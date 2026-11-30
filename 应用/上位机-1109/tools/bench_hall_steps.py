"""Passive magnetic-target Hall capture, stationary samples only; legacy step defaults to 0.15 mm."""
from collections import deque
from contextlib import contextmanager
from dataclasses import asdict
import csv
import json
import math
import statistics
import time

from bench_force_sweep import bracket, validate_sweep_config
from bench_hall_capture import require_hall_origin, sample_key
from bench_hall_position import SourceHallPosition, source_profile, profile_with_params
from bench_rs485 import HistoryOverflow
from bench_scale_filter import ACCEPTED, PENDING, REJECTED, UNCHECKED
from bench_static_capture import StaticCapture, Stopped
from bench_stepper import wait_stopped
from bench_travel import ManualMove, PositionNoProgress, stable_scale


STEP_MM = .15
SAMPLE_WAIT_TIMEOUT_S = 120.0


class _InsufficientStepSamples(RuntimeError):
    """Wait for more valid samples after rejected magnetic readings."""


class _SampleWindowRestart(Exception):
    """Motion or magnetic instability invalidated a candidate stationary window."""


POINT_FIELDS = ("point_index", "cycle", "direction", "target_mm", "magnetic_relative_mm", "magnetic_absolute_mm",
                "comparison_magnetic_mm", "magnetic_reference_mm", "magnetic_coordinate_sign", "plot_scale_sign",
                "actual_step_mm", "target_error_mm", "magnetic_range_mm", "hall_sin_raw_mean", "hall_cos_raw_mean",
                "hall_sin_raw_std", "hall_cos_raw_std", "source_hall_position_mm", "source_hall_position_std_mm",
                "reported_position_mm", "reported_position_std_mm", "comparison_position_source",
                "comparison_hall_position_mm", "comparison_hall_position_std_mm",
                "source_position_error_mm", "reported_position_error_mm", "position_error_mm", "hall_count", "scale_count", "motor_count",
                "first_hall_seq", "last_hall_seq", "start_mono_s", "end_mono_s", "motor_id", "motor_size")


def step_targets(start, end, cycles=1, step_mm=STEP_MM):
    if not all(math.isfinite(v) for v in (start, end)) or not isinstance(cycles, int) or not 1 <= cycles <= 100:
        raise ValueError("逐点起止位置须有限，往返次数须为 1..100 整数")
    if not math.isfinite(step_mm) or step_mm <= 0:
        raise ValueError("逐点间距须为有限正数")
    count = math.floor((abs(end-start)+1e-9)/step_mm)
    if count < 1:
        raise ValueError(f"逐点行程至少需要 {step_mm:g} mm")
    if (count*2+1)*cycles > 10001:
        raise ValueError("逐点采集最多 10001 个测点，请减少行程或往返次数")
    sign = 1 if end > start else -1
    grid = [round(start+sign*i*step_mm, 9) for i in range(count+1)]
    result = []
    for cycle in range(1, cycles+1):
        result.extend((cycle, "outbound", target) for target in grid)
        result.extend((cycle, "return", target) for target in reversed(grid[:-1]))
    return result


def capture_targets(config):
    step_mm=config.get('step_mm',STEP_MM)
    if not config.get('combined_force_hall'):
        return step_targets(config['start_mm'],config['end_mm'],config['cycles'],step_mm)
    start,end=config['start_mm'],config['end_mm']
    # 力与霍尔联测覆盖终点余量，且远端保留独立去/回程采样。
    base=step_targets(start,end,config['cycles'],step_mm)
    grid=[target for cycle,direction,target in base if cycle==1 and direction=='outbound']
    tolerance=config.get('arrival_mm',.03)
    if not math.isfinite(tolerance) or not 0<tolerance<step_mm/2:
        raise ValueError(f'联测到位容差须小于 {step_mm:g} mm 步长的一半')
    remainder=abs(grid[-1]-end)
    if remainder>1e-9:
        # 极短余量会落在上一点的到位容差内，导致不移动却重复采样。
        if remainder<=max(step_mm/2,2*tolerance):grid[-1]=end
        else:grid.append(end)
    result=[(cycle,direction,target) for cycle in range(1,config['cycles']+1)
            for direction,targets in [('outbound',grid),('return',list(reversed(grid)))] for target in targets]
    if len(result)>10001:raise ValueError('联测最多 10001 个测点，请缩短行程或减少往返次数')
    return result


def validate_step_config(c, mechanics):
    raw, actual = validate_sweep_config(c, mechanics, require_separate_endpoints=False)
    targets = capture_targets(c)
    for name in ("step_settle_s", "step_sample_s", "step_stability_mm"):
        if not math.isfinite(c[name]):
            raise ValueError(name+" 须为有限数")
    if c["step_settle_s"] < 0 or not .2 <= c["step_sample_s"] <= 30:
        raise ValueError("停稳等待须非负，每点采样须为 0.2..30 秒")
    if not 0 < c["arrival_mm"] <= .3 or not 0 < c["step_stability_mm"] <= .02:
        raise ValueError("逐点到位容差须在 (0,0.3] mm；采样波动须在 (0,0.02] mm")
    if c["plot_scale_sign"] not in (-1, 1):
        raise ValueError("绘图磁栅方向须为 +1 或 -1")
    if c.get("comparison_position_source", "source") not in ("source", "reported"):
        raise ValueError("位置对比来源须为 source 或 reported")
    source_profile(c["can_motor_id"], c["small_firmware"])
    planned_end = max((p[2] for p in targets), key=lambda value: abs(value-c["start_mm"]))
    c.update(step_mm=c.get('step_mm',STEP_MM), planned_end_mm=planned_end, planned_points=len(targets))
    return raw, actual


def summarize_step(point, target, cycle, direction, calculated, scales, motors, c, previous=None):
    if len(calculated) < 5 or len(scales) < 3 or len(motors) < 2:
        raise _InsufficientStepSamples(f"停稳测点新鲜样本不足：霍尔{len(calculated)}、磁栅{len(scales)}、步进{len(motors)}")
    if any(m.alarm or m.state != 2 or abs(m.speed_rps) > .01 for m in motors):
        raise RuntimeError("逐点采样期间步进未停稳或存在报警")
    if max(m.position for m in motors)-min(m.position for m in motors) > 1:
        raise RuntimeError("逐点采样期间步进脉冲位置发生变化")
    if len({(s.reference_mm, s.coordinate_sign) for s in scales}) != 1:
        raise RuntimeError("逐点采样期间磁栅坐标改变")
    values = [s.value for s in scales]
    if any(not math.isfinite(v) or abs(v-target) > c["arrival_mm"] for v in values):
        raise RuntimeError("逐点采样期间磁栅超出目标容差，禁止将该点视为到位")
    if max(values)-min(values) > c["step_stability_mm"]:
        raise RuntimeError("逐点采样磁栅波动过大，请增加停稳等待并检查机构")
    # No extrapolation: only stationary Hall frames with bracketing BS2T data.
    paired = []
    for h, derived in calculated:
        try:
            a, b, u = bracket(scales, h.t, c["pair_gap_s"])
        except ValueError:
            continue
        magnetic = a.value+(b.value-a.value)*u
        absolute = a.absolute_mm+(b.absolute_mm-a.absolute_mm)*u
        paired.append((h, derived, magnetic, absolute))
    if len(paired) < 5:
        raise _InsufficientStepSamples("停稳测点双侧对齐的霍尔—磁栅样本不足，请增加采样时间")
    mean, std = statistics.fmean, statistics.pstdev
    magnetic = mean(p[2] for p in paired)
    native = mean(p[1]["source_hall_position_mm"] for p in paired)
    reported_values = [p[0].hall_mm for p in paired]
    if not all(math.isfinite(v) for v in reported_values):
        raise RuntimeError("板端位置反馈包含无效值，不能用于修正效果验证")
    reported = mean(reported_values)
    comparison_source = c.get("comparison_position_source", "source")
    comparison = reported if comparison_source == "reported" else native
    comparison_std = std(reported_values) if comparison_source == "reported" else std(p[1]["source_hall_position_mm"] for p in paired)
    row = dict(point_index=point, cycle=cycle, direction=direction, target_mm=target,
               magnetic_relative_mm=magnetic, magnetic_absolute_mm=mean(p[3] for p in paired),
               comparison_magnetic_mm=magnetic*c["plot_scale_sign"],
               magnetic_reference_mm=scales[0].reference_mm, magnetic_coordinate_sign=scales[0].coordinate_sign,
               plot_scale_sign=c["plot_scale_sign"], actual_step_mm=None if previous is None else magnetic-previous,
               target_error_mm=magnetic-target, magnetic_range_mm=max(values)-min(values),
               hall_sin_raw_mean=mean(p[0].sin_raw for p in paired), hall_cos_raw_mean=mean(p[0].cos_raw for p in paired),
               hall_sin_raw_std=std(p[0].sin_raw for p in paired), hall_cos_raw_std=std(p[0].cos_raw for p in paired),
               source_hall_position_mm=native, source_hall_position_std_mm=std(p[1]["source_hall_position_mm"] for p in paired),
               reported_position_mm=reported, reported_position_std_mm=std(reported_values),
               comparison_position_source=comparison_source, comparison_hall_position_mm=comparison,
               comparison_hall_position_std_mm=comparison_std,
               source_position_error_mm=native-magnetic*c["plot_scale_sign"],
               reported_position_error_mm=reported-magnetic*c["plot_scale_sign"],
               position_error_mm=comparison-magnetic*c["plot_scale_sign"], hall_count=len(paired), scale_count=len(scales),
               motor_count=len(motors), first_hall_seq=paired[0][0].seq, last_hall_seq=paired[-1][0].seq,
               start_mono_s=paired[0][0].t, end_mono_s=paired[-1][0].t,
               motor_id=c["can_motor_id"], motor_size=c["source_motor_size"])
    return row, paired


class HallStepCapture(StaticCapture):
    def __init__(self, service, mechanics, config, folder, history, can_check, release_dut,
                 log=lambda _: None, on_point=lambda _: None, *, resume=None, on_skip=lambda _: None):
        super().__init__(service, history, can_check, release_dut, mechanics, config, folder, log)
        profile = source_profile(config["can_motor_id"], config["small_firmware"])
        if config.get('hall_parameters') is not None:
            profile = profile_with_params(profile, config['hall_parameters'])
        self.decoder = SourceHallPosition(
            profile,
            verify_board_angle=config.get("verify_board_angle", True))
        self.config["source_motor_size"] = self.decoder.profile.motor_size
        self.calculated = deque(maxlen=30000)
        self.last_key = None
        self.on_point = on_point
        self.plot_files = []
        self.plot_warning = ""
        self.resume = resume
        self.on_skip = on_skip
        self.skipped_points = [dict(row) for row in resume.skipped_points] if resume is not None else []
        if resume is not None:
            self.rows = [dict(row) for row in resume.rows]
        self.scale_rejected_count = 0
        self.scale_pending_count = 0
        self.scale_unchecked_count = 0
        self.seq_gaps = []
        self._scale_rejection_generation = 0
        self._scale_rejection_logged = False
        self._scale_wait_deadline = None
        self.diag_since = time.monotonic()
        self.last_transport_summary = ""

    def _guard_data(self):
        guard = getattr(self.service, "_hall_step_guard_check", self.service._guard_check)
        return guard()

    @contextmanager
    def _scale_wait_budget(self, deadline):
        previous = self._scale_wait_deadline
        self._scale_wait_deadline = min(previous, deadline) if previous is not None else deadline
        try:
            yield
        finally:
            self._scale_wait_deadline = previous

    def check(self):
        deadline = self._scale_wait_deadline
        if deadline is None:
            deadline = time.monotonic() + self.config["point_timeout_s"]
        waiting = False
        while True:
            data = super().check()
            recover=getattr(self.service,"recover_scale_block",None)
            if recover is not None and recover(self.mechanics):
                # Refresh the snapshot after publishing the corrected accepted
                # value and re-run the passive-current check before using it.
                data = super().check()
            if self.service.motion_inhibit.is_set():
                raise Stopped("运动已停止 / 台架保护触发")
            s = data["scale"]
            if (s.reference_mm, s.coordinate_sign) != (self.config["scale_reference_mm"], self.config["coordinate_sign"]):
                raise RuntimeError("逐点过程中磁栅零点或方向改变，已停止")
            pending = getattr(self.service, "pending_scale_rejection", lambda: None)()
            confirming = getattr(self.service, "pending_scale_confirmation", lambda: None)()
            if pending is None and confirming is None:
                # A good reply can replace a rejected one after the guard snapshot.
                # Fetch it before handing data to stable_scale or the sample window.
                if time.monotonic()-s.t > self.config["stale_s"]:
                    if time.monotonic() >= deadline:
                        raise RuntimeError("等待新鲜磁栅读数超时，已退出采集")
                    self.cancel.wait(min(.01, max(0., deadline-time.monotonic())))
                    continue
                if waiting:
                    self.log("磁栅有效读数已恢复；重新确认到位和完整停稳窗口")
                return data
            sample = pending or confirming
            if (sample.reference_mm, sample.coordinate_sign) != (self.config["scale_reference_mm"], self.config["coordinate_sign"]):
                raise RuntimeError("逐点过程中磁栅零点或方向改变，已停止")
            self.drain_raw()
            if not waiting:
                if pending is None:
                    self.log("磁栅位置变化，等待步进反馈追平；暂不判定跳变，本步不追加或重发运动")
                else:
                    self.log("磁栅异常值已剔除，等待有效读数恢复；本步不追加或重发运动指令")
                waiting = True
            if time.monotonic() >= deadline:
                raise RuntimeError("磁栅读数持续未确认：等待有效读数恢复超时，已退出采集")
            self.cancel.wait(min(.01, max(0., deadline-time.monotonic())))

    def _classify_scale_sample(self, sample):
        state = getattr(sample, "filter_state", "") or ACCEPTED
        if state == REJECTED:
            self.scale_rejected_count += 1
            self._scale_rejection_generation += 1
            if not self._scale_rejection_logged:
                self.log(f"剔除磁栅读数 {sample.value:.6f} mm：{sample.rejection_reason}")
                self._scale_rejection_logged = True
        elif state == PENDING:
            self.scale_pending_count += 1
        elif state == UNCHECKED:
            self.scale_unchecked_count += 1
        else:
            self._scale_rejection_logged = False

    def drain_raw(self):
        for role in ("scale", "stepper", "force"):
            reader = getattr(self.service, "raw_readings_since", None) or self.service.readings_since
            try:
                samples = reader(role, self.last_seq.get(role))
            except HistoryOverflow as exc:
                raise RuntimeError(f"{role} 接收缓冲溢出（历史 20000 条已被覆盖），逐点采集停止") from exc
            expected = self.last_seq.get(role)
            for sample in samples:
                if expected is not None and sample.seq != expected+1:
                    # 读取失败不再占用序号；这里只记录异常缺口，不据此报“溢出”。
                    gap = sample.seq-expected-1
                    self.seq_gaps.append(dict(role=role, expected=expected+1, received=sample.seq,
                                              missing=gap, host_s=time.time()))
                    self.log(f"{role} 序号缺口 {gap} 条（{expected+1}→{sample.seq}）；"
                             f"按实际数据继续，仅历史覆盖才判溢出")
                expected = sample.seq
                self.last_seq[role] = sample.seq
                self._row("raw_"+role, asdict(sample))
                if role == "scale":
                    self._classify_scale_sample(sample)
        history = self.hall_history()
        if not history:
            return
        if self.last_key is None:
            # Seed on the latest frame before any move. Its board position/zero
            # supplies the initial cycle; do not pretend earlier history is new.
            history = history[-1:]
        for sample in history:
            if self.last_key is not None and sample_key(sample) <= self.last_key:
                continue
            derived = self.decoder.update(sample)
            self.last_key = sample_key(sample)
            self.calculated.append((sample, derived))
            self._row("raw_hall", dict(asdict(sample), **derived))

    def arrive(self, target):
        # Arrival acceptance must not skip targets that fall within the arrival tolerance.
        half_pulse_mm = self.mechanics.mm_per_rev / self.mechanics.pulses_per_rev / 2
        with self._scale_wait_budget(time.monotonic()+self.config["point_timeout_s"]):
            return ManualMove.arrive(self, target, skip_tolerance_mm=min(self.config["arrival_mm"], half_pulse_mm))

    def _check_sample_deadline(self, deadline, target):
        if time.monotonic() >= deadline:
            raise RuntimeError(f"测点 {target:.6f} mm 等待连续停稳采样超过 120 s；已退出采集")

    def _wait_sample_phase(self, seconds, target, deadline):
        """Require a quiet phase; one bad frame invalidates the whole attempt."""
        phase_start = time.monotonic()
        rejection_generation = self._scale_rejection_generation
        phase_end = phase_start + seconds
        while True:
            self._check_sample_deadline(deadline, target)
            data = self.check()
            self.drain_raw()
            if self._scale_rejection_generation != rejection_generation:
                raise _SampleWindowRestart("磁栅异常值被剔除，需重新建立完整采样窗口")
            motor = data["stepper"]
            if motor.alarm:
                raise RuntimeError(f"逐点采样期间步进报警 {motor.alarm}")
            if not math.isfinite(motor.speed_rps):
                raise RuntimeError("逐点采样期间步进速度反馈无效")
            if motor.state != 2 or abs(motor.speed_rps) > .01:
                raise _SampleWindowRestart()
            if abs(data["scale"].value-target) > self.config["arrival_mm"]:
                raise RuntimeError("逐点采样期间磁栅超出目标容差")
            if not math.isfinite(data["scale"].value):
                raise RuntimeError("逐点采样期间磁栅实测位置无效")
            scales = [s.value for s in self.service.readings_since("scale", None) if s.t >= phase_start]
            if any(not math.isfinite(v) for v in scales):
                raise RuntimeError("逐点采样期间磁栅实测位置无效")
            if scales and max(scales)-min(scales) > self.config["step_stability_mm"]:
                raise _SampleWindowRestart("磁栅读数变化，需重新等待稳定")
            # Inspect every received frame, including frames superseded between
            # two checks of the latest snapshot. Never average a speed spike away.
            for sample in self.service.readings_since("stepper", None):
                if sample.t < phase_start:
                    continue
                if sample.alarm:
                    raise RuntimeError(f"逐点采样期间步进报警 {sample.alarm}")
                if not math.isfinite(sample.speed_rps):
                    raise RuntimeError("逐点采样期间步进速度反馈无效")
                if sample.state != 2 or abs(sample.speed_rps) > .01:
                    raise _SampleWindowRestart()
            now = time.monotonic()
            self._check_sample_deadline(deadline, target)
            if now >= phase_end:
                return now
            self.cancel.wait(min(.01, phase_end-now, deadline-now))

    def sample_point(self, target, index, cycle, direction):
        deadline = time.monotonic() + SAMPLE_WAIT_TIMEOUT_S
        with self._scale_wait_budget(deadline):
            return self._sample_point(target, index, cycle, direction, deadline)

    def validate_point(self, row):
        """Subclasses validate additional channels before committing any point files."""
        verify=getattr(self.service,'validate_motion_reference',None)
        if verify:
            data=self.check()
            verify(data['scale'],data['stepper'],self.mechanics)

    def _sample_point(self, target, index, cycle, direction, deadline):
        # A single deadline covers all settling, sampling and bracket retries.
        # Retrying a candidate window never issues another movement command.
        self.log(f"测点 {index}：等待 |速度|≤0.01 rps 的连续采样窗口，最多 120 s")
        def check_waiting():
            self._check_sample_deadline(deadline, target)
            return self.check()
        while True:
            self._check_sample_deadline(deadline, target)
            try:
                stable_scale(self.service, check=check_waiting, drain=self.drain_raw,
                             timeout=deadline-time.monotonic())
                self._wait_sample_phase(self.config["step_settle_s"], target, deadline)
                begin = time.monotonic()
                end = self._wait_sample_phase(self.config["step_sample_s"], target, deadline)
                # Require the following magnetic bracket to remain quiet too.
                bracket_end = self._wait_sample_phase(self.config["pair_gap_s"], target, deadline)
                calculated = [(h, d) for h, d in self.calculated if begin <= h.t <= end]
                window = lambda role: [s for s in self.service.readings_since(role, None)
                                       if begin <= s.t <= bracket_end]
                motors = window("stepper")
                if any(m.alarm for m in motors):
                    raise RuntimeError("逐点采样期间步进存在报警")
                if any(not math.isfinite(m.speed_rps) for m in motors):
                    raise RuntimeError("逐点采样期间步进速度反馈无效")
                if any(m.state != 2 or abs(m.speed_rps) > .01 for m in motors):
                    raise _SampleWindowRestart()
                scales = window("scale")
                if scales and max(s.value for s in scales)-min(s.value for s in scales) > self.config["step_stability_mm"]:
                    raise _SampleWindowRestart("磁栅读数变化，需重新等待稳定")
                previous = float(self.rows[-1]["magnetic_relative_mm"]) if self.rows else None
                row, paired = summarize_step(index, target, cycle, direction, calculated,
                                             scales, motors, self.config, previous)
                self.validate_point(row)
                self._check_sample_deadline(deadline, target)
                break
            except _InsufficientStepSamples:
                self.log(f"测点 {index}：有效磁栅配对样本不足，继续读取下一条并重建采样窗口")
            except _SampleWindowRestart as exc:
                reason = str(exc) or "速度或运动状态发生变化"
                self.log(f"测点 {index}：{reason}，当前窗口作废，在原位置重新等待停稳")
            except RuntimeError:
                self._check_sample_deadline(deadline, target)
                raise
        for h, derived, magnetic, absolute in paired:
            self._row("point_hall_samples", dict(point_index=index, cycle=cycle, direction=direction,
                      target_mm=target, magnetic_relative_mm=magnetic, magnetic_absolute_mm=absolute,
                      comparison_magnetic_mm=magnetic*self.config["plot_scale_sign"], **asdict(h), **derived))
        self._row("hall_step_points", row, POINT_FIELDS)
        self.rows.append(row)
        self.on_point(row)
        self.log(f"逐点 {index}/{self.config['planned_points']}：设定 {row['target_mm']:.5f} mm；磁栅实测 {row['magnetic_relative_mm']:.5f} mm；"
                 f"Sin {row['hall_sin_raw_mean']:.2f} / Cos {row['hall_cos_raw_mean']:.2f}；对比位置 {row['comparison_hall_position_mm']:.5f} mm；来源 {row['comparison_position_source']}")

    def execute(self):
        guard = getattr(self.service, "scale_jump_filter", None)
        if guard is None:
            return self._execute()
        # Pending must resolve well inside stale_s (1 s in production), otherwise
        # the guard would see an ageing accepted value and stop the bench.
        stale = float(self.config.get("stale_s", 1.))
        confirm = max(.15, min(.6, stale-.3))
        with guard(self.mechanics, confirm_s=confirm):
            return self._execute()

    def _transport_diagnostics(self):
        """One run's failed frames, stop triggers, sequence gaps and filter counters."""
        data = dict(io_errors=[], stop_events=[], first_io_error=None, error_counts={},
                    scale_filter=None, seq_gaps=list(self.seq_gaps),
                    scale_wait=dict(rejected=self.scale_rejected_count, pending=self.scale_pending_count,
                                    unchecked=self.scale_unchecked_count),
                    scale_block_recovery=dict(
                        count=getattr(self.service, "_scale_recovery_count", 0),
                        last=getattr(self.service, "_scale_recovery_last", None)),
                    summary="")
        collector = getattr(self.service, "transport_diagnostics", None)
        if collector is not None:
            data.update(collector(self.diag_since, self.diag_since))
        errors = data.get("io_errors") or []
        first = errors[0] if errors else None
        describe = getattr(self.service, "describe_io_error", None)
        data["summary"] = describe(first) if (first is not None and describe is not None) else ""
        data["seq_gaps"] = list(self.seq_gaps)
        data["note"] = ("读取失败不再占用序号，seq_gaps 只在异常时记录；真正历史覆盖由 HistoryOverflow 判定。"
                        "io_errors 只含本任务；first_io_error 与 error_counts 为连接以来累计，"
                        "stop_events 保存 323 停止命令与触发原因。")
        return data

    def _skip_no_progress(self, exc, index, cycle, direction, target):
        # No sampling has started. A typed failure only follows completed pulse
        # readback and a fresh stable ruler window; other faults must propagate.
        self.check()
        row = dict(point_index=index, cycle=cycle, direction=direction, target_mm=target,
                   start_mm=exc.start.value, end_mm=exc.end.value,
                   target_error_mm=exc.end.value-target, progress_mm=exc.progress_mm,
                   reason_code='position_no_progress', reason=str(exc), host_s=time.time())
        skipped = self.skipped_points + [row]
        path = self.folder/'skipped_points.json'
        temporary = path.with_suffix('.json.tmp')
        temporary.write_text(json.dumps(skipped, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')
        temporary.replace(path)
        self.skipped_points = skipped
        self.log(f"跳过第 {index} 点（{'去程' if direction=='outbound' else '回程'}，目标 {target:.6f} mm）："
                 f"磁栅 {exc.end.value:.6f} mm，误差 {exc.end.value-target:+.6f} mm；"
                 "补走未向目标产生足够位移，本点不采样，继续下一个计划点")
        self.on_skip(row)

    def _capture_targets(self, targets):
        # The cursor counts both committed measurements and explicit skips.
        # Accepted rows keep their planned indices, including after a restart.
        completed = self.resume.completed if self.resume is not None else 0
        for index, (cycle, direction, target) in enumerate(targets[completed:], completed+1):
            data = self.check()
            already_moved = self.resume is not None and index == completed+1 and self.resume.pending_move_completed
            if already_moved:
                if abs(data['scale'].value-target) > self.config['arrival_mm']:
                    raise RuntimeError('中断前已发送位移，但当前磁栅未到目标；禁止自动补走')
                self.log(f'第 {index} 点的位移已在中断前完成，原位置重采，不重复发送')
            else:
                try:
                    self.arrive(target)
                except PositionNoProgress as exc:
                    if not (self.config.get('combined_force_hall') and self.config.get('skip_no_progress_point')):
                        raise
                    self._skip_no_progress(exc, index, cycle, direction, target)
                    continue
            self.sample_point(target, index, cycle, direction)

    def _execute(self):
        c = self.config
        self.diag_since = time.monotonic()
        validate_step_config(c, self.mechanics)
        targets = capture_targets(c)
        if self.resume is not None:
            from bench_hall_resume import validate_resume_config
            validate_resume_config(self.resume, c, self.mechanics)
            if not self.folder.is_dir():
                raise RuntimeError("续测目录不存在，不能继续；请恢复原工件记录后重试")
        else:
            self.folder.mkdir(parents=True, exist_ok=False)
        self.state = "running"
        active_filter = getattr(self.service, "_scale_jump_filter", None)
        metadata = dict(config=c, mechanics=asdict(self.mechanics), bus=self.service.metadata(),
                        hall_position=self.decoder.metadata(),
                        motion=f"{c['step_mm']:g} mm magnetic target grid; verified finite pulses; bounded ruler correction={bool(c.get('allow_arrival_correction'))}",
                        endpoint=("combined capture includes terminal remainder and both endpoint direction samples" if c.get('combined_force_hall')
                                  else f"only full {c['step_mm']:g} mm steps; unused terminal remainder is not moved"),
                        sampling="continuous quiet window, abs(speed)<=0.01 rps; transient speed restarts settling/sample/bracket; raw frames preserved",
                        sample_wait_timeout_s=SAMPLE_WAIT_TIMEOUT_S,
                        scale_jump_filter=dict(
                            enabled=active_filter is not None,
                            threshold_mm=getattr(active_filter, "jump_mm", .3),
                            confirm_s=getattr(active_filter, "confirm_s", None),
                            settle_s=getattr(self.service, "_scale_filter_settle_s", None),
                            policy=("only confirmed standstill readings anchor the filter; moving readings are unchecked; "
                                    "a threshold excess is pending until stepper feedback catches up, then rejected")),
                        graph="selected board-reported final feedback or raw-ADC source replay versus magnetic position times plot_scale_sign; both saved; no zero/scale refit",
                        comparison_position_source=c.get("comparison_position_source", "source"))
        if self.resume is not None:
            metadata["resume"] = dict(source_folder=str(self.resume.folder), completed_points=len(self.resume.rows),
                                      processed_points=self.resume.completed, skipped_count=len(self.resume.skipped_points),
                                      next_point=self.resume.completed+1, raw_previous_folder="previous_capture",
                                      pending_move_completed=self.resume.pending_move_completed, source_sha256=self.resume.source_hashes)
        if self.resume is None:
            handle = open(self.folder/"hall_step_points.csv", "x", newline="", encoding="utf-8-sig")
            self.writers["hall_step_points"] = csv.DictWriter(handle, fieldnames=POINT_FIELDS)
            self.writers["hall_step_points"].writeheader()
            handle.flush()  # A skip can be committed before the first accepted sample.
        else:
            with open(self.folder/"hall_step_points.csv", encoding="utf-8-sig", newline="") as existing:
                header = next(csv.reader(existing), [])
            if header != list(POINT_FIELDS):
                raise RuntimeError("上次记录的测点列与当前版本不一致，不能追加续测；请保留原始数据并重新测量")
            # utf-8 (not utf-8-sig): appending must not insert a second BOM.
            handle = open(self.folder/"hall_step_points.csv", "a", newline="", encoding="utf-8")
            self.writers["hall_step_points"] = csv.DictWriter(handle, fieldnames=POINT_FIELDS)
        self.files["hall_step_points"] = handle
        (self.folder/"config.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf8")
        self.last_seq = {role: s.seq for role, s in self.service.snapshot()[0].items()}
        try:
            if self.resume is not None:
                from bench_hall_resume import seed_resume_files, validate_resume_live
                seed_resume_files(self, self.resume)
            self.release_dut()
            start = stable_scale(self.service, check=self.check, drain=self.drain_raw, timeout=c["point_timeout_s"])
            if self.resume is None:
                require_hall_origin(start, c)
            else:
                info = validate_resume_live(self.resume, start, self.hall_history()[-1],
                                            self.check()["stepper"], self.mechanics)
                self.log(f"继续：保留 {len(self.rows)} 个有效点、{len(self.skipped_points)} 个跳过点（上一目标 {info['resumed_from']:.6f} mm），"
                         f"当前磁栅 {info['current_mm']:.6f} mm；从第 {info['completed']+1} 点开始")
            self._capture_targets(targets)
            self.state = "completed"
        except Stopped as exc:
            self.state, self.error = "stopped", str(exc)
        except Exception as exc:
            self.state, self.error = "failed", str(exc)
        finally:
            stop = None
            try:
                stop = self.service.stop_motion()
            except Exception as exc:
                self.state = "failed"
                self.error += "；步进停止请求失败："+str(exc)
            try:
                self.release_dut()
            except Exception as exc:
                self.state = "failed"
                self.error += "；被测电机关闭失败："+str(exc)
            try:
                if stop is None:
                    raise RuntimeError("停止请求未提交")
                stop.result(2)
                wait_stopped(self.service, allow_disabled=True)
            except Exception as exc:
                self.service.stop_unconfirmed = True
                self.state = "failed"
                self.error += "；步进停止未确认："+str(exc)
            try:
                self.drain_raw()
            except Exception as exc:
                self.state = "failed"
                self.error += "；原始数据保存失败："+str(exc)
            finally:
                for f in self.files.values():
                    f.close()
            try:
                from bench_hall_step_plot import export_step_plots
                self.plot_files, self.plot_warning = export_step_plots(self.folder, self.rows)
            except Exception as exc:
                self.plot_warning = "数据已保存，绘图失败："+str(exc)
            diagnostics = {}
            if self.folder.is_dir():
                try:
                    diagnostics = self._transport_diagnostics()
                    (self.folder/"通信诊断.json").write_text(
                        json.dumps(diagnostics, ensure_ascii=False, indent=2), encoding="utf8")
                except Exception as exc:
                    self.plot_warning = ((self.plot_warning+"；") if self.plot_warning else "")+"通信诊断保存失败："+str(exc)
                summary = diagnostics.get("summary") or ""
                if summary:
                    self.last_transport_summary = summary
                    if self.state in ("failed", "stopped"):
                        # The original error stays first; the failed frame follows it.
                        self.error = (self.error+"；" if self.error else "")+"首发通信异常："+summary
                transport = dict(summary=summary,
                                 io_errors=len(diagnostics.get("io_errors") or []),
                                 stop_events=len(diagnostics.get("stop_events") or []),
                                 seq_gaps=len(self.seq_gaps),
                                 scale_pending=self.scale_pending_count,
                                 scale_unchecked=self.scale_unchecked_count)
                for name, value in (("commands", self.service.command_log),
                                    ("result", dict(state=self.state, error=self.error, points=len(self.rows),
                                                    processed_points=len(self.rows)+len(self.skipped_points),
                                                    skipped_count=len(self.skipped_points), skipped_points=self.skipped_points,
                                                    planned_points=len(targets), scale_rejected_count=self.scale_rejected_count,
                                                    transport=transport, plot_files=self.plot_files,
                                                    plot_warning=self.plot_warning))):
                    (self.folder/(name+".json")).write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding="utf8")
        return self.rows
