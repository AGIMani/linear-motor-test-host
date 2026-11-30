"""Power-off roundtrip force measurement: exact finite pulses, then stopped windows.

No CAN dependency, dynamic interpolation or alarm clearing. Production may opt
into bounded ruler correction before stationary sampling. Transient motor settling
restarts the stationary window, never the movement. All raw samples are preserved; hard faults still stop the run.
"""
from dataclasses import asdict
import csv
import json
import math
import statistics
import time

from bench_static_capture import StaticCapture, Stopped
from bench_stepper import wait_stopped, MotionNotStopped
from bench_force_plot import svg_chart

STEP_PULSES = 100


class StationaryWindowInterrupted(RuntimeError):
    """Only transient motor motion may retry a window at the same position."""


class InvalidForcePoint(RuntimeError):
    """Measurement rejection; continuation still requires independent guards."""


FIELDS = ("cycle", "direction", "phase", "point_index", "leg_point_index", "move_pulses",
          "cumulative_pulses", "target_mm", "host_s", "sample_start_host_s", "sample_end_host_s",
          "position_mm", "absolute_position_mm", "reference_mm", "stroke_mm",
          "scale_std_mm", "scale_range_mm", "force_raw", "force_unit", "force_N", "force_std_N",
          "force_min_N", "force_max_N", "motor_position_pulse", "motor_target_pulse",
          "motor_speed_rps", "motor_alarm", "motor_state", "scale_samples", "force_samples",
          "motor_samples", "scale_mean_host_s", "force_mean_host_s", "motor_mean_host_s",
          "scale_force_mean_gap_ms", "scale_first_seq", "scale_last_seq", "force_first_seq",
          "force_last_seq", "motor_first_seq", "motor_last_seq", "valid_pair", "stationary",
          "error_reason", "target_stroke_mm", "observed_position_mm", "observed_force_N")


def pulse_plan(start, end, mechanics):
    """100-pulse chunks plus remainder; quantize inward at the far endpoint."""
    mechanics.validate()
    mechanics.check_position(start)
    mechanics.check_position(end)
    unit = mechanics.mm_per_rev / mechanics.pulses_per_rev
    total = math.floor(abs(end-start)/unit + 1e-8)
    if total < 1:
        raise ValueError("往返行程不足一个脉冲")
    if math.ceil(total/STEP_PULSES) > 10000:
        raise ValueError("单程最多 10000 步，请缩短测试行程")
    sign = (1 if end > start else -1) * mechanics.direction
    whole, remainder = divmod(total, STEP_PULSES)
    return [sign*STEP_PULSES]*whole + ([sign*remainder] if remainder else [])


def validate_static_force_config(c, mechanics):
    if c.get("physical_power_off_confirmed") is not True:
        raise ValueError("必须确认已物理断开被测电机功率电源")
    mechanics.validate()
    for name in ("start_mm", "end_mm", "speed_mm_s", "settle_s", "sample_s",
                 "arrival_mm", "stability_mm", "point_timeout_s"):
        if not math.isfinite(c[name]):
            raise ValueError(f"{name} 须为有限数")
    if c["settle_s"] < 0 or any(c[k] <= 0 for k in ("sample_s", "arrival_mm", "stability_mm", "point_timeout_s")):
        raise ValueError("停稳时间须非负；采样时间、容差、位移范围和超时须为正数")
    if c["arrival_mm"] >= STEP_PULSES*mechanics.mm_per_rev/mechanics.pulses_per_rev/2:
        raise ValueError("到位容差须小于 100 pulse 步长的一半，避免混淆相邻测点")
    if not isinstance(c["cycles"], int) or not 1 <= c["cycles"] <= 100:
        raise ValueError("往返次数须为 1..100 的整数")
    pulse_plan(c["start_mm"], c["end_mm"], mechanics)
    return mechanics.speed(c["speed_mm_s"])


class ForceStatic(StaticCapture):
    def __init__(self, service, mechanics, config, folder, log=lambda _:None,
                 on_row=lambda _:None, power_check=lambda:None):
        super().__init__(service, lambda:[], lambda:None, lambda:None, mechanics, config, folder, log)
        self.on_row, self.power_check = on_row, power_check
        self.points = []
        self.stationary_events = []
        self.coordinate_frame = None
        self.motor_origin = None
        self.expected_motor = None
        self.expected_stopped_target = None
        self.resume_cancel = None
        self.plan = []
        self.prefix = []
        self.origin = None
        self.next_point = 0
        self.pending = None
        self.pause_snapshot = None
        self.attempts = []
        self.metadata = {}
        self.corrected_motion_pending = False
        self.force_limit = service.guard[1] if getattr(service, "guard", None) else None
        self.stale_s = service.guard[2] if getattr(service, "guard", None) else 1

    @property
    def total_points(self):
        return 2*(len(self.plan)+1)*self.config["cycles"] if self.plan else 0

    @property
    def can_resume(self):
        return bool(self.plan and self.next_point < self.total_points
                    and self.state in ("failed", "stopped") and self.pause_snapshot
                    and not self.corrected_motion_pending)

    def _row(self, name, data, fields=None):
        # Resuming appends to the same files, with a single header and BOM.
        if name not in self.files:
            path = self.folder/(name+".csv")
            exists = path.exists() and path.stat().st_size > 0
            f = open(path, "a" if exists else "x", encoding="utf-8-sig", newline="")
            self.files[name] = f
            self.writers[name] = csv.DictWriter(f, fieldnames=fields or list(data))
            if not exists:
                self.writers[name].writeheader()
        self.writers[name].writerow(data)
        self.files[name].flush()

    def _checkpoint(self):
        data = dict(version=1, state=self.state, next_point=self.next_point,
                    total_points=self.total_points, pending=self.pending,
                    expected_motor=self.expected_motor, pause_snapshot=self.pause_snapshot,
                    corrected_motion_pending=self.corrected_motion_pending,
                    coordinate_frame=self.coordinate_frame, attempts=self.attempts,
                    resume_scope="same application and serial session; live state must match pause")
        temp = self.folder/"resume_checkpoint.tmp"
        temp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf8")
        temp.replace(self.folder/"resume_checkpoint.json")

    def _job(self, cursor):
        n = len(self.plan)+1
        cycle0, offset = divmod(cursor, 2*n)
        returning = offset >= n
        index = offset % n
        cumulative = self.prefix[-1-index] if returning else self.prefix[index]
        previous = cumulative if index == 0 else (self.prefix[-index] if returning else self.prefix[index-1])
        unit = self.mechanics.mm_per_rev/self.mechanics.pulses_per_rev*self.mechanics.direction
        return dict(cycle=cycle0+1, direction="return" if returning else "outbound", index=index,
                    pulses=cumulative-previous, cumulative=cumulative,
                    target=round(self.origin+cumulative*unit, 12),
                    expected_start=round(self.origin+previous*unit, 12),
                    motor_before=self.motor_origin+previous, motor_after=self.motor_origin+cumulative)

    def _commit_point(self):
        if self.plan:
            self.next_point += 1
            self.pending = None
            self._checkpoint()

    def check(self):
        if self.cancel.is_set() or (self.resume_cancel is not None and self.resume_cancel.is_set()):
            raise Stopped("用户停止")
        self.power_check()
        samples = self.service._guard_check()
        scale = samples["scale"]
        frame = (scale.reference_mm, scale.coordinate_sign)
        if self.coordinate_frame is None:
            self.coordinate_frame = frame
        elif frame != self.coordinate_frame:
            raise RuntimeError("磁栅参考点 / 坐标方向发生变化；禁止继续运动")
        if not all(math.isfinite(samples[r].value) for r in ("scale", "force")):
            raise RuntimeError("磁栅或力反馈为非有限数；禁止继续运动")
        if self.service.motion_inhibit.is_set():
            raise Stopped("运动已被停止 / 保护触发")
        if any(n > self.error_baseline.get(role, 0) for role, n in self.service.error_totals().items()):
            raise RuntimeError("本轮发生通信错误，请检查后重采")
        return samples

    def _stationary_event(self, kind, reason, target, motor=None):
        event = dict(host_s=time.time(), kind=kind, reason=reason, target_mm=target,
                     saved_points=len(self.rows))
        if motor is not None:
            event.update(motor_seq=motor.seq, motor_state=motor.state,
                         motor_speed_rps=motor.speed_rps, motor_position_pulse=motor.position)
        self.stationary_events.append(event)
        self.log(f"静止测力：{reason}；原地重新停稳 / 采样，不重发运动命令")

    def _check_stationary_safety(self, data, target, motor_target):
        motor = data["stepper"]
        if motor.alarm or motor.state not in (2, 3):
            raise RuntimeError("停稳 / 采样期间步进故障、脱机或状态无效")
        if not math.isfinite(motor.speed_rps):
            raise RuntimeError("步进速度反馈无效")
        if motor.target != motor_target:
            raise RuntimeError("停稳 / 采样期间步进目标改变；禁止继续运动")
        if target is not None and abs(data["scale"].value-target) > self.config["arrival_mm"]:
            raise InvalidForcePoint("停稳 / 采样窗口内磁栅偏离目标")

    def _settle(self, target, deadline, motor_target):
        data = self.check()
        motor = data["stepper"]
        last_seq = motor.seq
        quiet_since = time.monotonic()
        quiet_host = time.time()
        positions, fresh_stops = [], 0
        reported_seq = None
        while True:
            data = self.check(); motor = data["stepper"]
            self.drain_raw()
            self._check_stationary_safety(data, target, motor_target)
            # Examine all intervening feedback, not only the latest cache.
            new = self.service.readings_since("stepper", last_seq)
            for sample in new:
                last_seq = sample.seq
                if (sample.alarm or sample.state not in (2, 3) or sample.target != motor_target
                        or not math.isfinite(sample.speed_rps)):
                    raise RuntimeError("停稳期间步进故障 / 脱机 / 目标改变")
                moving = sample.state != 2 or abs(sample.speed_rps) > .01
                changed = positions and max(positions+[sample.position])-min(positions+[sample.position]) > 1
                if moving or changed:
                    quiet_since = time.monotonic(); quiet_host = time.time(); positions=[]; fresh_stops=0
                    self._stationary_event("settle_reset", "检测到短暂运动反馈，重新计算停稳时间", target, sample)
                    reported_seq = sample.seq
                elif sample.request_host_s >= quiet_host:
                    positions.append(sample.position); fresh_stops += 1
            if motor.state != 2 or abs(motor.speed_rps) > .01:
                quiet_since = time.monotonic(); quiet_host = time.time(); positions=[]; fresh_stops=0
                if reported_seq != motor.seq:
                    self._stationary_event("settle_reset", "检测到短暂运动反馈，重新计算停稳时间", target, motor)
                    reported_seq = motor.seq
            now = time.monotonic()
            if now >= deadline:
                if motor.state == 2 and abs(motor.speed_rps) <= .01 and fresh_stops < 2:
                    raise RuntimeError("停稳新鲜反馈样本不足，确认超时；未继续运动")
                raise RuntimeError("本点持续运动或反复不稳定，停稳 / 采样超时；未重发运动命令")
            if fresh_stops >= 2 and now-quiet_since >= self.config["settle_s"]:
                return motor_target
            self.cancel.wait(min(.01, deadline-now))

    def _hold(self, seconds, target, deadline, motor_target):
        finish = time.monotonic() + seconds
        positions = []
        while time.monotonic() < finish:
            data = self.check()
            motor = data["stepper"]
            self.drain_raw()
            self._check_stationary_safety(data, target, motor_target)
            if time.monotonic() >= deadline:
                raise RuntimeError("本点停稳 / 采样超时；未重发运动命令")
            if motor.state != 2 or abs(motor.speed_rps) > .01:
                raise StationaryWindowInterrupted("采样期间出现运动反馈，丢弃本窗口")
            positions.append(motor.position)
            if max(positions)-min(positions) > 1:
                raise StationaryWindowInterrupted("采样期间步进位置变化，丢弃本窗口")
            self.cancel.wait(min(.01, max(0, min(finish, deadline)-time.monotonic())))

    def _window(self, target=None, deadline=None):
        deadline = time.monotonic()+self.config["point_timeout_s"] if deadline is None else deadline
        motor_target = self.check()["stepper"].target
        while True:
            self._settle(target, deadline, motor_target)
            try:
                return self._sample_window(target, deadline, motor_target)
            except StationaryWindowInterrupted as exc:
                self._stationary_event("window_discarded", str(exc), target)
                # Same point, same overall deadline. Never call _advance or
                # move_pulses here: retry acquisition, not physical movement.

    def _sample_window(self, target, deadline, motor_target):
        start_mono, start_host = time.monotonic(), time.time()
        interruption = None
        try:
            self._hold(self.config["sample_s"], target, deadline, motor_target)
        except StationaryWindowInterrupted as exc:
            interruption = exc
        end_mono, end_host = time.monotonic(), time.time()
        self.check()
        if end_mono >= deadline:
            raise RuntimeError("本点停稳 / 采样超时；未重发运动命令")
        # Require the entire reading transaction to lie in the stationary
        # window, not a cached sample or a poll that began during movement.
        window = {role:[s for s in self.service.readings_since(role, None)
                        if start_mono <= s.t <= end_mono and s.request_host_s >= start_host
                        and s.receive_host_s <= end_host]
                  for role in ("scale", "force", "stepper")}
        scales, forces, motors = (window[r] for r in ("scale", "force", "stepper"))
        # Check even a motor transaction crossing a window boundary; excluding
        # it from statistics must not hide its alarm or movement feedback.
        overlapping = [m for m in self.service.readings_since("stepper", None)
                       if m.request_host_s <= end_host and m.receive_host_s >= start_host]
        if any(m.alarm or m.state not in (2, 3) or m.target != motor_target
               or not math.isfinite(m.speed_rps) for m in overlapping):
            raise RuntimeError("采样窗口内步进故障 / 脱机 / 目标改变")
        # Validate frame/units/numbers before any skippable measurement error.
        # A speed transient must never hide another fault.
        x = [s.value for s in scales]
        if any((s.reference_mm, s.coordinate_sign) != self.coordinate_frame for s in scales):
            raise RuntimeError("磁栅参考点 / 坐标方向发生变化")
        if len({s.unit_code for s in forces}) > 1:
            raise RuntimeError("静止窗口内力单位发生变化")
        if not all(math.isfinite(v) for v in x+[s.value for s in forces]+[s.raw for s in forces]):
            raise RuntimeError("静止窗口内出现非有限数")
        if x and max(x)-min(x) > self.config["stability_mm"]:
            raise InvalidForcePoint("静止窗口内磁栅跳变 / 未稳定")
        if target is not None and any(abs(v-target) > self.config["arrival_mm"] for v in x):
            raise InvalidForcePoint("静止窗口内磁栅未到位")
        if interruption is not None:
            raise interruption
        if any(m.state != 2 or abs(m.speed_rps) > .01 for m in overlapping):
            raise StationaryWindowInterrupted("采样原始反馈包含运动，丢弃本窗口")
        if overlapping and max(m.position for m in overlapping)-min(m.position for m in overlapping) > 1:
            raise StationaryWindowInterrupted("采样原始步进位置变化，丢弃本窗口")
        if not motors:
            raise RuntimeError("静止窗口缺少新鲜步进反馈，不能确认停止")
        if len(scales) < 3 or len(forces) < 2:
            raise InvalidForcePoint(f"静止窗口新鲜样本不足：磁栅{len(scales)}、力{len(forces)}；请增大每点采样时间")
        return start_host, end_host, window

    def _save_point(self, cycle, direction, leg_index, target, pulses, cumulative, window):
        start, end, data = window
        scales, forces, motors = (data[r] for r in ("scale", "force", "stepper"))
        mean, std = statistics.fmean, statistics.pstdev
        position = mean(s.value for s in scales)
        axis_sign = 1 if self.config["end_mm"] > self.config["start_mm"] else -1
        row = dict(cycle=cycle, direction=direction, phase="stationary", point_index=len(self.rows)+1,
            leg_point_index=leg_index, move_pulses=pulses, cumulative_pulses=cumulative,
            target_mm=target, host_s=(start+end)/2, sample_start_host_s=start, sample_end_host_s=end,
            position_mm=position, absolute_position_mm=mean(s.absolute_mm if s.absolute_mm is not None else s.value for s in scales),
            reference_mm=scales[0].reference_mm, stroke_mm=(position-self.config["start_mm"])*axis_sign,
            scale_std_mm=std(s.value for s in scales), scale_range_mm=max(s.value for s in scales)-min(s.value for s in scales),
            force_raw=mean(s.raw for s in forces), force_unit=forces[0].unit,
            force_N=mean(s.value for s in forces), force_std_N=std(s.value for s in forces),
            force_min_N=min(s.value for s in forces), force_max_N=max(s.value for s in forces),
            motor_position_pulse=mean(m.position for m in motors), motor_target_pulse=motors[-1].target,
            motor_speed_rps=mean(m.speed_rps for m in motors), motor_alarm=motors[-1].alarm, motor_state=motors[-1].state,
            scale_samples=len(scales), force_samples=len(forces), motor_samples=len(motors),
            scale_mean_host_s=mean(s.host_s for s in scales), force_mean_host_s=mean(s.host_s for s in forces),
            motor_mean_host_s=mean(m.host_s for m in motors),
            scale_force_mean_gap_ms=(mean(s.host_s for s in scales)-mean(s.host_s for s in forces))*1000,
            scale_first_seq=scales[0].seq, scale_last_seq=scales[-1].seq,
            force_first_seq=forces[0].seq, force_last_seq=forces[-1].seq,
            motor_first_seq=motors[0].seq, motor_last_seq=motors[-1].seq, valid_pair=True, stationary=True,
            error_reason="", target_stroke_mm=(target-self.config["start_mm"])*axis_sign,
            observed_position_mm=position, observed_force_N=mean(s.value for s in forces))
        self.rows.append(row)
        self._row("force_points", row, FIELDS)
        self._commit_point()
        self.on_row(row)
        self.log(f"往返{cycle} · {'去程' if direction=='outbound' else '回程'} 点{leg_index}：磁栅 {position:.4f} mm | 静止力 {row['force_N']:+.4f} N | {len(forces)} 样本")

    def _save_invalid(self, cycle, direction, leg_index, target, pulses, cumulative, reason):
        data = self.check()
        scale, force, motor = (data[r] for r in ("scale", "force", "stepper"))
        axis_sign = 1 if self.config["end_mm"] > self.config["start_mm"] else -1
        row = dict(cycle=cycle, direction=direction, phase="invalid", point_index=len(self.rows)+1,
            leg_point_index=leg_index, move_pulses=pulses, cumulative_pulses=cumulative,
            target_mm=target, target_stroke_mm=(target-self.config["start_mm"])*axis_sign,
            host_s=time.time(), valid_pair=False, stationary=False, error_reason=str(reason),
            observed_position_mm=scale.value, observed_force_N=force.value,
            reference_mm=scale.reference_mm, motor_position_pulse=motor.position,
            motor_target_pulse=motor.target, motor_speed_rps=motor.speed_rps,
            motor_alarm=motor.alarm, motor_state=motor.state)
        # Blank force_N/position_mm are intentional: these are observations,
        # not a valid paired measurement or a fabricated zero-force point.
        self.rows.append(row)
        self._row("force_points", row, FIELDS)
        self._commit_point()
        self.on_row(row)
        self.stationary_events.append(dict(kind="invalid_point", **row))
        self.log(f"往返{cycle} · {'去程' if direction=='outbound' else '回程'} 点{leg_index} ×：{reason}；保留无效点，确认安全后继续")

    def _confirm_safe_position(self, deadline):
        """Fresh stopped feedback and stable in-range scale, independent of grid.

        A stable scale offset may invalidate a point without changing the
        finite pulse plan. Persistent uncertainty, lost steps, or a changed
        motor target cannot be skipped.
        """
        start_host = time.time()
        motor = self.check()["stepper"]
        self._settle(None, deadline, motor.target)
        stopped_motor = self.check()["stepper"]
        while time.monotonic() < deadline:
            data = self.check()
            self.drain_raw()
            motor = data["stepper"]
            if motor.state != 2 or abs(motor.speed_rps) > .01:
                raise RuntimeError("继续前步进未停止；禁止继续运动")
            if motor.target != stopped_motor.target or abs(motor.position-stopped_motor.position) > 1:
                raise RuntimeError("继续前步进目标 / 停止位置改变；禁止继续运动")
            tolerance = max(1, math.ceil(self.config["arrival_mm"] *
                            self.mechanics.pulses_per_rev/self.mechanics.mm_per_rev))
            stopped_target = self.expected_motor if self.expected_stopped_target is None else self.expected_stopped_target
            if self.expected_motor is not None and (abs(motor.target-stopped_target) > 1
                    or abs(motor.position-self.expected_motor) > tolerance):
                raise RuntimeError("步进累计脉冲目标 / 反馈不符；禁止继续运动")
            scales = [s for s in self.service.readings_since("scale", None)
                      if s.request_host_s >= start_host]
            if any((s.reference_mm, s.coordinate_sign) != self.coordinate_frame for s in scales):
                raise RuntimeError("磁栅参考点 / 坐标方向发生变化")
            if any(not math.isfinite(s.value) for s in scales):
                raise RuntimeError("磁栅反馈无效")
            if len(scales) >= 3:
                recent = scales[-3:]
                if max(s.value for s in recent)-min(s.value for s in recent) <= self.config["stability_mm"]:
                    self.mechanics.check_position(data["scale"].value)
                    return data
            self.cancel.wait(.01)
        raise RuntimeError("磁栅持续不稳定 / 新鲜样本不足，无法确认安全位置；停止后续运动")

    def _capture_point(self, cycle, direction, index, target, pulses, cumulative, deadline, movement=None):
        try:
            if movement is not None:
                movement()
            self._save_point(cycle, direction, index, target, pulses, cumulative,
                             self._window(target, deadline=deadline))
        except InvalidForcePoint as exc:
            self._save_invalid(cycle, direction, index, target, pulses, cumulative, exc)
            self._confirm_safe_position(deadline)

    def _advance_to_ruler_target(self, pulses, target, deadline):
        """Keep the magnetic grid; account for verified extra pulses separately."""
        from bench_travel import ManualMove
        data = self._confirm_safe_position(deadline)
        before = data['stepper'].position
        remaining = deadline-time.monotonic()
        if remaining <= 0:
            raise RuntimeError('测点定位超时，未继续运动')
        move = ManualMove(self.service, self.mechanics,
                          dict(self.config, point_timeout_s=remaining), self.folder, self.log)
        move.cancel = self.cancel
        move.check = self.check
        move.drain_raw = self.drain_raw
        move._row = self._row
        # A cancelled correction may end beyond the old nominal pulse segment.
        # Never reconcile it as that segment on Resume; retain all saved points.
        self.corrected_motion_pending = True
        if self.pending is not None:
            self.pending['stage'] = 'ruler_positioning'
        self._checkpoint()
        move.arrive(target, data['scale'])
        motor = self.check()['stepper']
        actual_pulses = motor.position-before
        self.motor_origin += motor.position-(self.expected_motor+pulses)
        self.expected_motor = motor.position
        self.expected_stopped_target = motor.target
        corrections = move.config.get('arrival_corrections', [])
        if self.points:
            self.points[-1].update(actual_pulses=actual_pulses,
                                   arrival_corrections=corrections, stopped_t=motor.t)
        self.corrected_motion_pending = False
        if self.pending is not None:
            self.pending['stage'] = 'ruler_arrived'
        self._checkpoint()

    def _advance(self, pulses, expected_start, target, deadline=None):
        if self.config.get('allow_arrival_correction', False):
            deadline = time.monotonic()+self.config['point_timeout_s'] if deadline is None else deadline
            return self._advance_to_ruler_target(pulses, target, deadline)
        deadline = time.monotonic()+self.config["point_timeout_s"] if deadline is None else deadline
        self.mechanics.check_position(expected_start)
        self.mechanics.check_position(target)
        expected_motor = self.expected_motor + pulses
        # Both the planned grid and the stable measured projected endpoint
        # must remain in the independent safety range. Never correct offset.
        def on_start():
            if self.pending is not None:
                self.pending["stage"] = "start_attempted"
                self._checkpoint()
        while True:
            data = self._confirm_safe_position(deadline)
            before = data["stepper"]
            try:
                self.service.move_pulses(pulses, self.mechanics, data["scale"].value,
                                         self.config["arrival_mm"], on_start=on_start)
                break
            except MotionNotStopped:
                self._stationary_event("pre_start_wait", "启动前出现运动反馈，本步尚未发送，重新等待停稳", target)
        if self.pending is not None:
            self.pending["stage"] = "started"
            self._checkpoint()
        self.expected_motor = expected_motor
        self.expected_stopped_target = expected_motor
        launched = time.monotonic()
        deadline = launched + self.config["point_timeout_s"] if deadline is None else deadline
        previous = None
        stopped_at = None
        tolerance_pulse = max(1, math.ceil(self.config["arrival_mm"]*self.mechanics.pulses_per_rev/self.mechanics.mm_per_rev))
        while time.monotonic() < deadline:
            data = self.check()
            motor = data["stepper"]
            fresh_stop = (motor.seq > before.seq and motor.t > launched+.1 and motor.state == 2
                          and abs(motor.speed_rps) <= .01)
            if fresh_stop:
                if abs(motor.target-expected_motor) > 1 or abs(motor.position-expected_motor) > tolerance_pulse:
                    raise RuntimeError("步进停止但脉冲目标 / 反馈不符；禁止重发或自动补步")
                if previous and motor.seq > previous.seq and abs(motor.position-previous.position) <= 1:
                    stopped_at = motor.t
                if previous is None or motor.seq > previous.seq:
                    previous = motor
            else:
                previous = None
                stopped_at = None
            if stopped_at is not None and data["scale"].t > stopped_at:
                if self.points:
                    self.points[-1]["stopped_t"] = stopped_at
                if abs(data["scale"].value-target) > self.config["arrival_mm"]:
                    raise InvalidForcePoint("单步已停止但磁栅未到位 / 跳变")
                return
            self.drain_raw()
            self.cancel.wait(.01)
        raise RuntimeError("单步停止确认超时；请检查实机")

    def _scan_remaining(self):
        c = self.config
        while self.next_point < self.total_points:
            job = self._job(self.next_point)
            if self.pending is None:
                self.pending = dict(cursor=self.next_point, stage="not_started",
                                    remaining_pulses=job["pulses"], **job)
                self._checkpoint()
            pulses = self.pending["remaining_pulses"]
            started = time.monotonic()
            deadline = started+c["point_timeout_s"]
            if job["pulses"]:
                self.points.append(dict(cycle=job["cycle"], direction=job["direction"],
                    leg_point_index=job["index"], pulses=pulses, planned_pulses=job["pulses"],
                    target_mm=job["target"], start_t=started, attempt=len(self.attempts)))
            self.log(f"继续测点 {self.next_point+1}/{self.total_points} · {job['direction']} {pulses:+d} pulse → {job['target']:.4f} mm")
            unit = self.mechanics.mm_per_rev/self.mechanics.pulses_per_rev*self.mechanics.direction
            self._capture_point(job["cycle"], job["direction"], job["index"], job["target"],
                job["pulses"], job["cumulative"], deadline,
                movement=(lambda:self._advance(pulses, round(job["target"]-pulses*unit,12),
                                                job["target"], deadline=deadline)) if pulses else None)
            if job["pulses"]:
                self.points[-1].update(finished_t=time.monotonic(), valid_pair=self.rows[-1]["valid_pair"])

    def _prepare_resume(self):
        if not self.can_resume:
            raise RuntimeError("没有可继续的测力断点；起点尚未建立或任务已完成")
        # Read-only reconciliation happens before re-arming or any motion.
        motor = wait_stopped(self.service)
        data = self.service._guard_check()
        scale = data["scale"]
        pause = self.pause_snapshot
        if motor.alarm:
            raise RuntimeError("请先停稳并清除步进报警 / 警告")
        if (scale.reference_mm, scale.coordinate_sign) != self.coordinate_frame:
            raise RuntimeError("零点 / 坐标方向已变化，不能沿用原测力断点")
        if (abs(motor.position-pause["motor_position"]) > 1 or motor.target != pause["motor_target"]
                or abs(scale.value-pause["scale_mm"]) > self.config["arrival_mm"]):
            raise RuntimeError("暂停后位置或步进目标已变化，不能确认原断点；请重新开始测试")
        params = self.service.parameters()
        if params[242] != self.mechanics.pulses_per_rev or params[296] != 1:
            raise RuntimeError("驱动器脉冲换算 / 控制模式已变化，不能继续原测试")
        raw, _ = self.mechanics.speed(self.config["speed_mm_s"])
        if raw < max(params[301], params[302]):
            raise RuntimeError("驱动器起停速度已变化，不满足原测试速度")
        job = self._job(self.next_point)
        remaining = job["pulses"]
        if self.pending is not None and self.pending["stage"] == 'ruler_arrived':
            if abs(motor.position-job['motor_after']) > 1 or motor.target != job['motor_after']:
                raise RuntimeError('补走后的步进反馈已改变，不能继续原测点')
            remaining = 0
        elif self.pending is not None and self.pending["stage"] in ("start_attempted", "started", "reconciled"):
            lo, hi = sorted((job["motor_before"],job["motor_after"]))
            if not lo <= motor.position <= hi or motor.target not in (job["motor_before"],job["motor_after"],motor.position):
                raise RuntimeError("当前位置不在中断单步范围内，无法确定剩余脉冲")
            remaining = job["motor_after"]-motor.position
        elif abs(motor.position-job["motor_before"]) > 1 or motor.target != job["motor_before"]:
            raise RuntimeError("尚未启动的测点与步进当前位置不符，不能继续")
        # Keep all earlier attempts/rows; only the unresolved finite segment
        # can receive a new command after the operator presses Continue.
        self.service.set_temporary_speed(raw, self.config.get("accel_rps2",params[303]),
                                         self.config.get("decel_rps2",params[304]))
        if self.cancel.is_set() or (self.resume_cancel is not None and self.resume_cancel.is_set()):
            raise Stopped("用户停止恢复")
        self.service.arm(self.mechanics, self.force_limit, self.stale_s)
        self.pending = dict(cursor=self.next_point, stage="reconciled", remaining_pulses=remaining, **job)
        self.expected_motor = motor.position if remaining != job["pulses"] else job["motor_before"]
        self.expected_stopped_target = motor.target
        self.error_baseline = self.service.error_totals()
        self.check()
        self.log(f"恢复断点 {self.next_point+1}/{self.total_points}，剩余 {remaining:+d} pulse；原目录追加保存")

    def resume(self, cancel_prepare=None):
        if not self.can_resume:
            raise RuntimeError("没有可继续的测力断点，或本轮已完成")
        self.resume_cancel = cancel_prepare
        return self.execute(resuming=True)

    def execute(self, resuming=False):
        c = self.config
        _, c["actual_speed_mm_s"] = validate_static_force_config(c, self.mechanics)
        if not resuming:
            self.folder.mkdir(parents=True, exist_ok=False)
            self.metadata = dict(config=c, mechanics=asdict(self.mechanics), bus=self.service.metadata(),
            mode="power_off_stationary_roundtrip", step_pulses=STEP_PULSES,
            step_mm=STEP_PULSES*self.mechanics.mm_per_rev/self.mechanics.pulses_per_rev,
            endpoint_policy="final remainder; inward pulse quantization; reverse same pulse chunks",
            sampling="fresh stationary windows; arithmetic means and population standard deviations; no moving interpolation",
            stationary_policy="transient motor motion resets settle; interrupted windows discarded and reacquired at same point; shared point deadline; no motion retry",
            invalid_policy="measurement-only rejection saved with reason and blank paired values; resume fixed pulse plan after fresh stopped/stable safe-position checks; hard faults stop",
            power_off="operator-confirmed physical disconnection; not electronically verified",
            force_tare="software offset in bus.force_zero; signed raw transmitter values preserved")
            if c.get('allow_arrival_correction', False):
                self.metadata.update(
                    endpoint_policy='magnetic target grid; bounded ruler correction; actual pulses in points.json',
                    stationary_policy='verify pulse completion and ruler arrival before a new stationary sample window',
                    correction_resume_policy='completed corrections retain pulse accounting; interrupted positioning requires a new run')
            for role, s in self.service.snapshot()[0].items():
                self.last_seq[role] = s.seq
        metadata = self.metadata
        self.files, self.writers = {}, {}
        if resuming:
            self.cancel.clear()
        attempt = dict(start_host_s=time.time(), resumed=resuming, first_point=self.next_point)
        self.attempts.append(attempt)
        try:
            if resuming:
                self._prepare_resume()
                attempt["armed"] = True
            self.state, self.error = "running", ""
            self.check()
            # Verify current scale stability before its value is used for the
            # sole positioning move to the start. Subsequent moves use pulses.
            if not resuming:
                self._window()
                self.arrive(c["start_mm"])
                first_window = self._window(c["start_mm"])
                self.origin = round(statistics.fmean(s.value for s in first_window[2]["scale"]), 12)
                self.motor_origin = first_window[2]["stepper"][-1].position
                self.expected_motor = self.motor_origin
                self.expected_stopped_target = first_window[2]["stepper"][-1].target
                self.plan = pulse_plan(self.origin, c["end_mm"], self.mechanics)
                self.prefix = [0]
                for n in self.plan:
                    self.prefix.append(self.prefix[-1]+n)
                metadata.update(actual_start_mm=self.origin, motor_origin_pulse=self.motor_origin, planned_outbound_pulses=self.plan,
                    reachable_end_mm=round(self.origin+sum(self.plan)*self.mechanics.mm_per_rev/self.mechanics.pulses_per_rev*self.mechanics.direction, 12))
                self._save_point(1,"outbound",0,self.origin,0,0,first_window)
            self._scan_remaining()
            self.state = "completed"
        except Stopped as exc:
            self.state, self.error = "stopped", str(exc)
        except Exception as exc:
            self.state, self.error = "failed", str(exc)
        finally:
            try:
                self.service.stop_motion().result(2)
                motor = wait_stopped(self.service)
                scale = self.service.snapshot()[0]["scale"]
                # Do not replace the trusted pause reference after a rejected
                # resume, or a second click could legitimise an external move.
                if self.state == "completed" or not resuming or attempt.get("armed"):
                    self.pause_snapshot = dict(motor_position=motor.position, motor_target=motor.target,
                                               scale_mm=scale.value, host_s=time.time())
            except Exception as exc:
                self.service.stop_unconfirmed = True
                self.state = "failed"
                self.error += ("；" if self.error else "")+"停止未确认："+str(exc)
            try:
                self.drain_raw()
            except Exception as exc:
                self.state = "failed"
                self.error += ("；" if self.error else "")+"原始数据保存失败："+str(exc)
            finally:
                for f in self.files.values():
                    f.close()
            # Save configuration even when the first point could not be made.
            (self.folder/"config.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf8")
            (self.folder/"force_vs_stroke.svg").write_text(svg_chart(self.rows, True, abs(c["end_mm"]-c["start_mm"]), stationary=True), encoding="utf8")
            (self.folder/"points.json").write_text(json.dumps(self.points, ensure_ascii=False, indent=2), encoding="utf8")
            (self.folder/"stationary_events.json").write_text(json.dumps(self.stationary_events, ensure_ascii=False, indent=2), encoding="utf8")
            (self.folder/"commands.json").write_text(json.dumps(self.service.command_log, ensure_ascii=False, indent=2), encoding="utf8")
            counts = {d:sum(r["direction"] == d for r in self.rows) for d in ("outbound", "return")}
            attempt.update(end_host_s=time.time(), state=self.state, error=self.error, next_point=self.next_point)
            self._checkpoint()
            result = dict(state=self.state, error=self.error, mode="stationary", points=len(self.rows),
                          direction_points=counts, step_pulses=STEP_PULSES,
                          valid_points=sum(bool(r["valid_pair"]) for r in self.rows),
                          invalid_points=sum(not r["valid_pair"] for r in self.rows),
                          resumable=self.can_resume, next_point=self.next_point, total_points=self.total_points,
                          attempts=self.attempts)
            (self.folder/"result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf8")
        return self.rows
