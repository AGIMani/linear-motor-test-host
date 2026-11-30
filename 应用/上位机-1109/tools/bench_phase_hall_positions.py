"""Finite bench positioning and independent BS2T hold checks during HIC1 scans."""
from dataclasses import asdict
import math
import re
import statistics as st
import time

from bench_stepper import Mechanics, wait_stopped
from bench_travel import ManualMove, stable_scale


class PhasePositionDeviation(RuntimeError):
    """A finite reading in the original coordinate frame exceeded the hold band."""
    def __init__(self, sample, anchor, limit):
        self.sample, self.anchor, self.limit = sample, anchor, float(limit)
        self.delta_mm = sample.value - anchor.value
        super().__init__(f"磁栅偏移 {self.delta_mm:+.6f} mm 超过 ±{self.limit:g} mm "
                         f"（基准 {anchor.value:.6f} mm，实测 {sample.value:.6f} mm）")


def parse_positions(text):
    values = [float(v) for v in re.split(r"[\s,;，；、]+", text.strip()) if v]
    if not values or len(values) > 100 or not all(math.isfinite(v) for v in values):
        raise ValueError("位置列表须包含1..100个有限数，使用逗号、空格或分号分隔")
    if len(set(values)) != len(values):
        raise ValueError("位置列表不能重复；按输入顺序逐点移动")
    return values


class PhasePositioner(ManualMove):
    def __init__(self, service, mechanics, config, cancel, can_check=lambda:None, log=lambda _:None):
        super().__init__(service, mechanics, config, ".", log)
        self.cancel = cancel
        self.can_check = can_check
        self.coordinate_frame = (service.position_reference_mm, service.position_axis_sign)
        self.anchor = None
        self.anchor_motor = None
        self.stepper_bad_since = None
        self.stepper_bad_position_since = None
        self.index = 0
        self.target = None
        self.window_start = None
        self.window_scales = []
        self.moves = []
        self.prepared = False
        self.recovering_skipped_point = False

    def prepare(self, folder):
        self.folder = folder
        self.prepared = True
        self.can_check()
        self.service.stop_motion().result(2)
        wait_stopped(self.service)
        p = self.service.parameters()
        m = self.mechanics
        self.mechanics = Mechanics(m.mm_per_rev, p[242], m.direction, m.minimum_mm, m.maximum_mm, m.maximum_speed_mm_s)
        self.mechanics.validate()
        for x in self.config["positions_mm"]:
            self.mechanics.check_position(x)
        raw, actual = self.mechanics.speed(self.config["position_speed_mm_s"])
        if p[296] != 1 or raw < max(p[301], p[302]):
            raise ValueError("核对步进内部脉冲模式296=1；移动速度不得低于301/302起停速度")
        self.config["actual_position_speed_mm_s"] = actual
        self.speed_raw = raw
        self.last_seq = {r: s.seq for r, s in self.service.snapshot()[0].items()}

    def drain_raw(self):
        reader = getattr(self.service, "raw_readings_since", self.service.readings_since)
        for role in ("scale", "force", "stepper"):
            for sample in reader(role, self.last_seq.get(role)):
                previous = self.last_seq.get(role)
                if previous is not None and sample.seq != previous+1:
                    raise RuntimeError(f"{role}原始反馈缓冲溢出，停止测量")
                self.last_seq[role] = sample.seq
                self._row("raw_"+role, dict(position_index=self.index, target_position_mm=self.target, **asdict(sample)))
                if self.anchor is not None:
                    self._check_hold(role, sample)
                if role == "scale" and self.window_start is not None and sample.t >= self.window_start:
                    self.window_scales.append(sample)

    def _check_hold(self, role, sample):
        if role == "scale":
            if (not getattr(sample, "accepted", True) or not math.isfinite(sample.value)
                    or (sample.reference_mm, sample.coordinate_sign) != self.coordinate_frame):
                raise RuntimeError("施加相电流期间磁栅读数无效或坐标改变，停止本点与后续扫描")
            if (not self.recovering_skipped_point and
                    abs(sample.value-self.anchor.value) > self.config["position_stability_mm"] + 1e-9):
                raise PhasePositionDeviation(sample, self.anchor, self.config["position_stability_mm"])
        elif role == "stepper":
            if sample.alarm:
                raise RuntimeError("施加相电流期间步进驱动器报警，停止测量")
            if not math.isfinite(sample.position):
                raise RuntimeError("施加相电流期间步进位置无效，停止测量")
            # The holding counter can report a few correction pulses while the
            # carriage is stationary.  Convert pulses to millimetres and
            # require a sustained excess before treating it as motion.
            pulse_mm = abs(float(self.mechanics.mm_per_rev) / float(self.mechanics.pulses_per_rev))
            position_limit_mm = max(float(self.config["position_stability_mm"]), 2.0 * pulse_mm)
            position_delta_mm = abs(float(sample.position - self.anchor_motor.position)) * pulse_mm
            now = time.monotonic()
            if position_delta_mm > position_limit_mm:
                if self.stepper_bad_position_since is None:
                    self.stepper_bad_position_since = now
                elif now - self.stepper_bad_position_since >= .30:
                    raise RuntimeError(
                        f"施加相电流期间步进位置持续变化（{position_delta_mm:.4f} mm），停止测量")
            else:
                self.stepper_bad_position_since = None
            unsteady = (sample.state != 2 or not math.isfinite(sample.speed_rps)
                        or abs(sample.speed_rps) > .01)
            # A single Modbus sample can report a spurious speed while the position
            # counter and the scale never move; only a sustained report means motion.
            now = time.monotonic()
            if not unsteady:
                self.stepper_bad_since = None
            elif self.stepper_bad_since is None:
                self.stepper_bad_since = now
            elif now-self.stepper_bad_since >= .5:
                raise RuntimeError("施加相电流期间步进未保持停稳，停止测量")
        elif role == "force":
            limit = self.config.get("force_limit_N")
            if not math.isfinite(sample.value) or (limit is not None and abs(sample.value) > limit):
                raise RuntimeError("实测受力无效或超过停止上限")

    def check(self):
        self.can_check()
        data = super().check()
        s = data["scale"]
        if (s.reference_mm, s.coordinate_sign) != self.coordinate_frame:
            raise RuntimeError("多位置测量期间磁栅零点或坐标方向改变")
        if self.anchor is not None:
            for role, sample in data.items():
                self._check_hold(role, sample)
        self.drain_raw()
        return data

    def move(self, index, target, off_sample):
        if (off_sample.active or off_sample.off_mask != 3 or time.monotonic()-off_sample.t > .4
                or max(off_sample.ia_raw, off_sample.ib_raw)*off_sample.a_per_count > .05):
            raise RuntimeError("移动前未确认两相关断且实测电流低于0.05 A；禁止移动")
        if self.cancel.is_set():
            raise InterruptedError("测量已中止")
        self.index, self.target = index, target
        self.anchor = self.anchor_motor = None
        self.stepper_bad_since = None
        self.stepper_bad_position_since = None
        self.window_start = None
        self.service.arm(self.mechanics, self.config.get("force_limit_N"))
        self.service.set_temporary_speed(self.speed_raw, self.config["position_accel"], self.config["position_decel"])
        move = ManualMove(self.service, self.mechanics, self.config,
                          self.folder/"moves"/f"position_{index:03d}", self.log)
        move.cancel = self.cancel
        move.check = self.check
        move.execute(target)
        self.moves.append(dict(position_index=index, target_position_mm=target, state=move.state,
                               error=move.error, folder=str(move.folder)))
        if move.state != "completed":
            if self.cancel.is_set():
                raise InterruptedError("测量已中止")
            raise RuntimeError("换位置失败："+move.error)
        self.service.arm(self.mechanics, self.config.get("force_limit_N"))
        self.drain_raw()  # Drain moving feedback before activating the hold guard.
        end = stable_scale(self.service, check=self.check, drain=self.drain_raw)
        self.anchor, self.anchor_motor = end, self.service.snapshot()[0]["stepper"]
        self.stepper_bad_since = None
        self.stepper_bad_position_since = None
        self.check()
        return end.value

    def hold(self, off_sample):
        """Anchor the present position for manual CCR; do not command a move."""
        if (off_sample.active or off_sample.off_mask != 3 or time.monotonic()-off_sample.t > .4
                or max(off_sample.ia_raw, off_sample.ib_raw)*off_sample.a_per_count > .05):
            raise RuntimeError("直接CCR前未确认关断与余流")
        self.service.arm(self.mechanics, self.config.get("force_limit_N"))
        self.drain_raw()
        end = stable_scale(self.service, check=self.check, drain=self.drain_raw)
        self.index, self.target = 1, end.value
        self.anchor, self.anchor_motor = end, self.service.snapshot()[0]["stepper"]
        self.stepper_bad_since = None
        self.stepper_bad_position_since = None
        self.check()

    def begin_window(self, start):
        self.window_start = start
        self.window_scales = []

    def finish_skipped_point(self, off_sample):
        """Drain the rejected window while OFF; keep the original position anchor."""
        if (off_sample.active or off_sample.off_mask != 3 or time.monotonic()-off_sample.t > .4
                or max(off_sample.ia_raw, off_sample.ib_raw)*off_sample.a_per_count > .05):
            raise RuntimeError("跳过测点后未确认两相关断与余流，停止扫描")
        self.window_start, self.window_scales = None, []
        self.recovering_skipped_point = True
        try:
            # Use the existing settling time, with no new long retry/wait loop.
            # Only the displacement test is suspended while output is OFF.
            # Invalid coordinates, feedback loss, alarms and motion still fail.
            deadline = time.monotonic() + self.config["settle_s"]
            while True:
                self.check()
                if time.monotonic() >= deadline:
                    break
                self.cancel.wait(.01)
        finally:
            self.recovering_skipped_point = False

    def point_metadata(self):
        values = [s.value for s in self.window_scales]
        self.window_start = None
        if len(values) < 2:
            raise RuntimeError("电流采样窗口内新鲜磁栅反馈不足2条，不记录本点")
        return dict(position_index=self.index, target_position_mm=self.target,
                    position_mm=st.fmean(values), position_std_mm=st.pstdev(values),
                    position_min_mm=min(values), position_max_mm=max(values), position_samples=len(values),
                    position_anchor_mm=self.anchor.value, scale_reference_mm=self.coordinate_frame[0],
                    coordinate_sign=self.coordinate_frame[1], motor_present=True)

    def finish(self):
        if not self.prepared:
            return
        try:
            self.anchor = self.anchor_motor = None
            self.stepper_bad_position_since = None
            self.service.stop_motion().result(2)
            wait_stopped(self.service)
        finally:
            try:
                self.drain_raw()
            finally:
                for f in self.files.values():
                    f.close()

    def metadata(self):
        return dict(mechanics=asdict(self.mechanics), bus=self.service.metadata(), moves=self.moves,
                    actual_position_speed_mm_s=self.config.get("actual_position_speed_mm_s"),
                    position_alignment="BS2T host-time window during HIC1 sampling; current/Hall share one ADC sequence; BS2T is not hardware synchronized")
