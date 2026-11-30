"""Reject scale jumps unsupported by time-matched stepper feedback; never alter values.

判定与发布分开：
  accepted   停稳后用已确认锚点核对，差值在阈值内；可更新锚点。
  unchecked  步进未确认停稳（运动、状态 3、位置仍在变化）；原样发布供界面与
             新鲜度使用，但不作为锚点、不参与采样窗口、不允许据此发运动指令。
  pending    停稳后差值超阈值，但驱动器位置反馈通常滞后几十至几百毫秒；
             给步进一个追平窗口，窗口内标记待确认，不发布为有效值、不计数。
  rejected   追平窗口结束仍超阈值；保持上一个已确认锚点，持续异常持续拒绝。

旧实现把“磁栅先更新、步进反馈后更新”的两个时刻当成同一时刻：磁栅 0.603 mm
被接受时步进还停在 199 pulse，锚点被写成 (0.603, 199)；步进随后到 404，
之后每条 0.603 都被算成“磁栅 0、步进 +0.3075”，永久拒绝。现在只有停稳且
位置一段时间不变的读数才可能成为锚点，并用待确认窗口吸收异步反馈。
"""
import math
import time


DEFAULT_SCALE_JUMP_MM = .3
DEFAULT_CONFIRM_S = .6

ACCEPTED = "accepted"
PENDING = "pending"
REJECTED = "rejected"
UNCHECKED = "unchecked"


class ScaleJumpFilter:
    def __init__(self, mechanics, jump_mm=DEFAULT_SCALE_JUMP_MM, confirm_s=DEFAULT_CONFIRM_S):
        if not math.isfinite(jump_mm) or jump_mm <= 0:
            raise ValueError("磁栅跳变阈值须为有限正数")
        if not math.isfinite(confirm_s) or confirm_s < 0:
            raise ValueError("步进反馈确认窗口须为有限非负数")
        self.jump_mm = jump_mm
        self.confirm_s = confirm_s
        self.mm_per_pulse = mechanics.mm_per_rev / mechanics.pulses_per_rev * mechanics.direction
        self.anchor = None
        self.rejected_count = 0
        self.pending_count = 0
        self.unchecked_count = 0
        self._pending_since = None

    def evaluate(self, scale, motor, *, standstill=True, now=None):
        """Return (state, reason); state is one of ACCEPTED/PENDING/REJECTED/UNCHECKED."""
        now = time.monotonic() if now is None else now
        if not math.isfinite(scale.value):
            self._pending_since = None
            self.rejected_count += 1
            return REJECTED, "磁栅位置不是有限数"
        if not standstill:
            # Motion is not a jump: never anchor, never count, never publish as valid.
            self.unchecked_count += 1
            self._pending_since = None
            return UNCHECKED, ""
        if motor is None or not math.isfinite(getattr(motor, "position", float("nan"))):
            self.unchecked_count += 1
            self._pending_since = None
            return UNCHECKED, "缺少步进位置，暂不判定磁栅跳变"
        if self.anchor is None:
            self.anchor = (scale, motor.position)
            self._pending_since = None
            return ACCEPTED, ""
        previous, pulse_position = self.anchor
        if (scale.reference_mm, scale.coordinate_sign) != (previous.reference_mm, previous.coordinate_sign):
            # 新坐标系下旧锚点没有意义，以本帧重建，不能跨坐标比较。
            self.anchor = (scale, motor.position)
            self._pending_since = None
            return ACCEPTED, ""
        scale_delta = scale.value - previous.value
        motor_delta = (motor.position - pulse_position) * self.mm_per_pulse
        residual = scale_delta - motor_delta
        if abs(residual) <= self.jump_mm:
            # Only a consistent pair may become the next anchor.
            self.anchor = (scale, motor.position)
            self._pending_since = None
            return ACCEPTED, ""
        reason = (f"磁栅异常跳变：实测变化 {scale_delta:+.6f} mm，"
                  f"步进对应变化 {motor_delta:+.6f} mm，差值 {residual:+.6f} mm，"
                  f"阈值 {self.jump_mm:.3f} mm")
        if self._pending_since is None:
            self._pending_since = now
        if now - self._pending_since < self.confirm_s:
            self.pending_count += 1
            return PENDING, reason + f"；等待步进反馈追平（≤{self.confirm_s:g} s）"
        self.rejected_count += 1
        return REJECTED, reason + f"；已等待步进反馈 {self.confirm_s:g} s 仍未追平"

    def snapshot(self):
        anchor = None
        if self.anchor is not None:
            scale, pulse = self.anchor
            anchor = dict(scale_mm=scale.value, motor_pulse=pulse,
                          reference_mm=scale.reference_mm, coordinate_sign=scale.coordinate_sign)
        return dict(threshold_mm=self.jump_mm, confirm_s=self.confirm_s, anchor=anchor,
                    rejected=self.rejected_count, pending=self.pending_count,
                    unchecked=self.unchecked_count)
