"""Electrical alignment workflow; no hardware or GUI dependencies.

Command angles describe the excitation vector, never a measured position.
The temperature gate is shared across jogs, repeats and measurement rounds.
"""
from dataclasses import dataclass, field
from datetime import datetime
import math
from pathlib import Path
import threading
import time
import uuid


# None disables only the host temperature threshold. Valid, fresh telemetry is
# still required; driver faults and current protection are checked by the run.
TEMPERATURE_LIMIT_C = None


class AlignmentTemperatureGate:
    def __init__(self, temperature_limit_C=TEMPERATURE_LIMIT_C):
        if temperature_limit_C is not None:
            temperature_limit_C = float(temperature_limit_C)
            if not math.isfinite(temperature_limit_C) or temperature_limit_C <= 0:
                raise ValueError('温度上限须为空或有限正数')
        self.temperature_limit_C = temperature_limit_C
        self._lock = threading.Lock()
        self.sample = None
        self.adc_seq = None
        self.adc_changed_at = None

    def observe(self, sample):
        if sample is None:
            return
        with self._lock:
            if self.sample is not None and sample.t < self.sample.t:
                return
            if sample.sample_seq != self.adc_seq:
                self.adc_seq = sample.sample_seq
                self.adc_changed_at = sample.t
            self.sample = sample

    def reset_readback(self):
        with self._lock:
            self.sample = None
            self.adc_seq = self.adc_changed_at = None

    def status(self, now=None):
        now = time.monotonic() if now is None else now
        with self._lock:
            sample, changed = self.sample, self.adc_changed_at
        if sample is None:
            return False, '等待板端温度；未取得有效温度前禁止励磁'
        temperature = sample.temperature_C
        if not math.isfinite(temperature):
            return False, '温度无效，禁止励磁'
        if (changed is None or not 0 <= now-sample.t <= .4
                or not 0 <= now-changed <= .4):
            return False, '温度读数或 ADC 序号未更新，禁止励磁'
        limit = self.temperature_limit_C
        if limit is None:
            return True, f'板温 {temperature:.1f}℃；未设置软件温度上限'
        if temperature >= limit:
            return False, f'冷却锁定：{temperature:.1f}℃ ≥ {limit:g}℃；低于{limit:g}℃后可手动继续'
        return True, f'板温 {temperature:.1f}℃ < {limit:g}℃；允许手动励磁'

    def require_ready(self, sample=None):
        self.observe(sample)
        ready, message = self.status()
        if not ready:
            raise RuntimeError(message)


@dataclass
class AlignmentSession:
    command_deg: float | None = None
    reference_ready: bool = False
    origin_deg: float | None = None
    round_folder: Path | None = None
    sequence: int = 0
    capture_ok: bool = False
    command_applied: bool = False
    preparation_steps: int = 0
    failed_point: dict | None = None
    current_point_skipped: bool = False
    skipped_points: list = field(default_factory=list)

    scale_zero_absolute_mm: float | None = None

    def plan(self, action, profile):
        if action == 'initialize':
            if self.round_folder is not None:
                raise ValueError('请先结束本轮，再建立初始吸附')
            return (self.command_deg if self.command_deg is not None else
                    {'large': 0., 'medium': 180., 'small': -45.}[profile])
        if action in ('jog_neg45', 'jog_pos45'):
            if self.round_folder is not None:
                raise ValueError('正式测量中不能准备点动；请先结束本轮')
            if not self.command_applied:
                raise ValueError('请先在行程内部施加初始试探矢量；首次实际运动方向不确定')
            return self.command_deg + (-45. if action == 'jog_neg45' else 45.)
        if self.round_folder is None or self.origin_deg is None:
            raise ValueError('请先准备点动，再设为测量起点')
        if action == 'capture':
            return self.command_deg
        if action in ('step_neg45', 'step_pos45'):
            if not (self.capture_ok or self.current_point_skipped):
                raise ValueError('请先采集当前点；失败后请原角度重试，或显式跳过当前失败点后继续步进')
            return self.command_deg + (-45. if action == 'step_neg45' else 45.)
        raise ValueError('未知电角度操作')

    def set_origin(self, category, *, free_alignment_confirmed=False, scale_zero_absolute_mm=None):
        if not self.command_applied or self.command_deg is None or self.preparation_steps < 1:
            raise ValueError('请先施加初始试探矢量，再完成准备点动并观察位置响应')
        if not free_alignment_confirmed:
            raise ValueError('请确认通电时动子随试探相位改变位置且未顶住止挡；指令成功不能证明吸附成功')
        if self.round_folder is not None:
            raise ValueError('请先结束本轮，再设置新一轮起点')
        if scale_zero_absolute_mm is not None and not math.isfinite(float(scale_zero_absolute_mm)):
            raise ValueError('磁栅零点必须是有限数值')
        folder = Path(category) / ('轮次_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f')
                                  + '_' + uuid.uuid4().hex[:6])
        folder.mkdir(parents=True, exist_ok=False)
        self.scale_zero_absolute_mm = scale_zero_absolute_mm
        self.round_folder, self.origin_deg = folder, self.command_deg
        self.sequence, self.capture_ok = 0, False
        self.failed_point, self.current_point_skipped = None, False
        self.skipped_points = []
        self.reference_ready = True
        return folder

    def finish_command(self, action, target, completed, excitation_started,
                       *, shutdown_confirmed=False, failure_record=None):
        self.failed_point, self.current_point_skipped = None, False
        if completed or excitation_started:
            self.command_deg = target
        self.command_applied = completed
        if action in ('initialize', 'jog_neg45', 'jog_pos45'):
            self.reference_ready = False
            if action == 'initialize' or not completed:
                self.preparation_steps = 0
            else:
                self.preparation_steps += 1
        elif not completed:
            self.reference_ready = False
        if action not in ('initialize', 'jog_neg45', 'jog_pos45'):
            self.capture_ok = completed
            self.sequence += 1
            if (not completed and excitation_started and shutdown_confirmed is True
                    and failure_record is not None and self.round_folder is not None):
                self.failed_point = dict(failure_record, action=action,
                    command_angle_deg=target, relative_command_deg=target-self.origin_deg,
                    attempt_sequence=self.sequence-1, shutdown_confirmed=True)

    def can_skip(self):
        return (self.round_folder is not None and self.failed_point is not None
                and not self.capture_ok and not self.current_point_skipped
                and self.failed_point['command_angle_deg'] == self.command_deg)

    def skip_current(self):
        """Record a missing point. Never change the command or claim a measurement."""
        if not self.can_skip():
            raise ValueError('只能跳过本轮已施加励磁且确认关断的当前失败点')
        entry = dict(self.failed_point, skipped_at=datetime.now().isoformat(timespec='seconds'),
                     reason='operator_skip', valid=False)
        self.skipped_points.append(entry)
        self.failed_point = None
        self.current_point_skipped = True
        self.reference_ready = False
        return entry

    def end_round(self):
        self.round_folder = None
        self.origin_deg = None
        self.scale_zero_absolute_mm = None
        self.sequence = 0
        self.capture_ok = False
        self.reference_ready = False
        self.command_applied = False
        self.preparation_steps = 0
        self.failed_point, self.current_point_skipped = None, False
        self.skipped_points = []

    def metadata(self):
        return dict(schema='alignment_round_v2', command_angle_deg=self.command_deg,
                    calibration_method='magnetic_scale_current_vector' if self.scale_zero_absolute_mm is not None else 'legacy',
                    scale_zero_absolute_mm=self.scale_zero_absolute_mm,
                    origin_command_angle_deg=self.origin_deg,
                    relative_command_deg=(None if self.origin_deg is None or self.command_deg is None
                                          else self.command_deg - self.origin_deg),
                    next_sequence=self.sequence, capture_ok=self.capture_ok,
                    command_applied=self.command_applied,
                    current_point_skipped=self.current_point_skipped,
                    failed_point=self.failed_point,
                    skipped_points=[dict(entry) for entry in self.skipped_points],
                    skip_count=len(self.skipped_points),
                    preparation_steps=self.preparation_steps,
                    physical_reference_confirmed=self.reference_ready,
                    angle_semantics='excitation command, not independently measured travel',
                    auto_resume=False, temperature_limit_C=TEMPERATURE_LIMIT_C)
