"""Kx+B electrical-angle B-sweep with 3 mm/s round-trip net-force measurement and thermal auto-resume."""
from __future__ import annotations

from bisect import bisect_left
import csv
from dataclasses import asdict
import json
import hashlib
import math
from pathlib import Path
from statistics import fmean
import time

from prod_fixed_angle import FIXED_K_REFERENCE, PERIOD_MM, fixed_period_k
from prod_position_protocol import board_b_from_degrees
from prod_report import save_json


SCHEMA = 'kb_b_sweep_v1'
DIRECT_B_REFERENCE = 'candidate_deg'
LEGACY_SCHEMA = 'foc_iq_kb_sweep_v1'
SWEEP_TRIALS_CSV = '扫参明细.csv'
SWEEP_ANGLE_FIG = '电角度标定_扫参法'
CHECKPOINT_FILE = 'B扫参断点.json'
DEFAULT_COARSE_STEP_DEG = 30.0
DEFAULT_MEDIUM_STEP_DEG = 5.0
DEFAULT_FINE_STEP_DEG = 1.0
DEFAULT_CENTER_DEG = {'large': 153.0, 'medium': 185.0, 'small': 270.0}
DEFAULT_HALF_SPAN_DEG = {'large': 10.0, 'medium': 10.0, 'small': 10.0}
DEFAULT_STEP_DEG = 2.0
SPEED_MM_S = 3.0
SWEEP_ARRIVAL_MM = 0.1
IQ_A = 1.0
DEFAULT_FORCE_SIGN = -1
LEGS = ('forward', 'reverse')


def _norm_deg(deg: float) -> float:
    d = round(float(deg) % 360.0, 4)
    return 0.0 if d >= 360.0 else d


def _coarse_angles(coarse_step_deg: float) -> list[float]:
    n = max(1, math.ceil(360.0 / coarse_step_deg))
    angles = []
    seen = set()
    for i in range(n):
        raw = i * coarse_step_deg
        if raw >= 360.0 - 1e-6:
            break
        deg = _norm_deg(raw)
        if deg not in seen:
            seen.add(deg)
            angles.append(deg)
    return angles


def _refinement_half_count(prev_step_deg: float, step_deg: float) -> int:
    return max(1, int(math.ceil(prev_step_deg / step_deg - 1e-9)) - 1)


def _refinement_angles(center_deg: float, prev_step_deg: float, step_deg: float, exclude: set[float]) -> list[float]:
    n = _refinement_half_count(prev_step_deg, step_deg)
    angles = []
    seen = set(exclude)
    for k in range(-n, n + 1):
        deg = _norm_deg(center_deg + k * step_deg)
        if deg not in seen:
            seen.add(deg)
            angles.append(deg)
    return angles


def _plan_next_kb_stage(cfg: dict, scan_rows: list[dict]):
    """Determine next sweep stage and unmeasured angles from cfg and completed rows."""
    done = {_norm_deg(r['b_deg']): r for r in scan_rows}
    if cfg.get('sweep_mode', 'window') == 'window':
        angles = [_norm_deg(a) for a in cfg['angles_deg']]
        pending = [a for a in angles if a not in done]
        return 'window', '扫参', pending, len(angles), {}

    coarse_step = float(cfg.get('coarse_step_deg', DEFAULT_COARSE_STEP_DEG))
    medium_step = float(cfg.get('medium_step_deg', DEFAULT_MEDIUM_STEP_DEG))
    fine_step = float(cfg.get('fine_step_deg', DEFAULT_FINE_STEP_DEG))
    force_sign = int(cfg.get('force_sign', DEFAULT_FORCE_SIGN))
    n_m = _refinement_half_count(coarse_step, medium_step)
    n_f = _refinement_half_count(medium_step, fine_step)

    coarse_list = _coarse_angles(coarse_step)
    planned_total = len(coarse_list) + 2 * n_m + 2 * n_f
    coarse_pending = [a for a in coarse_list if a not in done]
    if coarse_pending:
        return 'coarse', f'粗扫({coarse_step:g}°)', coarse_pending, planned_total, {}

    coarse_best = max((done[a] for a in coarse_list), key=lambda r: force_sign * r['net_force_N'])
    medium_list = _refinement_angles(coarse_best['b_deg'], coarse_step, medium_step, set(coarse_list))
    medium_pending = [a for a in medium_list if a not in done]
    meta = {'coarse_best_b_deg': float(coarse_best['b_deg'])}
    if medium_pending:
        total_m = len(coarse_list) + len(medium_list) + 2 * n_f
        return 'medium', f"中扫({medium_step:g}°, 围绕 {coarse_best['b_deg']:g}°)", medium_pending, total_m, meta

    stage12 = set(coarse_list) | set(medium_list)
    medium_best = max((done[a] for a in coarse_list + medium_list), key=lambda r: force_sign * r['net_force_N'])
    fine_list = _refinement_angles(medium_best['b_deg'], medium_step, fine_step, stage12)
    fine_pending = [a for a in fine_list if a not in done]
    meta['medium_best_b_deg'] = float(medium_best['b_deg'])
    total_exact = len(coarse_list) + len(medium_list) + len(fine_list)
    return 'fine', f"精扫({fine_step:g}°, 围绕 {medium_best['b_deg']:g}°)", fine_pending, total_exact, meta


class ThermalProtectionTrip(RuntimeError):
    """Board default thermal protection tripped mid-sweep; cool down and resume."""

    def __init__(self, temp_c, leg, b_deg, started=None):
        self.temp_c = temp_c
        self.started = started
        self.leg = leg
        self.b_deg = b_deg
        super().__init__(f'B = {b_deg:g}° {leg} 触发板端温度保护（{temp_c:.1f} °C）')


def kb_sweep_config(recipe, bench_cfg, *, thrust_cfg=None, center_deg=None, half_span_deg=None, step_deg=None,
                    coarse_step_deg=None, medium_step_deg=None, fine_step_deg=None,
                    force_sign=DEFAULT_FORCE_SIGN, iq_A=IQ_A, speed_mm_s=SPEED_MM_S,
                    use_sim_lut=False, sim_table_path='', sim_table_unit='auto', sim_pos_sign=1.0,
                    preflight_flash=None):
    from bench_force_angle_math import DEFAULTS
    from bench_stepper import Mechanics

    profile = recipe['profile']
    if not all(math.isfinite(v) for v in (iq_A, speed_mm_s)):
        raise ValueError('扫参参数必须为有限数值')
    if iq_A <= 0 or iq_A > 2.5:
        raise ValueError('扫参电流 Iq 须在 0 至 2.5 A 之间')
    if speed_mm_s != SPEED_MM_S:
        raise ValueError(f'电角度标定速度须为 {SPEED_MM_S:g} mm/s')
    if force_sign not in (-1, 1):
        raise ValueError('推力方向请选择正向或负向')
    if use_sim_lut and not str(sim_table_path or '').strip():
        raise ValueError('已勾选启用仿真电角度表，请先导入仿真表文件 (CSV/TXT/XLSX)')

    use_window = any(v is not None for v in (center_deg, half_span_deg, step_deg))
    if not use_window:
        coarse = DEFAULT_COARSE_STEP_DEG if coarse_step_deg is None else float(coarse_step_deg)
        medium = DEFAULT_MEDIUM_STEP_DEG if medium_step_deg is None else float(medium_step_deg)
        fine = DEFAULT_FINE_STEP_DEG if fine_step_deg is None else float(fine_step_deg)
        if not all(math.isfinite(v) for v in (coarse, medium, fine)):
            raise ValueError('三级扫参步进必须为有限数值')
        if not (0.0 < fine < medium < coarse <= 180.0):
            raise ValueError('三级扫参步进须满足 0 < 精扫 < 中扫 < 粗扫 ≤ 180°')
        sweep_mode = 'three_stage_360'
        angles = _coarse_angles(coarse)
        n_m = _refinement_half_count(coarse, medium)
        n_f = _refinement_half_count(medium, fine)
        planned_points = len(angles) + 2 * n_m + 2 * n_f
        center = DEFAULT_CENTER_DEG.get(profile, 153.0)
        half_span = 180.0
        step = fine
    else:
        center = DEFAULT_CENTER_DEG.get(profile, 153.0) if center_deg is None else float(center_deg)
        half_span = DEFAULT_HALF_SPAN_DEG.get(profile, 10.0) if half_span_deg is None else float(half_span_deg)
        step = DEFAULT_STEP_DEG if step_deg is None else float(step_deg)
        if not all(math.isfinite(v) for v in (center, half_span, step)):
            raise ValueError('扫参参数必须为有限数值')
        if half_span < 0 or half_span > 180:
            raise ValueError('扫参半宽须在 0° 至 180° 之间')
        if step <= 0 or step > 90:
            raise ValueError('扫参步进须在 0° 至 90° 之间')
        sweep_mode = 'window'
        n_steps = int(round(2.0 * half_span / step))
        angles = []
        seen = set()
        for i in range(n_steps + 1):
            raw_deg = center - half_span + i * step
            if raw_deg > center + half_span + 1e-6:
                break
            deg = _norm_deg(raw_deg)
            if deg not in seen:
                seen.add(deg)
                angles.append(deg)
        planned_points = len(angles)
        coarse, medium, fine = DEFAULT_COARSE_STEP_DEG, DEFAULT_MEDIUM_STEP_DEG, step
    if not angles:
        raise ValueError('未生成有效的 B 扫参角度序列')

    period_mm = PERIOD_MM[profile]
    mechanics = Mechanics(**bench_cfg['mechanics'])
    a_per_count = float((thrust_cfg or {}).get('a_per_count', recipe.get('a_per_count', 0.001374)))
    cfg = dict(DEFAULTS,
               calibration_schema=SCHEMA, b_reference=DIRECT_B_REFERENCE, temperature_limit_C=None,
               sweep_mode=sweep_mode,
               coarse_step_deg=coarse, medium_step_deg=medium, fine_step_deg=fine,
               planned_points=planned_points,
               center_deg=center, half_span_deg=half_span, step_deg=step,
               angles_deg=angles, speed_mm_s=float(speed_mm_s), iq_A=float(iq_A),
               force_sign=int(force_sign), period_mm=period_mm, k_reference=FIXED_K_REFERENCE,
               use_sim_lut=bool(use_sim_lut),
               sim_table_path=str(sim_table_path or '').strip(),
               sim_table_unit=str(sim_table_unit or 'auto'),
               sim_pos_sign=float(sim_pos_sign),
               preflight_flash=preflight_flash,
               start_mm=float(recipe['start_mm']), end_mm=float(recipe['end_mm']),
               accel=int(bench_cfg['accel_rps2']), decel=int(bench_cfg['decel_rps2']),
               arrival_mm=SWEEP_ARRIVAL_MM,
               allow_arrival_correction=True,
               a_per_count=a_per_count,
               current_zero_limit_A=float(recipe.get('settings', {}).get('current_zero_limit_A', 0.05)),
               production_mechanics=asdict(mechanics))
    if (preflight_flash or {}).get('alignment_range'):
        from prod_position_lut import alignment_stroke
        cfg['start_mm'], cfg['end_mm'] = alignment_stroke(recipe, preflight_flash)
        board_table = preflight_flash['position_lut_group10']
        cfg['alignment_lut_source'] = {k: board_table[k] for k in ('source_started', 'datum', 'crc32', 'count', 'enable')}
    if use_sim_lut:
        cfg['sim_table_sha256'] = hashlib.sha256(Path(cfg['sim_table_path']).read_bytes()).hexdigest()
    return cfg


def _board_position(can, after, cancel):
    deadline = time.monotonic() + 1.5
    while time.monotonic() < deadline:
        if cancel.is_set():
            raise InterruptedError('已停止')
        sample = can.latest_sample()
        if sample and sample.t > after and sample.packet.get('telemetry_format') == 'TLM3':
            return sample.packet['pos_act']
        cancel.wait(0.02)
    raise RuntimeError('定位后未收到新鲜的 TLM3 板端位置')


def _interpolate(curve, x):
    if not curve:
        return None
    idx = bisect_left(curve, (x, -math.inf))
    if idx < len(curve) and curve[idx][0] == x:
        return curve[idx][1]
    if idx == 0 or idx == len(curve):
        return None
    x0, y0 = curve[idx - 1]
    x1, y1 = curve[idx]
    if x1 == x0:
        return y0
    return y0 + (y1 - y0) * ((x - x0) / (x1 - x0))


def _force_curve(rows, field):
    return sorted((r['position_mm'], r[field]) for r in rows if r['valid'] and r.get(field) is not None)


def _pair_stroke(force, scales, motors, currents, segment, cfg, mechanics, kb, b_deg, expected_iq, baseline=None):
    from bench_force_angle_stream import qualify_motion, window_velocity
    from bench_force_sweep import bracket, pair_force

    row = pair_force(force, scales, motors, segment, cfg, mechanics)
    if row['valid_pair']:
        left, right, _ = bracket(scales, force.t, cfg['pair_gap_s'])
        if not all(s.accepted and (s.reference_mm, s.coordinate_sign) ==
                   (cfg['scale_reference_mm'], cfg['scale_coordinate_sign']) for s in (left, right)):
            row.update(valid_pair=False, pair_error='磁栅读数无效或坐标改变')
    speed, reason = window_velocity(scales, force.t, segment, cfg)
    row.update(scale_window_velocity_mm_s=speed, cruise_error=reason)
    row.update(qualify_motion(row, motors, force.t, segment, cfg, mechanics))
    if force.t >= segment.get('correction_start_t', math.inf):
        row.update(cruise=False, phase='endpoint_correction', cruise_error='端点补走')
    row.update(b_deg=b_deg, leg=segment['leg'], id_A=None, iq_A=None,
               board_position_mm=None, board_temp_C=None, current_error='', valid=False)
    try:
        left, right, u = bracket(currents, force.t, cfg['pair_gap_s'])
        a, b = left.packet, right.packet
        if left.t < segment['start_t'] or right.t > segment['end_t']:
            raise ValueError('电流样本跨越行程边界')
        scale = cfg['a_per_count']
        for key, field in (('id_A', 'id_meas'), ('iq_A', 'iq_meas'),
                           ('board_position_mm', 'pos_act'), ('board_temp_C', 'mcu_temperature_c')):
            val = a[field] + u * (b[field] - a[field])
            row[key] = val * scale if key.endswith('_A') else val
        if any(abs(p['iq_ref'] * scale - expected_iq) > 0.005 for p in (a, b)):
            raise ValueError('电流给定回读与当前行程不符')
        limit = 0.12 if expected_iq else cfg['current_zero_limit_A']
        if max(abs(row['id_A']), abs(row['iq_A'] - expected_iq)) > limit:
            raise ValueError('实测 Id/Iq 偏离给定')
        row['valid'] = bool(row['valid_pair'] and row['cruise'])
    except ValueError as exc:
        row['current_error'] = str(exc)
    ref = (_interpolate(baseline, row['position_mm'])
           if baseline and row['position_mm'] is not None else None)
    row['baseline_N'] = ref
    row['net_force_N'] = None if ref is None else row['force_N'] - ref
    return row


def _sweep_current(sample):
    return (sample.packet.get('telemetry_format') == 'TLM3'
            and math.isfinite(sample.packet.get('id_meas', math.nan)))


class _LiveSweepLeg:
    """UI-side cursor over passive telemetry. The measurement owns the segment boundaries."""

    def __init__(self, motion, segment, b_deg, baseline):
        self.motion = motion
        self.segment = segment
        self.b_deg = b_deg
        self.baseline = baseline
        self.cursor = (-math.inf, -1)

    def read(self):
        from bench_force_angle_stream import MOTOR_VELOCITY_WINDOW_S

        motion = self.motion
        cfg = motion.cfg
        segment = self.segment.copy()
        end = segment.setdefault('end_t', time.monotonic())
        lookback = max(MOTOR_VELOCITY_WINDOW_S, cfg['velocity_window_s']) + cfg['pair_gap_s']
        start = max(segment['start_t'], self.cursor[0] - lookback)
        if end <= start:
            return []
        scales, motors, forces = (motion.service.raw_readings_window(role, start, end)
                                  for role in ('scale', 'stepper', 'force'))
        currents = []
        for sample in reversed(motion.can.history()):
            if sample.t < start:
                break
            if sample.t <= end and _sweep_current(sample):
                currents.append(sample)
        currents.reverse()
        if not (scales and motors and forces and currents):
            return []
        # A force reading may arrive before its right-hand ruler, drive, or CAN sample.
        ready = min(scales[-1].t, motors[-1].t, currents[-1].t)
        points = []
        iq = cfg['iq_A'] if self.b_deg is not None else 0.
        for force in forces:
            key = (force.t, force.seq)
            if key <= self.cursor or force.t > ready:
                continue
            row = _pair_stroke(force, scales, motors, currents, segment, cfg, motion.runner.mechanics,
                               None, self.b_deg, iq, self.baseline)
            self.cursor = key
            value = row['force_N'] if self.b_deg is None else row['net_force_N']
            if row['valid'] and value is not None and math.isfinite(value):
                points.append((row['position_mm'], value))
        return points


class _KbSweepMotion:
    """Round-trip stepper motion with live IQW1 refresh and board thermal-trip detection."""

    def __init__(self, bench, can, mechanics, cfg, folder, cancel, log=print):
        from bench_travel import ManualMove

        outer = self

        class _Runner(ManualMove):
            def __init__(inner):
                super().__init__(bench.service, mechanics, cfg, folder, log=log)
                inner.can = can
                inner.cancel = cancel
                inner.counts = 0.0
                inner.active_b_deg = None
                inner.active_leg = ''
                inner.excitation_started = None
                inner.next_iq = 0.0

            def check(inner):
                sensors = super().check()
                if inner.cancel.is_set():
                    raise InterruptedError('操作者停止')
                inner.can.check(max_age_s=0.6)
                if inner.excitation_started is None:
                    return sensors
                now = time.monotonic()
                packet = inner.can.latest_sample().packet
                temp_c = packet.get('mcu_temperature_c', math.nan)
                if now - inner.excitation_started >= 0.45:
                    iq_matches = abs(packet.get('iq_ref', math.nan) - inner.counts) <= 0.5
                    if packet.get('telemetry_format') != 'TLM3' or not iq_matches:
                        if packet.get('telemetry_format') == 'TLM3' and math.isfinite(temp_c):
                            raise ThermalProtectionTrip(temp_c, inner.active_leg, inner.active_b_deg, inner.excitation_started)
                        expected = inner.counts * inner.config['a_per_count']
                        raise RuntimeError(f"板端 {expected:+g} A 电流给定回读异常，已中止本次扫参")
                if now >= inner.next_iq:
                    inner.can.client.send_guarded_iq(inner.counts)
                    inner.next_iq = now + 0.15
                return sensors

            def _row(inner, name, data, fields=None):
                outer.write_rows(name, [data])

            def drain_raw(inner):
                pass

        self.runner = _Runner()
        self.can = can
        self.service = bench.service
        self.cancel = cancel
        self.cfg = cfg
        self.connection = (id(can.client), can.motor_id, can.channel)
        self.fault_sequence = None
        self.folder = Path(folder)
        self.files = {}
        self.writers = {}
        self.on_curve = None
        self.baseline = {}

    def write_rows(self, name, rows):
        if not rows:
            return
        if name not in self.files:
            path = self.folder / f'{name}.csv'
            existed = path.is_file() and path.stat().st_size > 0
            stream = path.open('a' if existed else 'w', newline='', encoding='utf-8-sig')
            self.files[name] = stream
            self.writers[name] = csv.DictWriter(stream, fieldnames=list(rows[0]))
            if not existed:
                self.writers[name].writeheader()
        self.writers[name].writerows(rows)
        self.files[name].flush()

    def close(self):
        for stream in self.files.values():
            stream.close()
        self.files.clear()
        self.writers.clear()

    def _cooling_readback(self):
        # A thermal fault may remain asserted while both bridges and all currents
        # already confirm OFF. An acknowledged non-thermal trip must still stop the job.
        proof = self.can.disable_for_ota(require_pwm=True, release_session=False,
                                         expected_connection=self.connection, thermal_pause=True)
        pwm = proof['pwm']
        flags, sequence = pwm['fault_flags'], pwm['fault_sequence']
        history = 0
        if self.fault_sequence is not None and sequence != self.fault_sequence:
            if sequence is None or (sequence - self.fault_sequence) % 65536 != 1 or not pwm['last_fault_flags']:
                raise RuntimeError('冷却期间板端故障记录不连续，已保持停机')
            history = pwm['last_fault_flags']
        self.fault_sequence = sequence
        if (flags | history) & ~2:
            from bench_phase_pwm import pwm_fault_names
            raise RuntimeError('板端另有故障，已保持停机：' + '、'.join(pwm_fault_names(flags | history)))
        return flags, history

    def _cooling_temperature(self):
        self.can.check(max_age_s=1.0)
        packet = self.can.latest_sample().packet
        temp_c = float(packet.get('mcu_temperature_c', math.nan))
        if packet.get('telemetry_format') != 'TLM3' or not math.isfinite(temp_c):
            raise RuntimeError('温度保护恢复期间未收到有效板温')
        return temp_c

    def wait_thermal_recovery(self, trip, on_status):
        """Wait for board recovery with output off, then retry the interrupted angle."""
        recover_t = float(self.cfg['recover_temp_C'])
        confirm_s = float(self.cfg['recover_confirm_ms']) / 1000.0 + 1.0
        self.runner.excitation_started = None
        owner = object()
        stop_time = time.monotonic()
        stopped = self.service.stop_motion(reason='电角度扫参冷却', pause_owner=owner)
        try:
            active, history = self._cooling_readback()
        finally:
            stopped.result(2)
        if not (active or history) and trip.temp_c < self.cfg['power_off_temp_C']:
            # The firmware can trip between two motion checks. Inspect the actual
            # TLM3 frames of this excitation, never a previous angle's heating.
            heated = trip.started is not None and any(
                trip.started <= sample.t <= stop_time and sample.packet.get('telemetry_format') == 'TLM3'
                and self.cfg['power_off_temp_C'] <= sample.packet.get('mcu_temperature_c', math.nan) < math.inf
                for sample in self.can.history())
            if not heated:
                raise RuntimeError('板端电流给定回读异常，未确认温度保护，已保持停机')
        cool_ok_since = None
        next_msg = 0.0
        while True:
            if self.cancel.is_set():
                raise InterruptedError('操作者停止')
            if (id(self.can.client), self.can.motor_id, self.can.channel) != self.connection:
                raise RuntimeError('冷却期间 CAN 连接或节点改变，已保持停机')
            temp_c = self._cooling_temperature()
            now = time.monotonic()
            if temp_c <= recover_t:
                if cool_ok_since is None:
                    cool_ok_since = now
                held = now - cool_ok_since
                if held >= confirm_s:
                    active, _ = self._cooling_readback()
                    if not active:
                        if self._cooling_temperature() <= recover_t:
                            break
                        cool_ok_since = None
                    if now >= next_msg:
                        on_status(f'B = {trip.b_deg:g}° 冷却中 · 等待板温及板端保护解除')
                        next_msg = now + 1.
                    self.cancel.wait(.2)
                    continue
                rem = max(0.0, confirm_s - held)
                if now >= next_msg:
                    on_status(f'B = {trip.b_deg:g}° 温度保护冷却中 · 板温 {temp_c:.1f} °C ≤ {recover_t:g} °C · 确认剩余 {rem:.1f} s')
                    next_msg = now + 0.5
            else:
                cool_ok_since = None
                if now >= next_msg:
                    on_status(f'B = {trip.b_deg:g}° 触发板端温度保护（{temp_c:.1f} °C），等待降至 ≤ {recover_t:g} °C 自动接续…')
                    next_msg = now + 1.0
            self.cancel.wait(0.2)
        reference = (self.cfg['scale_reference_mm'], self.cfg['scale_coordinate_sign'])
        self.service.resume_after_pause(owner, self.cancel, reference)
        on_status(f'温度保护已恢复（≤ {recover_t:g} °C），返回起点接续 B = {trip.b_deg:g}°…')
        self.runner.arrive(self.cfg['start_mm'])

    def run_round_trip(self, cycle, label, b_deg, powered, on_status):
        c = self.cfg
        segments = []
        self.runner.arrive(c['start_mm'])
        verify_on_exit = powered
        try:
            if powered:
                pwm = self.can.latest_pwm_snapshot()
                self.fault_sequence = pwm.fault_sequence if pwm and pwm.fault_history_present else None
                self.runner.active_b_deg = b_deg
                self.runner.active_leg = 'forward'
                self.runner.excitation_started = time.monotonic()
                self.runner.next_iq = 0.0
                self.runner.wait(max(c.get('settle_s', 0.2), 0.35), c['start_mm'])
            for leg, direction, target in (('forward', 'outbound', c['end_mm']),
                                           ('reverse', 'return', c['start_mm'])):
                self.runner.active_leg = leg
                on_status(f"{label} · {'去程' if leg == 'forward' else '回程'}")
                seg = dict(cycle=cycle, direction=direction, leg=leg, start_t=time.monotonic())
                segments.append(seg)
                if self.on_curve is not None:
                    self.on_curve(dict(leg=leg, b_deg=b_deg, start=True,
                                       reader=_LiveSweepLeg(self, seg, b_deg, self.baseline.get(leg))))

                def shortfall(_):
                    seg.setdefault('correction_start_t', time.monotonic())

                try:
                    self.runner.arrive(target, on_shortfall=shortfall)
                finally:
                    seg['end_t'] = time.monotonic()
        except ThermalProtectionTrip:
            # The cooling handler stops both devices and verifies OFF while the thermal bit is asserted.
            verify_on_exit = False
            raise
        finally:
            self.runner.excitation_started = None
            if verify_on_exit:
                self.can.disable_for_ota(require_pwm=True, release_session=False)
        return segments

    def read_segments(self, segments, kb, b_deg, expected_iq, baseline=None):
        can_history = self.can.history()
        result = {}
        for seg in segments:
            start, end = seg['start_t'], seg['end_t']
            scales, motors, forces = (self.service.raw_readings_window(role, start, end)
                                      for role in ('scale', 'stepper', 'force'))
            currents = [s for s in can_history if start <= s.t <= end
                        and _sweep_current(s)]
            rows = []
            for force in forces:
                row = _pair_stroke(force, scales, motors, currents, seg, self.cfg,
                                   self.runner.mechanics, kb, b_deg, expected_iq,
                                   baseline[seg['leg']] if baseline else None)
                rows.append(row)
            result[seg['leg']] = rows
            self.write_rows('推力曲线', rows)
        return result


def kb_sweep_figure(scan_rows, best_row, speed, serial, sim_lut_info=None, iq_A=IQ_A):
    """Report the angle sweep only. Position traces remain in the live view and raw data."""
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from matplotlib.font_manager import FontProperties

    font = FontProperties(family=['Microsoft YaHei', 'DejaVu Sans'])
    fig = Figure(figsize=(10, 4.4), layout='constrained')
    FigureCanvasAgg(fig)
    ax = fig.subplots()

    ordered = sorted(scan_rows, key=lambda r: float(r['b_deg']))
    xs = [r['b_deg'] for r in ordered]
    ax.plot(xs, [r['forward_mean_N'] for r in ordered], '--o', color='#2768a6', markersize=4, label='去程平均净推力')
    ax.plot(xs, [r['reverse_mean_N'] for r in ordered], '--s', color='#16826f', markersize=4, label='回程平均净推力')
    ax.plot(xs, [r['net_force_N'] for r in ordered], '-o', color='#ba5835', linewidth=1.8, markersize=5, label='去回程平均净推力')
    if best_row:
        ax.axvline(best_row['b_deg'], color='#aa2534', linestyle=':', linewidth=1.4,
                    label=f"最佳 B = {best_row['b_deg']:g}° ({best_row['net_force_N']:+.3f} N)")
    mode_tag = f"仿真表 ({sim_lut_info['table']['source_file']}) + B 偏置" if sim_lut_info else 'Kx+B'
    ax.set_title(f'{mode_tag} 电角度 B 扫参净推力曲线', fontproperties=font)
    ax.set_xlabel('B (°)', fontproperties=font)
    ax.set_ylabel('中间 80% 平均净推力 (N)', fontproperties=font)
    ax.grid(alpha=0.25)
    ax.legend(prop=font)

    fig.suptitle(f'{serial} · {mode_tag} B 扫参 · Iq = {iq_A:+g} A · {speed:g} mm/s', fontproperties=font)
    return fig


def save_kb_sweep_plot(path, scan_rows, best_row, best_curves, speed, serial, sim_lut_info=None, iq_A=IQ_A):
    # Preserve the calling convention for existing offline tools.
    fig = kb_sweep_figure(scan_rows, best_row, speed, serial, sim_lut_info, iq_A)
    if path is None:
        from prod_report_plot_data import figure_model
        return figure_model(fig)
    fig.savefig(path, dpi=160)


def station_report_models(folder, result):
    """Selectable curves for saved fixed-station K/B sweeps from earlier firmware."""
    from matplotlib.figure import Figure
    from prod_report_plot_data import figure_model
    from prod_analysis import thrust_force_value

    models = {}
    fit = result.get('fit') or {}
    points = sorted(fit.get('points_detail') or [], key=lambda p: p['position_mm'])
    bias = fit.get('intercept_at_zero_deg')
    if points:
        x = [p['position_mm'] for p in points]
        fig = Figure()
        angle, offsets = fig.subplots(2, 1)
        angle.plot(x, [p['predicted_deg'] for p in points], label='固定电周期 KX+B 直线')
        angle.plot(x, [p['theta_e_unwrapped_deg'] for p in points], 'o', label='各位置精扫最优电角度')
        angle.set(xlabel='查表补偿后霍尔位置 / mm', ylabel='展开电角度 / °')
        offsets.plot(x, [p['optimal_b_deg'] for p in points], 'o-', label='单点最优 B')
        if bias is not None:
            offsets.axhline(bias, linestyle='--', label='圆周均值 B')
        offsets.set(xlabel='查表补偿后霍尔位置 / mm', ylabel='最优偏置角 B / °')
        models[SWEEP_ANGLE_FIG] = figure_model(fig)

        fig = Figure()
        ax = fig.subplots()
        ax.plot(x, [p['residual_deg'] for p in points], 'o-', label='各位置最优 B 残差')
        ax.axhline(0., linestyle='--', label='0° 基准线')
        ax.set(xlabel='查表补偿后位置 / mm', ylabel='偏置残差 / °')
        models['电角度拟合残差'] = figure_model(fig)

    trials = Path(folder)/SWEEP_TRIALS_CSV
    if trials.is_file():
        groups = {}
        with trials.open(encoding='utf-8-sig', newline='') as handle:
            for row in csv.DictReader(handle):
                try:
                    station = (int(row['station']), float(row['target_mm']))
                    trial = (float(row['bias_deg']), float(row['force_on_N']))
                except (KeyError, TypeError, ValueError):
                    continue
                groups.setdefault(station, []).append(trial)
        if groups:
            fig = Figure()
            ax = fig.subplots()
            for (index, target), readings in sorted(groups.items()):
                angles, forces = zip(*sorted(readings, key=lambda pair: pair[0]))
                ax.plot(angles, forces, '.-', label=f'位置{index} ({target:g} mm)')
            if bias is not None:
                ax.axvline(bias, linestyle='--', label='标定 B')
            ax.set(xlabel='候选偏置角 B / °', ylabel='通电实测力 F_on / N')
            models['扫描力曲线'] = figure_model(fig)

    points = result.get('thrust_points') or []
    if points:
        fig = Figure()
        force_constant, levels = fig.subplots(2, 1)
        force_constant.scatter([p['position_mm'] for p in points], [p['abs_kt_N_per_A'] for p in points],
                               label='八位置实测 |Kt|')
        curve = (result.get('thrust_fit') or {}).get('curve') or []
        if curve:
            force_constant.plot([p['position_mm'] for p in curve], [p['kt_N_per_A'] for p in curve], label='二次拟合')
        force_constant.set(xlabel='位置 / mm', ylabel='推力系数 |Kt| / (N/A)')
        for position in result.get('positions') or []:
            measured = [row for row in position.get('levels', []) if row.get('valid')]
            if measured:
                levels.plot([row['iq_A'] for row in measured], [thrust_force_value(row) for row in measured],
                            '.-', label=position['name'])
        levels.set(xlabel='实测 Iq / A', ylabel='推力差 F − F0 / N')
        models['位置推力系数'] = figure_model(fig)
    return models


class LegacyBoardBCheckpoint(ValueError):
    """Some retained samples were measured with a different board angle."""


def _sweep_settings(cfg):
    keys = ('speed_mm_s', 'force_sign', 'angles_deg', 'sweep_mode', 'coarse_step_deg', 'medium_step_deg',
            'fine_step_deg', 'center_deg', 'half_span_deg', 'step_deg', 'iq_A', 'start_mm', 'end_mm',
            'period_mm', 'k_reference', 'b_reference', 'use_sim_lut', 'alignment_lut_source')
    settings = {key: cfg[key] for key in keys if key in cfg}
    if cfg.get('use_sim_lut'):
        settings.update({key: cfg[key] for key in ('sim_table_path', 'sim_table_unit', 'sim_pos_sign', 'sim_table_sha256')})
    return settings


def _read_sweep_settings(path):
    try:
        saved = json.loads(path.read_text(encoding='utf-8-sig'))
    except (OSError, ValueError) as exc:
        raise ValueError('B 扫参断点无法读取，请使用“单独测量”归档并重测') from exc
    if not isinstance(saved, dict):
        raise ValueError('B 扫参断点格式无效')
    return saved


def resume_sweep_options(folder):
    """Restore the sampling plan of an interrupted run while using the current bench and origin."""
    path = folder / CHECKPOINT_FILE
    if not path.is_file():
        return {}
    saved = _read_sweep_settings(path)
    if (saved.get('k_reference') != FIXED_K_REFERENCE or saved.get('b_reference') != DIRECT_B_REFERENCE
            or saved.get('speed_mm_s') != SPEED_MM_S):
        return {}
    keys = ['iq_A', 'force_sign']
    if saved.get('sweep_mode') == 'window':
        keys.extend(('center_deg', 'half_span_deg', 'step_deg'))
    else:
        keys.extend(('coarse_step_deg', 'medium_step_deg', 'fine_step_deg'))
    if saved.get('use_sim_lut'):
        keys.extend(('use_sim_lut', 'sim_table_path', 'sim_table_unit', 'sim_pos_sign'))
    return {key: saved[key] for key in keys if key in saved}


def load_sweep_checkpoint(folder: Path, cfg: dict, *, simulated: bool):
    path = folder / CHECKPOINT_FILE
    settings_path = folder / 'B扫参采集设置.json'
    if not path.is_file() and not settings_path.is_file():
        if any((folder / name).is_file() for name in ('position_arrivals.csv', '推力曲线.csv')):
            raise LegacyBoardBCheckpoint('旧标定没有速度及角度基准记录，须另起一轮标定。')
        return None
    saved = _read_sweep_settings(path if path.is_file() else settings_path)
    previous_speed = saved.get('speed_mm_s', 1.0)
    if previous_speed != cfg['speed_mm_s']:
        raise ValueError(f"原断点为 {previous_speed} mm/s，当前为 {cfg['speed_mm_s']:g} mm/s。请用“单独测量”按新速度重新标定。")
    if saved.get('b_reference') != DIRECT_B_REFERENCE:
        raise LegacyBoardBCheckpoint('旧断点的扫参方式或 B 角基准与当前不同，须重新按候选角标定。')
    if saved.get('k_reference') != FIXED_K_REFERENCE:
        raise LegacyBoardBCheckpoint('旧断点未采用固定电周期 K = 2π/P，须重新标定。')
    if path.is_file() and (saved.get('schema') != SCHEMA or saved.get('simulated') is not simulated):
        raise ValueError('B 扫参断点的版本或运行模式不同，请选择“单独测量”重新采集。')
    if _sweep_settings(saved) != _sweep_settings(cfg):
        raise ValueError('原断点的扫参设置与当前工件不一致，请选择“单独测量”重新标定。')
    if not path.is_file():
        return None
    try:
        if saved['k_board'] != fixed_period_k(cfg['period_mm']):
            raise ValueError('断点中的 K 与固定电周期不一致，请重新标定。')
        expected_k = fixed_period_k(cfg['period_mm'], float32=True)
        for row in saved['scan_rows']:
            if row['k_board_rad_per_mm'] != expected_k:
                raise ValueError('断点中已测角度的板端 K 与固定电周期不一致，请重新标定。')
            expected = board_b_from_degrees(row['b_deg'])
            if row['b_board_rad'] != expected:
                raise ValueError('断点中记录的板端 B 与候选角的弧度值不符，请重新标定。')
    except (KeyError, TypeError, OverflowError) as exc:
        raise ValueError('B 扫参断点缺少有效的标定数据，请单独重测。') from exc
    return saved


def _save_checkpoint(folder: Path, payload: dict):
    save_json(folder / CHECKPOINT_FILE, payload)


def _sim_eval_b(recipe, cfg, grid, k_board, true_b, b_deg, *, stage='window', trial_order=1):
    diff = math.radians(b_deg - true_b)
    base_f = cfg['force_sign'] * 4.85 * cfg['iq_A'] * math.cos(diff)
    fwd = base_f + 0.03
    rev = base_f - 0.03
    mean_f = 0.5 * (fwd + rev)
    b_rad = board_b_from_degrees(b_deg)
    row = dict(b_deg=b_deg, stage=stage, trial_order=trial_order,
               forward_mean_N=fwd, reverse_mean_N=rev, net_force_N=mean_f,
               kt_N_per_A=abs(mean_f) / cfg['iq_A'], iq_A=cfg['iq_A'],
               k_board_rad_per_mm=k_board, b_board_rad=b_rad,
               valid_forward=len(grid), valid_reverse=len(grid))
    pts = [(x, mean_f * (1.0 + 0.06 * math.sin(math.tau * x / cfg['period_mm']))) for x in grid]
    return row, pts


def _simulation_lut(cfg, k_board, datum):
    from prod_elec_lut_import import build_elec_lut_from_sim, load_sim_elec_angle_table
    table = load_sim_elec_angle_table(cfg['sim_table_path'], unit=cfg['sim_table_unit'], pos_sign=cfg['sim_pos_sign'])
    return build_elec_lut_from_sim(table, k_base_rad_per_mm=k_board, datum=datum)


def _simulate_kb_sweep(recipe, cfg, folder, cancel, on_status, on_point, origin, *, resume=False, on_curve=None):
    zero, sign = origin if origin is not None else (0.0, 1)
    start, end = cfg['start_mm'], cfg['end_mm']
    grid = [start + (end - start) * (0.10 + 0.80 * i / 32) for i in range(33)]
    k_board = fixed_period_k(cfg['period_mm'])
    k_float32 = fixed_period_k(cfg['period_mm'], float32=True)
    if cfg.get('sim_true_b_deg') is not None:
        true_b = float(cfg['sim_true_b_deg'])
    elif cfg.get('sweep_mode') == 'three_stage_360':
        true_b = {'large': 153.0, 'medium': 184.0, 'small': 268.0}.get(recipe['profile'], 153.0)
    else:
        true_b = 268.0 if recipe['profile'] == 'small' else cfg['center_deg']

    from prod_position_lut import datum_for_zero
    preflight = cfg.get('preflight_flash') or {}
    pos_info = dict(preflight.get('position_lut_group10') or {})
    zero_rad = pos_info.setdefault('zero_rad', (preflight.get('zero_unification') or {}).get('zero_rad', 0.0))
    pos_info.setdefault('datum', datum_for_zero(zero_rad))
    sim_lut_info = _simulation_lut(cfg, k_board, pos_info['datum']) if cfg.get('use_sim_lut') else None
    cp = load_sweep_checkpoint(folder, cfg, simulated=True) if resume else None
    if cp and (cp['position_datum'] != pos_info['datum'] or cp['scale_reference_mm'] != zero
               or cp['scale_coordinate_sign'] != sign):
        raise ValueError('模拟零点与断点不一致，请恢复原零点或单独重测。')
    scan_rows = list(cp.get('scan_rows', [])) if cp else []
    force_preview = list(cp.get('force_preview', [])) if cp else []
    best_curves_by_b = {}
    if cp and isinstance(cp.get('best_curves_by_b'), dict):
        for k_s, curves in cp['best_curves_by_b'].items():
            best_curves_by_b[float(k_s)] = {
                leg: [(float(x), float(y)) for x, y in pts] for leg, pts in curves.items()
            }

    def stream_curves(angle, pts):
        for leg in LEGS:
            stroke = pts if leg == 'forward' else list(reversed(pts))
            for offset in range(0, len(stroke), 8):
                on_curve(dict(leg=leg, b_deg=angle, start=offset == 0, points=stroke[offset:offset+8]))
                if cancel.wait(.05):
                    raise InterruptedError('操作者停止')

    if on_curve is not None and not cp:
        on_status('模拟采集 0 A 去回程基线')
        stream_curves(None, [(x, .2 * math.sin(math.tau * x / cfg['period_mm'])) for x in grid])
    stage_meta = {}
    while True:
        stage_key, stage_label, pending, total, stage_meta = _plan_next_kb_stage(cfg, scan_rows)
        if not pending:
            break
        for b_deg in pending:
            if cancel.is_set():
                raise InterruptedError('操作者停止')
            trial_no = len(scan_rows) + 1
            on_status(f'模拟{stage_label} · {trial_no}/{total} · B = {b_deg:g}°')
            row, pts = _sim_eval_b(recipe, cfg, grid, k_float32, true_b, b_deg,
                                   stage=stage_key, trial_order=trial_no)
            if on_curve is not None:
                stream_curves(b_deg, pts)
            scan_rows.append(row)
            best_curves_by_b[float(b_deg)] = {'forward': list(pts), 'reverse': list(pts)}
            for leg in LEGS:
                for x, y in pts[::2]:
                    force_preview.append(dict(b_deg=b_deg, leg=leg, position_mm=x, net_force_N=y))
            _save_checkpoint(folder, dict(
                **_sweep_settings(cfg), schema=SCHEMA, simulated=True,
                k_board=k_board, board_zero=0.0, position_datum=pos_info['datum'],
                scale_reference_mm=zero, scale_coordinate_sign=sign,
                scan_rows=scan_rows, force_preview=force_preview,
                best_curves_by_b={str(k): v for k, v in best_curves_by_b.items()},
            ))
            on_point(dict(kind='kb_scan', scan=list(scan_rows), latest=row,
                          curves={'forward': pts, 'reverse': pts},
                          index=len(scan_rows), total=total, stage=stage_label))
            cancel.wait(0.02)

    best = max(scan_rows, key=lambda r: cfg['force_sign'] * r['net_force_N'])
    best_curves = best_curves_by_b.get(float(best['b_deg'])) or {
        leg: [(r['position_mm'], r['net_force_N']) for r in force_preview
              if r['b_deg'] == best['b_deg'] and r['leg'] == leg] for leg in LEGS
    }
    kb_flash = dict(
        k_rad_per_mm=best['k_board_rad_per_mm'],
        b_rad=best['b_board_rad'],
        from_flash=1,
        verified=True,
        simulated=True,
        best_b_deg=best['b_deg'], candidate_b_deg=best['b_deg'],
        position_datum=pos_info['datum'],
        node=recipe['motor_id'],
        serial=recipe['serial'],
        timestamp=time.strftime('%Y-%m-%d %H:%M:%S'),
    )
    if cancel.is_set():
        raise InterruptedError('操作者停止，未写入标定结果')
    if sim_lut_info:
        table = sim_lut_info['table']
        kb_flash['elec_lut'] = dict(datum=table['datum'], crc32=table['crc32'], first_index=table['first_index'],
                                    count=sim_lut_info['count'], enabled=True, from_flash=True)
    save_json(folder / '电角度KB写板回读.json', kb_flash)
    return _finalize_result(recipe, cfg, folder, scan_rows, best, best_curves, force_preview,
                            pos_info=pos_info,
                            k_board=k_board, slope=1.0, board_zero=0.0,
                            thermal_pauses=[], actual_speed=cfg['speed_mm_s'],
                            scale_ref=zero, axis_sign=sign, simulated=True,
                            sim_lut_info=sim_lut_info, kb_flash_receipt=kb_flash, stage_meta=stage_meta)


def _finalize_result(recipe, cfg, folder, scan_rows, best, best_curves, force_preview, *,
                     pos_info, k_board, slope, board_zero, thermal_pauses, actual_speed,
                     scale_ref, axis_sign, simulated, sim_lut_info=None, kb_flash_receipt=None,
                     stage_meta=None):
    folder = Path(folder)
    scan_rows = sorted(scan_rows, key=lambda r: float(r['b_deg']))
    with (folder / 'B扫参汇总.csv').open('w', newline='', encoding='utf-8-sig') as f:
        w = csv.DictWriter(f, fieldnames=list(scan_rows[0]))
        w.writeheader()
        w.writerows(scan_rows)
    save_kb_sweep_plot(folder / 'B扫参曲线.png', scan_rows, best, best_curves, actual_speed,
                       recipe['serial'], sim_lut_info=sim_lut_info, iq_A=cfg['iq_A'])

    pos_best = max(scan_rows, key=lambda r: r['net_force_N'])
    neg_best = min(scan_rows, key=lambda r: r['net_force_N'])
    stage_meta = dict(stage_meta or {})
    mode_prefix = f"仿真电角度表({sim_lut_info['table']['source_file']}) + " if sim_lut_info else ''
    stage_note = ''
    if cfg.get('sweep_mode') == 'three_stage_360':
        c_b = stage_meta.get('coarse_best_b_deg')
        m_b = stage_meta.get('medium_best_b_deg')
        if c_b is not None and m_b is not None:
            stage_note = f"（360°三级寻优：{c_b:g}° → {m_b:g}° → {best['b_deg']:g}°）"
    flash_note = ' · Flash组9已写入回读一致' if (kb_flash_receipt or {}).get('from_flash') else ''
    summary = (f"{mode_prefix}最佳 B = {best['b_deg']:g}°{stage_note} · 平均净推力 {best['net_force_N']:+.3f} N "
               f"(去 {best['forward_mean_N']:+.3f} / 回 {best['reverse_mean_N']:+.3f} N) · "
               f"Kt = {best['kt_N_per_A']:.3f} N/A · "
               f"K = {best['k_board_rad_per_mm']:.6f} rad/mm, B = {best['b_board_rad']:+.6f} rad{flash_note}")
    if sim_lut_info:
        summary += (f" · 仿真表 {sim_lut_info['count']} 点 "
                    f"(残差 RMS={sim_lut_info['residual_rms_deg']:.2f}° / Max={sim_lut_info['residual_max_deg']:.2f}°)")
    if thermal_pauses:
        summary += f' · 温度保护自动续扫 {len(thermal_pauses)} 次'
    if cfg.get('alignment_lut_source'):
        summary += f" · Kx+B 实测有效范围 {cfg['start_mm']:g} 至 {cfg['end_mm']:g} mm（已截去末端回折段）"

    result = dict(
        calibration_schema=SCHEMA,
        sweep_mode=cfg.get('sweep_mode', 'window'),
        coarse_best_b_deg=stage_meta.get('coarse_best_b_deg'),
        medium_best_b_deg=stage_meta.get('medium_best_b_deg'),
        measurement_complete=True,
        quality_valid=True,
        simulated=simulated,
        recipe=recipe,
        scan_config=cfg,
        actual_speed_mm_s=actual_speed,
        scale_reference_mm=scale_ref,
        scale_coordinate_sign=axis_sign,
        position_datum=pos_info.get('datum', 0),
        position_zero_rad=pos_info.get('zero_rad', 0.0),
        position_lut_crc=pos_info.get('crc32', 0),
        position_lut_count=pos_info.get('count', 0),
        k_board_rad_per_mm=k_board,
        board_mm_per_ruler_mm=slope,
        board_at_ruler_zero_mm=board_zero,
        best_b_deg=best['b_deg'],
        best_k_board=best['k_board_rad_per_mm'],
        best_b_board=best['b_board_rad'],
        best_net_force_N=best['net_force_N'],
        best_forward_mean_N=best['forward_mean_N'],
        best_reverse_mean_N=best['reverse_mean_N'],
        best_kt_N_per_A=best['kt_N_per_A'],
        positive_peak_b_deg=pos_best['b_deg'],
        positive_peak_force_N=pos_best['net_force_N'],
        negative_peak_b_deg=neg_best['b_deg'],
        negative_peak_force_N=neg_best['net_force_N'],
        thermal_pauses=thermal_pauses,
        scan=scan_rows,
        best_curves=best_curves,
        force_preview=force_preview,
        kb_flash_receipt=kb_flash_receipt,
        preflight_flash=cfg.get('preflight_flash'),
        force_compensation=dict(state='applied', method='zero_current_roundtrip_baseline'),
        summary=summary,
    )
    if sim_lut_info:
        result.update(
            elec_angle_lut=sim_lut_info['table'],
            elec_lut_rows=[dict(board_pos_mm=x, residual_raw_deg=d, residual_deg=d)
                           for x, d in sim_lut_info['grid_points']],
            fitted_period_mm=sim_lut_info['sim_period_mm'],
            residual_rms_deg=sim_lut_info['residual_rms_deg'],
            residual_max_deg=sim_lut_info['residual_max_deg'],
        )
    save_json(folder / '结果.json', result)
    return result


def run_kb_b_sweep(bench, can, recipe, cfg, folder, cancel, *,
                   resume=False, simulate=False, simulated_origin=None,
                   on_status=lambda _: None, on_point=lambda _: None, on_curve=None):
    """Run Kx+B B-sweep (3 mm/s round-trip, no inter-angle cooldown, thermal auto-resume, auto Flash Group 9)."""
    from bench_rated_thrust import iq_counts
    from bench_stepper import wait_stopped

    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    if cfg.get('speed_mm_s') != SPEED_MM_S:
        raise ValueError(f'电角度标定速度须为 {SPEED_MM_S:g} mm/s')
    cfg = dict(cfg, k_reference=FIXED_K_REFERENCE, b_reference=DIRECT_B_REFERENCE, arrival_mm=SWEEP_ARRIVAL_MM)
    if (cfg.get('preflight_flash') or {}).get('alignment_range'):
        from prod_position_lut import alignment_stroke
        if [cfg['start_mm'], cfg['end_mm']] != alignment_stroke(recipe, cfg['preflight_flash']):
            raise ValueError('计划往返超出本工件局部板表的实测有效行程')
    if simulate:
        return _simulate_kb_sweep(recipe, cfg, folder, cancel, on_status, on_point, simulated_origin,
                                  resume=resume, on_curve=on_curve)

    cp = load_sweep_checkpoint(folder, cfg, simulated=False) if resume else None
    save_json(folder/'B扫参采集设置.json', dict(_sweep_settings(cfg), arrival_mm=cfg['arrival_mm']))
    service = bench.service
    mechanics, actual_speed = bench.prepare_motion(cfg['speed_mm_s'], allow_lower_start_stop=True)
    if cp and (cp['actual_speed_mm_s'] != actual_speed or cp['scale_reference_mm'] != bench.reference_mm
               or cp['scale_coordinate_sign'] != bench.axis_sign):
        raise ValueError('本轮的实际速度或磁栅零点与断点不同，请单独重测。')
    c = dict(cfg, allow_arrival_correction=True, actual_speed_mm_s=actual_speed,
             scale_reference_mm=bench.reference_mm, scale_coordinate_sign=bench.axis_sign)
    start, end = c['start_mm'], c['end_mm']
    grid = [start + (end - start) * (0.10 + 0.80 * i / 32) for i in range(33)]
    k_board = fixed_period_k(c['period_mm'])

    can.disable_and_verify()
    control = can.read_control_parameters(cancel=cancel)
    if control['current_limit_A'] < c['iq_A']:
        raise RuntimeError(f"板端电流上限 {control['current_limit_A']:g} A 低于扫参电流 {c['iq_A']:g} A")
    c.update(power_off_temp_C=control['power_off_temp_C'],
             recover_temp_C=control['recover_temp_C'],
             recover_confirm_ms=control['recover_confirm_ms'])

    pos_info = can.position_info()
    if cfg.get('alignment_lut_source'):
        expected = cfg['alignment_lut_source']
        if pos_info.get('from_flash') != 1 or any(pos_info.get(k) != expected[k] for k in ('datum', 'crc32', 'count', 'enable')):
            raise ValueError('开始电角度标定前，局部板表或工件零点已改变')
    if cp and (cp.get('position_datum') != pos_info.get('datum')
               or cp.get('position_lut_crc') != pos_info.get('crc32')
               or cp.get('position_lut_count') != pos_info.get('count')):
        raise ValueError('板端霍尔零点或位置表与断点不同，请单独重测。')
    saved_kb = can.read_elec_kb()
    saved_lut = None
    try:
        saved_lut = can.read_elec_lut()
    except Exception:
        saved_lut = None
    if c.get('use_sim_lut') and (saved_lut or {}).get('kind') == 'position_offset':
        raise ValueError('当前组 11 为零点偏置，不支持旧版电角度残差表扫参')
    motion = _KbSweepMotion(bench, can, mechanics, c, folder, cancel)
    motion.on_curve = on_curve
    motion.runner.counts = iq_counts(c['iq_A'], c['a_per_count'])
    thermal_pauses = []
    scan_rows = []
    force_preview = []
    best_curves_by_b = {}
    kb_saved_to_flash = False
    trial_lut = None
    can.client.begin_power_session(cancel)
    try:
        if saved_lut and saved_lut.get('enabled'):
            can.set_elec_lut_enable_ram(False)
        if cp:
            baseline = {leg: [(float(x), float(y)) for x, y in pts] for leg, pts in cp['baseline'].items()}
            slope = float(cp['slope'])
            board_at_ruler_zero = float(cp['board_zero'])
            scan_rows = list(cp.get('scan_rows', []))
            force_preview = list(cp.get('force_preview', []))
            thermal_pauses = list(cp.get('thermal_pauses', []))
            for k_s, curves in (cp.get('best_curves_by_b') or {}).items():
                best_curves_by_b[float(k_s)] = {
                    leg: [(float(x), float(y)) for x, y in pts] for leg, pts in curves.items()
                }
        else:
            # 1) Measure the 0 A force baseline. The position fit is diagnostic only.
            can.apply_elec_kb_ram(0.0, 0.0)
            on_status(f"采集 0 A 去回程基线，固定电周期 P = {c['period_mm']:g} mm，K = 2π/P…")
            base_segs = motion.run_round_trip(0, '0 A 基线', None, powered=False, on_status=on_status)
            base_rows = motion.read_segments(base_segs, None, None, expected_iq=0.0)
            baseline = {leg: _force_curve(base_rows[leg], 'force_N') for leg in LEGS}
            board_curves = {leg: _force_curve(base_rows[leg], 'board_position_mm') for leg in LEGS}
            pairs = []
            for x in grid:
                bf = _interpolate(board_curves['forward'], x)
                br = _interpolate(board_curves['reverse'], x)
                if bf is not None and br is not None:
                    pairs.append((x, 0.5 * (bf + br)))
            if len(pairs) < 8:
                raise RuntimeError('0 A 去回程有效板端位置采样点不足，无法核对位置反馈')
            cx = fmean(p[0] for p in pairs)
            cy = fmean(p[1] for p in pairs)
            denom = sum((p[0] - cx) ** 2 for p in pairs)
            if denom < 0.25:
                raise RuntimeError('0 A 行程跨度不足，无法核对位置反馈')
            slope = sum((p[0] - cx) * (p[1] - cy) for p in pairs) / denom
            if abs(slope) < 0.2:
                raise RuntimeError(f'板端霍尔位置相对磁栅斜率异常（{slope:.4f}）')
            board_at_ruler_zero = cy - slope * cx

        motion.baseline = baseline
        sim_lut_info = None
        if c.get('use_sim_lut') and c.get('sim_table_path'):
            on_status('加载仿真电角度表并下发至板端 RAM…')
            sim_lut_info = _simulation_lut(c, k_board, pos_info['datum'])
            can.disable_for_ota(require_pwm=True, release_session=False)
            trial_lut = sim_lut_info['table']
            can.save_elec_lut(trial_lut, ram_only=True)

        # 2) Sweep each B angle across adaptive stages (no inter-angle cooldown; thermal trip auto-resumes).
        stage_meta = {}
        while True:
            stage_key, stage_label, pending, total, stage_meta = _plan_next_kb_stage(c, scan_rows)
            if not pending:
                break
            for b_deg in pending:
                if cancel.is_set():
                    raise InterruptedError('操作者停止')
                trial_no = len(scan_rows) + 1
                b_board = board_b_from_degrees(b_deg)
                while True:
                    can.disable_for_ota(require_pwm=True, release_session=False)
                    applied_kb = can.apply_elec_kb_ram(k_board, b_board)
                    label = f'{stage_label} · {trial_no}/{total} · B = {b_deg:g}°'
                    try:
                        segs = motion.run_round_trip(trial_no, label, b_deg, powered=True, on_status=on_status)
                        break
                    except ThermalProtectionTrip as trip:
                        thermal_pauses.append(dict(b_deg=b_deg, leg=trip.leg, temp_c=trip.temp_c,
                                                   at_s=time.time()))
                        motion.wait_thermal_recovery(trip, on_status)

                leg_rows = motion.read_segments(segs, applied_kb, b_deg, expected_iq=c['iq_A'], baseline=baseline)
                fwd_curve = _force_curve(leg_rows['forward'], 'net_force_N')
                rev_curve = _force_curve(leg_rows['reverse'], 'net_force_N')
                fwd_vals = [v for x in grid if (v := _interpolate(fwd_curve, x)) is not None]
                rev_vals = [v for x in grid if (v := _interpolate(rev_curve, x)) is not None]
                if len(fwd_vals) < 6 or len(rev_vals) < 6:
                    raise RuntimeError(f'B = {b_deg:g}° 去回程有效匀速测点不足（去 {len(fwd_vals)} / 回 {len(rev_vals)}）')
                fwd_mean = fmean(fwd_vals)
                rev_mean = fmean(rev_vals)
                mean_force = 0.5 * (fwd_mean + rev_mean)
                iq_vals = [r['iq_A'] for leg in LEGS for r in leg_rows[leg] if r['valid'] and r['iq_A'] is not None]
                mean_iq = fmean(iq_vals) if iq_vals else c['iq_A']
                row = dict(
                    b_deg=b_deg,
                    stage=stage_key,
                    trial_order=trial_no,
                    forward_mean_N=fwd_mean,
                    reverse_mean_N=rev_mean,
                    net_force_N=mean_force,
                    kt_N_per_A=abs(mean_force) / max(abs(mean_iq), 1e-6),
                    iq_A=mean_iq,
                    k_board_rad_per_mm=applied_kb[0],
                    b_board_rad=applied_kb[1],
                    valid_forward=len(fwd_curve),
                    valid_reverse=len(rev_curve),
                )
                scan_rows.append(row)
                best_curves_by_b[float(b_deg)] = {'forward': fwd_curve, 'reverse': rev_curve}
                for leg, curve in (('forward', fwd_curve), ('reverse', rev_curve)):
                    stride = max(1, len(curve) // 60)
                    for px, py in curve[::stride]:
                        force_preview.append(dict(b_deg=b_deg, leg=leg, position_mm=px, net_force_N=py))
                _save_checkpoint(folder, dict(
                    **_sweep_settings(c), schema=SCHEMA, simulated=False, actual_speed_mm_s=actual_speed,
                    scale_reference_mm=c['scale_reference_mm'], scale_coordinate_sign=c['scale_coordinate_sign'],
                    position_datum=pos_info.get('datum', 0), position_lut_crc=pos_info.get('crc32'),
                    position_lut_count=pos_info.get('count'),
                    baseline=baseline, slope=slope, board_zero=board_at_ruler_zero, k_board=k_board,
                    scan_rows=scan_rows, force_preview=force_preview, thermal_pauses=thermal_pauses,
                    best_curves_by_b={str(k): v for k, v in best_curves_by_b.items()},
                ))
                on_point(dict(kind='kb_scan', scan=list(scan_rows), latest=row,
                              curves={'forward': fwd_curve, 'reverse': rev_curve},
                              index=len(scan_rows), total=total, stage=stage_label))

        best = max(scan_rows, key=lambda r: c['force_sign'] * r['net_force_N'])
        on_status(f"扫参完成（最佳 B = {best['b_deg']:g}°），正在写入 Flash 组 9 并回读验证…")
        service.stop_motion().result(2)
        wait_stopped(service, allow_disabled=True)
        if cancel.is_set():
            raise InterruptedError('操作者停止，未写入标定结果')
        actual_kb = can.save_elec_kb(best['k_board_rad_per_mm'], best['b_board_rad'])
        kb_saved_to_flash = True
        actual_lut = None
        if sim_lut_info:
            actual_lut = can.save_elec_lut(sim_lut_info['table'], ram_only=False)
        kb_flash = dict(
            actual_kb,
            best_b_deg=best['b_deg'], candidate_b_deg=best['b_deg'],
            position_datum=pos_info.get('datum', 0),
            node=recipe['motor_id'],
            serial=recipe['serial'],
            elec_lut=actual_lut,
            simulated=False,
            timestamp=time.strftime('%Y-%m-%d %H:%M:%S'),
        )
        save_json(folder / '电角度KB写板回读.json', kb_flash)
        return _finalize_result(
            recipe, c, folder, scan_rows, best, best_curves_by_b[float(best['b_deg'])], force_preview,
            pos_info=pos_info, k_board=k_board, slope=slope, board_zero=board_at_ruler_zero,
            thermal_pauses=thermal_pauses, actual_speed=actual_speed,
            scale_ref=bench.reference_mm, axis_sign=bench.axis_sign, simulated=False,
            sim_lut_info=sim_lut_info, kb_flash_receipt=kb_flash, stage_meta=stage_meta,
        )
    finally:
        try:
            service.stop_motion().result(2)
            wait_stopped(service, allow_disabled=True)
        except Exception:
            pass
        try:
            can.client.end_power_session()
            can.disable_and_verify()
            if not kb_saved_to_flash:
                can.apply_elec_kb_ram(saved_kb['k_rad_per_mm'], saved_kb['b_rad'])
                if saved_lut and saved_lut.get('enabled'):
                    same_table = trial_lut is None or all(saved_lut.get(k) == trial_lut[k]
                                                         for k in ('crc32', 'datum', 'first_index'))
                    can.set_elec_lut_enable_ram(same_table)
                elif trial_lut is not None:
                    can.set_elec_lut_enable_ram(False)
        finally:
            motion.close()
