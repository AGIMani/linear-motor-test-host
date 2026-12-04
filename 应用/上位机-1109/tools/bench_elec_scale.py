"""Electrical-angle / BS2T calibration, using the existing PWC1 protocol.

The measured current-vector direction is an alignment reference, not an independent
measurement of rotor flux. Absolute accuracy still depends on free settling.
"""
from __future__ import annotations
from contextlib import ExitStack
from dataclasses import asdict
import csv
import json
import math
from pathlib import Path
import statistics as stats
import time

from bench_phase_pwm import PwmHallRun, PwmSample, pair_from_diff
from bench_phase_hall import parse_temperature_limit
from bench_rs485 import Reading

MAX_VECTOR_PWM = 4199  # 0x206 CCR range; magnitude of the angle vector, not each phase.
DEFAULTS = dict(pwm=MAX_VECTOR_PWM, repeats=2, before_s=.20, min_hold_s=1., stable_s=.50,
                sample_s=.30, current_rise_s=.20, timeout_s=2.5, cooldown_s=.50,
                current_limit_A=2., temperature_limit_C=80., min_current_A=.10,
                idle_current_max_A=.05, position_p2p_mm=.010, position_shift_mm=.003,
                repeat_position_mm=.100, angle_p2p_deg=3., repeat_angle_deg=.573,
                max_pair_gap_s=.10, freshness_s=.30, minimum_move_mm=.02,
                max_step_mm=3., unpowered_drift_mm=.10, unpowered_settle_timeout_s=5.)
ANGLE_DEFINITION = ('theta_i = atan2(I_DRV2, I_DRV1); alpha=DRV1=A, '
                    'beta=DRV2=B. theta_e approximately theta_i after free alignment. '
                    'IPROPI magnitudes use actual CCR polarity; inactive components assumed zero.')


def finite(value, name):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(name + '必须是有限数值')
    return value


def unwrap_deg(wrapped, target):
    return target + (wrapped - target + 180.) % 360. - 180.


def vector_ccr(angle_deg, pwm, *, step_deg=45):
    angle_deg = finite(angle_deg, '指令角')
    if abs(angle_deg / step_deg - round(angle_deg / step_deg)) > 1e-8:
        raise ValueError(f'指令角须为{step_deg}°的整数倍；累计角允许超过360°')
    if int(pwm) != pwm or not 1 <= pwm <= MAX_VECTOR_PWM:
        raise ValueError(f'PWM矢量幅值须为1..{MAX_VECTOR_PWM}整数')
    # Full-scale cardinal vectors use 4199/0; no minimum 512-count common-mode
    # window is reserved. Keep the vector angle and measured-current checks.
    theta = math.radians(angle_deg % 360.)
    a, b = round(pwm * math.cos(theta)), round(pwm * math.sin(theta))
    ap = pair_from_diff(a) if a else (0, 0)
    bp = pair_from_diff(b) if b else (0, 0)
    return ap[0], ap[1], bp[1], bp[0]


def make_config(node, minimum_mm=None, maximum_mm=None, **values):
    c = dict(DEFAULTS, node=int(node),
             minimum_mm=None if minimum_mm is None else finite(minimum_mm, '磁栅下限'),
             maximum_mm=None if maximum_mm is None else finite(maximum_mm, '磁栅上限'))
    c.update(values)
    if c['node'] not in range(1, 9):
        raise ValueError('请选择具体Motor ID 1..8')
    if (c['minimum_mm'] is None) != (c['maximum_mm'] is None):
        raise ValueError('行程上下限须同时填写或同时省略')
    if c['minimum_mm'] is not None and c['minimum_mm'] >= c['maximum_mm']:
        raise ValueError('磁栅绝对下限必须小于上限，填写可自由吸附的有效范围')
    vector_ccr(0, c['pwm'])
    if c['repeats'] != 2:
        raise ValueError('每点必须完成两次重复测量')
    for key in DEFAULTS:
        if key == 'temperature_limit_C':
            continue
        if finite(c[key], key) <= 0:
            raise ValueError(key + '必须大于0')
    c['temperature_limit_C'] = parse_temperature_limit(c['temperature_limit_C'])
    if c['current_limit_A'] > 5.:
        raise ValueError('相电流停止上限不超过5 A')
    if c['timeout_s'] > 2.5 or c['freshness_s'] > .4:
        raise ValueError('单次励磁上限不超过2.5秒，读数过期门限不超过0.4秒')
    if c['unpowered_settle_timeout_s'] < max(c['cooldown_s'], c['stable_s']) or c['unpowered_settle_timeout_s'] > 30.:
        raise ValueError('断电停稳等待上限须覆盖冷却和判稳时间，且不超过30秒')
    if c['min_hold_s'] + c['stable_s'] + c['sample_s'] >= c['timeout_s']:
        raise ValueError('保持、判稳和采样总时长须小于励磁上限')
    return c


def scale_absolute(sample):
    # MotionBench.value may have a software zero and sign applied; retain the ruler coordinate.
    return finite(sample.absolute_mm if sample.absolute_mm is not None else sample.value, '磁栅读数')


def position_allowed(sample, config):
    x = scale_absolute(sample)
    return config['minimum_mm'] is None or config['minimum_mm'] < x < config['maximum_mm']


def current_components(sample, c):
    a_on = sample.ccr[0] != sample.ccr[1]
    b_on = sample.ccr[2] != sample.ccr[3]
    for on, magnitude in ((a_on, sample.ia_raw * sample.a_per_count),
                          (b_on, sample.ib_raw * sample.a_per_count)):
        if on and magnitude < c['min_current_A']:
            raise ValueError('励磁相实测电流不足，不能作为有效吸附点')
        if not on and magnitude > c['idle_current_max_A']:
            raise ValueError('未励磁相电流偏大，电流矢量方向不可靠')
        if magnitude > c['current_limit_A']:
            raise ValueError('相电流超过停止上限')
    if not a_on and not b_on:
        raise ValueError('零电流没有角度')
    return sample.ia_A if a_on else 0., sample.ib_A if b_on else 0.


def _coverage(samples, duration, label, maximum_gap):
    if len(samples) < 5 or samples[-1].t - samples[0].t < duration * .65:
        raise ValueError(label + '独立样本不足5个或时间覆盖不足65%')
    if any(b.t <= a.t for a, b in zip(samples, samples[1:])):
        raise ValueError(label + '时间戳未严格递增')
    if max(b.t - a.t for a, b in zip(samples, samples[1:])) > maximum_gap:
        raise ValueError(label + '连续样本时间间隔过大')


def window_point(pwm_samples, scale_samples, target_deg, c, start, end):
    """Use only one common, stationary host-time window; never interpolate motion."""
    expected = vector_ccr(target_deg, c['pwm'])
    ps, seen = [], set()
    for s in pwm_samples:
        if start <= s.t <= end and s.sample_seq not in seen:
            if not s.active or s.off_mask or s.ccr != expected or s.current_loop or s.position_loop or s.fault_flags:
                raise ValueError('采样窗口PWM状态或CCR不匹配')
            if not math.isfinite(s.temperature_C):
                raise ValueError('采样窗口板温无效')
            if c['temperature_limit_C'] is not None and s.temperature_C >= c['temperature_limit_C']:
                raise ValueError('采样窗口板温超限')
            ps.append(s); seen.add(s.sample_seq)
    ss, seen = [], set()
    for s in scale_samples:
        if start <= s.t <= end and s.seq not in seen:
            # Require the complete RS485 transaction to lie inside the PWM window.
            half_rtt = max(0., (s.receive_host_s - s.request_host_s) / 2.)
            if s.t - half_rtt < start or s.t + half_rtt > end:
                continue
            if not s.accepted or not math.isfinite(s.value):
                raise ValueError('磁栅读数无效')
            if not position_allowed(s, c):
                raise ValueError('磁栅到达有效行程边界')
            ss.append(s); seen.add(s.seq)
    _coverage(ps, end - start, '电流', c['max_pair_gap_s'])
    _coverage(ss, end - start, '磁栅', c['max_pair_gap_s'])
    gap = max(max(min(abs(p.t - s.t) for s in ss) for p in ps),
              max(min(abs(s.t - p.t) for p in ps) for s in ss))
    if gap > c['max_pair_gap_s']:
        raise ValueError('电流与磁栅采样时间间隔过大')
    xs = [scale_absolute(s) for s in ss]
    position = stats.fmean(xs)
    middle = (start + end) / 2.
    left, right = [scale_absolute(s) for s in ss if s.t < middle], [scale_absolute(s) for s in ss if s.t >= middle]
    if len(left) < 2 or len(right) < 2:
        raise ValueError('磁栅前后半窗口样本不足')
    span, shift = max(xs) - min(xs), abs(stats.fmean(right) - stats.fmean(left))
    if span > c['position_p2p_mm'] or shift > c['position_shift_mm']:
        raise ValueError(f'磁栅尚未停稳：峰峰值{span:.6f} mm，均值漂移{shift:.6f} mm')
    components = [current_components(s, c) for s in ps]
    angles = [unwrap_deg(math.degrees(math.atan2(b, a)), target_deg) for a, b in components]
    angle = stats.fmean(angles)
    if max(angles) - min(angles) > c['angle_p2p_deg']:
        raise ValueError('实测电流矢量角波动过大')
    if abs(angle - target_deg) >= 22.5:
        raise ValueError('实测电流矢量偏离指令角超过22.5°，请检查相序与电流测量')
    return dict(valid=True, command_unwrapped_deg=target_deg,
                theta_i_unwrapped_deg=angle, theta_i_wrapped_deg=(angle + 180.) % 360. - 180.,
                scale_absolute_mm=position, scale_p2p_mm=span, scale_shift_mm=shift,
                scale_std_mm=stats.pstdev(xs), angle_p2p_deg=max(angles) - min(angles),
                alpha_A=stats.fmean(a for a, _ in components), beta_A=stats.fmean(b for _, b in components),
                temperature_max_C=max(s.temperature_C for s in ps),
                hall_sin_mean=stats.fmean(s.hall_sin for s in ps), hall_cos_mean=stats.fmean(s.hall_cos for s in ps),
                pwm_samples=len(ps), scale_samples=len(ss), max_pair_gap_ms=gap * 1000.,
                window_start_monotonic_s=start, window_end_monotonic_s=end,
                host_s=stats.fmean(s.host_s for s in ps), angle_source='measured_current_vector')


def combine_repeats(rows, c, previous=None, motion_sign=None):
    if len(rows) != c['repeats'] or not all(r.get('valid') is True for r in rows):
        raise ValueError('本点两次重复未全部通过')
    if len({r['command_unwrapped_deg'] for r in rows}) != 1:
        raise ValueError('重复测量的指令角不一致')
    xs = [r['scale_absolute_mm'] for r in rows]
    ys = [r['theta_i_unwrapped_deg'] for r in rows]
    # Absolute ruler readings are large; tolerate only floating-point subtraction
    # roundoff at the inclusive position boundary (far below ruler resolution).
    if max(xs) - min(xs) > c['repeat_position_mm'] + 1e-9 or max(ys) - min(ys) > c['repeat_angle_deg']:
        raise ValueError('两次吸附位置或电流矢量角不一致，请原角度重试')
    result = dict(rows[-1], scale_absolute_mm=stats.fmean(xs), theta_i_unwrapped_deg=stats.fmean(ys),
                  repeat_count=len(rows), repeat_position_span_mm=max(xs) - min(xs),
                  repeat_angle_span_deg=max(ys) - min(ys), phase_step_sign=0)
    result['theta_i_wrapped_deg'] = (result['theta_i_unwrapped_deg'] + 180.) % 360. - 180.
    if previous is not None:
        dtheta = result['command_unwrapped_deg'] - previous['command_unwrapped_deg']
        dx = result['scale_absolute_mm'] - previous['scale_absolute_mm']
        if abs(dtheta) > 45.00001:
            raise ValueError('正式测量相邻指令不可跳过45°步进')
        if abs(dtheta) < 1e-6:
            if abs(dx) > c['repeat_position_mm'] + 1e-9:
                raise ValueError('相同角度吸附到不同位置，需重新建立本轮参考')
        else:
            if not c['minimum_move_mm'] <= abs(dx) <= c['max_step_mm']:
                raise ValueError(f'45°步进实测位移{dx:+.6f} mm异常；检查止挡、束缚或跳极')
            sign = 1 if dx * dtheta > 0 else -1
            if motion_sign is not None and sign != motion_sign:
                raise ValueError('磁栅位移方向与已建立的相位方向不一致')
            result['motion_sign'] = sign
            result['phase_step_sign'] = 1 if dtheta > 0 else -1
    return result


def fit_points(rows, zero_mm=None):
    rows = [r for r in rows if r.get('valid') is True]
    if len(rows) < 3:
        return None
    x = [finite(r['scale_absolute_mm'], '磁栅位置') for r in rows]
    y = [finite(r['theta_i_unwrapped_deg'], '展开角度') for r in rows]
    if len(set(x)) < 3 or max(x) - min(x) < .1:
        return None
    # Fit around the first measured position to avoid cancellation at large ruler counts.
    xref = x[0] if zero_mm is None else finite(zero_mm, '磁栅零点')
    xr = [v - xref for v in x]
    xm, ym = stats.fmean(xr), stats.fmean(y)
    xx = sum((v - xm) ** 2 for v in xr)
    k = sum((a - xm) * (b - ym) for a, b in zip(xr, y)) / xx
    if abs(k) < 1e-12:
        return None
    bref = ym - k * xm
    residual = [b - (k * a + bref) for a, b in zip(xr, y)]
    sse = sum(e * e for e in residual)
    total = sum((v - ym) ** 2 for v in y)
    return dict(slope_deg_per_mm=k, intercept_absolute_deg=bref - k * xref,
                x_reference_mm=xref, intercept_at_reference_deg=bref,
                slope_rad_per_mm=math.radians(k), intercept_absolute_rad=math.radians(bref - k * xref),
                intercept_at_reference_rad=math.radians(bref), electrical_period_mm=360. / abs(k),
                rmse_deg=math.sqrt(sse / len(rows)), max_abs_error_deg=max(abs(e) for e in residual),
                r_squared=1. - sse / total if total else None, residuals_deg=residual,
                points=len(rows), measured_span_mm=max(x) - min(x),
                model='theta_e_rad = wrap_pi(k_rad_per_mm * (x_mm - x_reference_mm) + b_reference_rad)',
                position_source='BS2T absolute reading, no Hall-derived position',
                scope='Static current-vector alignment reference; fit residual is not absolute rotor-angle accuracy')


def write_csv(p, rows):
    rows = list(rows)
    if not rows:
        p.write_text('', encoding='utf-8-sig'); return
    with p.open('w', newline='', encoding='utf-8-sig') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        writer.writeheader(); writer.writerows(rows)


def save_session(folder, rows, metadata):
    rows = [r for r in rows if r.get('valid') is True]
    folder = Path(folder); folder.mkdir(parents=True, exist_ok=True)
    zero = metadata.get('scale_zero_absolute_mm')
    fit = fit_points(rows, zero_mm=zero)
    reference = zero if zero is not None else (rows[0]['scale_absolute_mm'] if rows else 0.)
    exported = [dict(r, scale_relative_mm=r['scale_absolute_mm'] - reference,
                     fit_residual_deg=fit['residuals_deg'][i] if fit else None) for i, r in enumerate(rows)]
    write_csv(folder / 'points.csv', exported)
    result = dict(metadata=metadata, angle_definition=ANGLE_DEFINITION, fit=fit,
                  fits_by_phase_direction={str(sign): fit_points([r for r in rows if r.get('phase_step_sign') == sign], zero_mm=zero)
                                           for sign in (-1, 1)})
    (folder / 'fit.json').write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf8')
    return fit


class ScaleAngleRun(PwmHallRun):
    """One button action: two excitations, common-window sampling, explicit OFF verification."""
    MAX_CURRENT_LIMIT_A = 5.0

    def __init__(self, client, receiver, scale, config, target_deg, folder, cancel,
                 *, prepare=False, previous=None, motion_sign=None, expected_idle_x=None,
                 on_status=lambda _: None, can_check=lambda: None):
        vector_ccr(target_deg, config['pwm'])
        transport = dict(config, minimum_ccr=-1, maximum_ccr=1, step_ccr=1,
                         settle_s=.1, phases=(1, 2), reverse=False, motor_present=False)
        super().__init__(client, receiver, transport, folder, cancel, on_status=on_status)
        self.scale, self.target_deg, self.prepare = scale, target_deg, prepare
        self.previous, self.motion_sign, self.expected_idle_x = previous, motion_sign, expected_idle_x
        self.can_check = can_check
        self.excitation_deadline = None
        self.excitation_attempted = False
        self.scale_rows, self.scale_last_seq = [], None
        self.scale_writer = self.scale_file = None
        self.point = None
        self.repeat = 0
        self.last_quality_error = ''

    def read_scale(self):
        samples, errors = self.scale.snapshot()
        s = samples.get('scale')
        if errors.get('scale') or s is None or not s.accepted or not math.isfinite(s.value):
            raise RuntimeError('磁栅缺失或通信错误：' + errors.get('scale', '无有效读数'))
        if not 0 <= time.monotonic() - s.t <= self.config['freshness_s']:
            raise RuntimeError('磁栅读数过期')
        if not position_allowed(s, self.config):
            raise RuntimeError('磁栅到达有效行程边界，已停止本次操作')
        return s

    def drain(self):
        if self.scale_last_seq is None:
            # The RS485 service survives retries and keeps up to 20,000 old
            # samples. Start this operation at the current reading, including
            # it once, instead of replaying minutes of history during PWM ACK.
            # Replaying that backlog delays fresh CAN checks past freshness_s.
            self.scale_last_seq = self.read_scale().seq - 1
        fresh = super().drain()
        for s in self.scale.readings_since('scale', self.scale_last_seq):
            self.scale_last_seq = s.seq
            self.scale_rows.append(s)
            if self.scale_writer:
                self.scale_writer.writerow(dict(asdict(s), stage=self.stage, repeat=self.repeat))
        if self.scale_file:
            self.scale_file.flush()
        return fresh

    def check(self, sample):
        self.can_check()
        super().check(sample)
        if not math.isfinite(sample.temperature_C):
            raise RuntimeError('板温读数无效，停止输出')
        self.read_scale()
        if self.excitation_deadline is not None and time.monotonic() >= self.excitation_deadline:
            raise RuntimeError('超过单次励磁时限；' + self.last_quality_error)

    def send(self, command, new=True):
        if command == 1:
            self.can_check()
            if self.cancel.is_set():
                raise InterruptedError('已停止，禁止继续励磁')
            s = self.latest
            if s is None or time.monotonic() - s.t > self.config['freshness_s'] or time.monotonic() - self.adc_changed_at > .4:
                raise RuntimeError('励磁前缺少更新的ADC/板温读回')
            if not math.isfinite(s.temperature_C):
                raise RuntimeError('板温读数无效，禁止励磁')
            if self.config['temperature_limit_C'] is not None and s.temperature_C >= self.config['temperature_limit_C']:
                raise RuntimeError('板温达到上限，等待降温后手动继续')
            self.read_scale()
            if self.excitation_deadline is not None and time.monotonic() >= self.excitation_deadline:
                raise RuntimeError('超过单次励磁时限')
            if any(self.output_ccr()):
                self.excitation_attempted = True
        return super().send(command, new)

    def shutdown(self):
        self.shutdown_confirmed = False
        return super().shutdown()

    def capture(self):
        self.stage = 'hold'
        hold_end = self.excitation_deadline - self.config['timeout_s'] + self.config['min_hold_s']
        while time.monotonic() < hold_end:
            for s in self.window(min(.05, hold_end - time.monotonic())):
                current_components(s, self.config)
        self.stage = 'settle_and_capture'
        # Require stability across the complete settling + measurement interval.
        duration = self.config['stable_s'] + self.config['sample_s']
        start = time.monotonic()
        ps = []
        while True:
            ps.extend(self.window(.05))
            now = time.monotonic()
            if now - start < duration:
                continue
            begin = now - duration
            try:
                window_point(ps, self.scale_rows, self.target_deg, self.config, begin, now)
                return window_point(ps, self.scale_rows, self.target_deg, self.config,
                                    now - self.config['sample_s'], now)
            except ValueError as exc:
                self.last_quality_error = str(exc)
                self.on_status('等待吸附停稳：' + str(exc))
            ps = [s for s in ps if s.t >= begin]

    def cooldown(self, position):
        """Allow passive recoil; require a fresh stable OFF window before re-excitation."""
        self.stage = 'cooldown'
        started = time.monotonic()
        timeout = self.config.get('unpowered_settle_timeout_s', 5.)
        deadline = started + timeout
        stable_s = self.config['stable_s']
        samples = []
        last_seq = None
        reason = '等待足够的新鲜磁栅样本'
        self.on_status('输出已关闭，允许回弹；等待磁栅停稳后再次励磁…')
        while time.monotonic() < deadline:
            if self.cancel.is_set():
                raise InterruptedError('已停止')
            self.send(2); self.drain()
            s = self.latest
            self.check(s)
            if (s.active or s.off_mask != 3 or any(s.ccr)
                    or max(s.ia_raw, s.ib_raw) * s.a_per_count > self.config['idle_current_max_A']):
                raise RuntimeError('冷却期间输出未保持关断')
            reading = self.read_scale()  # Keeps freshness, accepted-data and travel checks.
            half_rtt = max(0., (reading.receive_host_s-reading.request_host_s)/2.)
            if reading.seq != last_seq and reading.t-half_rtt >= started:
                last_seq = reading.seq
                if samples and reading.t <= samples[-1].t:
                    raise RuntimeError('断电停稳磁栅时间戳未递增')
                samples.append(reading)
                # Retain a complete stable_s interval, including its first sample.
                while len(samples) > 1 and reading.t-samples[1].t >= stable_s:
                    samples.pop(0)
            now = time.monotonic()
            if (now-started >= self.config['cooldown_s'] and len(samples) >= 5
                    and samples[-1].t-samples[0].t >= stable_s):
                try:
                    _coverage(samples, stable_s, '断电停稳磁栅', self.config['max_pair_gap_s'])
                    xs = [scale_absolute(r) for r in samples]
                    middle = (samples[0].t+samples[-1].t)/2.
                    left = [scale_absolute(r) for r in samples if r.t < middle]
                    right = [scale_absolute(r) for r in samples if r.t >= middle]
                    if len(left) < 2 or len(right) < 2:
                        raise ValueError('断电停稳前后半窗口样本不足')
                    span = max(xs)-min(xs)
                    shift = abs(stats.fmean(left)-stats.fmean(right))
                    if span > self.config['position_p2p_mm'] or shift > self.config['position_shift_mm']:
                        raise ValueError(f'回弹后尚未停稳：峰峰值{span:.6f} mm，均值漂移{shift:.6f} mm')
                    if self.cancel.is_set():
                        raise InterruptedError('已停止')
                    settled = stats.fmean(xs)
                    self.on_status(f"关断后磁栅已停稳，准备再次励磁；通电位置重复性须≤{self.config['repeat_position_mm']:.3f} mm")
                    return dict(cooldown_settled_absolute_mm=settled,
                                cooldown_rebound_mm=None if position is None else settled-position,
                                cooldown_wait_s=now-started, cooldown_position_p2p_mm=span,
                                cooldown_position_shift_mm=shift, cooldown_scale_samples=len(samples))
                except ValueError as exc:
                    reason = str(exc)
            self.cancel.wait(.03)
        raise RuntimeError(f'关断后等待位置停稳超时（{timeout:g}秒）：{reason}；未进行第二次励磁')

    def execute(self):
        self.state = 'running'
        try:
            self.folder.mkdir(parents=True, exist_ok=False)
            (self.folder / 'config.json').write_text(json.dumps(dict(config=self.config,
                target_deg=self.target_deg, prepare=self.prepare, angle_definition=ANGLE_DEFINITION,
                scale=self.scale.metadata(), synchronization='Independent host timestamps within one stationary excitation window',
                firmware_watchdog='The baseline PWM tick has no communication timeout. Explicit OFF/readback required.'),
                ensure_ascii=False, indent=2, allow_nan=False), encoding='utf8')
            with ExitStack() as stack:
                self.raw_file = stack.enter_context((self.folder / 'raw_pwm.csv').open('x', newline='', encoding='utf-8-sig'))
                fields = list(PwmSample.__dataclass_fields__) + ['stage', 'step', 'position_index', 'target_position_mm', 'ia_A', 'ib_A']
                self.raw_writer = csv.DictWriter(self.raw_file, fieldnames=fields); self.raw_writer.writeheader()
                self.scale_file = stack.enter_context((self.folder / 'raw_scale.csv').open('x', newline='', encoding='utf-8-sig'))
                self.scale_writer = csv.DictWriter(self.scale_file, fieldnames=list(Reading.__dataclass_fields__) + ['stage', 'repeat'])
                self.scale_writer.writeheader()
                self.receiver.clear()
                for self.repeat in range(1, 2 if self.prepare else self.config['repeats'] + 1):
                    self.step = self.repeat
                    self.manual_override = (0, 0, 0, 0)
                    self.confirm_off()
                    idle_x = scale_absolute(self.read_scale())
                    if self.repeat == 1 and self.expected_idle_x is not None and abs(idle_x - self.expected_idle_x) > self.config['unpowered_drift_mm']:
                        raise RuntimeError('两次操作之间动子发生明显移位，请重新建立角度参考')
                    self.on_status(f'累计{self.target_deg:+g}°，第{self.repeat}次吸附')
                    self.stage_send_zero()
                    self.window(self.config['before_s'])
                    self.stage = 'excitation'
                    self.manual_override = vector_ccr(self.target_deg, self.config['pwm'])
                    self.excitation_deadline = time.monotonic() + self.config['timeout_s']
                    self.send(1); self.wait_ack(1)
                    self.window(self.config['current_rise_s'])
                    row = self.capture()
                    row['repeat'] = self.repeat
                    self.rows.append(row)
                    self.excitation_deadline = None
                    self.manual_override = (0, 0, 0, 0)
                    self.confirm_off()
                    if not self.prepare and self.repeat < self.config['repeats']:
                        row.update(self.cooldown(row['scale_absolute_mm']))
                if not self.prepare:
                    self.point = combine_repeats(self.rows, self.config, self.previous, self.motion_sign)
                self.state = 'completed'
        except InterruptedError as exc:
            self.state, self.error = 'stopped', str(exc)
        except Exception as exc:
            self.state, self.error = 'failed', str(exc)
        finally:
            self.raw_writer = self.raw_file = self.scale_writer = self.scale_file = None
            self.excitation_deadline = None
            try:
                self.shutdown()
            except Exception as exc:
                self.state = 'failed'
                self.error += '；关断未确认，请人工切断功率：' + str(exc)
            if self.state != 'completed' or not self.shutdown_confirmed:
                self.point = None
                for row in self.rows:
                    row['valid'] = False
            try:
                write_csv(self.folder / 'repeats.csv', self.rows)
                (self.folder / 'commands.json').write_text(json.dumps(self.commands, ensure_ascii=False, indent=2), encoding='utf8')
                (self.folder / 'result.json').write_text(json.dumps(dict(state=self.state, error=self.error,
                    shutdown_confirmed=self.shutdown_confirmed, excitation_attempted=self.excitation_attempted,
                    point=self.point), ensure_ascii=False, indent=2, allow_nan=False), encoding='utf8')
            except Exception as exc:
                self.state = 'failed'; self.point = None
                self.error += '；结果保存失败：' + str(exc)
        return self
