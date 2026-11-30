"""Per-round-trip compromise between raw Hall ADC and force phase, on one scale clock."""
from __future__ import annotations

import math
import numpy as np

from prod_force_alignment import (CRITERIA, MIN_POINTS, MODE, _Curve, _valid,
                                  auto_align_force)

DIRECTIONS = ('outbound', 'return')
ALGORITHM = 'force_hall_minimax_relative_time_v1'


def _velocity(rows):
    """Use measured cruise velocities, or measured secant speeds for older rows."""
    speeds = []
    for direction in DIRECTIONS:
        valid = [r for r in rows if r['direction'] == direction and _valid(r)]
        cruise = [float(r['scale_cruise_velocity_mm_s']) for r in valid
                  if r.get('scale_cruise_velocity_mm_s') not in (None, '')]
        if len(cruise) < 3:
            timed = sorted((int(r['point_index']), str(r.get('capture_segment') or 0),
                            float(r['force_mono_s']), float(r['position_mm'])) for r in valid)
            cruise = [(x1-x0)/(t1-t0) for (i0,s0,t0,x0),(i1,s1,t1,x1) in zip(timed,timed[1:])
                      if s1 == s0 and i1 == i0+1 and t1 > t0]
        if len(cruise) < 3 or not np.all(np.isfinite(cruise)):
            raise ValueError('缺少有效的磁栅巡航实测速度')
        v = float(np.median(cruise))
        if v == 0 or np.mean(np.sign(cruise) == np.sign(v)) < CRITERIA['min_coverage']:
            raise ValueError('同一程的磁栅速度方向不一致')
        speeds.append(v)
    if speeds[0]*speeds[1] >= 0:
        raise ValueError('去回程实测速度未形成相反方向')
    return speeds


def _hall_curves(rows, samples):
    """Preserve the actual interpolation edges and missing-point gaps in both ADC channels."""
    lookup = {int(r['point_index']): r for r in rows}
    if len(lookup) != len(rows):
        raise ValueError('力记录含重复测点编号')
    channels = {d: [[], []] for d in DIRECTIONS}
    seen = set()
    for h in samples:
        index = int(h['point_index'])
        r = lookup.get(index)
        if r is None or index in seen or h['direction'] != r['direction']:
            raise ValueError('霍尔原始帧与本轮力记录的测点编号或方向不一致')
        seen.add(index)
        target = float(h['target_mm'])
        segment = str(h.get('capture_segment') or 0)
        if (segment != str(r.get('capture_segment') or 0)
                or int(h.get('cycle') or 1) != int(r.get('cycle') or 1)
                or abs(target-float(r['target_stroke_mm'])) > 1e-6):
            raise ValueError('霍尔原始帧的目标位置或采样段与力记录不一致')
        position = float(h['magnetic_relative_mm'] if h.get('magnetic_relative_mm') not in (None,'')
                         else h['comparison_magnetic_mm'])
        adc = [float(h[k]) for k in ('sin_raw', 'cos_raw')]
        if not math.isfinite(position) or not math.isfinite(target) or not all(
                v.is_integer() and 0 <= v <= 4095 for v in adc):
            raise ValueError('霍尔帧的磁栅位置或原始 ADC 无效')
        if h.get('raw_hex'):
            from tools.bench_telemetry import decode_telemetry
            packet = decode_telemetry(bytes.fromhex(h['raw_hex']))
            if [packet['hall_sin_raw'], packet['hall_cos_raw']] != adc:
                raise ValueError('霍尔原始 ADC 与 CAN 帧不符')
        for channel, value in zip(channels[h['direction']], adc):
            channel.append(dict(point_index=index, capture_segment=segment, target_stroke_mm=target,
                                step_mm=r.get('step_mm', .3), position_mm=position,
                                valid_pair=True, force_samples=1, force_N=value))
    if any(len(channels[d][0]) < MIN_POINTS for d in DIRECTIONS):
        raise ValueError('每个方向至少需要 12 个有效霍尔测点')
    return [[_Curve(c) for c in channels[d]] for d in DIRECTIONS]


def _hall_phase(rows, samples):
    forward, reverse = _hall_curves(rows, samples)
    step = min(float(r.get('step_mm', .3)) for r in rows)
    low = max(forward[0].low, reverse[0].low)
    high = min(forward[0].high, reverse[0].high)
    span = high-low
    limit = min(4*step, span/8)
    margin = max(3*step, limit/2+step)
    if not (0 < step and span > 2*margin):
        raise ValueError('霍尔去回程共同实测范围过短')
    grid = np.linspace(low+margin, high-margin, max(48, min(1000, math.ceil((span-2*margin)/(step/3)))))
    min_good = max(CRITERIA['min_grid_points'], math.ceil(len(grid)*CRITERIA['min_coverage']))

    def score(delta):
        f = np.column_stack([c.values(grid-delta/2) for c in forward])
        r = np.column_stack([c.values(grid+delta/2) for c in reverse])
        good = np.isfinite(f).all(axis=1) & np.isfinite(r).all(axis=1)
        if np.count_nonzero(good) < min_good:
            return math.inf, 0.
        f, r = f[good], r[good]
        amplitude = float(min(np.std(f,axis=0).min(), np.std(r,axis=0).min()))
        return float(np.sqrt(np.mean((r-f)**2))), amplitude

    deltas = np.linspace(-limit, limit, 2*math.ceil(limit/(step/100))+1)
    scores = np.array([score(d)[0] for d in deltas])
    k = int(np.argmin(scores))
    raw_rms, _ = score(0.)
    if not np.isfinite(raw_rms) or not np.isfinite(scores[k]):
        raise ValueError('有效霍尔区间覆盖不足')
    delta = float(deltas[k])
    rms, amplitude = score(delta)
    if amplitude <= 1.:
        raise ValueError('霍尔原始 ADC 起伏不足，无法识别错位')
    if k == 0 or k == len(deltas)-1:
        raise ValueError('霍尔错位估计位于搜索边界')
    if rms > amplitude*math.sqrt(2*(1-CRITERIA['min_correlation'])):
        raise ValueError('去回程霍尔原始 ADC 差异过大，无法可靠配对')
    separated = np.abs(deltas-delta) >= max(step/2, CRITERIA['separate_peak_mm'])
    minima = np.r_[True, scores[1:] <= scores[:-1]] & np.r_[scores[:-1] <= scores[1:], True]
    if np.any(separated & minima & (scores <= rms + max(1., CRITERIA['min_peak_margin']*amplitude))):
        raise ValueError('霍尔原始 ADC 存在多个相近的匹配位置')
    # A three-point refinement avoids quantizing the compromise to a search bin.
    y0, y1, y2 = scores[k-1:k+2]**2
    den = y0-2*y1+y2
    if np.isfinite(den) and den > 0:
        trial = delta+float(np.clip((y0-y2)/(2*den), -.5, .5))*(deltas[k+1]-delta)
        if score(trial)[0] < rms:
            delta = float(trial)
            rms, _ = score(delta)
    return delta, dict(before_rms_counts=raw_rms, best_rms_counts=rms,
                       search_limit_mm=limit, grid_points=len(grid))


def estimate_common_delay(force_rows, hall_samples, *, force_alignment=None):
    """Balance each channel's fraction of its own original round-trip displacement.

    delta is x_return minus x_outbound for a common feature. A positive delay
    asks the replay to use x(t-delay). No physical sensor latency is assumed.
    """
    result = dict(algorithm=ALGORITHM, status='unreliable', delay_s=0., reason='',
                  force_shift_mm=None, hall_shift_mm=None, velocity_difference_mm_s=None,
                  force_delay_s=None, hall_delay_s=None, confidence={})
    try:
        rows = list(force_rows)
        if (not rows or any(r.get('acquisition_mode') != MODE or r.get('direction') not in DIRECTIONS for r in rows)
                or len({int(r.get('cycle') or 1) for r in rows}) != 1):
            raise ValueError('需要同一完整往返的连续测量记录')
        f = auto_align_force(rows) if force_alignment is None else force_alignment
        confidence = f.get('confidence') or {}
        if f.get('status') == 'measured_position':
            raise ValueError('力曲线已按磁栅实测位置配对，未取得可用于时间补偿的独立力相位')
        if f.get('status') not in ('applied', 'no_shift') or not confidence.get('after'):
            raise ValueError(f.get('reason') or '力曲线错位不可可靠估计')
        force_shift = float(f['estimated_shift_mm'])
        if not np.isfinite(force_shift):
            raise ValueError('力曲线错位无效')
        h, hall_quality = _hall_phase(rows, hall_samples)
        v_out, v_ret = _velocity(rows)
        dv = v_ret-v_out
        result.update(force_shift_mm=force_shift, hall_shift_mm=h, velocity_difference_mm_s=dv,
                      outbound_velocity_mm_s=v_out, return_velocity_mm_s=v_ret,
                      force_delay_s=force_shift/dv, hall_delay_s=h/dv,
                      confidence=dict(hall=hall_quality, force_correlation=confidence['after']['correlation']))
        if f['status'] == 'no_shift' or min(abs(force_shift), abs(h)) <= CRITERIA['near_zero_mm']:
            result.update(status='no_shift', reason='至少一个通道的可辨识错位接近零或改善很小，保留原位置')
            return result
        if force_shift*h < 0:
            result['reason'] = '力与霍尔错位方向相反，共用时间补偿无法同时改善两个通道'
            return result
        # Equal and opposite fractional residuals. This signed harmonic mean
        # minimizes the larger of the two remaining fractions.
        tau = (2*force_shift*h/(force_shift+h))/dv
        residual_f, residual_h = force_shift-dv*tau, h-dv*tau
        result.update(status='applied', delay_s=tau, force_residual_mm=residual_f,
                      hall_residual_mm=residual_h,
                      remaining_fraction=abs(residual_f/force_shift),
                      reason='按本轮力与霍尔的相对剩余错位平衡计算共用等效时间')
    except (TypeError, KeyError, ValueError, IndexError, OverflowError, ZeroDivisionError) as exc:
        result['reason'] = str(exc)
    return result
