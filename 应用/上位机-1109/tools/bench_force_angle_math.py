"""Force-peak references in firmware Park coordinates; no hardware or GUI I/O.

Iq = -Ialpha*sin(theta_e) + Ibeta*cos(theta_e).
A positive-q force maximum implies theta_e = theta_i - 90 degrees.
Force polarity must be established independently; the force curve cannot resolve it.
"""
from __future__ import annotations
import math
import statistics as st

import numpy as np

from bench_elec_scale import finite, fit_points, unwrap_deg, vector_ccr


# Production derives its built-in scan settings from these bench defaults.
DEFAULTS = dict(arrival_mm=.05, point_timeout_s=120., excitation_timeout_s=300.,
    dwell_s=.3, cooldown_s=2., current_limit_A=1.5, min_current_A=.05,
    temperature_limit_C=80., idle_current_max_A=.05, angle_p2p_deg=3.,
    current_drift_pct=15., nominal_period_mm=None, min_prominence_N=.1,
    fit_error_deg=None, freshness_s=.5, pair_gap_s=.2, speed_tolerance=.2,
    force_q_sign=0, peak_sign=1, velocity_window_s=.2,
    arrival_correction_attempts=3, arrival_correction_limit_mm=.5)


def scan_vector_ccr(angle_deg, config):
    step = 30 if config.get('experiment') == 'thrust_scan' else 45
    return vector_ccr(angle_deg, config['pwm'], step_deg=step)


def validate_config(c, mechanics):
    mechanics.validate()
    if c['node'] not in range(1, 9):
        raise ValueError('请选择具体 Motor ID 1..8')
    if c.get('scale_zero_absolute_mm') is None or c.get('scale_reference_mm') is None:
        raise ValueError('请先在本页设置磁栅零点')
    zero = finite(c['scale_zero_absolute_mm'], '磁栅零点')
    reference = finite(c['scale_reference_mm'], '机构零点')
    sign = c.get('scale_coordinate_sign')
    if sign not in (-1, 1):
        raise ValueError('磁栅方向无效，请重新设零')
    offset = (zero-reference)*sign
    targets = [offset+finite(c[k], k) for k in ('start_mm', 'end_mm')]
    for target in targets:
        mechanics.check_position(target)
    bounds = dict(speed_mm_s=(.01, 60), arrival_mm=(.001, .1),
        point_timeout_s=(1, 600), excitation_timeout_s=(2, 1200), dwell_s=(.1, 5),
        current_limit_A=(.05, 2.25), min_current_A=(.01, 1),
        idle_current_max_A=(.005, .1), angle_p2p_deg=(.1, 10), current_drift_pct=(1, 30),
        min_prominence_N=(.001, 1000), cooldown_s=(0. if c.get('experiment') == 'thrust_scan' else .1, 30),
        freshness_s=(.1, .8), pair_gap_s=(.02, .5), speed_tolerance=(.01, .2))
    if 'sample_position_tolerance_mm' in c:
        bounds['sample_position_tolerance_mm'] = (.001, .1)
    if c.get('fit_error_deg') is not None:
        bounds['fit_error_deg'] = (.1, 180)
    if c['temperature_limit_C'] is not None:
        bounds['temperature_limit_C'] = (20, 80)
    for key, (lo, hi) in bounds.items():
        if not lo <= finite(c[key], key) <= hi:
            raise ValueError(f'{key} 须为 {lo}..{hi}')
    if c['arrival_correction_attempts'] not in range(4):
        raise ValueError('端点最多补走0..3次')
    if not 0 < finite(c['arrival_correction_limit_mm'],'补走距离上限') <= .5:
        raise ValueError('累计补走距离须为0..0.5 mm（不含0）')
    if not .12 <= finite(c['velocity_window_s'],'速度判定窗口') <= .3:
        raise ValueError('速度判定窗口须为0.12..0.3 s')
    period = c.get('nominal_period_mm')
    if period is not None and not .1 <= finite(period, '预估电周期') <= 100:
        raise ValueError('预估360°电周期须为0.1..100 mm，也可留空后再分析')
    if c['min_current_A'] >= c['current_limit_A']:
        raise ValueError('最小有效相电流须小于停止上限')
    if c.get('force_limit_N') is None or finite(c['force_limit_N'], '受力停止上限') <= 0:
        raise ValueError('请填写受力停止上限 N')
    if c['force_q_sign'] not in (-1, 0, 1) or c['peak_sign'] not in (-1, 1):
        raise ValueError('力极性或峰值方向无效')
    if not 1 <= finite(c['pwm'], '励磁幅值 PWM') <= 3175:
        raise ValueError('力峰扫描 PWM 幅值须为 1..3175，保留采样窗口')
    angles = c['angles_deg']
    if c.get('experiment') == 'thrust_scan':
        from prod_vector_scan import THRUST_ANGLES
        if not isinstance(angles, (list, tuple)) or tuple(angles) != THRUST_ANGLES:
            raise ValueError('推力系数必须依次测量 0、30、60、90°')
    elif not isinstance(angles, (list, tuple)) or not 1 <= len(angles) <= 8:
        raise ValueError('电矢量列表须含1..8个角度')
    angles = [finite(a, '电矢量角度') for a in angles]
    if len({a % 360 for a in angles}) != len(angles):
        raise ValueError('电矢量角度重复；最多扫描一个360°周期')
    for a in angles:
        scan_vector_ccr(a, c)
    for key in ('accel', 'decel'):
        if int(c[key]) != c[key] or not 5 <= c[key] <= 10000:
            raise ValueError('步进加减速度须为5..10000整数')
    distance = abs(targets[1]-targets[0])
    if distance <= 2*c['arrival_mm']:
        raise ValueError('往返行程须大于两倍到位容差')
    raw, actual = mechanics.speed(c['speed_mm_s'])
    travel = distance/actual + actual/mechanics.mm_per_rev*(1/c['accel']+1/c['decel']) + 1.
    if travel >= c['point_timeout_s']:
        raise ValueError(f'单程预计至少{travel:.1f}s，请缩短行程或提高单程超时')
    estimate = 2*(travel+c['dwell_s']) + .5
    if estimate >= c['excitation_timeout_s']:
        raise ValueError(f'往返预计至少{estimate:.1f}s，请缩短行程或提高每矢量励磁时限')
    return targets, angles, raw, actual


def _solve(matrix, rhs):
    a = [list(row)+[v] for row, v in zip(matrix, rhs)]
    for col in range(len(a)):
        pivot = max(range(col, len(a)), key=lambda i: abs(a[i][col]))
        a[col], a[pivot] = a[pivot], a[col]
        if abs(a[col][col]) < 1e-14:
            raise ValueError('峰值附近位置重复或跨度不足')
        div = a[col][col]
        a[col] = [v/div for v in a[col]]
        for i in range(len(a)):
            if i != col:
                factor = a[i][col]
                a[i] = [v-factor*w for v, w in zip(a[i], a[col])]
    return [row[-1] for row in a]


def _quadratic(xs, ys):
    origin = xs[len(xs)//2]
    u = [x-origin for x in xs]
    powers = [sum(x**n for x in u) for n in range(5)]
    a, b, d = _solve([[powers[4], powers[3], powers[2]],
                       [powers[3], powers[2], powers[1]],
                       [powers[2], powers[1], powers[0]]],
                      [sum(x*x*y for x, y in zip(u, ys)), sum(x*y for x, y in zip(u, ys)), sum(ys)])
    if a >= -1e-10:
        raise ValueError('峰顶曲率不明确')
    vertex = -b/(2*a)
    return origin+vertex, a*vertex*vertex+b*vertex+d


def _dedup_points(rows):
    points = sorted([r for r in rows if r.get('valid') and r['kind'] == 'excited'],
                    key=lambda r: r['absolute_position_mm'])
    if len(points) < 7:
        return []
    # Encoder quantization can repeat positions during a continuous pass.
    # Average those readings instead of treating them as independent fit points.
    grouped = []
    for r in points:
        if grouped and abs(r['absolute_position_mm']-grouped[-1][0]['absolute_position_mm']) < 1e-7:
            grouped[-1].append(r)
        else:
            grouped.append([r])
    return [dict(g[0], **{key:st.fmean(r[key] for r in g) for key in
            ('position_mm','net_force_N','theta_i_deg','current_A')},
            force_std_N=max(st.pstdev(r['net_force_N'] for r in g), max(r['force_std_N'] for r in g)))
            for g in grouped]


def _fit_sine_at_period(xs, ys, period, *, harmonics=1, linear=False):
    x0 = float(xs[0])
    dx = xs - x0
    w = 2.0 * math.pi / period
    cols = [np.cos(w * dx), np.sin(w * dx), np.ones_like(dx)]
    span = float(xs[-1] - xs[0])
    u = (xs - float(np.mean(xs))) / max(span, 1e-9)
    if linear:
        cols.append(u)
    if harmonics >= 2:
        cols.extend((np.cos(2.0 * w * dx), np.sin(2.0 * w * dx)))
    design = np.column_stack(cols)
    coef, _, rank, _ = np.linalg.lstsq(design, ys, rcond=None)
    pred = design @ coef
    rss = float(np.sum((ys - pred) ** 2))
    a, b, c_val = float(coef[0]), float(coef[1]), float(coef[2])
    slope = float(coef[3]) if linear else 0.0
    amp = math.hypot(a, b)
    phi_rel = math.atan2(b, a)
    if harmonics >= 2:
        idx2 = 4 if linear else 3
        amp2 = math.hypot(float(coef[idx2]), float(coef[idx2 + 1]))
    else:
        amp2 = 0.0
    if linear:
        y_det = ys - slope * u
        ss_sig = float(np.sum((y_det - float(np.mean(y_det))) ** 2))
        pred_det = pred - slope * u
    else:
        y_det = ys
        ss_sig = float(np.sum((ys - float(np.mean(ys))) ** 2))
        pred_det = pred
    r2_signal = 1.0 - rss / ss_sig if ss_sig > 1e-12 else 0.0
    ss_tot = float(np.sum((ys - float(np.mean(ys))) ** 2))
    r2_total = 1.0 - rss / ss_tot if ss_tot > 1e-12 else 0.0
    return dict(period=float(period), x0=x0, w=w, a=a, b=b, c=c_val, slope=slope,
                amp=amp, amp2=amp2, phi_rel=phi_rel, rss=rss, rank=int(rank),
                ncols=design.shape[1], r2_signal=r2_signal, r2_total=r2_total,
                pred=pred, pred_det=pred_det, y_det=y_det, coef=coef, linear=linear,
                harmonics=harmonics)


def _needs_linear_detrend(xs, ys, period):
    pure = _fit_sine_at_period(xs, ys, period, harmonics=1, linear=False)
    if pure['r2_total'] >= 0.70:
        return False
    lin = _fit_sine_at_period(xs, ys, period, harmonics=1, linear=True)
    return (lin['r2_total'] - pure['r2_total']) > 0.20 and lin['r2_signal'] >= 0.50


def _search_period(curves, period_lo, period_hi, *, linear=False):
    def total_rss(period):
        return sum(_fit_sine_at_period(xs, ys, period, harmonics=1, linear=linear)['rss']
                   for xs, ys in curves)
    grid = np.linspace(period_lo, period_hi, 81)
    best_p = float(min(grid, key=lambda p: total_rss(float(p))))
    step = (period_hi - period_lo) / 80.0
    lo = max(period_lo, best_p - step)
    hi = min(period_hi, best_p + step)
    gr = (math.sqrt(5.0) - 1.0) / 2.0
    c1, c2 = hi - gr * (hi - lo), lo + gr * (hi - lo)
    f1, f2 = total_rss(c1), total_rss(c2)
    for _ in range(28):
        if f1 < f2:
            hi, c2, f2 = c2, c1, f1
            c1 = hi - gr * (hi - lo)
            f1 = total_rss(c1)
        else:
            lo, c1, f1 = c1, c2, f2
            c2 = lo + gr * (hi - lo)
            f2 = total_rss(c2)
    return 0.5 * (lo + hi)


def estimate_shared_period(scan_groups, c):
    """Jointly estimate one shared electrical period across completed constant-speed scans."""
    nominal = c.get('nominal_period_mm')
    sign = c['peak_sign']
    curves = []
    for rows in scan_groups:
        points = _dedup_points(rows)
        if len(points) < 7:
            continue
        xs = np.array([r['absolute_position_mm'] for r in points], dtype=float)
        span = float(xs[-1] - xs[0])
        check_period = nominal or span
        if span <= 0 or float(np.max(np.diff(xs))) > check_period / 8:
            continue
        if nominal and span < 0.70 * nominal:
            continue
        ys = np.array([sign * r['net_force_N'] for r in points], dtype=float)
        curves.append((xs, ys))
    if not curves:
        return nominal
    if nominal:
        lo, hi = 0.65 * nominal, 1.35 * nominal
        linear_votes = sum(1 for xs, ys in curves if _needs_linear_detrend(xs, ys, nominal))
        use_linear = linear_votes * 2 > len(curves)
        return _search_period(curves, lo, hi, linear=use_linear)
    max_span = max(float(xs[-1] - xs[0]) for xs, _ in curves)
    median_step = st.median(float(np.median(np.diff(xs))) for xs, _ in curves)
    lo = max(4.0 * median_step, 0.25 * max_span)
    hi = max(lo * 1.5, 1.5 * max_span)
    return _search_period(curves, lo, hi, linear=False)


def extract_peaks(rows, c, *, period_override=None):
    """Locate interior signed sine maxima (or minima when peak_sign=-1) via whole-wave sine fitting."""
    points = _dedup_points(rows)
    if len(points) < 7:
        raw_valid = sum(1 for r in rows if r.get('valid') and r['kind'] == 'excited')
        return [], ('有效位置点不足7个' if raw_valid < 7 else '匀速段有效位置不足7个，请降低速度或增加行程')
    xs = np.array([r['absolute_position_mm'] for r in points], dtype=float)
    span = float(xs[-1] - xs[0])
    # Without a period only locate interior extrema; do not unwrap electrical angles.
    nominal = c.get('nominal_period_mm')
    check_period = nominal or span
    if float(np.max(np.diff(xs))) > check_period / 8:
        return [], '磁栅位置间隔过大，不能可靠提取峰值'
    angles = [r['theta_i_deg'] for r in points]
    if max(angles)-min(angles) > c['angle_p2p_deg']:
        return [], '整程实测电流矢量角漂移过大，请检查两相电流和温升'
    amps = [r['current_A'] for r in points]
    if (max(amps)-min(amps))/st.fmean(amps)*100 > c['current_drift_pct']:
        return [], '整程电流幅值漂移超限，力峰位置可能受温升影响'
    sign = c['peak_sign']
    ys = np.array([sign * r['net_force_N'] for r in points], dtype=float)
    if period_override is not None and math.isfinite(period_override) and period_override > 0:
        period = float(period_override)
    elif nominal:
        use_linear_search = _needs_linear_detrend(xs, ys, nominal)
        if span >= 0.85 * nominal:
            period = _search_period([(xs, ys)], 0.65 * nominal, 1.35 * nominal, linear=use_linear_search)
        else:
            period = float(nominal)
    else:
        median_step = float(np.median(np.diff(xs)))
        lo = max(4.0 * median_step, 0.25 * span)
        hi = max(lo * 1.5, 1.5 * span)
        period = _search_period([(xs, ys)], lo, hi, linear=False)

    use_linear = _needs_linear_detrend(xs, ys, period)
    fit = _fit_sine_at_period(xs, ys, period, harmonics=1, linear=use_linear)
    # When coverage exceeds one full period without a strong linear ramp, include
    # the 2nd spatial harmonic so non-integer-window harmonic leakage does not
    # bias the fundamental phase. Both +1 and -1 peak signs remain strictly 180 deg apart.
    if not use_linear and span >= 1.10 * period:
        fit2 = _fit_sine_at_period(xs, ys, period, harmonics=2, linear=False)
        if (fit2['rank'] == fit2['ncols'] and fit2['amp'] > 0
                and fit2['amp2'] < 0.35 * fit2['amp'] and fit2['rss'] <= fit['rss']):
            fit = fit2

    if fit['amp'] <= 0 or fit['r2_signal'] < 0.50 or 2.0 * fit['amp'] < c['min_prominence_N']:
        return [], '无合格内部峰值：检查扫描范围、力幅值和峰值方向；端点不作为峰值'

    w = fit['w']
    x0 = fit['x0']
    phi_rel = fit['phi_rel']
    # Interior bounds exclude scan endpoints.
    inner_lo, inner_hi = float(xs[1]), float(xs[-2])
    k_lo = math.floor((w * (inner_lo - x0) - phi_rel) / (2.0 * math.pi)) - 1
    k_hi = math.ceil((w * (inner_hi - x0) - phi_rel) / (2.0 * math.pi)) + 1
    method_name = 'sine-fit+2nd-harmonic interior maximum' if fit['harmonics'] >= 2 else 'sine-fit interior maximum'
    accepted = []
    for k in range(k_lo, k_hi + 1):
        x = x0 + (phi_rel + 2.0 * math.pi * k) / w
        if not (inner_lo <= x <= inner_hi):
            continue
        idx = int(np.searchsorted(xs, x))
        j = max(0, min(len(xs) - 2, idx - 1))
        u = (x - float(xs[j])) / (float(xs[j + 1]) - float(xs[j]))
        near = j if u < 0.5 else j + 1
        left_mask = (xs < x) & ((x - xs) <= period * 0.45)
        right_mask = (xs > x) & ((xs - x) <= period * 0.45)
        if not np.any(left_mask) or not np.any(right_mask):
            continue
        # Evaluate the fitted force at the exact fundamental peak x.
        dx_p = x - x0
        u_p = (x - float(np.mean(xs))) / max(span, 1e-9)
        y_fit_det = fit['a'] * math.cos(w * dx_p) + fit['b'] * math.sin(w * dx_p) + fit['c']
        if fit['harmonics'] >= 2:
            idx2 = 4 if fit['linear'] else 3
            y_fit_det += (float(fit['coef'][idx2]) * math.cos(2.0 * w * dx_p)
                          + float(fit['coef'][idx2 + 1]) * math.sin(2.0 * w * dx_p))
        y_fit = y_fit_det + fit['slope'] * u_p
        prom_fit = min(y_fit_det - float(np.min(fit['pred_det'][left_mask])),
                       y_fit_det - float(np.min(fit['pred_det'][right_mask])))
        prom_meas = min(y_fit_det - float(np.min(fit['y_det'][left_mask])),
                        y_fit_det - float(np.min(fit['y_det'][right_mask])))
        prominence = min(prom_fit, prom_meas) if prom_meas > 0 else prom_fit
        noise = max(r['force_std_N'] for r in points[max(0, near - 2):min(len(points), near + 3)])
        if prominence < max(c['min_prominence_N'], 4.0 * noise):
            continue
        interp = lambda key: points[j][key] + u * (points[j + 1][key] - points[j][key])
        theta_i = interp('theta_i_deg')
        theta_e = ((theta_i - 90 * sign * c['force_q_sign'] + 180) % 360 - 180
                   if c['force_q_sign'] else None)
        accepted.append(dict(scan_id=points[near]['scan_id'], leg=points[near]['leg'],
            command_deg=points[near]['command_deg'], peak_sign=sign,
            absolute_position_mm=float(x), position_mm=interp('position_mm'),
            measured_peak_position_mm=float(xs[near]), net_force_N=float(sign * y_fit),
            measured_net_force_N=interp('net_force_N'), prominence_N=float(prominence),
            theta_i_deg=theta_i, theta_e_wrapped_deg=theta_e, current_A=interp('current_A'),
            source_point=points[near]['point_index'], sine_period_mm=period,
            sine_r2=float(fit['r2_signal']), method=method_name))
    return sorted(accepted, key=lambda p: p['absolute_position_mm']), ('' if accepted else '无合格内部峰值：检查扫描范围、力幅值和峰值方向；端点不作为峰值')


def fit_peaks(peaks, c):
    if c['force_q_sign'] == 0:
        return dict(valid=False, reason='力正负与 +Iq 的关系尚未确认；保留峰值，确认后可重新分析')
    if not c.get('nominal_period_mm'):
        return dict(valid=False, reason='已保留力峰；在高级设置填写预估360°电周期后可重新拟合')
    if len(peaks) < 3:
        return dict(valid=False, reason='至少需要3个有效峰值点')
    ordered = sorted(peaks, key=lambda p:p['absolute_position_mm'])
    x0 = ordered[0]['absolute_position_mm']
    y0 = ordered[0]['theta_e_wrapped_deg']
    nominal = float(c['nominal_period_mm'])
    sine_periods = [float(p['sine_period_mm']) for p in ordered
                    if isinstance(p.get('sine_period_mm'), (int, float)) and math.isfinite(p['sine_period_mm']) and p['sine_period_mm'] > 0]
    init_periods = [nominal]
    if sine_periods:
        med_period = st.median(sine_periods)
        if abs(med_period / nominal - 1.0) <= 0.35 and abs(med_period - nominal) > 1e-6:
            init_periods.insert(0, med_period)
    candidates = []
    for sign in (-1, 1):
        best_for_sign = None
        for init_period in init_periods:
            slope, offset = sign*360/init_period, y0
            fit = None
            for _ in range(6):
                rows = [dict(valid=True, scale_absolute_mm=p['absolute_position_mm'],
                             theta_i_unwrapped_deg=unwrap_deg(p['theta_e_wrapped_deg'],
                                 slope*(p['absolute_position_mm']-x0)+offset)) for p in ordered]
                fit = fit_points(rows, zero_mm=x0)
                if not fit:
                    break
                slope, offset = fit['slope_deg_per_mm'], fit['intercept_at_reference_deg']
            if fit and slope*sign > 0 and abs(fit['electrical_period_mm']/nominal-1) <= .35:
                if best_for_sign is None or fit['rmse_deg'] < best_for_sign[0]['rmse_deg']:
                    best_for_sign = (fit, rows)
        if best_for_sign is not None:
            candidates.append(best_for_sign)
    candidates.sort(key=lambda pair:pair[0]['rmse_deg'])
    if not candidates:
        return dict(valid=False, reason='峰值与预估电周期不一致，无法展开；请核对360°电周期（不是单磁极极距）')
    fit, rows = candidates[0]
    if len(candidates) > 1 and candidates[1][0]['rmse_deg']-fit['rmse_deg'] < 3:
        return dict(valid=False, reason='正负电角度斜率无法区分；请增加含45°或90°间隔的矢量扫描')
    fit.update(valid=True, scope='Force-peak quadrature reference; residual is not absolute accuracy',
               position_source='BS2T absolute position at refined force maximum',
               angle_source='measured current angle minus signed 90 degrees',
               force_q_sign=c['force_q_sign'], peak_sign=c['peak_sign'],
               points_detail=[dict(p, theta_e_unwrapped_deg=r['theta_i_unwrapped_deg'], residual_deg=e)
                              for p, r, e in zip(ordered, rows, fit['residuals_deg'])])
    if c.get('scale_zero_absolute_mm') is not None:
        slope = fit['slope_deg_per_mm']*c['scale_coordinate_sign']
        intercept = (c['scale_zero_absolute_mm']-fit['x_reference_mm'])*fit['slope_deg_per_mm']+fit['intercept_at_reference_deg']
        fit.update(scale_zero_absolute_mm=c['scale_zero_absolute_mm'],
                   slope_zeroed_deg_per_mm=slope, slope_zeroed_rad_per_mm=math.radians(slope),
                   intercept_at_zero_deg=intercept, intercept_at_zero_rad=math.radians(intercept))
    return fit


def analyze(rows, c, complete_scans):
    by_scan = {}
    for row in rows:
        if row['kind'] == 'excited':
            by_scan.setdefault(row['scan_id'], []).append(row)
    completed_groups = [by_scan[sid] for sid in sorted(by_scan) if sid in complete_scans]
    shared_period = estimate_shared_period(completed_groups, c)
    peaks, scans = [], []
    for scan_id in sorted(by_scan):
        selected = by_scan[scan_id]
        if scan_id not in complete_scans:
            scans.append(dict(scan_id=scan_id, peaks=0, reason='扫描未完成，保留曲线但不参与标定'))
            continue
        found, reason = extract_peaks(selected, c, period_override=shared_period)
        peaks.extend(found)
        scans.append(dict(scan_id=scan_id, peaks=len(found), reason=reason))
    fit = fit_peaks(peaks, c)
    return dict(peaks=peaks, scans=scans, fit=fit, shared_period_mm=shared_period,
                fits_by_leg={leg:fit_peaks([p for p in peaks if p['leg'] == leg], c)
                             for leg in sorted({p['leg'] for p in peaks})})
