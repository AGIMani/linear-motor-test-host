"""同一批固定电矢量往返数据的电角度标定和位置推力系数分析。"""
from __future__ import annotations

from bisect import bisect_left
from collections import defaultdict
from itertools import groupby
import math
from pathlib import Path
from statistics import fmean

import numpy as np

from bench_force_angle_math import analyze, extract_peaks, fit_peaks
from prod_analysis import VECTOR_THRUST_FORMULA_VERSION, vector_thrust_coefficient


SCHEMA = 'force_peak_vector_v1'
ANGLES = tuple(range(0, 360, 45))
LEGS = ('forward', 'reverse')
MIN_THRUST_POINTS = 4


def _curve(rows):
    """Group repeated ruler positions before interpolating force and measured current."""
    values = sorted((r['absolute_position_mm'], r['net_force_N'], r['current_A'],
                     r['theta_i_deg'], r['force_std_N'])
                    for r in rows if r['valid'])
    positions, samples = [], []
    for x, group in groupby(values, key=lambda p: p[0]):
        points = list(group)
        positions.append(x)
        samples.append(tuple(fmean(values) for values in zip(*(p[1:] for p in points))))
    return positions, samples


def _interpolate(curve, x, max_gap):
    positions, samples = curve
    i = bisect_left(positions, x)
    if i < len(positions) and positions[i] == x:
        return samples[i]
    if i == 0 or i == len(positions) or positions[i] - positions[i-1] > max_gap:
        return None
    fraction = (x-positions[i-1]) / (positions[i]-positions[i-1])
    return tuple(a + fraction*(b-a) for a, b in zip(samples[i-1], samples[i]))


def _nearest(peaks, x, tolerance):
    peak = min(peaks, key=lambda p: abs(p['absolute_position_mm']-x), default=None)
    if peak and abs(peak['absolute_position_mm']-x) <= tolerance:
        return peak
    return None


def _bidirectional_peaks(angle, scans, config, *, period_override=None):
    """Find interior extrema on force averaged across the two legs at common positions."""
    forward, reverse = (scans[angle, leg]['curve'] for leg in LEGS)
    rows = []
    for i, (x, first) in enumerate(zip(*forward)):
        second = _interpolate(reverse, x, config['nominal_period_mm']/8)
        if second is None:
            continue
        force, current, angle_i, noise = (fmean(pair) for pair in zip(first, second))
        rows.append(dict(scan_id=scans[angle,'forward']['id'], valid=True, kind='excited',
            leg='bidirectional', absolute_position_mm=x, command_deg=angle, point_index=i,
            position_mm=(x-config['scale_zero_absolute_mm'])*config['scale_coordinate_sign'],
            net_force_N=force, theta_i_deg=angle_i, current_A=current, force_std_N=noise))
    peaks, reason = extract_peaks(rows, config, period_override=period_override)
    tolerance = (period_override or config.get('nominal_period_mm') or 1.) / 2
    for peak in peaks:
        x = peak['absolute_position_mm']
        fwd_peak = _nearest(scans[angle, 'forward']['peaks'], x, tolerance)
        rev_peak = _nearest(scans[angle, 'reverse']['peaks'], x, tolerance)
        peak['forward_position_mm'] = fwd_peak['position_mm'] if fwd_peak else None
        peak['reverse_position_mm'] = rev_peak['position_mm'] if rev_peak else None
        if fwd_peak and rev_peak:
            peak['roundtrip_shift_mm'] = rev_peak['position_mm'] - fwd_peak['position_mm']
        else:
            peak['roundtrip_shift_mm'] = None
    return peaks, reason


def _thrust_point(angle, scans, config, *, bidirectional=None, period_override=None, position_allowed=None):
    opposite = (angle+180) % 360
    wanted = [(command, leg) for command in (angle, opposite) for leg in LEGS]
    absent = [f'{command}° {leg}' for command, leg in wanted if (command, leg) not in scans]
    if absent:
        return None, '缺少完整行程：'+'、'.join(absent)
    period = config['nominal_period_mm']
    if not period:
        return None, '缺少预估360°电周期'
    sign = config['peak_sign']
    for key in wanted:
        if scans[key]['current_error']:
            return None, scans[key]['current_error']
    if bidirectional is not None:
        peaks, reason = bidirectional
    else:
        peaks, reason = _bidirectional_peaks(angle, scans, config, period_override=period_override)
    if not peaks:
        return None, reason
    candidates = []
    blocked_by_baseline = False
    for peak in peaks:
        x = peak['absolute_position_mm']
        pos_mm = (x-config['scale_zero_absolute_mm'])*config['scale_coordinate_sign']
        if position_allowed is not None and not position_allowed(pos_mm):
            blocked_by_baseline = True
            continue
        measurements = [_interpolate(scans[key]['curve'], x, period/8) for key in wanted]
        if any(value is None for value in measurements):
            continue
        # Per-leg details keep exactly which force and current readings entered
        # the common-position numerator and denominator.
        details = []
        for i, leg in enumerate(LEGS):
            force, current = measurements[i][:2]
            anti_force, anti_current = measurements[i+2][:2]
            # A background force can shift the independent raw minimum. Retain
            # it for inspection, but never substitute its force for Fopposite(x).
            trough = _nearest(scans[opposite, leg]['troughs'], x, period/2)
            leg_peak = _nearest(scans[angle, leg]['peaks'], x, period/2)
            details.append(dict(leg=leg, peak_force_N=force, opposite_force_N=anti_force,
                peak_current_A=current, opposite_current_A=anti_current,
                peak_scan_id=scans[angle, leg]['id'], opposite_scan_id=scans[opposite, leg]['id'],
                peak_absolute_position_mm=leg_peak['absolute_position_mm'] if leg_peak else None,
                trough_absolute_position_mm=trough['absolute_position_mm'] if trough else None))
        if any(sign*(d['peak_force_N']-d['opposite_force_N']) <= 0 for d in details):
            continue
        means = {key: fmean(d[key] for d in details) for key in
                 ('peak_force_N', 'opposite_force_N', 'peak_current_A', 'opposite_current_A')}
        force = sign*(means['peak_force_N']-means['opposite_force_N'])/2
        current = fmean((means['peak_current_A'], means['opposite_current_A']))
        kt = vector_thrust_coefficient(means['peak_force_N'], means['opposite_force_N'], current)
        candidates.append(dict(command_deg=angle, opposite_deg=opposite,
            position_mm=pos_mm,
            absolute_position_mm=x, peak_sign=sign, **means, mean_current_A=current,
            electromagnetic_force_N=force, kt_N_per_A=kt, legs=details))
    if not candidates:
        if blocked_by_baseline:
            return None, '电角度力峰位置落在齿槽力、摩擦力基线缺口内，已跳过该角度'
        return None, '峰位置缺少同位置反相有效样本，或实测峰谷差方向相反'
    # Multiple electrical periods can fit into a stroke. Select the strongest
    # measured peak having a matching trough and full bidirectional coverage.
    return max(candidates, key=lambda p: sign*p['peak_force_N']), ''


def _fit_thrust(points):
    if len(points) < MIN_THRUST_POINTS:
        return dict(valid=False, curve=[], reason=f'仅有 {len(points)}/{len(ANGLES)} 个同位置峰谷配对系数（至少需要 {MIN_THRUST_POINTS} 个）')
    x = np.array([p['position_mm'] for p in points], dtype=float)
    y = np.array([p['kt_N_per_A'] for p in points], dtype=float)
    left, right = float(min(x)), float(max(x))
    if np.min(np.diff(np.sort(x))) <= 1e-7:
        return dict(valid=False, curve=[], reason='有效电矢量未得到互不相同的实测位置')
    center, half_span = (left+right)/2, (right-left)/2
    u = (x-center)/half_span
    matrix = np.column_stack((np.ones_like(u), u, u*u))
    beta, _, rank, _ = np.linalg.lstsq(matrix, y, rcond=None)
    if rank != 3:
        return dict(valid=False, curve=[], reason='推力系数位置拟合矩阵秩不足')
    residuals = y-matrix@beta
    curve = []
    for pos in np.linspace(left, right, 161):
        z = (pos-center)/half_span
        curve.append(dict(position_mm=float(pos), kt_N_per_A=float(beta[0]+z*(beta[1]+z*beta[2]))))
    return dict(valid=True, reason='', model='二次最小二乘，限实测位置区间',
        formula='u=(x-center_mm)/half_span_mm; Kt=c0+c1*u+c2*u^2', center_mm=center,
        half_span_mm=half_span, coefficients=beta.tolist(), rmse_N_per_A=float(np.sqrt(np.mean(residuals**2))),
        max_abs_error_N_per_A=float(np.max(np.abs(residuals))), curve=curve)


def analyze_vector_scan(rows, config, complete_scans, *, position_allowed=None):
    """Analyze only completed, time-paired, constant-speed fixed-vector legs."""
    measured = []
    for row in rows:
        if row.get('kind') != 'excited':
            continue
        valid = row.get('valid') is True and row.get('cruise', True) is True
        if valid:
            valid = all(isinstance(row.get(k), (int, float)) and math.isfinite(row[k]) for k in
                        ('absolute_position_mm','position_mm','net_force_N','theta_i_deg','current_A','force_std_N'))
        valid = valid and row['current_A'] >= config['min_current_A']
        measured.append(dict(row, valid=valid))

    completed = set(complete_scans)
    result = analyze(measured, config, completed)
    shared_period = result.get('shared_period_mm')
    peaks = defaultdict(list)
    for peak in result['peaks']:
        peaks[peak['scan_id']].append(peak)
    scans = {}
    groups = defaultdict(list)
    for row in measured:
        if row['scan_id'] in completed:
            groups[row['scan_id']].append(row)
    opposite_config = dict(config, peak_sign=-config['peak_sign'])
    reasons = {s['scan_id']: s['reason'] for s in result['scans']}
    for scan_id, group in groups.items():
        key = (group[0]['command_deg'] % 360, group[0]['leg'])
        if any((r['command_deg'] % 360, r['leg']) != key for r in group) or key in scans:
            raise ValueError('同一扫描编号的电矢量或行程不一致，或同一矢量行程重复')
        troughs, _ = extract_peaks(group, opposite_config, period_override=shared_period)
        reason = reasons[scan_id]
        scans[key] = dict(id=scan_id, peaks=peaks[scan_id], troughs=troughs, curve=_curve(group),
                          current_error=reason if '漂移' in reason else '')

    bidirectional_by_angle = {}
    bidirectional_peaks = []
    if config.get('nominal_period_mm'):
        for angle in ANGLES:
            if all((angle, leg) in scans and not scans[angle, leg]['current_error'] for leg in LEGS):
                bi_peaks, bi_reason = _bidirectional_peaks(angle, scans, config, period_override=shared_period)
                bidirectional_by_angle[angle] = (bi_peaks, bi_reason)
                bidirectional_peaks.extend(bi_peaks)

    # Averaging forward and reverse curves at common positions cancels symmetric
    # motion/sensor lag while sine fitting suppresses top/valley ripple noise.
    if len(bidirectional_peaks) >= 3:
        fit = fit_peaks(bidirectional_peaks, config)
        if fit.get('valid'):
            fit['position_source'] = 'BS2T bidirectional sine-fit force maximum'
        fit_source_peaks = bidirectional_peaks
    else:
        fit = result['fit']
        fit_source_peaks = result['peaks']
    result = dict(result, fit=fit, bidirectional_peaks=bidirectional_peaks)

    points, diagnostics = [], []
    for angle in ANGLES:
        point, reason = _thrust_point(angle, scans, config,
                                      bidirectional=bidirectional_by_angle.get(angle),
                                      period_override=shared_period,
                                      position_allowed=position_allowed)
        if point is not None:
            points.append(point)
        else:
            diagnostics.append(dict(command_deg=angle, reason=reason))
    all_legs = {(angle,leg) for angle in ANGLES for leg in LEGS}
    all_scans_valid = (len(completed) == len(all_legs) and set(scans) == all_legs
                       and all(len(scans[k]['curve'][0]) >= 7 and not scans[k]['current_error'] for k in all_legs))
    if not all_scans_valid:
        thrust_fit = dict(valid=False, curve=[],
                          reason=f'仅有 {len(points)}/{len(ANGLES)} 个同位置峰谷配对系数，且存在未完成或无效的电矢量扫描')
    else:
        thrust_fit = _fit_thrust(points)
    thrust_fit['thrust_formula_version'] = VECTOR_THRUST_FORMULA_VERSION
    errors = [f['reason'] for f in (result['fit'], thrust_fit) if not f['valid']]
    # When all 16 legs are valid and enough paired points exist (e.g. a short-stroke
    # small motor whose stroke is ~1 electrical period, leaving 1 crest outside the
    # cruise interior), retain per-angle diagnostics for inspection without failing
    # the measurement or blocking the automated sequence.
    if diagnostics and not (all_scans_valid and thrust_fit['valid']):
        errors.append('；'.join(f"{d['command_deg']}°：{d['reason']}" for d in diagnostics))
    fit = result['fit']
    diagnostic = fit.get('diagnostic_fit')
    if diagnostic:
        details = []
        for peak in sorted(fit_source_peaks, key=lambda p: p['absolute_position_mm']):
            predicted = (diagnostic['slope_deg_per_mm']*(peak['absolute_position_mm']-diagnostic['x_reference_mm'])
                         + diagnostic['intercept_at_reference_deg'])
            residual = (peak['theta_e_wrapped_deg']-predicted+180.) % 360.-180.
            details.append(dict(peak, theta_e_unwrapped_deg=predicted+residual, residual_deg=residual))
        fit['diagnostic_points'] = details
    # A completed acquisition can hand over to the following independent
    # measurements even if a short stroke leaves one angle's crest outside the interior.
    measurement_complete = (all_scans_valid and len(points) >= MIN_THRUST_POINTS
                            and bool(config.get('nominal_period_mm'))
                            and config['force_q_sign'] in (-1,1) and thrust_fit['valid'])
    return dict(result, calibration_schema=SCHEMA, quality_valid=not errors, error='；'.join(errors),
                measurement_complete=measurement_complete,
                thrust_points=points, thrust_fit=thrust_fit, thrust_diagnostics=diagnostics,
                thrust_formula_version=VECTOR_THRUST_FORMULA_VERSION,
                thrust_formula='Imean=(Itheta(x)+Iopposite(x))/2; Kt=abs(Ftheta(x)-Fopposite(x))/(2*Imean)',
                current_source='去回程同位置实测电流矢量幅值 hypot(Ialpha,Ibeta)，单位 A',
                complete_scans=sorted(completed))


def report_plot_models(folder, result):
    """Reconstruct the report's figures from the same saved curves on regeneration."""
    from prod_angle_resume import capture_dir
    from prod_vector_compensation import read_vector_capture
    import csv
    corrected = folder/'校正扫描力.csv'
    applied = (result.get('force_compensation') or {}).get('state') == 'applied'
    rows = []
    if applied and corrected.is_file():
        with corrected.open(encoding='utf-8-sig', newline='') as file:
            for record in csv.DictReader(file):
                try:
                    rows.append(dict(command_deg=float(record['电角度°']),
                                     leg={'去程':'forward', '回程':'reverse'}[record['方向']],
                                     position_mm=float(record['位置mm']), net_force_N=float(record['校正后力N']),
                                     kind='excited', valid=True))
                except (ValueError, TypeError, KeyError):
                    continue
    elif not applied and (capture_dir(folder)/'points.csv').is_file():
        try:
            rows, _, _ = read_vector_capture(folder)
        except (ValueError, TypeError, KeyError, OSError):
            pass
    if not rows:
        rows = [dict(record, kind='excited', valid=True) for record in result.get('force_preview') or []]
    return _export_plots(folder, result, False, rows, models_only=True)


def _export_plots(folder, result, simulated, rows, *, models_only=False):
    from matplotlib import rc_context
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from prod_fixed_angle import FIGURE, SCHEMA as FIXED
    from prod_report import vector_force_caption
    from prod_vector_angle_plot import make_angle_figure, save_angle_plot
    from prod_report_plot_data import figure_model
    models = {}

    prefix = '【模拟数据】' if simulated else ''
    state = (result.get('force_compensation') or {}).get('state')
    caption = vector_force_caption(result)
    colors = ('#17679b', '#cb682a')
    def figure(size):
        fig = Figure(figsize=size, layout='constrained')
        FigureCanvasAgg(fig)
        return fig

    def save(fig, name):
        for ax in fig.axes:
            ax.grid(alpha=.22)
            if ax.get_legend_handles_labels()[0]:
                ax.legend(loc='best', fontsize=8)
        if models_only:
            models[name] = figure_model(fig)
        else:
            for ext in ('png','svg'):
                fig.savefig(folder/f'{name}.{ext}', dpi=125)
        fig.clear()

    with rc_context({'font.sans-serif':['Microsoft YaHei','SimHei','DejaVu Sans'],
                     'axes.unicode_minus':False}):
        fit = result.get('fit') or {}
        fixed = result.get('calibration_schema') == FIXED
        if models_only:
            angle = make_angle_figure(result, simulated=simulated)
            models[FIGURE if fixed else '电角度标定_磁栅'] = figure_model(angle)
            angle.clear()
        else:
            save_angle_plot(folder, result, simulated=simulated)
        fig = figure((9, 4))
        residual = fig.subplots()
        residual.set(title=prefix+'定点负向力峰的角度残差' if fixed else prefix+'电角度拟合残差 · '+caption,
                     xlabel='查表补偿后的霍尔位置 / mm' if fixed else '相对磁栅位置 / mm', ylabel='拟合残差 / °')
        points = fit.get('points_detail') or fit.get('diagnostic_points') or []
        if points:
            residual.scatter([p['position_mm'] for p in points], [p['residual_deg'] for p in points],
                             s=18, label='拟合残差' if fit.get('valid') else '诊断残差（标定需复核）')
            residual.axhline(0, color='#74818a', lw=.8)
        else:
            residual.text(.5,.5,fit.get('reason') or '尚无有效拟合残差', ha='center', va='center',
                          transform=residual.transAxes, wrap=True)
        save(fig, '电角度拟合残差')

        fig = figure((9, 5))
        ax = fig.subplots()
        points = [] if state == 'pending' else result.get('thrust_points') or []
        thrust = result.get('thrust_fit') or {}
        ax.set(title=prefix+'八位置推力系数 · '+caption, xlabel='相对磁栅位置 / mm', ylabel='推力系数 Kt / (N/A)')
        if points:
            ax.scatter([p['position_mm'] for p in points], [p['kt_N_per_A'] for p in points],
                       color=colors[0], zorder=3, label='同位置反相力差所得系数')
            for p in points:
                ax.annotate(f"{p['command_deg']}°",(p['position_mm'],p['kt_N_per_A']),
                            xytext=(3,5),textcoords='offset points',fontsize=8)
        if state == 'pending':
            ax.text(.5,.5,'等待同工件的 1 mm/s 齿槽力与摩擦力基线', ha='center', transform=ax.transAxes)
        elif thrust.get('valid'):
            curve = thrust['curve']
            ax.plot([p['position_mm'] for p in curve], [p['kt_N_per_A'] for p in curve],
                    color=colors[1], label=f"二次拟合，RMSE {thrust['rmse_N_per_A']:.3g} N/A")
        else:
            ax.text(.02,.98,thrust.get('reason', ''), va='top', transform=ax.transAxes)
        save(fig, '位置推力系数')

        fig = figure((12, 10))
        fig.suptitle(prefix+'固定电矢量往返扫描 · '+caption)
        groups = defaultdict(list)
        for r in rows:
            if (r.get('kind') == 'excited' and r.get('position_mm') is not None and
                    r.get('net_force_N') is not None and r.get('command_deg') is not None):
                groups[r['command_deg'] % 360, r['leg']].append(r)
        for angle, ax in zip(ANGLES, fig.subplots(4,2,sharex=True,sharey=state == 'applied').flat):
            for leg, color, label in zip(LEGS, colors, ('去程','回程')):
                values = groups[angle,leg]
                used = [r for r in values if r.get('valid')]
                excluded = [r for r in values if not r.get('valid')]
                ax.scatter([r['position_mm'] for r in excluded], [r['net_force_N'] for r in excluded],
                           s=3, alpha=.4, color='#a2a7aa', gid='zoom:'+label+'剔除点')
                xs = [r['position_mm'] for r in used]
                ys = [r['net_force_N'] for r in used]
                if state == 'applied':
                    # Show gaps longer than one 0.3 mm reference grid step.
                    gaps = np.flatnonzero(np.abs(np.diff(xs)) > .3) + 1
                    xs, ys = np.insert(xs, gaps, np.nan), np.insert(ys, gaps, np.nan)
                ax.plot(xs, ys, lw=.9, color=color, label=label if used else '')
            for p in points:
                if angle == p['command_deg']:
                    ax.scatter(p['position_mm'],p['peak_force_N'],color='#aa2534',s=24,label='取峰')
                elif angle == p['opposite_deg']:
                    ax.scatter(p['position_mm'],p['opposite_force_N'],color='#176241',s=24,marker='v',label='反相取值')
            ax.set_title(f'{angle}°', fontsize=10)
            ax.set_ylabel('校正后力 / N' if state == 'applied' else '力 / N')
        fig.supxlabel('相对磁栅位置 / mm')
        save(fig, '扫描力曲线')
    return models


def save_vector_analysis(folder, result, simulated=False, rows=()):
    """Write independent angle and thrust outputs even when one quality check fails."""
    from bench_elec_scale import write_csv
    from prod_report import save_json
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    save_json(folder/'fit.json', result['fit'])
    save_json(folder/'推力系数拟合.json', result['thrust_fit'])
    write_csv(folder/'电角度峰值.csv', result['fit'].get('points_detail') or
              result['fit'].get('diagnostic_points') or result['peaks'])
    points = result['thrust_points']
    write_csv(folder/'八位置推力系数.csv', ({k:v for k,v in point.items() if k!='legs'} for point in points))
    write_csv(folder/'八位置去回程峰谷.csv',
              (dict(command_deg=p['command_deg'], opposite_deg=p['opposite_deg'],
                    position_mm=p['position_mm'], absolute_position_mm=p['absolute_position_mm'], **leg)
               for p in points for leg in p['legs']))
    write_csv(folder/'八位置推力系数拟合.csv', result['thrust_fit']['curve'])
    if (result.get('force_compensation') or {}).get('state') == 'applied':
        rows = list(rows)
        write_csv(folder/'校正扫描力.csv', (
            {'扫描序号': row['scan_id'], '电角度°': row['command_deg'],
             '方向': '去程' if row['leg'] == 'forward' else '回程', '位置mm': row['position_mm'],
             '原始测力N': row['original_force_N'], '齿槽力N': row['cogging_force_N'],
             '同方向摩擦力N': row['directional_friction_N'], '校正后力N': row['net_force_N'],
             '实测矢量电流A': row['current_A']} for row in rows if row.get('valid')))
    _export_plots(folder, result, simulated, rows)
