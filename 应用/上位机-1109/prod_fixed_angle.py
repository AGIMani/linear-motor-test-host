"""Stationary electrical calibration in the workpiece's compensated Hall coordinate."""
from __future__ import annotations

import csv
import math
import os
import statistics
import struct
from pathlib import Path

SCHEMA = 'fixed_period_negative_force_v1'
KB_B_SWEEP_SCHEMA = 'kb_b_sweep_v1'
KB_SWEEP_SCHEMA = 'foc_iq_kb_sweep_v1'
VECTOR_SCHEMAS = (KB_B_SWEEP_SCHEMA, KB_SWEEP_SCHEMA, SCHEMA, 'force_peak_vector_v1')
PERIOD_MM = {'large': 13.2, 'medium': 14., 'small': 12.4}
FIXED_K_REFERENCE = 'fixed_period'
COARSE = tuple(range(0, 360, 30))
TRIALS = '定点扫角明细.csv'
FIGURE = '电角度标定_补偿后位置'


def fixed_period_k(period_mm, *, float32=False):
    """K in rad/mm. Only round to float32 for board values and their readback."""
    k = math.tau / period_mm
    return struct.unpack('<f', struct.pack('<f', k))[0] if float32 else k


def require_fixed_period_k(result):
    """Do not pair an offset measured at a different K with a new Group 9 slope."""
    recipe = result.get('recipe')
    profile = recipe.get('profile') if isinstance(recipe, dict) else None
    if not isinstance(profile, str) or profile not in PERIOD_MM:
        raise ValueError('电角度标定记录缺少有效的电机规格，无法核对固定电周期。')
    if result.get('best_k_board') != fixed_period_k(PERIOD_MM[profile], float32=True):
        raise ValueError('保存的 K 与该机型按 2π/P 计算的值不一致，请重新测量实验 3，再进行实验 4。')


def difference(deg):
    return (deg + 180.) % 360. - 180.


def positions(start, end):
    distance = abs(end - start)
    sign = 1 if end > start else -1
    return [start + sign*i for i in range(math.ceil(distance))] + [end]


def fine_offsets(coarse_best):
    return [(coarse_best + i) % 360 for i in range(-25, 26, 5) if i]


def settings(recipe, table):
    from prod_position_lut import valid_table
    if not valid_table(table) or not math.isfinite(table.get('zero_rad', math.nan)):
        raise ValueError('定点电角度标定需要本工件有效的 0.1 mm 霍尔位置补偿表')
    return dict(profile=recipe['profile'], period_mm=PERIOD_MM[recipe['profile']],
                step_mm=1., coarse_step_deg=30, fine_step_deg=5, position_lut=table)


def verify_datum(plan, proof, board, node, reference, sign):
    table = plan['position_lut']
    if (not proof or proof.get('node') != node or proof.get('axis_sign') != sign
            or proof.get('reference_mm') != reference or
            any(item.get(key) != table[key] for item in (proof, board) for key in ('datum', 'zero_rad'))):
        raise ValueError('霍尔补偿表、板端零角和当前工件零点不匹配，请使用同一零点的测量记录')


def hall_position(table, packet):
    from prod_position_lut import corrected
    raw = packet.get('hall_raw_position_mm')
    if (packet.get('telemetry_format') != 'TLM3' or raw is None or not math.isfinite(raw)
            or packet.get('hall_zero_angle_rad') != table['zero_rad']):
        raise ValueError('定点扫角需要同零点的 TLM3 原始霍尔位置和零角')
    return raw, float(corrected(table, raw))


class TrialQuality(ValueError):
    """A settled trial can be repeated at the same angle after verified shutoff."""


class PointQuality(ValueError):
    def __init__(self, points, message):
        self.points = set(points)
        super().__init__(message)


class AnglePaused(InterruptedError):
    """A measurement-quality pause. Device and shutdown faults keep their own error path."""


def scan_offsets(targets, measure, folder, status, cancel, *, saved=None, config=None):
    """Append each accepted offset once, reusing measurements from the chosen run."""
    path = Path(folder)/TRIALS
    cached = dict(saved or {})
    with path.open('x', newline='', encoding='utf-8-sig') as stream:
        writer = None
        def write(row):
            nonlocal writer
            if writer is None:
                writer = csv.DictWriter(stream,fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)

        for row in cached.values():
            write(row)
        stream.flush()
        peaks = []
        for index,target in enumerate(targets,1):
            def trial(bias):
                if cancel.is_set():
                    raise InterruptedError('定点扫角已停止')
                if (index,bias) in cached:
                    return cached[index,bias]
                status(f'定点扫角 {index}/{len(targets)} · 目标 {target:g} mm · 偏置 {bias:g}°')
                row = dict(point=index, target_mm=target, trial_offset_deg=bias,
                           **measure(index,target,bias))
                row['net_force_N'] = row['force_on_N']-row['force_off_N']
                if not all(math.isfinite(v) for v in row.values()):
                    raise ValueError('扫角收到无效位置、力或电流')
                write(row)
                stream.flush()
                os.fsync(stream.fileno())
                return row

            rows = [trial(bias) for bias in COARSE]
            best = min(rows,key=lambda r:r['net_force_N'])
            rows.extend(trial(bias) for bias in fine_offsets(best['trial_offset_deg']))
            if config:
                try:
                    peaks.append(station_peak(rows,index,target,360./config['fixed_angle']['period_mm'],config))
                except PointQuality as exc:
                    raise AnglePaused(f'{exc}。已暂停，点击“继续”复测该位置。') from exc
        if config:
            try:
                analyze_peaks(peaks,config)
            except PointQuality as exc:
                raise AnglePaused(f'{exc}。已暂停，点击“继续”复测异常位置。') from exc


def validate_trial(raw,k):
    row = {key: float(value) for key, value in raw.items()}
    if not all(math.isfinite(v) for v in row.values()):
        raise ValueError('定点扫角文件包含无效测量值')
    if not math.isclose(row['net_force_N'], row['force_on_N']-row['force_off_N'], abs_tol=1e-9):
        raise ValueError('定点扫角文件中的断电基线与净推力不一致')
    ia, ib = row['ia_A'], row['ib_A']
    current, goal = math.hypot(ia, ib), row['target_current_A']
    measured = math.degrees(math.atan2(ib, ia))-90.
    command = (k*row['position_mm']+row['trial_offset_deg']) % 360.
    if (goal <= 0 or not math.isclose(current, row['current_A'], rel_tol=1e-7)
            or abs(current-goal) > .030001*goal
            or abs(difference(measured-command)) > 2.50001
            or abs(difference(row['command_elec_deg']-command)) > .001):
        raise ValueError('定点扫角电流回读与该位置的候选偏置不一致')
    return row


def station_peak(rows,point,target,k,config):
    coarse = {r['trial_offset_deg']: r for r in rows if r['trial_offset_deg'] in COARSE}
    if set(coarse) != set(COARSE) or any(r['target_mm'] != target for r in rows):
        raise ValueError(f'{target:g} mm 定点粗扫不完整')
    coarse_best = min(COARSE, key=lambda b: coarse[b]['net_force_N'])
    expected = (*COARSE, *fine_offsets(coarse_best))
    if sorted(r['trial_offset_deg'] for r in rows) != sorted(expected):
        raise ValueError(f'{target:g} mm 定点细扫不完整')
    best = min(rows, key=lambda r: r['net_force_N'])
    opposite = coarse[min(COARSE, key=lambda b: abs(difference(b - best['trial_offset_deg'] - 180)))]
    noise = math.hypot(best['off_std_N'], best['on_std_N'])
    if best['net_force_N'] >= 0 or opposite['net_force_N']-best['net_force_N'] <= max(config['min_prominence_N'], 2*noise):
        raise PointQuality([point], f'{target:g} mm 无法分辨负向净推力峰，请检查测力和装夹')
    angle = (math.degrees(math.atan2(best['ib_A'], best['ia_A']))-90.) % 360.
    x = best['position_mm']
    return dict(best, theta_e_wrapped_deg=angle, bias_deg=(angle-k*x) % 360.)


def analyze_peaks(peaks,config):
    plan = config['fixed_angle']
    period = PERIOD_MM[plan['profile']]
    k = 360./period
    sx = sum(math.cos(math.radians(p['bias_deg'])) for p in peaks)
    sy = sum(math.sin(math.radians(p['bias_deg'])) for p in peaks)
    if math.hypot(sx, sy) < 1e-6*len(peaks):
        raise PointQuality([p['point'] for p in peaks], '各位置的最优偏置方向相互抵消，请复测定点力峰')
    b = math.degrees(math.atan2(sy, sx)) % 360.
    if b >= 360.-1e-10:
        b = 0.
    for p in peaks:
        predicted = k*p['position_mm'] + b
        residual = difference(p['theta_e_wrapped_deg']-predicted)
        p.update(predicted_deg=predicted, residual_deg=residual, theta_e_unwrapped_deg=predicted+residual)
    rmse = math.sqrt(statistics.mean(p['residual_deg']**2 for p in peaks))
    limit = config.get('fit_error_deg')
    if any(abs(p['residual_deg']) >= 90. for p in peaks) or (limit is not None and rmse > limit):
        affected = [p['point'] for p in peaks if abs(p['residual_deg']) >= 90. or (limit is not None and abs(p['residual_deg']) > limit)]
        raise PointQuality(affected, f'实测负力峰与固定电周期不一致，偏置残差 RMSE {rmse:.2f}°')
    table = plan['position_lut']
    return dict(valid=True, method=SCHEMA, electrical_period_mm=period, slope_zeroed_deg_per_mm=k,
                intercept_at_zero_deg=b, slope_zeroed_rad_per_mm=math.radians(k),
                intercept_at_zero_rad=math.radians(b), rmse_deg=rmse, points_detail=peaks,
                position_source='TLM3 raw Hall position + workpiece 0.1 mm LUT',
                angle_source='atan2(Ibeta,Ialpha) - 90 deg at minimum (F_on - F_off)',
                datum=table['datum'], zero_rad=table['zero_rad'], position_lut_crc32=table['crc32'])


def analyze(folder, config):
    plan = config['fixed_angle']
    period = PERIOD_MM[plan['profile']]
    if plan['period_mm'] != period:
        raise ValueError('定点扫角配置中的型号和电周期不匹配')
    k = 360./period
    targets = positions(config['start_mm'],config['end_mm'])
    groups = {}
    with (Path(folder)/TRIALS).open(encoding='utf-8-sig',newline='') as source:
        for raw in csv.DictReader(source):
            row = validate_trial(raw,k)
            groups.setdefault(row['point'],[]).append(row)
    if set(groups) != set(range(1,len(targets)+1)):
        raise ValueError('定点扫角的实测位置数与计划不一致')
    return analyze_peaks([station_peak(groups[i],i,target,k,config)
                          for i,target in enumerate(targets,1)],config)


def read_fit(folder, config):
    try:
        return analyze(folder, config)
    except (OSError, ValueError, TypeError, KeyError) as exc:
        return dict(valid=False, method=SCHEMA, reason='定点负向力峰标定失败：'+str(exc))


def apply_fit(result, fit):
    thrust = result['thrust_fit']
    if 'shared_period_mm' in result:
        result['thrust_scan_period_mm'] = result.pop('shared_period_mm')
    result.update(calibration_schema=SCHEMA, fit=fit, peaks=fit.get('points_detail', []), fits_by_leg={})
    result['quality_valid'] = bool(fit['valid'] and thrust['valid'] and result.get('measurement_complete'))
    result['error'] = '；'.join(m['reason'] for m in (fit, thrust) if not m.get('valid') and m.get('reason'))
    angle = (f"定点负向净推力标定 θ = {fit['slope_zeroed_deg_per_mm']:.6f} × x + "
             f"{fit['intercept_at_zero_deg']:.3f}°，{len(fit['points_detail'])} 个位置，"
             f"残差 RMSE {fit['rmse_deg']:.2f}°" if fit['valid'] else fit['reason'])
    result['summary'] = angle + '。' + (f"推力系数覆盖 {len(result['thrust_points'])} 个位置。"
                                        if thrust['valid'] else thrust.get('reason', ''))
    return result


def angle_figure(result, simulated=False):
    from matplotlib import rc_context
    from matplotlib.figure import Figure
    fit = result['fit']
    points = sorted(fit.get('points_detail', []), key=lambda p: p['position_mm'])
    with rc_context({'font.family': ['Microsoft YaHei', 'SimHei', 'DejaVu Sans'], 'axes.unicode_minus': False}):
        fig = Figure(figsize=(9, 6), layout='constrained')
        upper, lower = fig.subplots(2, sharex=True)
        fig.suptitle(('【模拟】' if simulated else '')+'定点电角度与负向净推力')
        if points:
            x = [p['position_mm'] for p in points]
            upper.plot(x, [p['predicted_deg'] for p in points], color='#b95b22',
                       label=f"固定斜率 {fit['slope_zeroed_deg_per_mm']:.4f} °/mm，b = {fit['intercept_at_zero_deg']:.2f}°")
            upper.plot(x, [p['theta_e_unwrapped_deg'] for p in points], 'o-', ms=3,
                       color='#17679b', label='负向净推力最强时的实测电角度')
            upper.legend()
            lower.plot(x, [p['net_force_N'] for p in points], 'o-', ms=3, color='#16746a')
        else:
            upper.text(.5, .5, fit.get('reason', ''), ha='center', transform=upper.transAxes)
        upper.set_ylabel('展开电角度 / °')
        lower.set_ylabel('最优净推力 / N')
        lower.set_xlabel('查表补偿后的霍尔位置 / mm')
        for ax in (upper, lower):
            ax.grid(alpha=.25)
        return fig
