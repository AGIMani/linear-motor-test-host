"""Horizontal force alignment for the fixed-angle thrust measurement (experiment 4)."""

import numpy as np

from prod_force_alignment import CRITERIA, MIN_POINTS, _shape_score
from prod_vector_scan import THRUST_ANGLES


GRID_MM = .025
LIMIT_MM = 1.2
STEP_MM = .005
PER_ANGLE_ALGORITHM = 'thrust_symmetric_per_angle_v1'
DELTAS = np.linspace(-LIMIT_MM, LIMIT_MM, 2*round(LIMIT_MM/STEP_MM)+1)


def _estimate(angle, forward, reverse, window):
    """Score every candidate on identical support. Never fit across an unrepaired gap."""
    info = dict(command_deg=angle, estimated_shift_mm=None, reason='')
    strokes = (forward, reverse)
    if not window or any(leg.breaks or len(leg.x) < MIN_POINTS for leg in strokes):
        info['reason'] = '缺少取峰区间或连续往返数据'
        return info
    lo, hi = window
    grid = np.linspace(lo, hi, 1+round((hi-lo)/GRID_MM))
    left = max(leg.x[0] for leg in strokes)+LIMIT_MM/2
    right = min(leg.x[-1] for leg in strokes)-LIMIT_MM/2
    x = grid[(grid >= left) & (grid <= right)]
    if (len(x) < max(CRITERIA['min_grid_points'], CRITERIA['min_coverage']*len(grid))
            or any(sum(x[0] <= k <= x[-1] for k in leg.x) < MIN_POINTS for leg in strokes)):
        info['reason'] = '往返共同实测范围或采样点数不足'
        return info
    info.update(fit_window_mm=[float(x[0]), float(x[-1])], grid_points=len(x))
    fx, rx = (np.asarray(leg.x) for leg in strokes)
    ff, rf = (np.array([leg.at(k)[0] for k in leg.x]) for leg in strokes)

    def score(delta):
        # Only the matching score is detrended. Actual pairing uses the measured forces.
        return _shape_score(x, np.interp(x-delta/2, fx, ff), np.interp(x+delta/2, rx, rf))

    baseline = score(0.)
    info['correlation_before'] = baseline['correlation']
    if min(baseline['rms_outbound_N'], baseline['rms_return_N']) < CRITERIA['flat_rms_N']:
        info['reason'] = '去趋势后力曲线起伏不足'
        return info
    scores = np.array([score(d)['correlation'] for d in DELTAS])
    best = int(np.argmax(scores))
    delta, peak = round(float(DELTAS[best]), 6), float(scores[best])
    info.update(estimated_shift_mm=delta, best_correlation=peak)
    # A second local maximum of similar strength can indicate a periodic alias.
    other = max((float(v) for i, v in enumerate(scores)
                 if abs(DELTAS[i]-delta) >= CRITERIA['separate_peak_mm']
                 and (i == 0 or v >= scores[i-1])
                 and (i == len(scores)-1 or v >= scores[i+1])), default=-1.)
    if best in (0, len(scores)-1):
        info['reason'] = '最优位移位于搜索边界'
    elif peak < CRITERIA['min_correlation']:
        info['reason'] = '去回程相关性不足'
    elif peak-other < CRITERIA['min_peak_margin']:
        info['reason'] = '存在多个接近的匹配峰'
    return info


def _align_angle(angle, legs, window):
    """The estimate and the decision to use it depend only on this angle's two legs."""
    row = _estimate(angle, legs[angle, 'forward'], legs[angle, 'reverse'], window)
    before = row.get('correlation_before')
    row.update(status='unreliable', shift_mm=0., forward_shift_mm=0., reverse_shift_mm=0.,
               correlation_after=before)
    if row['reason']:
        return row
    delta = row['estimated_shift_mm']
    near_zero = abs(delta) <= CRITERIA['near_zero_mm']
    if before >= CRITERIA['min_correlation'] and (
            near_zero or row['best_correlation']-before < CRITERIA['min_improvement']):
        row.update(status='no_shift', reason='错位接近零或对齐改善很小')
    elif near_zero:
        row['reason'] = '原始相关性不足且错位接近零'
    else:
        row.update(status='applied', shift_mm=delta, forward_shift_mm=delta/2,
                   reverse_shift_mm=-delta/2, correlation_after=row['best_correlation'])
    return row


def align_thrust_forces(legs, window):
    """Report overall quality without imposing a shared shift or veto on any angle."""
    records = [_align_angle(angle, legs, window) for angle in THRUST_ANGLES]
    errors = [f"{r['command_deg']:g}° {r['reason']}" for r in records if r['status'] == 'unreliable']
    applied = any(r['status'] == 'applied' for r in records)
    return dict(algorithm=PER_ANGLE_ALGORITHM, angles=records,
                status='unreliable' if errors else 'applied' if applied else 'no_shift',
                reason='，'.join(errors) or ('按各角度独立对齐' if applied else '各角度均无需平移'),
                grid_mm=GRID_MM, search_limit_mm=LIMIT_MM, resolution_mm=STEP_MM,
                min_correlation=CRITERIA['min_correlation'], current_basis='original_ruler_at_aligned_position')


def angle_alignment(alignment, angle):
    """Older records store one applied translation and only estimates per angle."""
    if alignment.get('algorithm') == PER_ANGLE_ALGORITHM:
        return next((r for r in alignment['angles'] if r['command_deg'] == angle), {})
    return alignment


def has_applied_shift(alignment):
    if alignment.get('algorithm') == PER_ANGLE_ALGORITHM:
        return any(r['status'] == 'applied' for r in alignment['angles'])
    return alignment.get('status') == 'applied'


def shift_label(row):
    if row['status'] == 'applied':
        return f"Δx = {row['shift_mm']:+.3f} mm"
    return '无需平移' if row['status'] == 'no_shift' else '未平移，待复核'


def alignment_caption(alignment):
    if alignment.get('algorithm') == PER_ANGLE_ALGORITHM:
        details = '，'.join(f"{r['command_deg']:g}° {r['shift_mm']:+.3f} mm" for r in alignment['angles']
                           if r['status'] == 'applied')
        summary = f'去回程力已自动水平对齐（各角度独立计算相对位移），{details}。' if details else ''
        for row in alignment['angles']:
            if row['status'] != 'applied':
                state = '无需平移' if row['status'] == 'no_shift' else '水平对齐待复核'
                summary += f"{row['command_deg']:g}° {state}（{row['reason']}），按原磁栅位置配对。"
        return summary
    if alignment['status'] == 'applied':
        return (f"去回程力已自动水平对齐，去程 {alignment['forward_shift_mm']:+.5g} mm，"
                f"回程 {alignment['reverse_shift_mm']:+.5g} mm。")
    state = '无需平移' if alignment['status'] == 'no_shift' else '水平对齐待复核'
    return f"{state}（{alignment['reason']}），按原磁栅位置配对。"
