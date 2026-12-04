"""Estimate a horizontal round-trip shift without changing measured forces.

Positive delta means F_out(x) resembles F_return(x + delta).  The displayed
coordinate of an outbound sample is x + delta/2 and that of a return sample
is x - delta/2.  These are analysis coordinates, never a new magnetic zero.
"""
from __future__ import annotations

import copy
import math
import numpy as np

from prod_analysis import (located_force, roundtrip_pairs, STATUS_PAIRED, STATUS_INVALID,
                           STATUS_OUTSIDE_COMMON, STATUS_WAIT_RETURN, STATUS_NO_OUTBOUND)

ALGORITHM = 'symmetric_position_alignment_v1'
ALIGNMENT_REVISION = 3
MODE = 'continuous_position_trigger'
MIN_POINTS = 12
MIN_CORRELATION = .75
# The offline report uses the same acceptance criteria as the desktop button.
CRITERIA = dict(min_correlation=MIN_CORRELATION, min_grid_points=36, min_coverage=.65,
                flat_rms_N=.02, near_zero_mm=.025, min_improvement=.005,
                separate_peak_mm=.15, min_peak_margin=.025)


def _valid(row):
    try:
        return (located_force(row) and int(row.get('force_samples', 1)) == 1
                and math.isfinite(float(row['target_stroke_mm']))
                and math.isfinite(float(row.get('step_mm', .3)))
                and float(row.get('step_mm', .3)) > 0)
    except (ValueError, TypeError, KeyError, OverflowError):
        return False


def _segment(row):
    return str(row.get('capture_segment', 0) or 0)


class _Curve:
    def __init__(self, rows):
        self.rows = sorted(rows, key=lambda r: float(r['target_stroke_mm']))
        self.own = {round(float(r['target_stroke_mm']), 6): r for r in self.rows}
        self.valid = [r for r in self.rows if _valid(r)]
        self.edges = []
        for a, b in zip(self.rows, self.rows[1:]):
            if not (_valid(a) and _valid(b)) or _segment(a) != _segment(b):
                continue
            step = float(a.get('step_mm', .3))
            try:
                consecutive = (a.get('point_index') is not None and b.get('point_index') is not None
                               and abs(int(a['point_index'])-int(b['point_index'])) == 1)
            except (ValueError, TypeError, OverflowError):
                consecutive = False
            if (not consecutive or abs(step-float(b.get('step_mm', .3))) > 1e-9
                    or abs(float(b['target_stroke_mm'])-float(a['target_stroke_mm'])-step) > 1e-6
                    or not 0 < float(b['position_mm'])-float(a['position_mm']) <= 2*step+1e-9):
                continue
            self.edges.append((a, b))
        self.low = min((float(r['position_mm']) for r in self.valid), default=math.inf)
        self.high = max((float(r['position_mm']) for r in self.valid), default=-math.inf)
        ordered = sorted(self.edges, key=lambda edge: float(edge[0]['position_mm']))
        self.x0 = np.array([float(a['position_mm']) for a,b in ordered])
        self.x1 = np.array([float(b['position_mm']) for a,b in ordered])
        self.f0 = np.array([float(a['force_N']) for a,b in ordered])
        self.f1 = np.array([float(b['force_N']) for a,b in ordered])
        exact = sorted((float(r['position_mm']),float(r['force_N'])) for r in self.valid)
        self.exact_x = np.array([x for x,_ in exact])
        self.exact_f = np.array([f for _,f in exact])

    def values(self, locations):
        """NaN denotes a gap; interpolation never spans a missing/invalid row."""
        result = np.full(len(locations), np.nan)
        if len(self.x0):
            index = np.clip(np.searchsorted(self.x0, locations, side='right')-1, 0, len(self.x0)-1)
            good = (locations >= self.x0[index]) & (locations <= self.x1[index])
            use = index[good]
            result[good] = self.f0[use]+(locations[good]-self.x0[use])/(self.x1[use]-self.x0[use])*(self.f1[use]-self.f0[use])
        if len(self.exact_x):
            index = np.clip(np.searchsorted(self.exact_x, locations), 0, len(self.exact_x)-1)
            good = np.abs(locations-self.exact_x[index]) <= 1e-9
            result[good] = self.exact_f[index[good]]
        return result

    def at(self, location, own):
        if own is None:
            return None, [], '该方向缺少本测点，禁止补点', False
        if not _valid(own):
            return None, [], own.get('error_reason') or '原始测点无效，禁止补点', False
        for row in self.valid:
            if abs(float(row['position_mm'])-location) <= 1e-9 and _segment(row) == _segment(own):
                return float(row['force_N']), [row], '', False
        for a, b in self.edges:
            x0, x1 = float(a['position_mm']), float(b['position_mm'])
            if x0 <= location <= x1 and _segment(a) == _segment(own):
                value = float(a['force_N'])+(location-x0)/(x1-x0)*(float(b['force_N'])-float(a['force_N']))
                return value, [a, b], '', False
        outside = not self.low <= location <= self.high
        reason = ('对齐后的共同位置在本方向实测范围之外，禁止外推' if outside else
                  '共同位置无连续有效样本包围，禁止跨漏点、序号缺口或采样段插值')
        return None, [], reason, outside


def display_force_pairs(force):
    """Official grid rows, ordered by analysis coordinate for drawing."""
    pairs = force.get('pairs', ())
    return sorted(pairs, key=lambda p: (int(p.get('cycle') or 1), float(p['target_stroke_mm'])))


def _display_join(previous, current, force):
    if int(previous.get('cycle') or 1) != int(current.get('cycle') or 1):
        return False
    x, y = float(previous['target_stroke_mm']), float(current['target_stroke_mm'])
    mode = force.get('acquisition_mode') or previous.get('acquisition_mode')
    step = previous.get('step_mm') or current.get('step_mm') or force.get('step_mm')
    # Early stationary records used configurable positions and carry only the two measured positions.
    stationary = mode == 'stationary' or (not mode and 'forward_position_mm' in previous
                                          and 'forward_raw_position_mm' not in previous)
    if step is not None or not stationary:
        if abs(y - x - float(step or .3)) > 1e-6:
            return False
    for leg in ('forward', 'return'):
        a = (previous.get('interpolation_sources') or {}).get(leg, ())
        b = (current.get('interpolation_sources') or {}).get(leg, ())
        for name in ('capture_segment', 'point_index'):
            left = {int(r[name]) for r in a if r.get(name) not in (None, '')}
            right = {int(r[name]) for r in b if r.get(name) not in (None, '')}
            if not left or not right:
                continue
            if name == 'capture_segment' and len(left | right) != 1:
                return False
            if name == 'point_index' and min(abs(u-v) for u in left for v in right) > 1:
                return False
    return True


def display_force_segments(force):
    """Separate plotting paths at unpaired rows, missing grid points and capture boundaries."""
    segments, active = [], []
    for pair in display_force_pairs(force):
        if pair.get('status') != STATUS_PAIRED:
            active = []
            continue
        if not active or not _display_join(active[-1], pair, force):
            active = []
            segments.append(active)
        active.append(pair)
    return segments


def _detrend(x, y):
    design = np.column_stack((np.ones(len(x)), x-x.mean()))
    return y-design@np.linalg.lstsq(design, y, rcond=None)[0]


def _score(curves, grid, delta):
    a = curves['outbound'].values(grid-delta/2)
    b = curves['return'].values(grid+delta/2)
    good = np.isfinite(a) & np.isfinite(b)
    count = int(good.sum())
    if count < max(CRITERIA['min_grid_points'], math.ceil(CRITERIA['min_coverage']*len(grid))):
        return None
    return _shape_score(grid[good], a[good], b[good])


def _shape_score(x, a, b):
    a, b = _detrend(x, a), _detrend(x, b)
    rms_a, rms_b = float(np.sqrt(np.mean(a*a))), float(np.sqrt(np.mean(b*b)))
    if min(rms_a, rms_b) <= 1e-12:
        correlation = 0.
    else:
        correlation = float(np.dot(a, b)/(np.linalg.norm(a)*np.linalg.norm(b)))
    return dict(correlation=correlation, points=len(x), rms_outbound_N=rms_a, rms_return_N=rms_b)


def _pairs(curves, raw_pairs, delta):
    pairs = copy.deepcopy(raw_pairs)
    for pair in pairs:
        key = float(pair['target_stroke_mm'])
        pair.update(cogging_force_N='', friction_force_N='', forward_force_N='', return_force_N='',
                    interpolation_sources={}, status=STATUS_INVALID, alignment_shift_mm=delta,
                    force_alignment_algorithm=ALGORITHM)
        errors, outside_flags = [], []
        for direction, prefix, label, offset in (
                ('outbound', 'forward', '去程', delta/2), ('return', 'return', '回程', -delta/2)):
            curve = curves[direction]
            own = curve.own.get(round(key, 6))
            if own is not None and _valid(own):
                pair[prefix+'_aligned_raw_position_mm'] = float(own['position_mm'])+offset
            pair[prefix+'_alignment_shift_mm'] = offset
            force, sources, error, outside = curve.at(key-offset, own)
            if error:
                errors.append(label+'：'+error); outside_flags.append(outside)
                continue
            pair[prefix+'_force_N'] = force
            pair['interpolation_sources'][prefix] = [dict(
                **{name: source.get(name, '') for name in ('point_index', 'target_stroke_mm',
                    'position_mm', 'force_N', 'force_seq', 'capture_segment')},
                aligned_position_mm=float(source['position_mm'])+offset) for source in sources]
        if not errors:
            f, b = pair['forward_force_N'], pair['return_force_N']
            pair.update(status=STATUS_PAIRED, cogging_force_N=(f+b)/2, friction_force_N=(f-b)/2,
                note=('算法对齐：去回程坐标对称平移后按共同位置插值；原始力值未改动' if delta else
                      '共同目标位置的相邻单次力插值；无相位平移，不跨漏点或采样段'))
        else:
            if round(key, 6) not in curves['return'].own:
                pair['status'] = STATUS_WAIT_RETURN
            elif round(key, 6) not in curves['outbound'].own:
                pair['status'] = STATUS_NO_OUTBOUND
            elif all(outside_flags):
                pair['status'] = STATUS_OUTSIDE_COMMON
            pair['note'] = '；'.join(errors)
    return pairs


def _alignment_curves(data):
    if not data or any(row.get('acquisition_mode') != MODE for row in data):
        return {}, '仅完整的连续去回程原始力记录支持算法对齐'
    if len({int(row.get('cycle') or 1) for row in data}) != 1:
        return {}, '不能混用多个往返周期估计相位差'
    return {direction: _Curve([row for row in data if row['direction'] == direction])
            for direction in ('outbound', 'return')}, ''


def _search_grid(curves, confidence):
    confidence['valid_points'] = {d: len(c.valid) for d, c in curves.items()}
    if min(confidence['valid_points'].values()) < MIN_POINTS:
        return None, None, '每个方向至少需要12个有效单次力测点'
    low = max(c.low for c in curves.values())
    high = min(c.high for c in curves.values())
    span = high-low
    if span <= 0:
        return None, None, '去回程没有共同实测范围'
    step = min(float(r.get('step_mm', .3)) for c in curves.values() for r in c.valid)
    limit = min(1.2, span/8)
    confidence['search_limit_mm'] = limit
    grid = np.linspace(low+limit+step, high-limit-step, max(48, min(1000, int(span/(step/3)))))
    if grid[-1] <= grid[0]:
        return None, None, '共同实测范围过短，不能可靠估计相位差'
    return grid, step, ''


def _candidate_shifts(limit):
    return np.linspace(-limit, limit, 2*math.ceil(limit/.005)+1)


def _measured_position_evidence(curves, grid, step, limit):
    """Check zero additional shift independently on each half of the ruler.

    Compare the *same* observed locations at every native-grid lag. A gap at
    any candidate excludes that location from every score in that half.
    """
    out, back = curves['outbound'], curves['return']
    if any(len(c.own) != len(c.rows) for c in (out, back)):
        return None
    targets = out.own.keys() | back.own.keys()
    paired = [x for x in out.own.keys() & back.own.keys()
              if _valid(out.own[x]) and _valid(back.own[x])]
    if len(paired) < max(MIN_POINTS, math.ceil(CRITERIA['min_coverage'] * len(targets))):
        return None
    largest_separation = 0.
    for target in paired:
        a, b = out.own[target], back.own[target]
        if any(abs(float(r.get('step_mm', .3)) - step) > 1e-9 for r in (a, b)):
            return None
        x1, x2 = float(a['position_mm']), float(b['position_mm'])
        largest_separation = max(largest_separation, abs(x1 - x2))
        if max(abs(x1 - target), abs(x2 - target), abs(x1 - x2)) > step / 2 + 1e-9:
            return None

    steps = math.floor(limit / step + 1e-9)
    if steps < 2:
        return None
    shifts = np.unique(np.r_[-limit, np.arange(-steps, steps + 1) * step, limit])
    zero = int(np.flatnonzero(shifts == 0.)[0])
    distant = np.abs(shifts) >= 2 * step - 1e-9
    windows = []
    for window in np.array_split(grid, 2):
        forward = np.array([out.values(window - d / 2) for d in shifts])
        reverse = np.array([back.values(window + d / 2) for d in shifts])
        good = np.isfinite(forward).all(axis=0) & np.isfinite(reverse).all(axis=0)
        count = int(good.sum())
        if count < max(CRITERIA['min_grid_points'], math.ceil(CRITERIA['min_coverage'] * len(window))):
            return None
        x = window[good]
        candidates = [_shape_score(x, f[good], b[good]) for f, b in zip(forward, reverse)]
        if min(candidates[zero]['rms_outbound_N'], candidates[zero]['rms_return_N']) < CRITERIA['flat_rms_N']:
            return None
        scores = np.array([item['correlation'] for item in candidates])
        center = float(scores[zero])
        far_best = float(scores[distant].max())
        if center <= 0 or center < scores.max() - 1e-12 or center - far_best < CRITERIA['min_peak_margin']:
            return None
        windows.append(dict(points=count, zero_correlation=center, best_distant_correlation=far_best))
    if max(w['zero_correlation'] for w in windows) < MIN_CORRELATION:
        return None
    return dict(paired_targets=len(paired), step_mm=step, max_separation_mm=largest_separation,
                windows=windows)


def report_alignment_input(rows):
    """Snapshot measured samples, valid interpolation edges and search grids. No shift is fitted here."""
    data = [r for r in rows if r.get('direction') in ('outbound', 'return')]
    curves, error = _alignment_curves(data)
    if error:
        return dict(error=error)
    confidence = {}
    grid, step, error = _search_grid(curves, confidence)
    if error:
        return dict(error=error)
    snapshot = dict(grid=grid.tolist(), deltas=_candidate_shifts(confidence['search_limit_mm']).tolist(),
                    step=step)
    for direction, curve in curves.items():
        if len(curve.own) != len(curve.rows) or not all(map(math.isfinite, curve.own)):
            return dict(error='原始记录含重复或无效的目标位置')
        valid = {id(row) for row in curve.valid}
        edge_starts = {id(left) for left, right in curve.edges}
        snapshot[direction] = [
            dict(target=round(float(row['target_stroke_mm']), 6),
                 x=float(row['position_mm']) if id(row) in valid else None,
                 y=float(row['force_N']) if id(row) in valid else None,
                 segment=_segment(row), edge=id(row) in edge_starts)
            for row in curve.rows]
    return snapshot


def auto_align_force(rows):
    """Return metadata plus raw/analysis pairs. No input row or force is changed.

    `shift_mm` is applied delta, zero unless status is `applied`.
    `estimated_shift_mm` is diagnostic and must not be treated as calibration.
    `measured_position` uses verified ruler pairs without a waveform shift or time-delay estimate.
    `unreliable` retains unshifted pairs for inspection; callers must expose
    that status rather than claiming successful phase correction.
    """
    data = [dict(row) for row in rows if row.get('direction') in ('outbound', 'return')]
    raw_pairs = roundtrip_pairs(data)
    result = dict(status='unreliable', algorithm=ALGORITHM, revision=ALIGNMENT_REVISION,
        shift_mm=0., estimated_shift_mm=0.,
        outbound_shift_mm=0., return_shift_mm=0., confidence={}, reason='', pairs=copy.deepcopy(raw_pairs),
        raw_pairs=raw_pairs,
        shift_definition='δ>0：F去(x)≈F回(x+δ)；去程分析坐标=x+δ/2，回程=x−δ/2；磁栅零点不变')
    curves, error = _alignment_curves(data)
    if error:
        result['reason'] = error
        return result
    result['pairs'] = _pairs(curves, raw_pairs, 0.)
    confidence = result['confidence']
    grid, step, error = _search_grid(curves, confidence)
    if error:
        result['reason'] = error
        return result
    baseline = _score(curves, grid, 0.)
    if baseline is None:
        result['reason'] = '共同位置连续有效样本覆盖不足'
        return result
    confidence['before'] = baseline
    if max(baseline['rms_outbound_N'], baseline['rms_return_N']) < CRITERIA['flat_rms_N']:
        result.update(status='no_shift', reason='力曲线平直或起伏小于0.02 N，无可辨识相位，保留原始坐标')
        return result
    deltas = _candidate_shifts(confidence['search_limit_mm'])
    scores = [_score(curves, grid, float(delta)) for delta in deltas]
    correlations = np.array([s['correlation'] if s is not None else -math.inf for s in scores])
    best = int(np.argmax(correlations)); delta = float(deltas[best])
    peak = float(correlations[best]); improvement = peak-baseline['correlation']
    result['estimated_shift_mm'] = delta
    confidence.update(after=scores[best], improvement=improvement,
                      minimum_correlation=MIN_CORRELATION, resolution_mm=float(deltas[1]-deltas[0]))
    if ((abs(delta) <= CRITERIA['near_zero_mm'] or improvement < CRITERIA['min_improvement'])
            and baseline['correlation'] >= MIN_CORRELATION):
        result.update(status='no_shift', reason='相位差接近零或对齐改善很小，保留原始坐标')
        return result
    alternatives = [float(correlations[i]) for i in range(len(deltas)) if
        abs(float(deltas[i])-delta) >= max(CRITERIA['separate_peak_mm'], step/2) and
        (i == 0 or correlations[i] >= correlations[i-1]) and
        (i == len(deltas)-1 or correlations[i] >= correlations[i+1])]
    runner_up = max(alternatives, default=-1.)
    confidence['runner_up_correlation'] = runner_up
    confidence['peak_margin'] = peak-runner_up
    if peak < MIN_CORRELATION:
        # A small best shift alone could also result from noise or a periodic alias.
        if (0 < peak and abs(delta) <= step / 2 and improvement < CRITERIA['min_improvement']
                and confidence['peak_margin'] >= CRITERIA['min_peak_margin']):
            evidence = _measured_position_evidence(curves, grid, step, confidence['search_limit_mm'])
            if evidence is not None:
                confidence['measured_position'] = evidence
                result.update(status='measured_position', reason='去回程磁栅位置吻合，两段行程均支持按实测位置配对，未额外平移')
                return result
        result.update(reason_code='weak_shape_correlation', reason='去回程形状相关性不足，无法可靠自动对齐')
        return result
    if best in (0, len(deltas)-1):
        result['reason'] = '最优位移位于搜索边界，可能超范围或错周'
        return result
    if peak-runner_up < CRITERIA['min_peak_margin']:
        result['reason'] = '存在近似等强的多个匹配峰，周期对应关系不唯一'
        return result
    result.update(status='applied', shift_mm=delta, outbound_shift_mm=delta/2,
                  return_shift_mm=-delta/2, reason='按去回程波形估计水平相位差，使用对称坐标平移后重新配对')
    result['pairs'] = _pairs(curves, raw_pairs, delta)
    return result
