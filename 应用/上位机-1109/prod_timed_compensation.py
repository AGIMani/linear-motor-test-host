"""Prepare a portable, read-only replay of one continuous round trip."""
from __future__ import annotations

from bisect import bisect_left
import csv
import json
import math
from pathlib import Path

import numpy as np

from prod_calibration import read_csv
from prod_dynamic_sampling import read_analysis_force_rows
from prod_force_alignment import _Curve, _detrend, _search_grid, _valid, CRITERIA, MIN_POINTS, MODE
from prod_roundtrip_delay import DIRECTIONS, estimate_common_delay


def _num(value):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError('数值不是有限数')
    return value


def _json(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


class _ScaleLeg:
    """Strictly increasing native clock within a single movement and capture."""
    def __init__(self, rows, start, end, cfg):
        self.times, self.positions, self.groups = [], [], []
        previous = None
        group = 0
        gap = _num(cfg['pair_gap_s'])
        origin = _num(cfg['scale_reference_mm'])
        sign = _num(cfg['coordinate_sign'])
        if end <= start or gap <= 0 or sign not in (-1, 1):
            raise ValueError('磁栅时间间隔或坐标配置无效')
        for r in rows:
            t = _num(r['t'])
            if not start <= t <= end:
                continue
            accepted = str(r.get('accepted', 'true')).lower() in ('true', '1')
            if (not accepted or r.get('filter_state', '') not in ('', 'accepted', 'unchecked')
                    or _num(r['coordinate_sign']) != sign or abs(_num(r['reference_mm'])-origin) > 1e-7):
                previous = None
                continue
            seq, position = int(r['seq']), _num(r['value'])
            if self.times and t <= self.times[-1]:
                raise ValueError('同一运动段内磁栅时标不递增')
            if previous is None or seq != previous + 1 or t-self.times[-1] > gap+1e-9:
                group += 1
            self.times.append(t)
            self.positions.append(position)
            self.groups.append(group)
            previous = seq

    def position(self, t):
        i = bisect_left(self.times, t)
        if i < len(self.times) and self.times[i] == t:
            return self.positions[i], self.groups[i]
        if i == 0 or i >= len(self.times) or self.groups[i-1] != self.groups[i]:
            return None, None
        k = (t-self.times[i-1])/(self.times[i]-self.times[i-1])
        return self.positions[i-1]+k*(self.positions[i]-self.positions[i-1]), self.groups[i]

    def replay(self, timestamp, original, delay):
        position, group = self.position(timestamp)
        corrected, new_group = self.position(timestamp-delay)
        # Require reproduction of the saved native coordinate to catch mixed captures/zeros.
        if position is None or abs(position-original)>1e-5 or group != new_group:
            return None
        return corrected


def _timelines(folder, segments, *, reference_config=None):
    captures = [folder, *(folder/'previous_capture').glob('segment_*')]
    legs = {}
    for capture in captures:
        if not capture.is_dir():
            continue
        config_file = capture/'config.json'
        if not config_file.is_file():
            continue
        info = _json(config_file)
        number = str(int(info.get('capture_segment') or 0))
        if number not in segments:
            continue
        cfg = info['config']
        if reference_config is not None and any(
                cfg.get(key) != reference_config.get(key) for key in
                ('scale_reference_mm', 'coordinate_sign', 'start_mm', 'end_mm', 'step_mm',
                 'speed_mm_s', 'actual_speed_mm_s')):
            raise ValueError('同向力基线的采样段零点、行程、速度或步距不一致')
        rows = read_csv(capture/'raw_scale.csv')
        for leg in _json(capture/'segments.json'):
            d = leg.get('direction')
            if d not in DIRECTIONS:
                continue
            start = _num(leg['start_mono_s'])
            end = _num(leg.get('continuous_end_mono_s') or leg['end_mono_s'])
            # Different attempts may have overlapping monotonic clock values after a restart.
            legs.setdefault((number, d), []).append(_ScaleLeg(rows, start, end, cfg))
    return legs


def _lookup(legs, row, t_name, original, delay):
    if row.get(t_name) in (None, ''):
        return None
    found = []
    for leg in legs.get((str(int(row.get('capture_segment') or 0)), row['direction']), []):
        value = leg.replay(_num(row[t_name]), original, delay)
        if value is not None:
            found.append(value)
    return found[0] if len(found) == 1 else None


def _force_pairs(rows):
    if not rows or any(r.get('acquisition_mode') != MODE or r.get('direction') not in DIRECTIONS for r in rows):
        return []
    curves = [_Curve([r for r in rows if r['direction'] == d]) for d in DIRECTIONS]
    if any(len(c.own) != len(c.rows) for c in curves):
        raise ValueError('同一方向存在重复目标位置')
    edges = [{(round(float(a['target_stroke_mm']),6), round(float(b['target_stroke_mm']),6)) for a,b in c.edges}
             for c in curves]
    pairs = []
    for x in sorted(set(curves[0].own) | set(curves[1].own)):
        f,b = (c.at(x, c.own.get(x))[0] for c in curves)
        good = f is not None and b is not None
        joined = bool(good and pairs and pairs[-1]['valid'] and all((pairs[-1]['x'],x) in e for e in edges))
        pairs.append(dict(x=x, forward=f, backward=b, valid=good, joined=joined,
                          cogging=(f+b)/2 if good else None, friction=(f-b)/2 if good else None))
    return pairs


def verified_directional_force_pairs(raw_folder, config):
    """Replay each native force timestamp on its own ruler leg, without a phase shift."""
    from prod_dynamic_capture import dynamic_targets

    rows = read_analysis_force_rows(raw_folder/'force_points.csv')
    planned = {target: i for i, target in enumerate(dynamic_targets(config), 1)}
    seen_targets, seen_sequences = set(), set()
    segments = {str(int(row.get('capture_segment') or 0)) for row in rows}
    legs = _timelines(raw_folder, segments, reference_config=config)
    for row in rows:
        key = (int(row.get('cycle') or 1), row['direction'], round(_num(row['target_stroke_mm']), 9))
        if planned.get(key) != int(row['point_index']) or key in seen_targets or row.get('acquisition_mode') != MODE:
            raise ValueError('同向力基线测点重复或与本轮磁栅采样网格不符')
        seen_targets.add(key)
        if not _valid(row):
            continue
        if abs(_num(row['step_mm']) - config['step_mm']) > 1e-9:
            raise ValueError('同向力基线的原始步距与测试配置不一致')
        if any(str(row.get(field, '')).lower() not in ('true', '1') for field in ('fresh_force', 'cruise')):
            row['position_verified'] = False
            continue
        sequence = (int(row.get('capture_segment') or 0), int(row['force_seq']))
        if sequence in seen_sequences:
            raise ValueError('同向力基线复用了同一条力传感器读数')
        seen_sequences.add(sequence)
        position = _num(row['position_mm'])
        if _lookup(legs, row, 'force_mono_s', position, 0.) is None:
            row['position_verified'] = False

    pairs = _force_pairs(rows)
    required = max(MIN_POINTS, math.ceil(len(planned) / len(DIRECTIONS) * CRITERIA['min_coverage']))
    if sum(p['valid'] for p in pairs) < required or not any(p['joined'] for p in pairs):
        raise ValueError('按读力时刻复核磁栅位置后，连续有效的同向力基线覆盖不足')
    return pairs


def _hall_rows(samples, steps, legs=None, delay=0.):
    points = []
    for r in sorted(samples, key=lambda s: int(s['point_index'])):
        i, d = int(r['point_index']), r['direction']
        x = _num(r.get('magnetic_relative_mm') or r['comparison_magnetic_mm'])
        target = _num(r['target_mm'])
        sin, cos = _num(r['sin_raw']), _num(r['cos_raw'])
        if d not in DIRECTIONS or not all(v.is_integer() and 0<=v<=4095 for v in (sin,cos)):
            raise ValueError('霍尔方向或原始 ADC 无效')
        if legs is not None:
            x = _lookup(legs,r,'t',x,delay)
        s = str(int(r.get('capture_segment') or 0))
        step = steps.get(i,.3)
        p = points[-1] if points else None
        joined = bool(x is not None and p and p['x'] is not None and d == p['direction'] and
                      s == p['capture_segment'] and i == p['point_index']+1 and
                      abs(abs(target-p['target'])-step)<=1e-6 and
                      (x-p['x'])*(target-p['target'])>0 and abs(x-p['x'])<=2*step+1e-9)
        points.append(dict(x=x,sin=int(sin),cos=int(cos),target=target,point_index=i,
                           capture_segment=s,direction=d,joined=joined))
    return points


def _adc_grid(points, direction, grid):
    result = np.full((len(grid),2), np.nan)
    pts = [p for p in points if p['direction']==direction]
    for a,b in zip(pts,pts[1:]):
        if not b['joined']:
            continue
        low,high = sorted((a['x'],b['x']))
        use = (grid>=low)&(grid<=high)
        w = (grid[use]-a['x'])/(b['x']-a['x'])
        for j,k in enumerate(('sin','cos')):
            result[use,j] = a[k]+w*(b[k]-a[k])
    return result


def _metrics(original, corrected, raw_hall, hall):
    metrics = dict.fromkeys(('force_correlation_before','force_correlation_after',
                             'hall_rms_before','hall_rms_after','hall_sin_rms_before',
                             'hall_sin_rms_after','hall_cos_rms_before','hall_cos_rms_after'))
    curves = [{d: _Curve([r for r in rows if r['direction'] == d]) for d in DIRECTIONS}
              for rows in (original, corrected)]
    grid, _, _ = _search_grid(curves[0], {})
    if grid is not None:
        sets = [[cs[d].values(grid) for d in DIRECTIONS] for cs in curves]
        good = np.isfinite(np.asarray(sets)).all(axis=(0,1))
        if good.sum() >= max(CRITERIA['min_grid_points'], math.ceil(CRITERIA['min_coverage']*len(grid))):
            for side, (forward, backward) in zip(('before', 'after'), sets):
                f, b = (_detrend(grid[good], a[good]) for a in (forward, backward))
                norm = np.linalg.norm(f)*np.linalg.norm(b)
                if norm > 1e-12:
                    metrics['force_correlation_'+side] = float(np.clip(f@b/norm,-1.,1.))
    grid=np.array(sorted({p['target'] for p in raw_hall}))
    diffs = []
    for pts in (raw_hall,hall):
        f,b = (_adc_grid(pts,d,grid) for d in DIRECTIONS)
        diffs.append(f-b)
    good=np.isfinite(diffs[0]).all(axis=1) & np.isfinite(diffs[1]).all(axis=1)
    if good.sum()>=MIN_POINTS:
        for side,diff in zip(('before','after'),diffs):
            metrics['hall_rms_'+side]=float(np.sqrt(np.mean(diff[good]**2)))
            for i, channel in enumerate(('sin','cos')):
                metrics['hall_'+channel+'_rms_'+side]=float(np.sqrt(np.mean(diff[good,i]**2)))
    return metrics


def build_timed_compensation(capture: Path):
    """Evaluate one recorded speed; missing or unusable input preserves available native series."""
    raw_pairs,raw_hall=[],[]
    result=dict(status='unreliable',delay_s=None,estimate={},reason='',pairs=[],raw_pairs=[],
                hall=[],raw_hall=[],metrics={},coverage={})
    try:
        folder=Path(capture)
        if (folder/'原始数据').is_dir():
            folder=folder/'原始数据'
        force=read_analysis_force_rows(folder/'force_points.csv') if (folder/'force_points.csv').is_file() else []
        raw_pairs=_force_pairs(force)
        samples=read_csv(folder/'point_hall_samples.csv') if (folder/'point_hall_samples.csv').is_file() else []
        steps={int(r['point_index']):_num(r.get('step_mm') or .3) for r in force}
        raw_hall=_hall_rows(samples,steps)
        if not force or not samples:
            raise ValueError('缺少本轮原始力测点或霍尔 ADC 帧')
        estimate=estimate_common_delay(force,samples)
        result['estimate']=estimate
        if estimate['status']=='unreliable':
            raise ValueError(estimate['reason'])
        pairs,hall=raw_pairs,raw_hall
        corrected=force
        if estimate['status']=='applied':
            delay=_num(estimate['delay_s'])
            legs=_timelines(folder,{str(int(r.get('capture_segment') or 0)) for r in force})
            if not legs:
                raise ValueError('缺少同一采集段的磁栅轨迹或运动时标')
            corrected=[]
            for row in force:
                new=dict(row)
                if _valid(row):
                    x=_lookup(legs,row,'force_mono_s',_num(row['position_mm']),delay)
                    new.update(position_mm=x,valid_pair=x is not None)
                corrected.append(new)
            pairs=_force_pairs(corrected)
            hall=_hall_rows(samples,steps,legs,delay)
            def enough(n,base):
                return n >= max(MIN_POINTS, math.ceil(CRITERIA['min_coverage']*base))
            if not enough(sum(p['valid'] for p in pairs),sum(p['valid'] for p in raw_pairs)) or any(
                    not enough(sum(p['x'] is not None and p['direction']==d for p in hall),
                               sum(p['direction']==d for p in raw_hall)) for d in DIRECTIONS):
                raise ValueError('同段可回查的磁栅覆盖不足，无法可靠重配')
        metrics=_metrics(force,corrected,raw_hall,hall)
        if estimate['status']=='applied' and any(v is None for v in metrics.values()):
            raise ValueError('共同位置覆盖或波形起伏不足，无法核验重配结果')
        if estimate['status']=='applied':
            degradation = []
            if metrics['force_correlation_after'] < metrics['force_correlation_before']-1e-9:
                degradation.append('去回程力相关系数降低')
            for ch in ('sin','cos'):
                # A one-count tolerance is the native ADC quantization increment.
                if metrics['hall_'+ch+'_rms_after'] > metrics['hall_'+ch+'_rms_before']+1.:
                    degradation.append('霍尔 '+ch.title()+' 往返差 RMS 增大超过 1 count')
            if degradation:
                estimate['candidate_metrics']=metrics
                raise ValueError('本轮时间回放未通过验证：'+'，'.join(degradation))
        result.update(status=estimate['status'],reason=estimate['reason'],delay_s=estimate['delay_s'],
                      pairs=pairs,hall=hall,metrics=metrics)
    except (OSError,ValueError,KeyError,IndexError,TypeError,AttributeError,OverflowError,ArithmeticError,
            csv.Error, np.linalg.LinAlgError) as exc:
        result.update(reason=str(exc),pairs=raw_pairs,hall=raw_hall)
    result.update(raw_pairs=raw_pairs,raw_hall=raw_hall,coverage=dict(
        raw_pairs=sum(p['valid'] for p in raw_pairs), pairs=sum(p['valid'] for p in result['pairs']),
        raw_hall=len(raw_hall),hall=sum(p['x'] is not None for p in result['hall'])))
    return result

