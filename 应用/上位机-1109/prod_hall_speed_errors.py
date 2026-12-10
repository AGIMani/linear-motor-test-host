"""Replay the one recorded Hall calibration against each speed's own measured positions."""
import csv
import math
from pathlib import Path
import struct

import numpy as np

from prod_calibration import NAMES, prepare_points, read_csv, stats
from prod_dynamic_route import start_endpoint
from prod_force_speed_comparison import MODE, speed_label, speed_palettes
from prod_force_sweep import PASS, PLAN, REFERENCE, pass_folder, read
from prod_recipes import PRODUCTION_DEFAULTS


_ERRORS = (OSError, ValueError, TypeError, KeyError, IndexError, AttributeError, ArithmeticError, csv.Error)


def _read_pass(folder, run):
    if run.get('sweep_id'):
        saved = read(folder/PASS)
        item = saved['round_trip']
        if (saved['run_id'] != run['sweep_id'] or item['requested_mm_s'] != run['requested_mm_s']
                or item['actual_mm_s'] != run['actual_mm_s'] or
                ('round_trip' in run and item != run['round_trip'])):
            raise ValueError('该档不属于本轮三档记录')
        return saved['result']
    return read(folder/'结果.json')


def _context(metadata):
    cfg = metadata['config']
    origin = metadata.get('origin') or [cfg['scale_reference_mm'], cfg['coordinate_sign']]
    profile = metadata['hall_position']['profile']
    return (metadata['simulated'], origin, cfg['start_mm'], cfg['end_mm'], start_endpoint(cfg),
            cfg.get('can_motor_id'), profile)


def _recorded_input(run, profile, current_limit):
    from prod_dynamic_capture import dynamic_targets
    from prod_dynamic_hall import missing_hall_points

    raw = run['folder']/'原始数据'
    metadata = read(raw/'config.json')
    cfg, state = metadata['config'], read(raw/'result.json')
    if (state['state'] != 'completed' or cfg['acquisition_mode'] != MODE
            or cfg['speed_mm_s'] != run['requested_mm_s'] or cfg['actual_speed_mm_s'] != run['actual_mm_s']):
        raise ValueError('该档速度或完成状态与采集记录不符')
    points, samples = read_csv(raw/'hall_step_points.csv'), read_csv(raw/'point_hall_samples.csv')
    targets = dynamic_targets(cfg)
    if len(points) != state['planned_points']:
        missing_hall_points(points, read_csv(raw/'force_points.csv'), cfg, state)
    if (len(targets) != state['planned_points'] or len(samples) != len(points) or not points):
        raise ValueError('霍尔帧数或运动计划与该档记录不符')
    matrix, truth, _, directions = prepare_points(points, samples, profile, current_limit,
            acquisition_mode=MODE, require_raw_frames=not metadata['simulated'])
    indices, segments, zeros = [], [], []
    by_index = {int(s['point_index']): s for s in samples}
    for i, point in enumerate(points):
        index = int(point['point_index'])
        if not 1 <= index <= len(targets) or (indices and index <= indices[-1]):
            raise ValueError('霍尔测点序号异常')
        frame = by_index[index]
        cycle, direction, target = targets[index - 1]
        segment = int(point.get('capture_segment') or 0)
        if (direction != point['direction'] or direction != frame['direction'] or cycle != int(frame['cycle'])
                or segment != int(frame.get('capture_segment') or 0) or abs(float(point['target_mm'])-target) > 1e-6
                or abs(float(frame.get('target_mm', target))-target) > 1e-6
                or not math.isclose(float(frame['magnetic_relative_mm']), truth[i], rel_tol=0., abs_tol=1e-7)):
            raise ValueError('霍尔帧与磁栅测点、方向或采样段不一致')
        indices.append(index)
        segments.append(segment)
        if not metadata['simulated']:
            zero = float(frame['hall_zero_angle_rad'])
            angle = float(frame['source_total_angle_rad'])
            native = (angle-zero)*profile['pitch_mm']/(2*math.pi)
            phase = float(frame['source_hall_angle_rad'])*profile['angle_sign']
            if (not math.isclose(native, matrix[i,1], abs_tol=1e-7, rel_tol=0.) or
                    not math.isclose(math.remainder(angle-phase, 2*math.pi), 0., abs_tol=1e-7)):
                raise ValueError('霍尔展开角、板端零角与原始位置不一致')
            zeros.append(zero)
    if zeros and max(zeros)-min(zeros) > 1e-6:
        raise ValueError('该档采集期间板端霍尔零角改变')
    configured_zero = cfg.get('board_hall_zero_angle_rad')
    if zeros and configured_zero is not None and not math.isclose(
            zeros[0], float(configured_zero), abs_tol=1e-6, rel_tol=0.):
        raise ValueError('该档逐帧板端零角与采集配置不一致')
    joined = [False] + [directions[i] == directions[i-1] and indices[i] == indices[i-1]+1
                        and segments[i] == segments[i-1] for i in range(1, len(points))]
    return matrix, truth, directions, joined, np.asarray(zeros), _context(metadata)


def _partial_mask(reference, directions, truth):
    # A local model can only be evaluated over its measured valid intervals per leg.
    result = np.zeros(len(truth), dtype=bool)
    interval = []
    def include(leg):
        if interval:
            result[:] |= (directions == leg) & (truth >= min(interval)-1e-7) & (truth <= max(interval)+1e-7)
            interval.clear()
    prev = None
    for direction, x, valid, joined in zip(reference['direction'], reference['position_mm'],
                                            reference['fit_mask'], reference['joined']):
        if not joined or not valid:
            include(prev)
        if valid:
            interval.append(x)
        prev = direction
    include(prev)
    return result


def _replay(inputs, reference_inputs, model, reference_series, is_reference):
    matrix, truth, directions, joined, zeros, context = inputs
    ref_matrix, ref_truth, ref_directions, _, ref_zeros, ref_context = reference_inputs
    if context != ref_context:
        raise ValueError('工件零点、方向或霍尔配置与 1 mm/s 档不一致')
    pitch = float(model['profile']['pitch_mm'])
    design = matrix.copy()
    raw = design[:,1]
    note = ''
    if len(zeros) and abs(zeros[0]-ref_zeros[0]) > 1e-6:
        # SourceHallPosition stores (unwrapped_angle - board_zero) * pitch / 2π.
        # Change only the recorded board origin; never estimate an offset from this leg.
        raw += (zeros-ref_zeros[0])*pitch/(2*math.pi)
        note = '板端霍尔零角已按逐帧记录换算到 1 mm/s 基准'
    if not is_reference:
        for i, continuous in enumerate(joined):
            if continuous:
                continue
            same = np.flatnonzero(ref_directions == directions[i])
            j = same[np.argmin(np.abs(ref_truth[same]-truth[i]))]
            relative_error = (raw[i]-truth[i])-(ref_matrix[j,1]-ref_truth[j])
            if abs(relative_error) >= pitch/2:
                raise ValueError('该档与 1 mm/s 档霍尔展开整周不一致，无法确认共同位置基准')
    offset = float(model['parameter_reference']['raw_offset_mm'])
    raw -= offset
    corrected = design @ [model['firmware_coefficients'][key] for key in NAMES]
    if not np.all(np.isfinite(corrected)):
        raise ValueError('六参数回放产生无效位置')
    if is_reference:
        saved = model['series']
        if (list(directions) != saved['direction'] or len(truth) != len(saved['position_mm']) or
                not all(np.allclose(a, b, atol=1e-7, rtol=0.) for a, b in (
                    (truth, saved['position_mm']), (design[:,1], saved['raw_mm']), (corrected, saved['corrected_mm'])))):
            raise ValueError('1 mm/s 原始帧无法复现记录中的标定曲线')
        mask = np.asarray(saved.get('fit_mask', [True]*len(truth)), dtype=bool)
    elif model.get('hall_partial_fit'):
        mask = _partial_mask(reference_series, directions, truth)
    else:
        mask = np.ones(len(truth), dtype=bool)
    series = dict(direction=directions.tolist(), position_mm=truth.tolist(), raw_mm=design[:,1].tolist(),
                  corrected_mm=corrected.tolist(), fit_mask=mask.tolist(), joined=[bool(v) for v in joined])
    metrics = {}
    for leg, key in [('outbound','outbound'), ('return','return_validation')]:
        use = mask & (directions == leg)
        if np.any(use):
            metrics[key] = dict(before=stats((design[:,1]-truth)[use]), after=stats((corrected-truth)[use]))
    return dict(series=series, metrics=metrics, note=note)


def position_error_runs(hall_folder, result, comparison_runs=None):
    """Verified overlays in plan order, or an empty list for a standalone calibration."""
    base = Path(hall_folder).resolve()
    sweep = result.get('speed_sweep')
    try:
        if sweep:
            plan = read(base/PLAN)
            if (sweep['run_id'] != plan['run_id'] or sweep['runs'] != plan['completed']
                    or sweep['hall_reference_speed_mm_s'] != REFERENCE):
                return []
            runs = [dict(requested_mm_s=r['requested_mm_s'], actual_mm_s=r['actual_mm_s'],
                         folder=pass_folder(base, r['requested_mm_s']), sweep_id=sweep['run_id'],
                         round_trip=r) for r in sweep['runs']]
        else:
            runs = [dict(r, folder=(base.parent/r['source']).resolve()) for r in comparison_runs or []]
            if any(not r['folder'].is_relative_to(base.parent) for r in runs):
                return []
        references = [r for r in runs if r['requested_mm_s'] == REFERENCE]
        if len(runs) < 2 or len(references) != 1:
            return []
        ref = references[0]
        model = _read_pass(ref['folder'], ref)
        if (not sweep and ref['folder'] == base and (result.get('position_lut') or result.get('host_adc_path') or result.get('firmware_coefficients'))):
            model = result
        if model.get('position_lut') or model.get('host_adc_path'):
            from prod_position_lut import hall_error_plot_data, measured_pairs, position_series, series_for, valid_table
            from prod_hall_adc_path import position_from_adc, valid_path
            host = 'host_adc_path' in model
            key = 'host_adc_path' if host else 'position_lut'
            table = model[key]
            if not (valid_path(table) if host else valid_table(table)) or (sweep and table != result.get(key)):
                return []
            scope = (model.get('alignment_position_lut') or table).get('alignment_range')
            reference_series, _ = hall_error_plot_data(model)
            limit = float((result.get('recipe') or {}).get('settings',{}).get(
                'passive_current_limit_counts', PRODUCTION_DEFAULTS['passive_current_limit_counts']))
            reference_meta = read(ref['folder']/'原始数据'/'config.json')
            palettes = speed_palettes(r['requested_mm_s'] for r in runs)
            views = []
            for run in runs:
                view = dict(requested_mm_s=run['requested_mm_s'], actual_mm_s=run['actual_mm_s'],
                    label=speed_label(run), color=palettes[run['requested_mm_s']].force, reason='', series={}, metrics={})
                try:
                    folder = run['folder']/'原始数据'
                    meta = read(folder/'config.json'); cfg = meta['config']
                    if (_context(meta) != _context(reference_meta) or cfg.get('position_datum') != table['datum']
                            or struct.pack('<f', float(cfg['position_zero_rad'])) != struct.pack('<f', table['zero_rad'])):
                        raise ValueError('该档的板端零点或磁栅坐标不同')
                    adc = [] if host else None
                    pairs = measured_pairs(folder, cfg, limit, meta.get('simulated', False), adc=adc)
                    if host and len(adc) != len(pairs):
                        raise ValueError('该档缺少同步的双通道 ADC')
                    if scope:
                        lo, hi = sorted(scope['stroke_mm'])
                        keep = [i for i, p in enumerate(pairs) if lo <= p[2] <= hi]
                        pairs = [pairs[i] for i in keep]
                        if host:
                            adc = [adc[i] for i in keep]
                    if host:
                        series, metrics = position_series(pairs, position_from_adc(table, adc))
                    else:
                        series, metrics = series_for(pairs, model.get('full_position_lut') or table)
                    series.setdefault('fit_mask', [True]*len(pairs))
                    series.setdefault('joined', [i>0 and p[0]==pairs[i-1][0] and p[4]==pairs[i-1][4]+1 for i,p in enumerate(pairs)])
                    series, metrics = hall_error_plot_data(model, series=series, metrics=metrics)
                    if run is ref and series['corrected_mm'] != reference_series['corrected_mm']:
                        raise ValueError('标定档原始帧未复现已保存的位置表曲线')
                    view.update(series=series, metrics=metrics)
                except _ERRORS as exc:
                    view['reason'] = str(exc)
                views.append(view)
            return views
        if (model.get('parameter_reference', {}).get('input') != 'workpiece_relative_raw'
                or not model.get('series') or not model.get('firmware_coefficients')
                or (sweep and model['firmware_coefficients'] != result.get('firmware_coefficients'))):
            return []
        settings = (result.get('recipe') or {}).get('settings', {})
        if not settings and (base/'测试配置.json').is_file():
            settings = read(base/'测试配置.json').get('recipe', {}).get('settings', {})
        limit = float(settings.get('passive_current_limit_counts', PRODUCTION_DEFAULTS['passive_current_limit_counts']))
        reference_inputs = _recorded_input(ref, model['profile'], limit)
        reference = _replay(reference_inputs, reference_inputs, model, None, True)
    except _ERRORS:
        return []
    views = []
    palettes = speed_palettes(run['requested_mm_s'] for run in runs)
    for run in runs:
        view = dict(requested_mm_s=run['requested_mm_s'], actual_mm_s=run['actual_mm_s'],
                    label=speed_label(run), color=palettes[run['requested_mm_s']].force, reason='', series={}, metrics={})
        try:
            if run is ref:
                view.update(reference)
            else:
                _read_pass(run['folder'], run)
                inputs = _recorded_input(run, model['profile'], limit)
                view.update(_replay(inputs, reference_inputs, model, reference['series'], False))
        except _ERRORS as exc:
            view['reason'] = str(exc) if not isinstance(exc, FileNotFoundError) else '缺少该档原始霍尔记录'
        views.append(view)
    return views
