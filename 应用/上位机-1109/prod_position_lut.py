"""Production 0.1 mm Hall position table in the board's explicitly saved coordinate frame."""
import bisect
import csv
import json
import math
from pathlib import Path
import struct
import zlib

import numpy as np

from prod_calibration import stats

STEP = 0.1
MAX_POINTS = 801
TAG = 0x4C550000


def table_crc(table):
    offsets = table['offset_um']
    wire = struct.pack('<IhH', table['datum'], table['first_index'], len(offsets))
    return zlib.crc32(wire + struct.pack(f'<{len(offsets)}h', *offsets))


def valid_table(table):
    try:
        first, values = table['first_index'], table['offset_um']
        return (table['datum'] >> 16 == TAG >> 16 and table['step_mm'] == STEP and
                math.isfinite(table['zero_rad']) and
                2 <= len(values) <= MAX_POINTS and 0 <= -first < len(values) and values[-first] == 0 and
                all(b - a > -100 for a, b in zip(values, values[1:])) and table['crc32'] == table_crc(table))
    except (KeyError, IndexError, TypeError, ValueError, struct.error, OverflowError):
        return False


def corrected(table, raw):
    index = np.asarray(raw, dtype=float) * 10 - table['first_index']
    delta = np.interp(index, np.arange(len(table['offset_um'])), table['offset_um'])
    return np.asarray(raw, dtype=float) + .001 * delta


def _read(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def _rows(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        yield from csv.DictReader(stream)


def _pair_segment(folder, cfg, direction, start, end, current_limit, adc):
    # ProductionApp selects the configured bench tools before measurements start.
    from bench_telemetry import passive_current_complete

    scales = []
    for row in _rows(folder/'raw_scale.csv'):
        if row.get('accepted', '').lower() == 'false' or row.get('filter_state', '') not in ('', 'accepted', 'unchecked'):
            continue
        t, x = float(row['t']), float(row['value'])
        if not start-cfg['pair_gap_s'] <= t <= end+cfg['pair_gap_s']:
            continue
        if (not math.isfinite(x) or float(row['reference_mm']) != cfg['scale_reference_mm'] or
                int(row['coordinate_sign']) != cfg['coordinate_sign']):
            raise ValueError('磁栅真值缺失或工件坐标改变')
        scales.append((t, x, int(row['seq'])))
    times = [s[0] for s in scales]
    if any(a >= b for a, b in zip(times, times[1:])):
        raise ValueError('磁栅读数时标未单调递增')
    for row in _rows(folder/'raw_hall.csv'):
        t = float(row['t'])
        if not start <= t <= end:
            continue
        frame = bytes.fromhex(row['raw_hex'])
        if len(frame) != 64 or frame[60:] != b'TLM3' or frame[20:22] != b'L1':
            raise ValueError('缺少板端原始霍尔位置标识，请使用配套查表固件重新采集')
        raw, = struct.unpack_from('<f', frame, 16)
        zero, = struct.unpack_from('<f', frame, 52)
        currents = (*struct.unpack_from('<2f', frame, 8), *struct.unpack_from('<2i', frame, 24))
        if zero != cfg['position_zero_rad'] or not math.isfinite(raw):
            raise ValueError('原始霍尔帧的零角或原始位置校验失败')
        if not passive_current_complete(currents, current_limit):
            # Keep the raw frame on disk. Each usable frame supplies its own time and ruler position.
            continue
        i = bisect.bisect_right(times, t)
        if not 0 < i < len(scales):
            continue
        a, b = scales[i-1:i+1]
        if b[2] != a[2]+1 or b[0]-a[0] > cfg['pair_gap_s']:
            continue
        truth = a[1] + (b[1]-a[1]) * ((t-a[0])/(b[0]-a[0]))
        if adc is not None:
            adc.append(struct.unpack_from('<2H', frame, 44))
        yield (direction, raw, truth, t, int(row['seq']))


def measured_pairs(folder, cfg, current_limit, simulated=False, *, adc=None):
    if simulated:
        rows = list(_rows(folder/'position_lut_samples.csv'))
        if adc is not None and all(r.get('sin_raw') and r.get('cos_raw') for r in rows):
            adc.extend((float(r['sin_raw']), float(r['cos_raw'])) for r in rows)
        return [(r['direction'], float(r['raw_mm']), float(r['truth_mm']), float(r['t']), int(r['seq']))
                for r in rows]
    pairs = []
    previous = folder/'previous_capture'
    parts = sorted(previous.glob('segment_*'), key=lambda p: int(p.name.split('_')[-1])) if previous.exists() else []
    committed = list(_rows(folder/'hall_step_points.csv'))
    for part in [*parts, folder]:
        local = _read(part/'config.json')
        conf = local['config']
        if any(conf.get(k) != cfg.get(k) for k in ('position_datum', 'position_zero_rad', 'coordinate_sign',
                                                   'scale_reference_mm', 'can_motor_id')):
            raise ValueError('续测原始段的磁栅或板端零点不一致')
        if not (part/'segments.json').is_file():
            if part == folder: raise ValueError('缺少连续测量行程记录')
            continue
        for seg in _read(part/'segments.json'):
            direction = seg['direction']
            start = seg['start_mono_s']
            end = seg.get('continuous_end_mono_s') or seg.get('end_mono_s')
            if part != folder:
                retained = [float(r['end_mono_s']) for r in committed if r['direction'] == direction and
                            int(r.get('capture_segment') or 0) == local.get('capture_segment', 0)]
                if not retained: continue
                end = min(end, max(retained)) if end is not None else max(retained)
            if end is None: raise ValueError('连续测量缺少本次行程的结束时间')
            pairs.extend(_pair_segment(part, cfg, direction, start, end, current_limit, adc))
    return pairs


def series_for(pairs, table):
    return position_series(pairs, corrected(table, [p[1] for p in pairs]))


def position_series(pairs, estimate):
    legs, raw, truth, times, seq = map(list, zip(*pairs))
    result = dict(direction=legs, position_mm=truth, raw_mm=raw, corrected_mm=estimate.tolist(),
                  hall_mono_s=times, hall_seq=seq)
    metrics = {}
    for leg, name in [('outbound', 'outbound'), ('return', 'return_validation')]:
        mask = np.asarray(legs) == leg
        if not np.any(mask): raise ValueError('缺少完整去回程霍尔与磁栅配对')
        y = np.asarray(truth)[mask]
        metrics[name] = dict(before=stats(np.asarray(raw)[mask]-y), after=stats(estimate[mask]-y))
    return result, metrics


def make_result(folder, metadata, profile, settings):
    cfg = metadata['config']
    adc = []
    pairs = measured_pairs(folder, cfg, float(settings['passive_current_limit_counts']), metadata.get('simulated', False), adc=adc)
    origin = cfg['position_datum']
    if origin >> 16 != TAG >> 16 or not pairs:
        raise ValueError('请在工件起点重算并保存板端霍尔零点后重新采集')
    buckets = {}
    for leg, raw, truth, _, _ in pairs:
        if leg == 'outbound':
            buckets.setdefault(math.floor(raw*10 + .5), []).append(truth-raw)
    if not buckets or 0 not in buckets or abs(float(np.median(buckets[0]))) > STEP:
        raise ValueError('去程未覆盖同一个板端和磁栅零点，请回到工件零点重新设零')
    first, last = min(buckets), max(buckets)
    if last-first+1 > MAX_POINTS or last <= first:
        raise ValueError('查表范围无效或超过 80 mm')
    offsets, counts = [], []
    for index in range(first, last+1):
        samples = buckets.get(index)
        if not samples:
            raise ValueError(f'原始霍尔位置 {index/10:.1f} mm 档缺少同步测量，无法生成完整查表')
        offsets.append(0 if index == 0 else round(1000*float(np.median(samples))))
        counts.append(len(samples))
    if any(abs(q) > 32767 for q in offsets):
        raise ValueError('霍尔位置差超出带符号微米表范围')
    table = dict(datum=origin, zero_rad=cfg['position_zero_rad'], first_index=first, step_mm=STEP,
                 offset_um=offsets, outbound_counts=counts)
    table['crc32'] = table_crc(table)
    if valid_table(table):
        calibration = dict(position_lut=table, model='板端未补偿位置 + 0.1 mm 分档的磁栅差值线性插值',
                           fit='同一工件零点；去程按原始霍尔位置分档取磁栅减霍尔的中位数，回程独立验证')
        series, metrics = series_for(pairs, table)
    elif any(b - a <= -100 for a, b in zip(offsets, offsets[1:])):
        # A scalar table cannot represent a fold. Keep the extra information in the two raw channels.
        if len(adc) != len(pairs):
            raise ValueError('板端位置表回折，缺少同步的双通道原始 ADC，无法重算上位机位置')
        from prod_hall_adc_path import fit_path, position_from_adc, validation_limits
        path = fit_path(pairs, adc, cfg)
        series, metrics = position_series(pairs, position_from_adc(path, adc))
        series['adc'] = [list(reading) for reading in adc]
        rmse_limit, max_limit = validation_limits(settings)
        error = metrics['return_validation']['after']
        if error['rmse_mm'] > rmse_limit or error['max_abs_mm'] > max_limit:
            raise ValueError(f"双通道位置回程验证超限。RMSE {error['rmse_mm']:.4f}/{rmse_limit:g} mm，"
                             f"最大误差 {error['max_abs_mm']:.4f}/{max_limit:g} mm，请复核霍尔信号")
        calibration = dict(host_adc_path=path, validation_stroke_mm=[cfg['start_mm'], cfg['end_mm']],
                           model='上位机双通道霍尔位置标定',
                           fit='按去程磁栅位置建立 Sin/Cos 轨迹，回程仅以双通道 ADC 估计位置并与磁栅独立比较')
    else:
        raise ValueError('板端位置表的零位、范围或 CRC 校验失败')
    issues = []
    for leg in ('outbound', 'return'):
        truth = [p[2] for p in pairs if p[0] == leg]
        if any(min(abs(x-end) for x in truth) > STEP for end in (cfg['start_mm'], cfg['end_mm'])):
            issues.append('同步采样未覆盖端点附近的完整行程：'+leg)
    limits = [settings.get('hall_validation_rmse_mm'), settings.get('hall_validation_max_mm')]
    for key, limit in zip(('rmse_mm','max_abs_mm'), limits):
        if limit is not None:
            if not math.isfinite(float(limit)) or limit <= 0: raise ValueError('回程验收门限无效')
            if metrics['return_validation']['after'][key] > limit: issues.append('回程验证超过门限 '+key)
    if 'host_adc_path' in calibration and issues:
        raise ValueError('双通道位置标定未通过全行程验证。'+'、'.join(issues))
    return dict(**calibration, series=series, metrics=metrics, profile=profile, quality_valid=not issues,
                limits_configured=all(x is not None for x in limits), notes=issues,
                outbound_points=series['direction'].count('outbound'), return_points=series['direction'].count('return'))
