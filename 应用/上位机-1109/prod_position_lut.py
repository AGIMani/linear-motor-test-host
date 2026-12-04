"""Production 0.1 mm Hall position table with direct int8 offset codes (0.1 mm/code, 0x20E Group 10)."""
import bisect
import csv
import json
import math
from pathlib import Path
import re
import struct
import zlib

import numpy as np

from prod_calibration import _allows_partial_cycle, _profile_value, hall_return_limits, is_medium_hall_motor, stats

STEP = 0.1
MAX_POINTS = 801
FIRMWARE_MAX_POINTS = 200
LEGACY_DELTA_MAX_POINTS = 250
DIRECT_SCHEMA = 'offset_0p1mm_v1'
DELTA_SCHEMA = 'delta_um_v2'
TAG = 0x4C550000
MISSING_PREFIX_NOTE = '回折前的一维板表未生成：'


def datum_for_zero(zero_rad):
    packed = struct.pack('<f', float(zero_rad))
    return TAG | (zlib.crc32(packed) & 0xFFFF)


def encode_code_wire(codes):
    vals = [int(c) for c in codes]
    if any(not -128 <= c <= 127 for c in vals):
        raise ValueError('位置查表偏移码超出 int8 (-128..127，即 -12.8..+12.7 mm) 范围')
    return struct.pack(f'<{len(vals)}b', *vals) if vals else b''


def decode_code_wire(enable, count, wire):
    wire = bytes(wire)
    if enable == 0 and count == 0:
        if wire:
            raise ValueError('停用位置表不应携带补偿字节')
        return []
    if enable not in (1, 2) or not 2 <= count <= FIRMWARE_MAX_POINTS:
        raise ValueError(f'位置表使能或总点数超出协议范围（enable 须为 1/2，点数 2..{FIRMWARE_MAX_POINTS}）')
    if len(wire) != count:
        raise ValueError(f'位置表字节长度不符：期望 {count} B，实得 {len(wire)} B')
    return list(struct.unpack(f'<{count}b', wire))


def lut_table_crc(enable, count, wire):
    return zlib.crc32(bytes((int(enable) & 0xFF, int(count) & 0xFF)) + bytes(wire))


# Legacy delta-um helpers retained for read-only backward compatibility with archived records.
def encode_delta_wire(base_um, delta_um):
    base = int(base_um)
    deltas = [int(d) for d in delta_um]
    if not -32768 <= base <= 32767:
        raise ValueError('首点补偿量超出 int16 微米范围')
    if any(not -128 <= d <= 127 for d in deltas):
        raise ValueError('相邻 0.1 mm 差分补偿量超出 int8 (-128..127 um) 范围')
    return struct.pack('<h', base) + (struct.pack(f'<{len(deltas)}b', *deltas) if deltas else b'')


def decode_delta_wire(enable, count, wire):
    wire = bytes(wire)
    if enable == 0 and count == 0:
        if wire:
            raise ValueError('停用位置表不应携带补偿字节')
        return 0, [], []
    if enable not in (1, 2) or not 2 <= count <= LEGACY_DELTA_MAX_POINTS:
        raise ValueError('位置表使能或总点数超出协议范围')
    if len(wire) != count + 1:
        raise ValueError(f'差分位置表字节长度不符：期望 {count + 1} B，实得 {len(wire)} B')
    base_um, = struct.unpack_from('<h', wire, 0)
    deltas = list(struct.unpack_from(f'<{count - 1}b', wire, 2))
    offsets = [base_um]
    acc = base_um
    for d in deltas:
        if (enable == 1 and d >= 100) or (enable == 2 and d <= -100):
            raise ValueError('差分位置表出现回折，违反严格单调条件')
        acc += d
        if not -32768 <= acc <= 32767:
            raise ValueError('累计位置补偿超出 int16 微米范围')
        offsets.append(acc)
    return base_um, deltas, offsets


delta_table_crc = lut_table_crc


def is_direct_table(table):
    return isinstance(table, dict) and (table.get('schema') == DIRECT_SCHEMA or 'codes' in table)


def is_delta_table(table):
    return isinstance(table, dict) and not is_direct_table(table) and (
        table.get('schema') == DELTA_SCHEMA or 'delta_um' in table
    )


def knot_raw_mm(table, index):
    if is_direct_table(table) or is_delta_table(table):
        sign = 1.0 if int(table.get('enable', 1)) == 2 else -1.0
        return round(sign * index * STEP, 4)
    return round((int(table['first_index']) + index) * STEP, 4)


def format_code_initializer(table_or_codes):
    if isinstance(table_or_codes, dict):
        table = ensure_lut_table(table_or_codes)
        codes = table['codes']
    else:
        codes = [int(c) for c in table_or_codes]
    return '{' + ', '.join(str(int(c)) for c in codes) + '}'


def parse_code_initializer(text):
    """Parse '{0, 2, -3, ...}' (unit 0.1 mm/code) into list[int]."""
    cleaned = re.sub(r'//.*?$|/\*.*?\*/', '', str(text), flags=re.M | re.S).strip()
    if cleaned.startswith('{') and cleaned.endswith('}'):
        cleaned = cleaned[1:-1]
    tokens = [tok.strip() for tok in re.split(r'[,;；\s]+', cleaned) if tok.strip()]
    if len(tokens) < 2:
        raise ValueError('位置查表至少需要 2 个码值：{0, 码1, 码2, ...}（单位 0.1 mm/码）')
    if len(tokens) > FIRMWARE_MAX_POINTS:
        raise ValueError(f'位置查表点数 {len(tokens)} 超过上限 {FIRMWARE_MAX_POINTS}')
    codes = []
    for idx, tok in enumerate(tokens):
        val = float(tok)
        if not math.isfinite(val) or not val.is_integer():
            raise ValueError(f'第 {idx} 项 "{tok}" 不是整数码值（单位 0.1 mm/码）')
        code = int(val)
        if not -128 <= code <= 127:
            raise ValueError(f'第 {idx} 项码值 {code} 超出 int8 范围 [-128, +127]')
        codes.append(code)
    return codes


def _fmt_mm_item(v):
    if abs(v) < 5e-7:
        return '0'
    return f'{v:.3f}'.rstrip('0').rstrip('.')


def format_delta_mm_initializer(table):
    if is_direct_table(table):
        return format_code_initializer(table)
    items = [table['base_um'] * 0.001, *(d * 0.001 for d in table['delta_um'])]
    return '{' + ', '.join(_fmt_mm_item(v) for v in items) + '}'


def parse_delta_mm_initializer(text):
    """Legacy parser kept for backward compatibility."""
    cleaned = re.sub(r'//.*?$|/\*.*?\*/', '', str(text), flags=re.M | re.S).strip()
    if cleaned.startswith('{') and cleaned.endswith('}'):
        cleaned = cleaned[1:-1]
    tokens = [tok.strip() for tok in re.split(r'[,;\s]+', cleaned) if tok.strip()]
    if len(tokens) < 2:
        raise ValueError('差分位置表至少需要 2 个数值')
    if len(tokens) > LEGACY_DELTA_MAX_POINTS:
        raise ValueError(f'位置表点数 {len(tokens)} 超过上限 {LEGACY_DELTA_MAX_POINTS}')
    values_mm = [float(t) for t in tokens]
    base_um = int(round(values_mm[0] * 1000.0))
    if not -32768 <= base_um <= 32767:
        raise ValueError('首点补偿量超出 int16 微米范围')
    deltas = []
    offsets = [base_um]
    acc = base_um
    for idx, dm in enumerate(values_mm[1:], 1):
        d = int(round(dm * 1000.0))
        if not -128 <= d <= 127:
            raise ValueError(f'第 {idx} 个差分项 {dm} mm ({d} um) 超出 int8 范围 [-128, +127] um')
        acc += d
        if not -32768 <= acc <= 32767:
            raise ValueError(f'第 {idx} 点累计补偿 {acc} um 超出 int16 范围')
        deltas.append(d)
        offsets.append(acc)
    return base_um, deltas, offsets


def _build_direct_table(enable, codes, *, zero_rad, datum=None, outbound_counts=None, fine_offset_um=None):
    enable = int(enable)
    codes = [int(c) for c in codes]
    wire = encode_code_wire(codes)
    decode_code_wire(enable, len(codes), wire)
    zero_f32 = struct.unpack('<f', struct.pack('<f', float(zero_rad)))[0]
    counts = list(outbound_counts) if outbound_counts is not None else [1] * len(codes)
    if len(counts) < len(codes):
        counts.extend([0] * (len(codes) - len(counts)))
    counts = counts[:len(codes)]
    table = dict(
        schema=DIRECT_SCHEMA,
        datum=int(datum if datum is not None else datum_for_zero(zero_f32)),
        zero_rad=zero_f32,
        enable=enable,
        first_index=0,
        step_mm=STEP,
        unit_mm_per_code=STEP,
        count=len(codes),
        codes=codes,
        offset_mm=[round(c * STEP, 1) for c in codes],
        offset_um=[c * 100 for c in codes],
        outbound_counts=counts,
        crc32=lut_table_crc(enable, len(codes), wire),
        code_initializer=format_code_initializer(codes),
    )
    if fine_offset_um is not None:
        fine = [int(u) for u in fine_offset_um]
        if len(fine) != len(codes) or fine[0] != 0 or any(not -32768 <= u <= 32767 for u in fine):
            raise ValueError('精细位置补偿表点数、零位或微米范围无效')
        table['fine_offset_um'] = fine
        table['fine_offset_mm'] = [round(u * 0.001, 4) for u in fine]
    return table


def ensure_lut_table(table):
    """Return a validated DIRECT_SCHEMA (0.1 mm/code int8) table, converting legacy tables if needed."""
    if not isinstance(table, dict):
        raise ValueError('位置补偿表格式无效')
    if table.get('schema') == DIRECT_SCHEMA or ('codes' in table and 'crc32' in table):
        if not valid_table(table):
            raise ValueError('位置补偿表校验未通过')
        return table
    if 'enable' in table and 'codes' in table:
        built = _build_direct_table(
            table['enable'], table['codes'],
            zero_rad=table.get('zero_rad', 0.0),
            datum=table.get('datum'),
            outbound_counts=table.get('outbound_counts'),
            fine_offset_um=table.get('fine_offset_um'),
        )
        if not valid_table(built):
            raise ValueError('位置补偿表校验未通过')
        return built
    if 'enable' in table and 'offset_um' in table and (is_delta_table(table) or 'first_index' not in table or table.get('first_index') == 0):
        enable = int(table['enable'])
        raw_offsets = [int(v) for v in table['offset_um']][:FIRMWARE_MAX_POINTS]
        if enable not in (1, 2) or not 2 <= len(raw_offsets) <= FIRMWARE_MAX_POINTS:
            raise ValueError('位置补偿表 enable 或点数无效')
        codes = [max(-128, min(127, int(round(u / 100.0)))) for u in raw_offsets]
        codes[0] = 0
        fine_um = [0, *raw_offsets[1:]]
        built = _build_direct_table(
            enable, codes,
            zero_rad=table.get('zero_rad', 0.0),
            datum=table.get('datum'),
            outbound_counts=table.get('outbound_counts'),
            fine_offset_um=fine_um,
        )
        if not valid_table(built):
            raise ValueError('转换后的 0.1 mm/码位置补偿表校验未通过')
        return built
    if not valid_table(table):
        raise ValueError('历史位置补偿表校验未通过')
    first = int(table['first_index'])
    values = [int(v) for v in table['offset_um']]
    zero_pos = -first
    neg_slice = [values[zero_pos - k] for k in range(zero_pos + 1)]
    pos_slice = values[zero_pos:]
    if len(neg_slice) >= len(pos_slice) and len(neg_slice) >= 2:
        enable, raw_offsets = 1, neg_slice
    elif len(pos_slice) >= 2:
        enable, raw_offsets = 2, pos_slice
    else:
        raise ValueError('位置表有效单侧节点不足 2 个')
    raw_offsets = raw_offsets[:FIRMWARE_MAX_POINTS]
    codes = [max(-128, min(127, int(round(u / 100.0)))) for u in raw_offsets]
    codes[0] = 0
    fine_um = [0, *raw_offsets[1:]]
    return _build_direct_table(
        enable, codes,
        zero_rad=table['zero_rad'],
        datum=table['datum'],
        outbound_counts=table.get('outbound_counts'),
        fine_offset_um=fine_um,
    )


# Alias retained for callers importing ensure_delta_table.
ensure_delta_table = ensure_lut_table


def table_crc(table):
    if is_direct_table(table):
        enable = int(table['enable'])
        codes = [int(c) for c in table['codes']]
        count = int(table.get('count', len(codes)))
        wire = encode_code_wire(codes) if count else b''
        return lut_table_crc(enable, count, wire)
    if is_delta_table(table):
        enable = int(table['enable'])
        count = int(table.get('count', len(table['offset_um'])))
        wire = encode_delta_wire(table['base_um'], table['delta_um']) if count else b''
        return lut_table_crc(enable, count, wire)
    offsets = table['offset_um']
    wire = struct.pack('<IhH', table['datum'], table['first_index'], len(offsets))
    return zlib.crc32(wire + struct.pack(f'<{len(offsets)}h', *offsets))


def valid_table(table):
    try:
        if is_direct_table(table):
            enable = int(table['enable'])
            codes = [int(c) for c in table['codes']]
            count = int(table.get('count', len(codes)))
            wire = encode_code_wire(codes)
            decoded = decode_code_wire(enable, count, wire)
            offsets_ok = (
                'offset_um' not in table
                or list(table['offset_um']) == [c * 100 for c in decoded]
            )
            fine = table.get('fine_offset_um')
            fine_ok = (
                fine is None
                or (
                    len(fine) == count
                    and int(fine[0]) == 0
                    and all(-32768 <= int(u) <= 32767 for u in fine)
                )
            )
            return (
                table['datum'] >> 16 == TAG >> 16
                and table['step_mm'] == STEP
                and table.get('first_index', 0) == 0
                and 2 <= count <= FIRMWARE_MAX_POINTS
                and decoded[0] == 0
                and offsets_ok
                and fine_ok
                and table['crc32'] == lut_table_crc(enable, count, wire)
            )
        if is_delta_table(table):
            enable = int(table['enable'])
            offsets = table['offset_um']
            count = int(table.get('count', len(offsets)))
            wire = encode_delta_wire(table['base_um'], table['delta_um'])
            base, deltas, decoded = decode_delta_wire(enable, count, wire)
            return (
                table['datum'] >> 16 == TAG >> 16
                and table['step_mm'] == STEP
                and table.get('first_index', 0) == 0
                and 2 <= count <= LEGACY_DELTA_MAX_POINTS
                and base == 0
                and decoded == list(offsets)
                and len(deltas) == count - 1
                and table['crc32'] == lut_table_crc(enable, count, wire)
            )
        first, values = table['first_index'], table['offset_um']
        return (table['datum'] >> 16 == TAG >> 16 and table['step_mm'] == STEP and
                2 <= len(values) <= MAX_POINTS and 0 <= -first < len(values) and values[-first] == 0 and
                all(b - a > -100 for a, b in zip(values, values[1:])) and table['crc32'] == table_crc(table))
    except (KeyError, IndexError, TypeError, ValueError, struct.error, OverflowError):
        return False


def in_table_mask(table, raw):
    raw_arr = np.asarray(raw, dtype=float)
    if is_direct_table(table):
        enable = int(table.get('enable', 0))
        count = len(table.get('codes') or ())
        if enable not in (1, 2) or count < 2:
            return np.zeros(raw_arr.shape, dtype=bool)
        idx = raw_arr * 10.0 if enable == 2 else -raw_arr * 10.0
        return (idx >= 0.0) & (idx <= count - 1)
    if is_delta_table(table):
        enable = int(table.get('enable', 0))
        count = len(table.get('offset_um') or ())
        if enable not in (1, 2) or count < 2:
            return np.zeros(raw_arr.shape, dtype=bool)
        idx = raw_arr * 10.0 if enable == 2 else -raw_arr * 10.0
        return (idx >= 0.0) & (idx <= count - 1)
    idx = raw_arr * 10.0 - table['first_index']
    return (idx >= 0.0) & (idx <= len(table['offset_um']) - 1)


def corrected_wire(table, raw):
    """Interpolate strictly using the firmware 0.1 mm/code int8 wire table."""
    raw_arr = np.asarray(raw, dtype=float)
    if is_direct_table(table):
        enable = int(table.get('enable', 0))
        codes = np.asarray(table.get('codes', ()), dtype=float)
        if enable not in (1, 2) or len(codes) < 2:
            return np.array(raw_arr, dtype=float, copy=True)
        idx = raw_arr * 10.0 if enable == 2 else -raw_arr * 10.0
        inside = (idx >= 0.0) & (idx <= len(codes) - 1)
        delta_mm = np.where(inside, 0.1 * np.interp(idx, np.arange(len(codes)), codes), 0.0)
        return raw_arr + delta_mm
    return corrected(table, raw)


def corrected(table, raw):
    raw_arr = np.asarray(raw, dtype=float)
    if is_direct_table(table):
        enable = int(table.get('enable', 0))
        fine = table.get('fine_offset_um')
        if fine is not None and len(fine) >= 2 and enable in (1, 2):
            fine_arr = np.asarray(fine, dtype=float)
            idx = raw_arr * 10.0 if enable == 2 else -raw_arr * 10.0
            inside = (idx >= 0.0) & (idx <= len(fine_arr) - 1)
            delta_mm = np.where(inside, 0.001 * np.interp(idx, np.arange(len(fine_arr)), fine_arr), 0.0)
            return raw_arr + delta_mm
        return corrected_wire(table, raw_arr)
    if is_delta_table(table):
        enable = int(table.get('enable', 0))
        offsets = np.asarray(table.get('offset_um', ()), dtype=float)
        if enable not in (1, 2) or len(offsets) < 2:
            return np.array(raw_arr, dtype=float, copy=True)
        idx = raw_arr * 10.0 if enable == 2 else -raw_arr * 10.0
        inside = (idx >= 0.0) & (idx <= len(offsets) - 1)
        delta = np.where(inside, np.interp(idx, np.arange(len(offsets)), offsets), 0.0)
        return raw_arr + 0.001 * delta
    index = raw_arr * 10 - table['first_index']
    delta = np.interp(index, np.arange(len(table['offset_um'])), table['offset_um'])
    return raw_arr + .001 * delta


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
    expected_zero = struct.unpack('<f', struct.pack('<f', float(cfg['position_zero_rad'])))[0]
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
        if not math.isfinite(zero) or abs(zero - expected_zero) > 1e-6 or not math.isfinite(raw):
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


def series_for(pairs, table, valid_mask=None):
    legs, raw, truth, times, seq = map(list, zip(*pairs))
    estimate = corrected(table, raw)
    inside = in_table_mask(table, raw)
    scope = table.get('alignment_range')
    if scope:
        lo, hi = sorted(scope['stroke_mm'])
        truth_values = np.asarray(truth)
        inside &= (lo <= truth_values) & (truth_values <= hi)
    if valid_mask is not None:
        inside = inside & np.asarray(valid_mask, dtype=bool)
    joined = [False] + [
        legs[i] == legs[i - 1]
        and seq[i] == seq[i - 1] + 1
        and abs(truth[i] - truth[i - 1]) <= 0.5
        for i in range(1, len(pairs))
    ]
    result = dict(
        direction=legs,
        position_mm=truth,
        raw_mm=raw,
        corrected_mm=estimate.tolist(),
        fit_mask=inside.tolist(),
        joined=joined,
        hall_mono_s=times,
        hall_seq=seq,
    )
    metrics = {}
    raw_arr = np.asarray(raw, dtype=float)
    truth_arr = np.asarray(truth, dtype=float)
    legs_arr = np.asarray(legs)
    for leg, name in [('outbound', 'outbound'), ('return', 'return_validation')]:
        mask = legs_arr == leg
        if not np.any(mask):
            raise ValueError('缺少完整去回程霍尔与磁栅配对')
        after_mask = mask & inside
        if not np.any(after_mask):
            if scope:
                raise ValueError('局部位置表的有效行程缺少去程或回程实测')
            after_mask = mask
        before_mask = after_mask if scope else mask
        metrics[name] = dict(
            before=stats(raw_arr[before_mask] - truth_arr[before_mask]),
            after=stats(estimate[after_mask] - truth_arr[after_mask]),
        )
    return result, metrics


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


class _FoldedPosition(ValueError):
    pass


def _build_outbound_lut(pairs, indices, direction_sign, rail_end_fold):
    buckets = {}
    for idx in indices:
        _, raw, truth, _, _ = pairs[idx]
        buckets.setdefault(math.floor(raw * 10 + 0.5), []).append(truth - raw)
    if not buckets or 0 not in buckets or abs(float(np.median(buckets[0]))) > STEP:
        raise ValueError('去程未覆盖同一个板端和磁栅零点，请回到工件零点重新设零')
    if rail_end_fold:
        raise _FoldedPosition("行程末端的原始霍尔位置回折")
    # The fine scalar table must be single-valued before any quantization for Flash.
    medians_um = {i: 0 if i == 0 else round(1000 * float(np.median(values))) for i, values in buckets.items()}
    if any(medians_um[i+1] - q <= -100 for i, q in medians_um.items() if i+1 in medians_um):
        raise _FoldedPosition('一维霍尔位置表回折')
    max_step = max(k for k in range(FIRMWARE_MAX_POINTS) if direction_sign * k in buckets)
    for k in range(max_step + 1):
        grid_idx = direction_sign * k
        if grid_idx not in buckets:
            raise ValueError(f'原始霍尔位置 {grid_idx/10:.1f} mm 档缺少同步测量，无法生成完整查表')
    if max_step < 1:
        raise ValueError('查表有效行程不足 0.1 mm')

    codes = [0]
    fine_offsets = [0]
    counts = [len(buckets[0])]
    for k in range(1, max_step + 1):
        idx = direction_sign * k
        samples = buckets[idx]
        fine_um = medians_um[idx]
        med_diff_mm = float(np.median(samples))
        if not -32768 <= fine_um <= 32767:
            raise ValueError(f'第 {k} 档精细补偿差值 {med_diff_mm:+.3f} mm 超出 int16 微米范围')
        code = int(round(med_diff_mm / STEP))
        if not -128 <= code <= 127:
            raise ValueError(f'第 {k} 档补偿差值 {med_diff_mm:+.3f} mm 超出 int8 0.1 mm/码范围 [-12.8, +12.7] mm')
        codes.append(code)
        fine_offsets.append(fine_um)
        counts.append(len(samples))
    return codes, fine_offsets, counts, max_step


def alignment_prefix_table(pairs, cfg, arrival_mm):
    """Fit a Group 10 table only on the common monotone prefix of the two measured legs."""
    start, end = cfg['start_mm'], cfg['end_mm']
    if start != 0 or not math.isfinite(end) or end == 0:
        raise ValueError('局部板表需要从工件零点起测的有效行程')
    sign = 1 if end > 0 else -1
    directions, board, position, _, _ = zip(*pairs, strict=True)
    legs = np.asarray(directions)
    ruler = sign * np.asarray(position, dtype=float)
    raw = sign * np.asarray(board, dtype=float)
    if raw.shape != ruler.shape or not np.all(np.isfinite(raw)) or not np.all(np.isfinite(ruler)):
        raise ValueError('缺少与磁栅同步的有限板端位置')
    bins = np.floor(ruler / STEP + .5).astype(int)
    stops = []
    fold_found = False
    for leg in ('outbound', 'return'):
        mask = legs == leg
        bins_leg = bins[mask]
        indices = np.unique(bins_leg[bins_leg >= 0])
        if (not len(indices) or indices[0] > 1 or np.min(np.abs(ruler[mask])) > STEP
                or np.min(np.abs(ruler[mask] - abs(end))) > STEP):
            raise ValueError('局部板表缺少去程或回程的行程端点实测')
        departure = raw[mask & (bins == 2)]
        leaves_zero_knot = departure.size > 0 and np.median(departure) > STEP / 2
        previous = None
        for i, index in enumerate(indices):
            if i and index != indices[i-1] + 1:
                raise ValueError('回折前磁栅实测档位不连续，无法确认板端标定区间')
            median = float(np.median(raw[mask & (bins == index)]))
            if previous is not None and median <= previous:
                # At departure the first two ruler bins can still measure the same
                # board zero knot. Require the very next measured bin to leave it.
                zero_jitter = (index == 1 and leaves_zero_knot and
                               max(abs(previous), abs(median), previous - median) < STEP / 2)
                if not zero_jitter:
                    fold_found = True
                    break
            previous = median
            last = int(index)
        stops.append(last)
    last = min(stops)
    # The inverse fit in board-raw bins can fold even when the ruler-bin medians
    # stay ordered. Remove measured end bins until both representations agree.
    while last >= 1:
        outbound = np.flatnonzero((legs == 'outbound') & (bins <= last))
        try:
            codes, fine, counts, max_step = _build_outbound_lut(pairs, outbound, sign, False)
        except _FoldedPosition:
            pass
        else:
            if np.all(1 + sign * np.diff(codes) >= 0):
                break
        fold_found = True
        last -= 1
    else:
        raise ValueError('去回程没有共同的单调板表区间')
    if not fold_found:
        raise ValueError('实测去回程未识别到可截取的末端回折，无法生成局部板表')
    table = _build_direct_table(2 if sign > 0 else 1, codes, zero_rad=cfg['position_zero_rad'],
                                datum=cfg['position_datum'], outbound_counts=counts, fine_offset_um=fine)
    if not valid_table(table):
        raise ValueError('保留区间的板端量化位置表校验未通过')
    # Outside the last encoded raw knot the board drops its correction to zero.
    # Leave room for the real motion controller's arrival tolerance on both legs.
    support = min(last * STEP, abs(end))
    # The zero knot has zero correction, including zero-bin jitter on its other side.
    outside = (raw > max_step * STEP) | (raw < -STEP/2)
    steps = math.floor((support - arrival_mm) / STEP + 1e-10)
    if np.any(outside & (ruler <= support)):
        first_outside = float(np.min(ruler[outside & (ruler <= support)]))
        steps = min(steps, math.ceil((first_outside - arrival_mm) / STEP - 1e-10) - 1)
    if steps < 1:
        raise ValueError('去回程共同的单调区间不足以容纳到位容差')
    stop = round(steps * STEP, 4)
    returning = (legs == 'return') & (ruler >= -STEP) & (ruler <= stop)
    if not returning.any() or np.max(ruler[returning]) < stop - STEP:
        raise ValueError('局部板表缺少独立回程验证数据')
    residual = corrected_wire(table, sign * raw[returning]) - sign * ruler[returning]
    table['alignment_range'] = dict(stroke_mm=[start, sign * stop], requested_stroke_mm=[start, end],
                                   return_points=int(returning.sum()), return_error=stats(residual))
    return table


def alignment_stroke(recipe, receipt):
    requested = [recipe['start_mm'], recipe['end_mm']]
    scope = (receipt or {}).get('alignment_range')
    if scope is None:
        return requested
    stroke = scope.get('stroke_mm', []) if isinstance(scope, dict) else []
    if (not is_medium_hall_motor(recipe.get('profile'), recipe.get('motor_size'))
            or receipt.get('verified') is not True or receipt.get('node') != recipe['motor_id']
            or receipt.get('serial') != recipe['serial'] or not isinstance(scope, dict)
            or scope.get('requested_stroke_mm') != requested or not requested[1]
            or not isinstance(stroke, (tuple, list)) or len(stroke) != 2 or stroke[0] != requested[0] or stroke[0] != 0
            or not isinstance(stroke[1], (int, float)) or not 0 < stroke[1] / requested[1] < 1):
        raise ValueError('局部板表的标定行程与本工件不匹配')
    return stroke


def _dual_channel_result(pairs, adc, cfg, profile, settings, sizes):
    if len(adc) != len(pairs):
        raise ValueError('板端位置表回折，缺少同步的双通道原始 ADC，无法重算上位机位置')
    from prod_hall_adc_path import fit_path, position_from_adc, validation_limits
    path = fit_path(pairs, adc, cfg, motor_size=_profile_value(profile, 'motor_size'))
    series, metrics = position_series(pairs, position_from_adc(path, adc))
    series['adc'] = [list(reading) for reading in adc]
    rmse_limit, max_limit = validation_limits(settings, *sizes)
    error = metrics['return_validation']['after']
    if not all(math.isfinite(error[k]) for k in ('rmse_mm', 'max_abs_mm')):
        raise ValueError('回程误差统计含非有限数值')
    if rmse_limit is not None and (error['rmse_mm'] > rmse_limit or error['max_abs_mm'] > max_limit):
        raise ValueError(f"双通道位置回程验证超限。RMSE {error['rmse_mm']:.4f}/{rmse_limit:g} mm，"
                         f"最大误差 {error['max_abs_mm']:.4f}/{max_limit:g} mm，请复核霍尔信号")
    calibration = dict(host_adc_path=path, validation_stroke_mm=[cfg['start_mm'], cfg['end_mm']],
                       model='上位机双通道霍尔位置标定',
                       fit='按去程磁栅位置建立 Sin/Cos 轨迹，回程仅以双通道 ADC 估计位置并与磁栅独立比较')
    issues = []
    for leg in ('outbound', 'return'):
        truth = [p[2] for p in pairs if p[0] == leg]
        if any(min(abs(x-end) for x in truth) > STEP for end in (cfg['start_mm'], cfg['end_mm'])):
            issues.append('同步采样未覆盖端点附近的完整行程：'+leg)
    limits = hall_return_limits(settings, *sizes)
    if issues:
        raise ValueError('双通道位置标定未通过全行程验证。'+'、'.join(issues))
    return dict(**calibration, series=series, metrics=metrics, profile=profile, quality_valid=True,
                limits_configured=all(x is not None for x in limits), notes=[],
                outbound_points=series['direction'].count('outbound'), return_points=series['direction'].count('return'))


def _medium_folded_result(pairs, adc, cfg, profile, settings, sizes):
    from prod_kb_sweep import SWEEP_ARRIVAL_MM
    try:
        table = alignment_prefix_table(pairs, cfg, SWEEP_ARRIVAL_MM)
    except ValueError as exc:
        result = _dual_channel_result(pairs, adc, cfg, profile, settings, sizes)
        result['notes'].append(MISSING_PREFIX_NOTE+str(exc))
        return result
    try:
        result = _dual_channel_result(pairs, adc, cfg, profile, settings, sizes)
    except ValueError:
        # A crossing beyond the retained endpoint need not invalidate the measured prefix.
        # Check the actual two-channel frames within that prefix before accepting it.
        from prod_hall_adc_path import fit_path, position_from_adc
        start, end = table['alignment_range']['stroke_mm']
        sign = 1 if end > start else -1
        usable = [i for i, row in enumerate(pairs) if -STEP <= sign * row[2] <= abs(end)]
        retained = [pairs[i] for i in usable]
        readings = [adc[i] for i in usable]
        path = fit_path(retained, readings, cfg, motor_size=_profile_value(profile, 'motor_size'))
        position_from_adc(path, readings)
        series, metrics = series_for(retained, table)
        return dict(position_lut=table, series=series, metrics=metrics, profile=profile,
                    model='中电机回折前实测区间的一维位置表', fit='去程制表，回程独立验证，有效范围内计算误差',
                    quality_valid=True, limits_configured=False, notes=[],
                    outbound_points=series['direction'].count('outbound'), return_points=series['direction'].count('return'))
    result['alignment_position_lut'] = table
    return result


def make_result(folder, metadata, profile, settings):
    cfg = metadata['config']
    sizes = (cfg.get('motor_size'), cfg.get('source_motor_size'), _profile_value(profile, 'motor_size'))
    if isinstance(profile, dict) and not profile.get('motor_size') and is_medium_hall_motor(*sizes):
        profile = dict(profile, motor_size='中电机')
    adc = []
    pairs = measured_pairs(folder, cfg, float(settings['passive_current_limit_counts']), metadata.get('simulated', False), adc=adc)
    origin = cfg['position_datum']
    if origin >> 16 != TAG >> 16 or not pairs:
        raise ValueError('请在工件起点重算并保存板端霍尔零点后重新采集')
    direction_sign = -1 if float(cfg['end_mm']) < 0 else 1
    enable = 1 if direction_sign < 0 else 2
    partial_allowed = _allows_partial_cycle(profile)

    out_indices = [i for i, p in enumerate(pairs) if p[0] == 'outbound']
    if not out_indices:
        raise ValueError('去程未覆盖同一个板端和磁栅零点，请回到工件零点重新设零')

    out_prog = [direction_sign * pairs[i][1] for i in out_indices]
    peak_pos = int(np.argmax(out_prog))
    peak_prog = out_prog[peak_pos]
    tail_min_prog = min(out_prog[peak_pos:])
    rail_end_fold = partial_allowed and peak_prog - tail_min_prog > 0.05
    medium = is_medium_hall_motor(*sizes)
    if medium and not rail_end_fold:
        # Examine both traversals in ruler order; do not treat a single noisy frame as a fold.
        for leg in ('outbound', 'return'):
            groups = {}
            for direction, raw, truth, _, _ in pairs:
                if direction == leg:
                    index = math.floor(direction_sign * truth / STEP + .5)
                    groups.setdefault(index, []).append(direction_sign * raw)
            medians = np.array([np.median(groups[i]) for i in sorted(groups)])
            if len(medians) and np.any(np.maximum.accumulate(medians) - medians > STEP/2):
                rail_end_fold = True
                break
    try:
        codes, fine_offsets, counts, max_step = _build_outbound_lut(pairs, out_indices, direction_sign, rail_end_fold)
    except _FoldedPosition:
        if medium and len(adc) == len(pairs):
            return _medium_folded_result(pairs, adc, cfg, profile, settings, sizes)
        return _dual_channel_result(pairs, adc, cfg, profile, settings, sizes)

    # Extend edge knot up to the 200-point limit so stroke-end turnaround samples
    # (e.g. raw=-19.85 mm at truth=-19.0 mm) stay inside the LUT rather than dropping to 0.
    max_abs_raw = max((direction_sign * p[1] for p in pairs), default=0.0)
    needed_step = min(FIRMWARE_MAX_POINTS - 1, max(max_step, math.ceil(max_abs_raw * 10.0 - 1e-9)))
    while len(codes) - 1 < needed_step:
        codes.append(codes[-1])
        fine_offsets.append(fine_offsets[-1])
        counts.append(0)

    table = _build_direct_table(
        enable, codes,
        zero_rad=float(cfg['position_zero_rad']),
        datum=origin,
        outbound_counts=counts,
        fine_offset_um=fine_offsets,
    )
    if not valid_table(table):
        raise ValueError('生成的 0.1 mm/码 位置补偿表校验未通过，请检查零点与原始配对')

    series, metrics = series_for(pairs, table)
    raw_arr = np.asarray(series['raw_mm'], dtype=float)
    truth_arr = np.asarray(series['position_mm'], dtype=float)
    legs_arr = np.asarray(series['direction'])
    in_lut_arr = in_table_mask(table, raw_arr)
    inside_arr = np.asarray(series['fit_mask'], dtype=bool)
    wire_est = corrected_wire(table, raw_arr)
    firmware_lut_metrics = {}
    for leg, name in (('outbound', 'outbound'), ('return', 'return_validation')):
        m = legs_arr == leg
        am = m & inside_arr
        if not np.any(am):
            am = m
        firmware_lut_metrics[name] = dict(
            before=stats(raw_arr[m] - truth_arr[m]),
            after=stats(wire_est[am] - truth_arr[am]),
        )
    issues = []
    far_end = cfg['end_mm']
    end_tol = max(STEP, float(cfg.get('step_mm') or STEP))
    for leg in ('outbound', 'return'):
        truth = [p[2] for p in pairs if p[0] == leg]
        if any(min(abs(x-end) for x in truth) > end_tol for end in (cfg['start_mm'], far_end)):
            issues.append('同步采样未覆盖端点附近的完整行程：'+leg)
    out_of_lut = int(np.sum(~in_lut_arr))
    if out_of_lut:
        issues.append(f'有 {out_of_lut} 个采样点超出 200 点（19.9 mm）0x0A 查表范围，曲线与修正后统计已排除表外段')
    limits = hall_return_limits(settings, *sizes)
    for key, limit in zip(('rmse_mm','max_abs_mm'), limits):
        if limit is not None:
            if not math.isfinite(float(limit)) or limit <= 0: raise ValueError('回程验收门限无效')
            if metrics['return_validation']['after'][key] > limit: issues.append('回程验证超过门限 '+key)
    payload = dict(position_lut=table, series=series, metrics=metrics,
                   firmware_lut_metrics=firmware_lut_metrics, profile=profile,
                   model='测试结果采用 0.1 mm 分档 1 um 精细差值线性插值展示；下发 Flash 组 0x0A 采用 0.1 mm/码 int8 编码（每点 1 B）',
                   quality_valid=not issues,
                   limits_configured=all(x is not None for x in limits), notes=issues,
                   outbound_points=series['direction'].count('outbound'), return_points=series['direction'].count('return'),
                   fit='同一工件零点；去程按 0.1 mm 分档保留 1 um 精细差值用于结果展示与回程验证，同时量化为 0.1 mm/码 int8 下发板端 Flash')
    return payload
