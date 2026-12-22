"""Production 0.1 mm Hall position table with direct int8 offset codes (0.1 mm/code, 0x20E Group 10)."""
import bisect
import csv
from dataclasses import dataclass
from itertools import pairwise
import json
import math
from pathlib import Path
import re
import struct
import zlib

import numpy as np

from prod_calibration import (PositionNodeError, _profile_value, check_medium_hall_amplitudes,
                              hall_motor_profile, hall_return_limits, is_medium_hall_motor, stats)
from prod_recipes import HALL_MIN_TRAVEL_MM

STEP = 0.1
COS_ENTRY_MM = 14.2
COS_FULL_MM = 15.0
COS_ENTRY_BIN = round(COS_ENTRY_MM / STEP)
MEDIUM_COS_POLICY = 'medium_cos_v1'
ZERO_OFFSET_TOLERANCE_MM = 0.2
# Split zero-crossing diagnostics at half a Hall bin.
# TLM3 transmits float32, so the encoded boundary is 0.050000000745... mm.
ZERO_CROSSING_MM = STEP / 2
_ZERO_BOUND = float(np.float32(ZERO_CROSSING_MM))
MAX_POINTS = 801
FIRMWARE_MAX_POINTS = 220  # Group 10 carries one signed offset byte per point, including zero.
LEGACY_DIRECT_MAX_POINTS = 200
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


def recorded_prefix_uses_medians(result):
    """Only an archived prefix without a center review needs the old cut for CRC replay."""
    table = result.get('alignment_position_lut') or result.get('position_lut') or {}
    return bool(table.get('alignment_range') and 'group10_review' not in result)


def recorded_review_options(result):
    """Replay the original fold and grid policies so saved tables retain their CRC."""
    return dict(legacy_prefix=recorded_prefix_uses_medians(result),
                extend_to_hall='lut_hall_points' in result,
                medium_cos=(result.get('group10_review') or {}).get('policy') == MEDIUM_COS_POLICY)


def _medium_cos_capture(cfg, motor_size=None):
    return (is_medium_hall_motor(cfg.get('motor_size'), cfg.get('source_motor_size'), motor_size)
            and cfg.get('start_mm') == 0 and float(cfg['end_mm']) <= -COS_FULL_MM)


def recorded_lut_point_limit(result):
    """Recover the capacity used for a saved fit so replay reproduces its table and CRC."""
    table = result.get('alignment_position_lut') or result.get('position_lut')
    if 'lut_point_limit' not in result:
        if is_direct_table(table) and len(table.get('codes', ())) <= LEGACY_DIRECT_MAX_POINTS:
            return LEGACY_DIRECT_MAX_POINTS
        return FIRMWARE_MAX_POINTS
    limit = result['lut_point_limit']
    if type(limit) is not int or limit not in (LEGACY_DIRECT_MAX_POINTS, FIRMWARE_MAX_POINTS):
        raise ValueError('保存的位置查表点数上限无效')
    return limit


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


def _pair_segment(folder, cfg, direction, start, end, current_limit, adc, feedback=None, comparison=None):
    # ProductionApp selects the configured bench tools before measurements start.
    from bench_telemetry import passive_current_complete, decode_telemetry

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
        tag = frame[60:]
        extended = comparison is not None and feedback is not None and tag in (b'HLP1', b'HLP2')
        if extended:
            packet = decode_telemetry(frame, allow_missing_passive_current=True)
            raw = packet['hall_raw_position_mm']
        elif len(frame) == 64 and tag == b'TLM3' and frame[20:22] == b'L1':
            raw, = struct.unpack_from('<f', frame, 16)
        else:
            raise ValueError('缺少板端原始霍尔位置标识，请使用配套查表固件重新采集')
        if comparison is not None:
            fmt = tag.decode('ascii')
            if comparison.setdefault('format', fmt) != fmt:
                raise ValueError('复测遥测格式不一致，禁止混用不同来源的位置')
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
        if feedback is not None:
            if extended:
                # All three values share the board mechanical zero. +4 includes
                # an independent host offset and is kept separately for diagnostics.
                board = packet['hall_blended_mm']
                comparison.setdefault('group10_mm', []).append(packet['hall_group10_mm'])
                comparison.setdefault('pos_act_mm', []).append(packet['pos_act'])
            else:
                board, = struct.unpack_from('<f', frame, 4)
            if not math.isfinite(board):
                raise ValueError('位置复测收到非有限的板端实际位置')
            feedback.append(board)
        if adc is not None:
            adc.append((packet['hall_sin_raw'], packet['hall_cos_raw']) if extended
                       else struct.unpack_from('<2H', frame, 44))
        yield (direction, raw, truth, t, int(row['seq']))


def measured_pairs(folder, cfg, current_limit, simulated=False, *, adc=None, current_segments=None, segment_starts=None, feedback=None, comparison=None):
    if simulated:
        if feedback is not None:
            raise ValueError('模拟数据不能作为板端实测位置')
        rows = list(_rows(folder/'position_lut_samples.csv'))
        if adc is not None and all(r.get('sin_raw') and r.get('cos_raw') for r in rows):
            adc.extend((float(r['sin_raw']), float(r['cos_raw'])) for r in rows)
        return [(r['direction'], float(r['raw_mm']), float(r['truth_mm']), float(r['t']), int(r['seq']))
                for r in rows]
    pairs = []
    previous = folder/'previous_capture'
    parts = sorted(previous.glob('segment_*'), key=lambda p: int(p.name.split('_')[-1])) if previous.exists() else []
    committed = list(_rows(folder/'hall_step_points.csv')) if parts else []
    for part in [*parts, folder]:
        local = _read(part/'config.json')
        conf = local['config']
        if any(conf.get(k) != cfg.get(k) for k in ('position_datum', 'position_zero_rad', 'coordinate_sign',
                                                   'scale_reference_mm', 'can_motor_id')):
            raise ValueError('续测原始段的磁栅或板端零点不一致')
        if part == folder and current_segments is not None:
            segments = current_segments
        elif (part/'segments.json').is_file():
            segments = _read(part/'segments.json')
        elif part == folder:
            raise ValueError('缺少连续测量行程记录')
        else:
            continue
        for seg in segments:
            direction = seg['direction']
            start = seg['start_mono_s']
            end = seg.get('continuous_end_mono_s') or seg.get('end_mono_s')
            if part != folder:
                retained = [float(r['end_mono_s']) for r in committed if r['direction'] == direction and
                            int(r.get('capture_segment') or 0) == local.get('capture_segment', 0)]
                if not retained: continue
                end = min(end, max(retained)) if end is not None else max(retained)
            if end is None: raise ValueError('连续测量缺少本次行程的结束时间')
            first = len(pairs)
            pairs.extend(_pair_segment(part, cfg, direction, start, end, current_limit, adc, feedback, comparison))
            if segment_starts is not None and 0 < first < len(pairs):
                if pairs[first-1][0] == direction:
                    segment_starts.add(first)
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


def hall_error_plot_data(result, *, series=None, metrics=None):
    """Use the same retained measurements for both error curves and their statistics."""
    series = (result.get('series') or {}) if series is None else series
    metrics = (result.get('metrics') or {}) if metrics is None else metrics
    table = result.get('alignment_position_lut') or result.get('position_lut') or {}
    scope = table.get('alignment_range')
    if not scope or not series:
        return series, metrics
    lo, hi = sorted(scope['stroke_mm'])
    x, raw, corrected_pos = (np.asarray(series[k], dtype=float) for k in ('position_mm', 'raw_mm', 'corrected_mm'))
    keep = (lo <= x) & (x <= hi) & np.isfinite(raw) & np.isfinite(corrected_pos)
    keep &= np.asarray(series.get('fit_mask', True), dtype=bool)
    indices = np.flatnonzero(keep)
    clipped = {k: [series[k][i] for i in indices] for k in
               ('direction', 'position_mm', 'raw_mm', 'corrected_mm', 'hall_seq') if k in series}
    joined = series.get('joined')
    seq = series.get('hall_seq')
    legs = np.asarray(series['direction'])
    clipped['joined'] = [bool(j and i == indices[j-1] + 1 and legs[i] == legs[i-1]
                              and (joined is None or joined[i])
                              and (seq is None or seq[i] == seq[i-1]+1)) for j, i in enumerate(indices)]
    clipped['fit_mask'] = [True] * len(indices)
    errors = {}
    for leg, key in (('outbound', 'outbound'), ('return', 'return_validation')):
        mask = keep & (legs == leg)
        if mask.any():
            errors[key] = dict(before=stats(raw[mask]-x[mask]), after=stats(corrected_pos[mask]-x[mask]))
    return clipped, errors


def _node_faults(offsets, direction_sign):
    # Check integer micrometre nodes before quantizing to the group 10 wire codes.
    nodes = {i: 100 * i + round(1000 * offset) for i, offset in offsets.items()}
    faults = []
    for i in sorted(nodes, reverse=direction_sign < 0):
        j = i + direction_sign
        if j in nodes and direction_sign * (nodes[j] - nodes[i]) <= 0:
            faults.append((i, j, nodes[i], nodes[j]))
    return faults


def _center_values(pairs, indices, targets, direction_sign, segment_starts, *, ruler=False):
    """Sample one leg at exact centers, then at continuous, forward crossings only."""
    raw, truth, times, seq = map(np.asarray, zip(*(pairs[i][1:] for i in indices)))
    axis, values = (truth, raw) if ruler else (raw, truth)
    travel = direction_sign * axis
    joined = (np.diff(indices) == 1) & (np.diff(seq) == 1) & (np.diff(times) > 0)
    if segment_starts:
        joined &= ~np.isin(indices[1:], list(segment_starts))
    if ruler:
        joined &= np.abs(np.diff(axis)) <= .5

    centers = {}
    for i in targets:
        center = i / 10
        # Raw Hall is float32 on the wire. Ruler positions are interpolated doubles.
        if ruler:
            exact = np.flatnonzero(np.abs(axis - center) <= 1e-9)
        else:
            exact = np.flatnonzero((axis == center) | (axis == float(np.float32(center))))
        if exact.size:
            centers[i] = float(values[exact[0]])
            continue
        target = direction_sign * center
        crossings = np.flatnonzero(joined & (travel[:-1] < target) & (target < travel[1:]))
        if crossings.size:
            left = crossings[0]
            right = left + 1
            weight = (center - axis[left]) / (axis[right] - axis[left])
            centers[i] = float(values[left] + weight * (values[right] - values[left]))
    return centers


def _center_offsets(pairs, indices, targets, direction_sign, segment_starts):
    """Estimate truth minus bin center from outbound frames in acquisition order."""
    centers = _center_values(pairs, indices, targets, direction_sign, segment_starts)
    return {i: value - i / 10 for i, value in centers.items()}


def center_repair_note(indices):
    centers = '、'.join(f'{i / 10:.1f}' for i in indices)
    return f'霍尔档位 {centers} mm 已用中心法重算，整表节点复查通过'


def _outbound_knots(pairs, indices, direction_sign, segment_starts=(), *, medium_review=None):
    buckets = {}
    for idx in indices:
        _, raw, truth, _, _ = pairs[idx]
        # Group 10 begins at zero. Keep reverse samples in the capture, but
        # never invent knots on the other side of its first encoded node.
        if direction_sign * raw < -_ZERO_BOUND:
            continue
        index = 0 if direction_sign * raw < 0 else math.floor(raw * 10 + 0.5)
        buckets.setdefault(index, []).append(truth - raw)
    offsets = {i: float(np.median(values)) for i, values in buckets.items()}
    if 0 not in offsets or abs(offsets[0]) > ZERO_OFFSET_TOLERANCE_MM:
        raise ValueError('去程未覆盖同一个板端和磁栅零点，请回到工件零点重新设零')
    offsets[0] = 0.0
    faults = _node_faults(offsets, direction_sign)
    if not faults:
        return buckets, offsets, []

    if medium_review is not None:
        # Even with ordered ruler medians, two Hall knots can map to the same
        # late ruler position. Discard the ambiguous branch from this fit only.
        # Compare the physical nodes (µm), never the raw Hall bin numbers.
        near_um = min((direction_sign * second for _, _, _, second in faults
                       if direction_sign * second > round(COS_ENTRY_MM * 1000)), default=None)
        if near_um is not None:
            last = max(COS_ENTRY_BIN, (near_um + 50) // 100 - 1)
            if medium_review.last is None or last < medium_review.last:
                medium_review.last = last
                kept = _retained_outbound(pairs, indices, direction_sign, last)
                return _outbound_knots(pairs, kept, direction_sign, segment_starts)

    # Repair the union of the original faulty pairs once. The board zero stays anchored.
    targets = sorted({i for pair in faults for i in pair[:2] if i != 0}, reverse=direction_sign < 0)
    centers = _center_offsets(pairs, indices, targets, direction_sign, segment_starts)
    offsets.update(centers)
    remaining = _node_faults(offsets, direction_sign)
    missing = [i for i in targets if i not in centers]
    if remaining or missing:
        if remaining:
            i, j, first, second = remaining[0]
            stage = '中心法整表复查'
        else:
            i, j, first, second = next(pair for pair in faults if any(k in missing for k in pair[:2]))
            stage = '中位数初检'
        delta = second - first
        kind = '持平' if delta == 0 else '回折'
        change = f'{delta:+d}' if delta else '0'
        reason = (f'{stage}：霍尔位置表节点{kind}，霍尔档位 {i/10:.1f} → {j/10:.1f} mm，'
                  f'节点磁栅坐标 {first/1000:.3f} → {second/1000:.3f} mm，变化 {change} μm')
        if missing:
            labels = '、'.join(f'{k/10:.1f}' for k in missing)
            reason += f'。{labels} mm 档缺少中心实测帧或同段连续跨中心帧，无法完成中心法复查'
        raise PositionNodeError(reason)
    return buckets, offsets, targets


def _outbound_indices(pairs, adc, cfg, motor_size=None):
    indices = [i for i, row in enumerate(pairs) if row[0] == 'outbound']
    if not indices:
        raise ValueError('缺少去程霍尔与磁栅同步采样，请检查采集记录')
    sizes = (cfg.get('motor_size'), cfg.get('source_motor_size'), motor_size)
    if is_medium_hall_motor(*sizes):
        saved = cfg.get('hall_parameters')
        if saved is not None:
            check_medium_hall_amplitudes(saved[2:], *sizes)
        # A partial stroke can legitimately show little variation on one channel.
        # Use only a full outbound stroke, allowing one LUT bin at each endpoint.
        travel = [pairs[i][2] for i in indices]
        if adc and max(travel) - min(travel) >= HALL_MIN_TRAVEL_MM['medium'] - 2*STEP:
            amplitudes = np.ptp(np.asarray(adc, dtype=float)[indices], axis=0) / 2
            check_medium_hall_amplitudes(amplitudes, *sizes)
    return indices


def _terminal_fold(profiles, *, confirmed=False):
    """Find the earliest shared turn near a peak, ignoring dips that recover."""
    stops = []
    for profile in profiles.values():
        if len(profile) < 3:
            continue
        indices = sorted(profile)
        values = np.array([profile[i] for i in indices])
        high = int(np.argmax(values))
        peak = values[high]
        if peak - values[high:].min() > STEP / 2:
            confirmed = True
        turns = np.flatnonzero((np.diff(values) <= 0) & (values[:-1] >= peak - STEP / 2))
        if turns.size:
            stops.append(indices[turns[0]])
    return min(stops) if confirmed and stops else None


@dataclass
class _RulerReview:
    profiles: dict
    initial_last: int | None
    last: int | None
    checked: int
    medium_cos: bool = False

    def note(self):
        if self.medium_cos:
            status = '已用中心法复查通过' if self.checked else '单调性检查通过'
            scope = ('组 10 保留全行程' if self.last is None else
                     f'组 10 仅使用磁栅行程 {self.last/10:.1f} mm 档及以前的有效映射')
            return f'中电机 0～{COS_ENTRY_MM:g} mm {status}，{scope}。末段由组 10 与组 13 融合，保留全程数据'
        if self.last is None:
            return '组 10 全行程中心法复查通过，保留全行程'
        cutoff = f'{self.last/10:.1f} mm'
        if self.initial_last is not None and self.initial_last != self.last:
            cutoff = f'{self.initial_last/10:.1f} → ' + cutoff
        return f'组 10 全行程中心法复查后末端仍有回折，按两程共同有效段制表，磁栅行程截止档 {cutoff}'


def _review_ruler(pairs, sign, segment_starts=(), *, legacy_prefix=False, medium_cos=False):
    """Check both legs. Only the Hall-only region is mandatory for a COS capture."""
    profiles = {}
    corrected = {}
    checked = 0
    end_confirmed = False
    for leg in ('outbound', 'return'):
        indices = [i for i, row in enumerate(pairs) if row[0] == leg]
        groups = {}
        entry_samples = []
        for i in indices:
            _, raw, truth, _, _ = pairs[i]
            k = math.floor(sign * truth * (1 / STEP) + .5)
            if k >= 0:
                groups.setdefault(k, []).append(sign * raw)
                if medium_cos and k == COS_ENTRY_BIN and sign * truth <= COS_ENTRY_MM:
                    entry_samples.append(sign * raw)
        # The 14.2 bin straddles the boundary. Later samples may have turned.
        if entry_samples:
            groups[COS_ENTRY_BIN] = entry_samples
        bins = sorted(groups)
        medians = {k: float(np.median(groups[k])) for k in bins}
        profiles[leg] = medians
        corrected[leg] = medians.copy()
        if legacy_prefix or len(bins) < 3:
            continue
        faults = [(i, j) for i, j in zip(bins, bins[1:])
                  if (not medium_cos or j <= COS_ENTRY_BIN) and medians[j] <= medians[i]]
        if not faults:
            continue
        targets = {sign * k for pair in faults for k in pair}
        checked += len(targets)
        direction = sign if leg == 'outbound' else -sign
        centers = _center_values(pairs, indices, targets, direction, segment_starts, ruler=True)
        # Do not improve a pair with just one side measured, or bridge a capture break.
        missing = {k for pair in faults if any(sign * j not in centers for j in pair) for k in pair}
        for k, raw in centers.items():
            if sign * k not in missing:
                corrected[leg][sign * k] = sign * raw
        if medium_cos:
            continue
        # A small dip alone is inconclusive. If both final centers independently
        # confirm the same reversal, handle it as an end fold, not an interior retry.
        i, j = bins[-2:]
        if (j == i + 1 and medians[j] <= medians[i] and i not in missing and j not in missing
                and corrected[leg][j] <= corrected[leg][i]):
            end_confirmed = True
    if medium_cos:
        # A second branch of the Hall curve would give one raw bin two ruler
        # positions. Limit only the scalar fit, even if the dip later recovers.
        last = min((i for profile in corrected.values() for i, j in pairwise(profile)
                    if i >= COS_ENTRY_BIN and profile[j] <= profile[i]), default=None)
        return _RulerReview(corrected, last, last, checked, medium_cos=True)
    initial = _terminal_fold(profiles)
    # A confirmed drop must fully recover. A smaller residual fold still limits the table.
    last = _terminal_fold(corrected, confirmed=end_confirmed or initial is not None)
    return _RulerReview(corrected, initial, last, checked)


def _group10_fold_bin(pairs, sign, segment_starts=(), *, legacy_prefix=False):
    return _review_ruler(pairs, sign, segment_starts, legacy_prefix=legacy_prefix).last


def _retained_outbound(pairs, outbound, sign, last):
    if last is None:
        return outbound
    # A folded raw reading can re-enter an earlier Hall bin. Cut on the
    # independent ruler and preserve original indices for split-run repairs.
    # A sharp reversal can start inside the last 0.1 mm bin on either leg.
    edge = {'outbound': [], 'return': []}
    bins = []
    for leg, raw, truth, _, _ in pairs:
        index = math.floor(sign * truth * (1 / STEP) + .5)
        bins.append(index)
        if index == last and leg in edge:
            edge[leg].append((sign * truth, sign * raw))
    stop = math.inf
    for points in edge.values():
        if points:
            turn, peak = max(points, key=lambda p: p[1])
            if any(y > turn and peak - x > STEP / 2 for y, x in points):
                stop = min(stop, turn)
    return [i for i in outbound if bins[i] <= last and sign * pairs[i][2] <= stop]


def _check_ruler_order(review):
    """Interior folds must trigger a new pass, never discard the remaining stroke."""
    for leg, profile in review.profiles.items():
        if len(profile) < 3 and review.last is None:
            continue  # Two points suffice for a zero check, not a reversal.
        limit = COS_ENTRY_BIN if review.medium_cos else review.last
        bins = [k for k in profile if limit is None or k <= limit]
        for i, j in zip(bins, bins[1:]):
            first, second = profile[i], profile[j]
            if second > first:
                continue
            # The first two ruler bins can still measure the same board zero knot.
            if (i == 0 and j == 1 and profile.get(2, 0.) > STEP / 2
                    and max(abs(first), abs(second), first - second) < STEP / 2):
                continue
            name = '去程' if leg == 'outbound' else '回程'
            kind = '回折' if second < first else '持平'
            raise PositionNodeError(f'中心法复查后，{name}磁栅行程 {i/10:.1f} 至 {j/10:.1f} mm '
                                    f'的霍尔位置节点{kind}，去回程没有共同的单调板表区间')


def _group10_knots(pairs, outbound, sign, segment_starts, *, legacy_prefix=False, medium_cos=False):
    """Select the usable Hall branch without removing any samples from the capture."""
    review = _review_ruler(pairs, sign, segment_starts, legacy_prefix=legacy_prefix,
                           medium_cos=medium_cos and not legacy_prefix)
    if review.medium_cos:
        _check_ruler_order(review)
        kept = _retained_outbound(pairs, outbound, sign, review.last)
        return review, _outbound_knots(pairs, kept, sign, segment_starts, medium_review=review)
    try:
        knots = _outbound_knots(pairs, outbound, sign, segment_starts)
    except ValueError:
        # A confirmed tail can re-enter even the zero bin. Refit from clean
        # measurements below. Without a residual turn the error is a real failure.
        if review.last is None:
            raise
    if review.last is not None:
        kept = _retained_outbound(pairs, outbound, sign, review.last)
        knots = _outbound_knots(pairs, kept, sign, segment_starts)
    _check_ruler_order(review)
    return review, knots


def check_outbound_nodes(folder, cfg, current_limit, *, segments=None, simulated=False, log=None):
    """Check Group 10 nodes on the common usable stroke, including resumed segments."""
    adc, segment_starts = [], set()
    pairs = measured_pairs(folder, cfg, current_limit, simulated, adc=adc, current_segments=segments,
                           segment_starts=segment_starts)
    outbound = _outbound_indices(pairs, adc, cfg)
    sign = -1 if cfg['end_mm'] < 0 else 1
    review, (_, _, repaired) = _group10_knots(pairs, outbound, sign, segment_starts,
                                             medium_cos=_medium_cos_capture(cfg))
    if log and (review.checked or review.medium_cos):
        log(review.note())
    return repaired


def _stroke_point_count(cfg):
    end = float(cfg['end_mm'])
    if cfg['start_mm'] != 0 or not math.isfinite(end) or end == 0:
        raise ValueError('位置查表需要从工件零点起测的有效行程')
    # Include zero and the first 0.1 mm knot covering a fractional endpoint.
    return 1 + math.ceil(round(abs(end) / STEP, 9))


def _build_outbound_lut(buckets, offsets_mm, direction_sign, point_limit):
    max_step = max(direction_sign * i for i in buckets if 0 <= direction_sign * i < point_limit)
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
        offset = offsets_mm[idx]
        fine_um = round(1000 * offset)
        if not -32768 <= fine_um <= 32767:
            raise ValueError(f'第 {k} 档精细补偿差值 {offset:+.3f} mm 超出 int16 微米范围')
        code = int(round(offset / STEP))
        if not -128 <= code <= 127:
            raise ValueError(f'第 {k} 档补偿差值 {offset:+.3f} mm 超出 int8 0.1 mm/码范围 [-12.8, +12.7] mm')
        codes.append(code)
        fine_offsets.append(fine_um)
        counts.append(len(buckets[idx]))
    return codes, fine_offsets, counts, max_step


def _validate_prefix(legs, ruler, profiles, last, end):
    for leg, profile in profiles.items():
        mask = legs == leg
        indices = [k for k in profile if k <= last]
        if (not indices or indices[0] > 1 or np.min(np.abs(ruler[mask])) > STEP
                or np.min(np.abs(ruler[mask] - abs(end))) > STEP):
            raise ValueError('局部板表缺少去程或回程的行程端点实测')
        if any(j != i + 1 for i, j in zip(indices, indices[1:])):
            raise ValueError('回折前磁栅实测档位不连续，无法确认板端标定区间')


def alignment_prefix_table(pairs, cfg, arrival_mm, *, return_limits=(None, None), segment_starts=(),
                           point_limit=FIRMWARE_MAX_POINTS, size_by_stroke=True, reviewed=None):
    """Fit a Group 10 table only on the common monotone prefix of the two measured legs."""
    if size_by_stroke:
        point_limit = min(point_limit, _stroke_point_count(cfg))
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
    indices = np.flatnonzero(legs == 'outbound')
    review, knots = reviewed or _group10_knots(pairs, indices, sign, segment_starts,
                                              medium_cos=_medium_cos_capture(cfg))
    last = review.last
    if last is None:
        raise ValueError('实测去回程未识别到可截取的末端回折，无法生成局部板表')
    while last >= 1:
        if last != review.last:
            outbound = _retained_outbound(pairs, indices, sign, last)
            knots = _outbound_knots(pairs, outbound, sign, segment_starts)
        buckets, offsets, _ = knots
        _validate_prefix(legs, ruler, review.profiles, last, end)
        codes, fine, counts, max_step = _build_outbound_lut(buckets, offsets, sign, point_limit)
        if np.all(1 + sign * np.diff(codes) >= 0):
            break
        last -= 1
    else:
        raise ValueError('去回程没有共同的单调板表区间')
    table = _build_direct_table(2 if sign > 0 else 1, codes, zero_rad=cfg['position_zero_rad'],
                                datum=cfg['position_datum'], outbound_counts=counts, fine_offset_um=fine)
    if not valid_table(table):
        raise ValueError('保留区间的板端量化位置表校验未通过')
    # Outside the last encoded raw knot the board drops its correction to zero.
    # Leave room for the real motion controller's arrival tolerance on both legs.
    support = min(last * STEP, abs(end))
    # Only crossing the far end can shorten the usable prefix. A reading on
    # the opposite side of zero remains in the independent return validation.
    outside = raw > max_step * STEP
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
    error = stats(residual)
    for key, limit in zip(('rmse_mm', 'max_abs_mm'), return_limits, strict=True):
        if limit is not None:
            if not math.isfinite(float(limit)) or float(limit) <= 0:
                raise ValueError('回程验收门限无效')
            if error[key] > float(limit):
                raise ValueError(f'回折前板表回程验证超过门限 {key}（{error[key]:.4f} mm）')
    table['alignment_range'] = dict(stroke_mm=[start, sign * stop], requested_stroke_mm=[start, end],
                                   return_points=int(returning.sum()), return_error=error)
    return table


def alignment_stroke(recipe, receipt):
    requested = [recipe['start_mm'], recipe['end_mm']]
    scope = (receipt or {}).get('alignment_range')
    if scope is None:
        return requested
    stroke = scope.get('stroke_mm', []) if isinstance(scope, dict) else []
    profile = hall_motor_profile(recipe.get('profile'), recipe.get('motor_size'))
    # Before size was recorded, scoped receipts could only be issued for medium motors.
    if (profile is None or receipt.get('profile', 'medium') != profile
            or receipt.get('verified') is not True or receipt.get('node') != recipe['motor_id']
            or receipt.get('serial') != recipe['serial'] or not isinstance(scope, dict)
            or scope.get('requested_stroke_mm') != requested or not requested[1]
            or not isinstance(stroke, (tuple, list)) or len(stroke) != 2 or stroke[0] != requested[0] or stroke[0] != 0
            or not isinstance(stroke[1], (int, float)) or not 0 < stroke[1] / requested[1] < 1):
        raise ValueError('局部板表的标定行程与本工件不匹配')
    return stroke


def checked_position_pairs(series):
    """Require finite, synchronized Hall and ruler arrays, regardless of direction."""
    if not isinstance(series, dict):
        raise ValueError('缺少原始霍尔与同步磁栅采样')
    try:
        raw = np.asarray(series.get('raw_mm'), dtype=float)
        ruler = np.asarray(series.get('position_mm'), dtype=float)
    except (ValueError, TypeError, OverflowError) as exc:
        raise ValueError('原始霍尔与同步磁栅采样格式无效') from exc
    if (raw.ndim != 1 or raw.shape != ruler.shape or not raw.size
            or not np.isfinite(raw).all() or not np.isfinite(ruler).all()):
        raise ValueError('原始霍尔与同步磁栅采样不完整')
    return raw, ruler


def zero_crossing_notes(series, direction_sign):
    """Describe reversed samples without changing fit quality or write permission."""
    raw, ruler = checked_position_pairs(series)
    reverse = direction_sign * raw < 0
    near = reverse & (np.abs(raw) <= _ZERO_BOUND) & (np.abs(ruler) <= _ZERO_BOUND)
    outside = np.flatnonzero(reverse & ~near)
    notes = []
    if outside.size:
        i = outside[0]
        sources = '、'.join(name for name, value in (('原始霍尔', raw[i]), ('同步磁栅', ruler[i]))
                           if abs(value) > _ZERO_BOUND)
        notes.append(f'有 {outside.size} 帧反向越零超出 ±{ZERO_CROSSING_MM:g} mm，仅作记录。'
                     f'首帧超差项为{sources}（原始霍尔 {raw[i]:+.9f} mm，同步磁栅 {ruler[i]:+.9f} mm）')
    if near.any():
        notes.append(f'零点附近有 {int(near.sum())} 帧轻微越零，原始霍尔和同步磁栅均在 ±{ZERO_CROSSING_MM:g} mm 内，'
                     f'霍尔最大越零量 {np.max(np.abs(raw[near])):.6f} mm，保留原始采样')
    return notes


def _folded_result(pairs, cfg, profile, settings, sizes, segment_starts, point_limit, size_by_stroke, reviewed):
    """只用回折前的单调区间生成组 10。原始全行程保留给组 13 和独立复测。"""
    from prod_kb_sweep import SWEEP_ARRIVAL_MM
    limits = hall_return_limits(settings, *sizes)
    table = alignment_prefix_table(pairs, cfg, SWEEP_ARRIVAL_MM, return_limits=limits,
                                   segment_starts=segment_starts, point_limit=point_limit,
                                   size_by_stroke=size_by_stroke, reviewed=reviewed)
    series, metrics = series_for(pairs, table)
    return dict(position_lut=table, series=series, metrics=metrics, profile=profile,
                model='组 10 回折前的单调区间', fit='去程制表，回程校验组 10 量化码',
                quality_valid=True, limits_configured=all(x is not None for x in limits), notes=[],
                outbound_points=series['direction'].count('outbound'),
                return_points=series['direction'].count('return'))


def _check_cos_entry(table, pairs, outbound, review):
    """A COS estimate alone cannot start the firmware latch on the outbound leg."""
    kept = _retained_outbound(pairs, outbound, -1, review.last)
    raw = np.asarray([pairs[i][1] for i in kept])
    travel = np.asarray([-pairs[i][2] for i in kept])
    # Beyond the last knot the board returns raw Hall. Do not count that jump
    # as a valid entry. The firmware comparison is strict and uses float32.
    g = -corrected_wire(table, raw).astype(np.float32)
    transition = (travel >= COS_ENTRY_MM) & (travel <= COS_FULL_MM)
    crossed = in_table_mask(table, raw) & transition & (g > np.float32(COS_ENTRY_MM))
    if not crossed.any():
        raise PositionNodeError(f'中电机去程 {COS_ENTRY_MM:g}～{COS_FULL_MM:g} mm 内，组 10 表内量化位置未越过 '
                                f'{COS_ENTRY_MM:g} mm，无法确认组 13 能进入融合区')
    return float(travel[np.flatnonzero(crossed)[0]])


def make_result(folder, metadata, profile, settings, *, lut_point_limit=None, size_by_stroke=True,
                legacy_prefix=False, medium_cos=True, extend_to_hall=True):
    point_limit = FIRMWARE_MAX_POINTS if lut_point_limit is None else lut_point_limit
    cfg = metadata['config']
    sizing = dict(lut_point_limit=point_limit)
    if size_by_stroke:
        sizing['lut_requested_points'] = _stroke_point_count(cfg)
    sizes = (cfg.get('motor_size'), cfg.get('source_motor_size'), _profile_value(profile, 'motor_size'))
    if isinstance(profile, dict) and not profile.get('motor_size') and is_medium_hall_motor(*sizes):
        profile = dict(profile, motor_size='中电机')
    adc, segment_starts = [], set()
    pairs = measured_pairs(folder, cfg, float(settings['passive_current_limit_counts']), metadata.get('simulated', False),
                           adc=adc, segment_starts=segment_starts)
    origin = cfg['position_datum']
    if origin >> 16 != TAG >> 16 or not pairs:
        raise ValueError('请在工件起点重算并保存板端霍尔零点后重新采集')
    direction_sign = -1 if float(cfg['end_mm']) < 0 else 1
    enable = 1 if direction_sign < 0 else 2
    out_indices = _outbound_indices(pairs, adc, cfg, _profile_value(profile, 'motor_size'))

    review, knots = _group10_knots(pairs, out_indices, direction_sign, segment_starts,
                                    legacy_prefix=legacy_prefix,
                                    medium_cos=medium_cos and _medium_cos_capture(cfg, sizes[-1]))
    # Group 10 indexes raw Hall, not ruler travel. Both legs determine the
    # required range, but only the outbound samples determine the offsets.
    extend_to_hall = size_by_stroke and extend_to_hall and hall_motor_profile(*sizes) in ('large', 'small')
    if extend_to_hall:
        max_raw = max(direction_sign * p[1] for p in pairs)
        sizing['lut_hall_points'] = 1 + math.ceil(round(max_raw / STEP, 9))

    if not legacy_prefix and (review.medium_cos or review.checked or knots[2]):
        sizing['group10_review'] = dict(initial_fold_bin=review.initial_last, fold_bin=review.last,
                                        checked_bins=review.checked, repaired_hall_bins=knots[2],
                                        note=review.note() if review.medium_cos or review.checked else center_repair_note(knots[2]))

    def check_entry(table):
        if review.medium_cos:
            entry = _check_cos_entry(table, pairs, out_indices, review)
            sizing['group10_review'].update(policy=MEDIUM_COS_POLICY, transition_check_mm=entry)

    if review.last is not None:
        # A folded table stops at the last usable outbound knot, with no tail padding.
        result = _folded_result(pairs, cfg, profile, settings, sizes, segment_starts, point_limit,
                                size_by_stroke and not extend_to_hall, (review, knots))
        check_entry(result['position_lut'])
        if review.medium_cos or review.checked:
            result['fit'] += '。' + review.note()
        result.update(sizing)
        if segment_starts:
            result['series']['hall_segment_starts'] = sorted(segment_starts)
        if size_by_stroke:
            result['notes'].extend(zero_crossing_notes(result['series'], direction_sign))
        return result
    buckets, offsets, repaired = knots
    grid_count = sizing.get('lut_requested_points', point_limit)
    if extend_to_hall:
        grid_count = max(grid_count, min(sizing['lut_hall_points'], point_limit))
    codes, fine_offsets, counts, max_step = _build_outbound_lut(buckets, offsets, direction_sign, grid_count)
    if not size_by_stroke:
        # Reproduce the grid and CRC of results saved before stroke-based sizing.
        max_raw = max(direction_sign * p[1] for p in pairs)
        grid_count = 1 + min(point_limit - 1, max(max_step, math.ceil(max_raw * 10.0 - 1e-9)))
    issues = []
    far_end = cfg['end_mm']
    end_tol = max(STEP, float(cfg.get('step_mm') or STEP))
    for leg in ('outbound', 'return'):
        truth = [p[2] for p in pairs if p[0] == leg]
        if not truth or any(min(abs(x-end) for x in truth) > end_tol for end in (cfg['start_mm'], far_end)):
            issues.append('同步采样未覆盖端点附近的完整行程：'+leg)
    tail = grid_count - len(codes)
    if size_by_stroke and tail and issues:
        # A short Hall range can have a valid endpoint offset only after the ruler reached the stroke.
        raise ValueError('、'.join(issues))
    codes.extend([codes[-1]] * tail)
    fine_offsets.extend([fine_offsets[-1]] * tail)
    counts.extend([0] * tail)

    table = _build_direct_table(
        enable, codes[:point_limit],
        zero_rad=float(cfg['position_zero_rad']),
        datum=origin,
        outbound_counts=counts[:point_limit],
        fine_offset_um=fine_offsets[:point_limit],
    )
    if not valid_table(table):
        raise ValueError('生成的 0.1 mm/码 位置补偿表校验未通过，请检查零点与原始配对')

    check_entry(table)
    local_table = table
    if grid_count > point_limit:
        local_table = dict(enable=enable, step_mm=STEP, count=grid_count, codes=codes,
                           fine_offset_um=fine_offsets, outbound_counts=counts)
    series, metrics = series_for(pairs, local_table)
    raw_arr = np.asarray(series['raw_mm'], dtype=float)
    truth_arr = np.asarray(series['position_mm'], dtype=float)
    legs_arr = np.asarray(series['direction'])
    in_lut_arr = in_table_mask(table, raw_arr)
    wire_est = corrected_wire(table, raw_arr)
    firmware_lut_metrics = {}
    for leg, name in (('outbound', 'outbound'), ('return', 'return_validation')):
        m = legs_arr == leg
        am = m & in_lut_arr
        if not np.any(am):
            if size_by_stroke:
                raise ValueError(f'组 10 有效范围内缺少同步实测：{leg}')
            am = m
        firmware_lut_metrics[name] = dict(
            before=stats(raw_arr[m] - truth_arr[m]),
            after=stats(wire_est[am] - truth_arr[am]),
        )
    notes = []
    if size_by_stroke:
        if tail:
            notes.append(f'末端 {tail} 个霍尔档无去程实测帧，沿用最后一个实测档的补偿值')
        if grid_count > point_limit:
            notes.append(f'本地位置表 {grid_count} 点，组 10 取从零点开始的前 {point_limit} 点，'
                         f'原始霍尔位置 0 至 {knot_raw_mm(table, point_limit - 1):g} mm')
        last_index = table['count'] - 1 if extend_to_hall else grid_count - 1
        past_end = int(np.sum(direction_sign * raw_arr * 10 > last_index))
        if past_end and extend_to_hall and table['count'] == point_limit:
            notes.append(f'组 10 已达 {point_limit} 点上限，制表时有 {past_end} 帧原始霍尔位置超过表尾，'
                         '表外由固件返回原始位置')
        elif past_end:
            notes.append(f'有 {past_end} 个原始霍尔采样点超过设定行程的末档，已从表内修正统计中排除')
    elif (out_of_lut := int(np.sum(~in_lut_arr))):
        last_raw = knot_raw_mm(table, table['count'] - 1)
        issues.append(f"有 {out_of_lut} 个采样点超出本次组 10 位置查表范围（{table['count']} 点，"
                      f"原始霍尔位置 0 至 {last_raw:g} mm），曲线与修正后统计已排除表外段")
    limits = hall_return_limits(settings, *sizes)
    for key, limit in zip(('rmse_mm','max_abs_mm'), limits):
        if limit is not None:
            if not math.isfinite(float(limit)) or limit <= 0: raise ValueError('回程验收门限无效')
            if metrics['return_validation']['after'][key] > limit: issues.append('回程验证超过门限 '+key)
    payload = dict(position_lut=table, **sizing, series=series, metrics=metrics,
                   firmware_lut_metrics=firmware_lut_metrics, profile=profile,
                   model='组 10 位置表，步距 0.1 mm，int8 补偿码',
                   quality_valid=not issues,
                   limits_configured=all(x is not None for x in limits), notes=issues + notes,
                   outbound_points=series['direction'].count('outbound'), return_points=series['direction'].count('return'),
                   fit='同一工件零点，去程制表，回程检查制表数据。实际精度见板端复测')
    if local_table is not table:
        payload['full_position_lut'] = local_table
    if segment_starts:
        payload['series']['hall_segment_starts'] = sorted(segment_starts)
    if review.medium_cos or review.checked:
        payload['fit'] += '。' + review.note()
    if repaired:
        payload['fit'] += '。' + center_repair_note(repaired)
    if size_by_stroke:
        payload['notes'].extend(zero_crossing_notes(series, direction_sign))
    return payload
