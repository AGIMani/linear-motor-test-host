"""组 13 主机端制表、编解码和 CAN FD 分段收发。长度与偏移均为字节。"""
import json
import math
import struct
import time
import zlib
from pathlib import Path

import generate_cos_lut as gen
from prod_calibration import medium_hall_result

WIRE = struct.Struct('<31f')
SEGMENTS = ((0, 56), (56, 56), (112, 12))
KEY = 'position_cos_group13'
PROOF = '位置COS补偿表写板回读.json'


def encode(values):
    """检查真正发送的 float32。固件允许存零，但零表不用于生产补偿。"""
    if (not isinstance(values, (tuple, list)) or len(values) != 31
            or any(type(x) not in (int, float) or not 0 < x <= 4095 for x in values)):
        raise ValueError('组 13 需要 31 个大于 0 且不超过 4095 的有限 COS 码值，含零时固件不启用融合')
    data = WIRE.pack(*values)
    actual = WIRE.unpack(data)
    if actual[0] <= 0 or any(b <= a for a, b in zip(actual, actual[1:])):
        raise ValueError('组 13 的实际 float32 码值必须为正且严格递增')
    return data


def generate(folder, result, recipe, simulated):
    """从本轮导出的原始 ADC 生成。保留原脚本的方向平均、外推和小数位规则。"""
    if recipe.get('profile') != 'medium' or not medium_hall_result(result, recipe):
        raise ValueError('组 13 位置 COS 补偿表仅适用于中电机，请核对工件与采集规格')
    path = Path(folder) / gen.DEFAULT_CSV_NAME
    adc = result['hall_adc']
    lut = result['position_lut']
    if lut.get('enable') != 1 or not 2 <= lut.get('count', 0) <= 200:
        raise ValueError('融合要求组 10 使能为 1，表长 2～200 点')
    if recipe['start_mm'] != 0 or recipe['end_mm'] > -15.0:
        raise ValueError('中电机 COS 标定需要从工件零点向负方向覆盖融合区间')
    column = ('Cos原始counts' if result.get('acquisition_mode') == 'continuous_position_trigger'
              else 'Cos原始均值counts')
    groups = gen.load_hall_csv(path, cos_column=column)
    reference = {}
    for leg, x, c in zip(adc['direction'], adc['position_mm'], adc['cos_raw'], strict=True):
        reference.setdefault(leg, []).append((float(x), float(c)))
    if (set(groups) != {'outbound', 'return'} or set(reference) != set(groups)
            or any(len(g) < 2 or g[0][0] > -15 or g[-1][0] < -14 for g in groups.values())):
        raise ValueError('去回程原始 ADC 未覆盖 14～15 mm 区间，不能生成生产用 COS 表')
    if any(gen._merge_duplicate_positions(reference[k]) != g for k, g in groups.items()):
        raise ValueError('原始 CSV 与当前工件的 ADC 记录不一致')
    values, warnings = gen.build_cos_lut(groups)
    data = encode(values)
    filename, _, _ = gen.write_outputs(path.parent, values, groups, start_mm=14., step_mm=.1,
        motor_serial=recipe['serial'], motor_id=recipe['motor_id'], motor_size=recipe['motor_size'],
        source=path.name, warnings=warnings)
    table = json.loads(filename.read_text(encoding='utf-8'))
    table.update(crc32=zlib.crc32(data), simulated=bool(simulated),
                 group10_crc32=result['position_lut']['crc32'], datum=result['position_lut']['datum'])
    from prod_report import save_json
    save_json(filename, table)
    return table


def expected(result, recipe, simulated, folder=None):
    if result.get('cos_error'):
        raise ValueError('组 13 制表失败。'+result['cos_error'])
    tab = result.get('position_cos_lut') or {}
    lut = result.get('position_lut') or {}
    if (recipe.get('profile') != 'medium' or not medium_hall_result(result, recipe)
            or tab.get('kind') != 'position_cos_lut'
            or tab.get('motor_serial') != recipe['serial'] or tab.get('motor_id') != recipe['motor_id']
            or tab.get('motor_size') != recipe['motor_size'] or tab.get('simulated') is not bool(simulated)
            or (tab.get('format'), tab.get('point_count'), tab.get('start_mm'), tab.get('step_mm')) != (1,31,14.,.1)
            or tab.get('group10_crc32') != lut.get('crc32') or tab.get('datum') != lut.get('datum')
            or lut.get('enable') != 1 or not 2 <= lut.get('count', 0) <= 200):
        raise ValueError('没有与本工件、节点、组 10 和零点匹配的 COS 表，请重新完成实验 1')
    data = encode(tab['values'])
    if zlib.crc32(data) != tab['crc32']:
        raise ValueError('组 13 本地 CRC32 不一致')
    if folder is not None:
        path = Path(folder)
        if json.loads((path/gen.DEFAULT_OUTPUT_JSON).read_text(encoding='utf-8-sig')) != tab:
            raise ValueError('组 13 文件与本轮标定记录不同，禁止下发')
        groups = gen.load_hall_csv(path/gen.DEFAULT_CSV_NAME, cos_column=(
            'Cos原始counts' if result.get('acquisition_mode') == 'continuous_position_trigger' else 'Cos原始均值counts'))
        if set(groups) != {'outbound','return'} or encode(gen.build_cos_lut(groups)[0]) != data:
            raise ValueError('组 13 与本轮去回程 ADC 重新制表结果不一致')
    return tab


def query(exchange, token):
    try:
        reply = exchange(0x13, 13, token=token, accepted=(0,7))
    except TimeoutError as exc:
        raise TimeoutError('组 13 查询无应答，请检查 CAN 和统一测试固件是否支持 0x20E 组 13') from exc
    length, status, crc, version, motor = struct.unpack_from('<H B I B B', reply, 5)
    if version != 1 or motor not in (0, 1, 2) or length != (0 if status == 7 else 124) or (not length and crc):
        raise ValueError('组 13 查询返回的版本、型号、长度或空表 CRC 异常')
    return dict(version=version, motor=motor, wire_bytes=length, crc32=crc, present=bool(length))


def read_table(exchange, token):
    info = query(exchange, token)
    if info['motor'] != 1:
        raise ValueError('板端型号与中电机不符，已停止组 13 读写')
    if not info['present']:
        return dict(info, count=0, values=[], usable=False)
    data = bytearray()
    for offset, n in SEGMENTS:
        r = exchange(0x14, 13, token=token, b5=offset, b7=n)
        if struct.unpack_from('<H', r, 5)[0] != offset:
            raise ValueError('组 13 回读偏移不匹配')
        data.extend(r[8:8+n])
    if zlib.crc32(data) != info['crc32']:
        raise ValueError('组 13 回读数据与板端 CRC32 不符')
    values = list(WIRE.unpack(data))
    if not all(math.isfinite(x) and 0 <= x <= 4095 for x in values):
        raise ValueError('组 13 回读码值无效')
    usable = values[0] > 0 and all(b > a for a,b in zip(values, values[1:]))
    return dict(info, count=31, values=values, usable=usable)


def matches(table, readback):
    return bool(readback and readback.get('present') and readback.get('usable')
                and readback.get('motor') == 1 and readback.get('version') == 1
                and readback.get('wire_bytes') == 124 and readback.get('count') == 31
                and readback.get('crc32') == table['crc32']
                and encode(readback['values']) == encode(table['values']))


def ensure_table(exchange, token, table, *, read_only=False):
    data = encode(table['values'])
    crc = zlib.crc32(data)
    if crc != table['crc32']:
        raise ValueError('组 13 下发前 CRC32 校验失败')
    original = read_table(exchange, token)
    if matches(table, original):
        return dict(original, verified=True, reused=True)
    if read_only:
        raise ValueError('组 13 已变化或没有有效表，复测终止')
    last = time.monotonic()
    def request(op, offset, body=b'', n=0):
        nonlocal last
        if time.monotonic()-last >= 10:
            raise TimeoutError('组 13 分段会话已超时')
        r = exchange(op, 13, body, token=token, b5=offset, b7=n)
        last = time.monotonic()
        if struct.unpack_from('<H', r, 5)[0] != offset:
            raise ValueError(f'组 13 操作 0x{op:02X} 回显不匹配')
    request(0x10, WIRE.size)
    for offset, n in SEGMENTS:
        request(0x11, offset, data[offset:offset+n].ljust(56, b'\0'), n)
    timed_out = False
    try:
        request(0x12, 0, struct.pack('<I', crc))
    except TimeoutError:
        timed_out = True  # A lost commit ACK does not authorize a second Flash write.
    actual = read_table(exchange, (token % 255) + 1)
    if not matches(table, actual):
        raise ValueError('组 13 保存后 124 字节与本工件 COS 表不一致')
    return dict(actual, verified=True, reused=False, save_ack_timeout=timed_out)


def verify_cos(can, table, simulated_flash, node, *, read_only=False):
    if simulated_flash is None:
        return can.ensure_cos_table(table, read_only=read_only)
    key = ('group13_cos', node)
    saved = simulated_flash.get(key)
    same = matches(table, saved)
    if not same and read_only:
        raise ValueError('模拟组 13 回读不一致')
    if not same:
        saved = dict(usable=True, version=1, motor=1, wire_bytes=124, crc32=table['crc32'],
                     present=True, count=31, values=list(WIRE.unpack(encode(table['values']))))
        simulated_flash[key] = saved
    if not matches(table, saved):
        raise ValueError('模拟组 13 CRC32 不一致')
    return dict(saved, verified=True, reused=same)


def restore_proof(folder, result, record, recipe, simulated):
    # A hand read can legitimately report no table or a different CRC.
    result.pop('cos_readback', None)
    if recipe.get('profile') != 'medium' or not medium_hall_result(result, recipe):
        return
    try:
        proof = json.loads((Path(folder)/PROOF).read_text(encoding='utf-8-sig'))
        if (isinstance(proof, dict) and proof.get('source_started') == record.get('started')
                and proof.get('serial') == recipe['serial'] and proof.get('node') == recipe['motor_id']
                and proof.get('simulated') is bool(simulated)
                and proof.get('group10_crc32') == result['position_lut']['crc32']
                and proof.get('datum') == result['position_lut']['datum']):
            values = proof.get('values') or []
            if values:
                if (not all(math.isfinite(v) and 0 <= v <= 4095 for v in values)
                        or zlib.crc32(WIRE.pack(*values)) != proof['crc32']):
                    return
            result['cos_readback'] = proof
    except (KeyError, TypeError, ValueError, OSError, struct.error, OverflowError):
        return
