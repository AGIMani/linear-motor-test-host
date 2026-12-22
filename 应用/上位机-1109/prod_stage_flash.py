"""Verify the previous experiment's calibration on the connected board before motion."""
from datetime import datetime
import json
from pathlib import Path
import math
import struct

from prod_continue import _core
from prod_calibration import hall_result_profile, hall_return_limits
from prod_fixed_angle import require_fixed_period_k
import prod_cos_lut as cos
from prod_position_lut import (alignment_stroke, ensure_lut_table, recorded_lut_point_limit,
                               recorded_review_options, checked_position_pairs)
from prod_position_protocol import extract_current_comp_groups, valid_elec_lut

POSITION_BLOCKED = '✗ 位置表检查未通过'
STAGE_SOURCES = {'phase_comp': ('phase_hall',), 'phase_hall': ('hall',), 'elec_alignment': ('hall', 'phase_hall'),
                 'thrust_scan': ('elec_alignment',)}
GROUP_KEYS = {'hall': 'position_lut_group10', 'phase_hall': 'current_comp_groups2_5',
              'elec_alignment': 'elec_kb_group9'}


def has_limited_hall(result, recipe):
    scoped = (result.get('position_lut') or {}).get('alignment_range')
    return bool(scoped and hall_result_profile(result, recipe))


def uses_scoped_alignment(task, session):
    if session is None or task not in ('elec_alignment', 'thrust_scan'):
        return False
    records = session.data.get('measurements', {})
    hall = (records.get('hall') or {}).get('result') or {}
    if not has_limited_hall(hall, session.data.get('recipe')):
        return False
    if task == 'elec_alignment':
        return True
    angle = (records.get('elec_alignment') or {}).get('result') or {}
    return bool((angle.get('preflight_flash') or {}).get('alignment_range'))


def board_hall_table(result):
    if (result.get('rail_end_truncation') or {}).get('applied'):
        raise ValueError('当前历史板表只验证了回折前的区间。请重新计算或采集本工件霍尔位置，确认整段行程的标定结果。')
    if not result.get('position_lut'):
        raise ValueError('本工件霍尔记录缺少 0.1 mm 板端位置补偿表')
    if result['position_lut'].get('alignment_range'):
        raise ValueError('回折前的局部板表只适用于匹配工件的实测有效行程')
    return ensure_lut_table(result['position_lut'])


def alignment_hall_table(result, recipe, folder=None, *, simulated=None):
    if not has_limited_hall(result, recipe):
        return board_hall_table(result)
    if not result.get('hall_fitted') or (result.get('recipe') and _core(result['recipe']) != _core(recipe)):
        raise ValueError('霍尔实测数据与本工件规格、节点或行程不匹配')
    point_limit = recorded_lut_point_limit(result)
    size_by_stroke = 'lut_requested_points' in result
    table = ensure_lut_table(result['position_lut'])
    if table['alignment_range']['requested_stroke_mm'] != [recipe['start_mm'], recipe['end_mm']]:
        raise ValueError('保存的局部板表来自不同行程')
    if folder is not None:
        from prod_calibration import analyze_capture
        raw = Path(folder)/'原始数据'
        capture = json.loads((raw/'config.json').read_text('utf-8-sig'))
        if simulated is not None and capture.get('simulated') is not simulated:
            raise ValueError('用于局部板表的原始采集与本工件运行模式不一致')
        fresh = analyze_capture(raw, 'hall', recipe['settings'], lut_point_limit=point_limit,
                                size_by_stroke=size_by_stroke, **recorded_review_options(result))
        replay_table = fresh.get('alignment_position_lut') or fresh.get('position_lut')
        if 'hall_segment_starts' not in result.get('series', {}):
            # Older saved series have no segment boundaries; the raw replay still checks the entire table.
            fresh.get('series', {}).pop('hall_segment_starts', None)
        if (table != replay_table or capture['config']['can_motor_id'] != recipe['motor_id']
                or hall_result_profile(fresh, recipe) != recipe['profile']
                or any(fresh.get(key) != result.get(key) for key in ('series', 'comparison_frame'))):
            raise ValueError('保存的霍尔位置与原始磁栅、板端遥测重放不一致')
    return table


def check_hall_normalization(can, result, **read_options):
    actual, from_flash = can.read_hall_parameters(**read_options)
    expected = [result['profile'][k] for k in ('sin_offset', 'cos_offset', 'sin_amplitude', 'cos_amplitude')]
    if from_flash != 1 or list(actual) != expected:
        raise ValueError('板端组 6 霍尔参数与本轮制表时的实测参数不一致')
    return tuple(actual)


def _verify_lut(can, table, zero, flash, node, *, read_only=False):
    keys = ('schema', 'enable', 'count', 'crc32', 'datum', 'zero_rad')
    info = can.position_info() if flash is None else (zero or dict(
        datum=table['datum'], zero_rad=table['zero_rad'], from_flash=1))
    if (info.get('from_flash') != 1 or info.get('datum') != table['datum']
            or abs(info['zero_rad'] - table['zero_rad']) > 1e-5):
        raise ValueError('板端组 7 霍尔零点与本工件位置查表的零点不一致，请恢复匹配的零点或重新标定。')
    current = can.read_position_table() if flash is None else flash.get(('group10_lut', node), {})
    reused = all(current.get(key) == table[key] for key in ('enable', 'count', 'crc32', 'datum', 'codes'))
    if read_only and (not reused or info.get('zero_rad') != table['zero_rad']
                      or current.get('from_flash') != 1
                      or current.get('zero_rad') != table['zero_rad']):
        raise ValueError('组 7 零点或组 10 位置表与原记录不符，已暂停，未改写板端')
    if not reused:
        if flash is None:
            written = can.save_position_table(table, verify_zero=True)
            if not written.get('verified') or any(written[key] != table[key] for key in ('enable', 'count', 'crc32', 'datum')):
                raise ValueError('板端组 10 与本工件霍尔位置表回读不一致')
        else:
            flash[('group10_lut', node)] = dict(table, wire_bytes=table['count'])
    receipt = {key: table[key] for key in keys}
    return dict(receipt, wire_bytes=table['count'], reused=reused), dict(
        datum=info['datum'], zero_rad=info['zero_rad'], from_flash=1, verified=True)


def _check_kb_inputs(records, zero):
    result = records['elec_alignment']['result']
    previous = result.get('preflight_flash') or {}
    prior_lut = previous.get('position_lut_group10') or {}
    if zero and (prior_lut.get('datum') or result.get('position_datum')):
        if zero.get('datum') != (prior_lut.get('datum') or result['position_datum']):
            raise ValueError('本工件已重新设零，请使用当前零点重新标定电角度。')
    hall = records.get('hall') or {}
    if hall.get('state') == 'completed':
        lut = alignment_hall_table(hall['result'], result.get('recipe') or {})
        if lut.get('alignment_range') != previous.get('alignment_range'):
            raise ValueError('电角度标定有效行程与当前霍尔实测区间不同，请重新标定')
        if lut.get('alignment_range'):
            scope = alignment_stroke(result['recipe'], previous)
            scan = result.get('scan_config') or {}
            if ([scan.get('start_mm'), scan.get('end_mm')] != scope
                    or prior_lut.get('source_started') != hall.get('started')):
                raise ValueError('电角度结果的实际扫描行程或霍尔来源与局部板表不一致')
        expected = prior_lut or dict(datum=result.get('position_datum'), count=result.get('position_lut_count'),
                                     crc32=result.get('position_lut_crc'))
        if (expected.get('count') and any(expected[k] != lut[k] for k in ('datum', 'count', 'crc32'))):
            raise ValueError('本工件的霍尔位置表与电角度标定使用的表不同，请按最新结果重新标定电角度。')
    phase = records.get('phase_hall') or {}
    prior_comp = (previous.get('current_comp_groups2_5') or {}).get('groups')
    if phase.get('state') == 'completed' and prior_comp:
        groups, _ = extract_current_comp_groups(phase['result'])
        if any(list(groups[g]) != prior_comp.get(str(g), prior_comp.get(g)) for g in (2, 3, 4, 5)):
            raise ValueError('本工件的电流补偿与电角度标定使用的参数不同，请按最新结果重新标定电角度。')


def _group9_target(result):
    try:
        k = float(result['best_k_board'])
        b = float(result['best_b_board'])
        candidate = float(result['best_b_deg'])
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        raise ValueError('电角度标定记录缺少有效的最佳候选角度或斜率，请重新标定。') from exc
    if not all(math.isfinite(value) for value in (k, b, candidate)):
        raise ValueError('本工件电角度标定的板端 K/B 无效')
    return struct.unpack('<2f', struct.pack('<2f', k, b))


def _verify_kb(can, result, flash, recipe, limit):
    if (result.get('calibration_schema') != 'kb_b_sweep_v1' or not result.get('measurement_complete')
            or _core(result.get('recipe') or {}) != _core(recipe)):
        raise ValueError('本工件缺少已完成的 Kx+B 电角度标定，请先完成第 3 项。')
    require_fixed_period_k(result)
    expected = _group9_target(result)
    node = recipe['motor_id']
    table = result.get('elec_angle_lut')
    if table is not None and not valid_elec_lut(table):
        raise ValueError('电角度标定保存的可选残差表点数、范围或 CRC 无效')
    if flash is None:
        info = can.position_info()
        if (not result.get('position_datum') or info.get('from_flash') != 1
                or info['datum'] != result['position_datum']
                or (result.get('position_lut_count') and
                    (info['count'], info['crc32']) != (result['position_lut_count'], result['position_lut_crc']))):
            raise ValueError('板端霍尔零点或位置查表已改变，无法使用本工件的电角度 K/B。')
        if table is not None and table['datum'] != info['datum']:
            raise ValueError('电角度残差表使用的霍尔零点与当前板端不一致')
        actual = can.read_elec_kb()
    else:
        actual = flash.get(('group9_kb', node), {})
    preflight = result.get('preflight_flash') or {}
    if preflight.get('alignment_range'):
        board = info if flash is None else flash.get(('group10_lut', node), {})
        saved = preflight['position_lut_group10']
        if any(board.get(k) != saved.get(k) for k in ('enable', 'count', 'crc32')):
            raise ValueError('本工件局部板表的使能、点数或 CRC 已改变')
    def matches(values):
        return (values.get('from_flash') == 1 and
                (values.get('k_rad_per_mm'), values.get('b_rad')) == expected)
    reused = matches(actual)
    if not reused:
        if flash is None:
            can.save_elec_kb(*expected, limit_A=limit)
            actual = can.read_elec_kb()
        else:
            flash[('group9_kb', node)] = dict(k_rad_per_mm=expected[0], b_rad=expected[1], from_flash=1)
            actual = flash[('group9_kb', node)]
        if not matches(actual):
            raise ValueError('组 9 K/B 写入后的独立回读与本工件标定结果不一致')
    lut_receipt = _verify_angle_lut(can, table, flash, node, limit)
    return dict(actual, reused=reused, candidate_b_deg=float(result['best_b_deg']),
                position_datum=result.get('position_datum'), elec_lut=lut_receipt)


def _verify_angle_lut(can, table, flash, node, limit):
    current = can.read_elec_lut() if flash is None else flash.get(('group11_lut', node), {'enabled': False})
    if current.get('kind') == 'position_offset':
        if table is not None:
            raise ValueError('当前组 11 为零点偏置，无法沿用旧版电角度残差表')
        return dict(current, supported=False)
    if table is None:
        if current['enabled']:
            if flash is None:
                can.set_elec_lut_enable_ram(False)
                current = can.read_elec_lut()
            else:
                current = dict(current, enabled=False)
                flash[('group11_lut', node)] = current
            if current['enabled']:
                raise ValueError('第 3 项未使用残差表，板端电角度残差表仍然启用')
        return dict(enabled=False)
    expected = dict(datum=table['datum'], first_index=table['first_index'], count=len(table['delta_01mrad']),
                    crc32=table['crc32'], enabled=True, from_flash=True)
    def matches(candidate):
        return all(candidate.get(key) == value for key, value in expected.items())
    reused = matches(current)
    if not reused:
        if flash is None:
            can.save_elec_lut(table, ram_only=False, limit_A=limit)
            current = can.read_elec_lut()
        else:
            flash[('group11_lut', node)] = expected
            current = flash[('group11_lut', node)]
        if not matches(current):
            raise ValueError('板端组 11 电角度残差表的 CRC、点数、使能或 Flash 来源核对失败')
    return dict(expected, reused=reused)


def verify_stage(task, session, recipe, *, can, simulated_flash, zero_receipt=None, progress=None,
                 read_only_position=False, standalone_hall=False):
    """A successful receipt is bound to the current workpiece, board and source run."""
    progress = {} if progress is None else progress
    simulated = simulated_flash is not None
    if standalone_hall and task != 'phase_hall':
        raise ValueError('单独实验 1 仅允许下发位置表')
    if read_only_position and (task != 'phase_hall' or simulated):
        raise ValueError('只读位置核对仅适用于实机实验 2 续测')
    node = recipe['motor_id']
    if (session is None or session.simulate != simulated or session.data.get('serial') != recipe['serial']
            or (not simulated and can.motor_id != node)):
        raise ValueError('当前工件、实机模式或连接的电机节点与待下发参数不符')
    records = session.data['measurements']
    for source in STAGE_SOURCES[task]:
        rec = records.get(source) or {}
        if (rec.get('state') != 'completed' or not rec.get('result') or not rec.get('started')
                or _core(session.recipe_for(source)) != _core(recipe)):
            raise ValueError('缺少当前工件对应的已完成标定记录，无法核验板端参数')
    common = dict(serial=recipe['serial'], node=node, simulated=simulated)
    limit = float(recipe['settings']['current_zero_limit_A'])
    if not simulated:
        can.disable_and_verify(limit_A=limit)
    receipt = dict(common, verified=True, stage=task)
    if standalone_hall:
        receipt['standalone_hall'] = True
    if task in ('phase_hall', 'elec_alignment'):
        progress['hall'] = None
        hall = records['hall']['result']
        folder = session.folder / records['hall']['folder'] if records['hall'].get('folder') else None
        medium = recipe['profile'] == 'medium'
        # Validate saved pairs on both paths without using the direction,
        # crossing count or cached quality flags as a write interlock.
        if 'series' in hall or hall.get('hall_fitted'):
            try:
                checked_position_pairs(hall.get('series'))
            except ValueError as exc:
                progress['hall'] = (POSITION_BLOCKED, str(exc))
                if medium:
                    progress['cos'] = ('○ 未下发', '组 10 位置表检查未通过')
                raise ValueError(f'{exc}，已暂停，未改写位置表') from exc
        if has_limited_hall(hall, recipe):
            if folder is None:
                raise ValueError('局部组 10 表缺少本工件的原始数据目录')
            table = alignment_hall_table(hall, recipe, folder, simulated=simulated)
            if task == 'elec_alignment':
                receipt.update(alignment_range=table['alignment_range'], profile=recipe['profile'])
        else:
            table = board_hall_table(hall)
        if read_only_position or (standalone_hall and not simulated):
            from prod_board_position import HALL_READ_RETRIES
            try:
                check_hall_normalization(can, hall, retries=HALL_READ_RETRIES)
            except TimeoutError as exc:
                experiment = '实验 1' if standalone_hall else '实验 2'
                raise TimeoutError(f'组 6 回读超时，请核对 CAN 通信后点击{experiment}的“继续”') from exc
        elif not simulated and (medium or table.get('alignment_range')):
            check_hall_normalization(can, hall)
        if medium:
            # Reject unsupported boards before modifying either position table.
            progress['hall'] = ('○ 未下发', '等待组 13 预检查')
            progress['cos'] = None
            target = cos.expected(hall, recipe, simulated, folder)
            if not simulated:
                can.check_cos_support()
            progress['hall'] = None
            progress['cos'] = ('○ 未下发', '等待组 10 核对')
        group10, zero = _verify_lut(can, table, zero_receipt, simulated_flash, node,
                                    read_only=read_only_position)
        if table.get('alignment_range'):
            group10['alignment_range'] = table['alignment_range']
        receipt.update(position_lut_group10=group10, zero_unification=zero)
        progress['hall'] = ('✓ Flash 分段回读一致', f"本工件位置表 {group10['count']} 点，CRC32=0x{group10['crc32']:08X}")
        if medium:
            progress['cos'] = None
            actual = cos.verify_cos(can, target, simulated_flash, node, read_only=read_only_position)
            if read_only_position and (not actual.get('verified') or not actual.get('reused')
                                       or not cos.matches(target, actual)):
                raise ValueError('组 13 与原记录不符，已暂停')
            receipt[cos.KEY] = dict(actual, **common, source_started=records['hall']['started'],
                                    datum=table['datum'], group10_crc32=table['crc32'])
            progress['cos'] = ('✓ COS 整表回读一致', f"31 点，CRC32=0x{actual['crc32']:08X}")
        if read_only_position:
            receipt['position_read_only'] = True
    if task in ('elec_alignment', 'phase_comp'):
        progress['phase_hall'] = None
        phase = records['phase_hall']['result']
        if task == 'phase_comp' and (not records['phase_hall'].get('standalone')
                                     or phase.get('state') != 'completed' or phase.get('stop_errors')):
            raise ValueError('实验 2 单独测量未安全完成，不能下发电流补偿')
        groups, details = extract_current_comp_groups(phase)
        if simulated:
            saved = simulated_flash.get(('groups2_5_comp', node), {})
            old_groups = saved.get('groups', {}) if saved.get('verified') else {}
            expected = {g: list(groups[g]) for g in (2, 3, 4, 5)}
            written = [g for g in expected if expected[g] != old_groups.get(g)]
            comp = dict(groups=expected, details=details, verified=True, reused=not written, written_groups=written)
            simulated_flash[('groups2_5_comp', node)] = comp
        else:
            comp = can.save_current_compensation(phase, limit_A=limit, reuse_matching=True)
            actual = comp.get('groups') or {}
            if (comp.get('verified') is not True or
                    any(list(groups[g]) != actual.get(g, actual.get(str(g))) for g in (2, 3, 4, 5))):
                raise ValueError('组 2～5 电流补偿尚未通过独立回读')
        receipt['current_comp_groups2_5'] = comp
        progress['phase_hall'] = ('✓ Flash 回读一致', '已核对组 2～5 的四组九点电流补偿')
    if task == 'thrust_scan':
        progress['elec_alignment'] = None
        _check_kb_inputs(records, zero_receipt)
        prior = records['elec_alignment']['result'].get('preflight_flash') or {}
        if prior.get('alignment_range'):
            alignment_stroke(recipe, prior)
            if not simulated:
                check_hall_normalization(can, records['hall']['result'])
            receipt.update(alignment_range=prior['alignment_range'], profile=recipe['profile'])
        receipt['elec_kb_group9'] = _verify_kb(can, records['elec_alignment']['result'], simulated_flash, recipe, limit)
    now = datetime.now().isoformat(sep=' ', timespec='microseconds')
    for source in STAGE_SOURCES[task]:
        key = GROUP_KEYS[source]
        receipt[key] = dict(receipt[key], **common, verified=True, timestamp=now, source_started=records[source]['started'])
    if task == 'phase_hall' and 'position_lut_group10' in receipt:
        receipt['position_lut_group10']['before_stage2_at'] = now
    if cos.KEY in receipt:
        receipt[cos.KEY]['timestamp'] = now
    return dict(receipt, timestamp=now)


def save_stage_receipt(session, receipt, *, preserve_hall=False):
    from prod_report import SUMMARY_DIR, save_json
    path = session.folder/SUMMARY_DIR/'参数下发Flash校验.json'
    previous = {}
    if (receipt['stage'] != 'phase_hall' or receipt.get('standalone_hall')) and path.is_file():
        try:
            saved = json.loads(path.read_text('utf-8-sig'))
            if isinstance(saved, dict):
                previous = saved
        except (json.JSONDecodeError, UnicodeDecodeError):
            pass  # Prior evidence is optional. Only store freshly verified groups in this case.
    if receipt.get('standalone_hall'):
        # Keep other stages' original evidence and timestamps in the summary.
        # Never treat them as groups read or authorized by this position check.
        receipt = dict(receipt)
        for source in ('phase_hall', 'elec_alignment'):
            key = GROUP_KEYS[source]
            item = previous.get(key) or {}
            record = session.data['measurements'].get(source) or {}
            if (isinstance(item, dict) and item.get('verified') and item.get('source_started')
                    and record.get('state') == 'completed' and item['source_started'] == record.get('started')
                    and all(item.get(k) == receipt.get(k) for k in ('serial', 'node', 'simulated'))):
                receipt[key] = item
    if receipt['stage'] == 'elec_alignment':
        old = previous.get('position_lut_group10') or {}
        current = receipt['position_lut_group10']
        keys = ('serial', 'node', 'simulated', 'source_started', 'datum', 'count', 'crc32')
        if (old.get('verified') is True and old.get('before_stage2_at')
                and all(old.get(key) == current[key] for key in keys)):
            current['before_stage2_at'] = old['before_stage2_at']
    if receipt['stage'] in ('thrust_scan', 'phase_comp'):
        # Only the saved summary inherits older evidence. Never authorize a new
        # measurement with an inherited receipt or rewrite the old COS proof.
        if receipt['stage'] == 'phase_comp':
            receipt = dict(receipt)
        for source in (('hall', 'phase_hall') if receipt['stage'] == 'thrust_scan' else ('hall', 'elec_alignment')):
            key = GROUP_KEYS[source]
            item = previous.get(key) or {}
            source_record = session.data['measurements'].get(source) or {}
            if (item.get('verified') is True and source_record.get('state') == 'completed'
                    and item.get('source_started') and item['source_started'] == source_record.get('started')
                    and all(item.get(k) == receipt[k] for k in ('serial', 'node', 'simulated'))):
                receipt[key] = item
                if source == 'hall' and 'zero_unification' in previous:
                    receipt['zero_unification'] = previous['zero_unification']
        previous_cos = previous.get(cos.KEY) or {}
        if ((session.data.get('recipe') or {}).get('profile') == 'medium'
                and previous_cos.get('verified') and receipt.get('position_lut_group10')
                and all(previous_cos.get(k) == receipt['position_lut_group10'].get(k)
                        for k in ('serial','node','simulated','source_started','datum'))
                and previous_cos.get('group10_crc32') == receipt['position_lut_group10']['crc32']):
            receipt[cos.KEY] = previous_cos
    if cos.KEY in receipt and not preserve_hall and receipt['stage'] not in ('phase_comp', 'thrust_scan'):
        rec = session.data['measurements']['hall']
        if rec.get('folder'):
            save_json(session.folder/rec['folder']/cos.PROOF, receipt[cos.KEY])
    save_json(path, receipt)

# Observations are independent of the stage gate. A manual read never authorizes motion.
OBSERVATIONS = '板端参数回读记录.json'
DISPLAY_GROUP = {'hall': 'lut', 'phase_hall': 'comp', 'elec_alignment': 'kb'}


def load_flash_observations(folder):
    from prod_report import SUMMARY_DIR
    try:
        data = json.loads((Path(folder)/SUMMARY_DIR/OBSERVATIONS).read_text(encoding='utf-8-sig'))
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def source_readback_matches(info, task, observation):
    record = (info.get('measurements') or {}).get(task) or {}
    recipe = info.get('recipe') or {}
    return (isinstance(observation, dict) and record.get('state') == 'completed'
            and bool(record.get('started')) and observation.get('source_started') == record['started']
            and observation.get('serial') == info.get('serial') and observation.get('node') == recipe.get('motor_id')
            and observation.get('simulated') is bool(info.get('simulated'))
            and all(isinstance(observation.get(k), str) for k in ('timestamp', 'status', 'detail')))


def save_observations(session, values):
    from prod_report import SUMMARY_DIR, save_json
    if not values:
        return
    info = session.data
    saved = load_flash_observations(session.folder)
    when = datetime.now().isoformat(sep=' ', timespec='microseconds')
    for task, (status, detail) in values.items():
        record = info['measurements'].get('hall' if task == 'cos' else task) or {}
        if record.get('state') == 'completed' and record.get('started'):
            saved[DISPLAY_GROUP.get(task, task)] = dict(serial=info['serial'], node=info['recipe']['motor_id'],
                simulated=session.simulate, source_started=record['started'], timestamp=when, status=status, detail=detail)
    save_json(session.folder/SUMMARY_DIR/OBSERVATIONS, saved)


def save_manual_readback(session, snap):
    recipe = session.data['recipe']
    if snap.get('node') != recipe['motor_id'] or bool(snap.get('simulated')) != session.simulate:
        raise ValueError('回读节点或模式与当前工件不一致')
    values = {}
    if recipe.get('profile') == 'medium':
        try:
            target = cos.expected(session.data['measurements']['hall']['result'], recipe, session.simulate)
            actual = snap.get('cos_group13') or {}
            ok = cos.matches(target, actual)
            rec = session.data['measurements']['hall']
            if rec.get('folder') and rec.get('started'):
                from prod_report import save_json
                proof = dict(actual, node=recipe['motor_id'], serial=recipe['serial'], simulated=session.simulate,
                             verified=ok, source_started=rec['started'], timestamp=snap.get('timestamp'),
                             datum=target['datum'], group10_crc32=target['group10_crc32'])
                save_json(session.folder/rec['folder']/cos.PROOF, proof)
                rec['result']['cos_readback'] = proof
            detail = f"31 点，CRC32=0x{target['crc32']:08X}" if ok else '组 13 与本工件不符或板端无有效表'
            values['cos'] = ('✓ 手动回读与本工件一致' if ok else '✗ COS 回读不符', detail)
        except (KeyError, ValueError, TypeError) as exc:
            values['cos'] = ('○ 无可核对的 COS 表', str(exc))
    for task in DISPLAY_GROUP:
        record = session.data['measurements'].get(task) or {}
        if (record.get('state') != 'completed' or not record.get('started') or not record.get('result')
                or _core(session.recipe_for(task)) != _core(recipe)):
            continue
        result = record['result']
        try:
            if task == 'hall':
                table = alignment_hall_table(result, recipe)
                lut, zero = snap['lut_group10'], snap['zero_group7']
                ok = (all(table[k] == lut.get(k) for k in ('enable', 'count', 'crc32', 'codes'))
                      and zero.get('from_flash') == 1 and zero.get('datum') == table['datum']
                      and abs(float(zero['zero_rad']) - table['zero_rad']) <= 1e-5)
                detail = f"本工件位置表 {table['count']} 点，逐点核对，CRC32=0x{table['crc32']:08X}"
                if table.get('alignment_range'):
                    start, end = table['alignment_range']['stroke_mm']
                    detail += f'，局部标定范围 {start:g} 至 {end:g} mm'
            elif task == 'phase_hall':
                groups, _ = extract_current_comp_groups(result)
                current = snap['comp_groups2_5']
                actual = current['groups']
                ok = (current.get('from_flash') == 1 and
                      all(list(groups[g]) == actual.get(g, actual.get(str(g))) for g in (2, 3, 4, 5)))
                detail = '逐项核对本工件组 2～5，每组 9 个值'
            else:
                if result.get('calibration_schema') != 'kb_b_sweep_v1' or not result.get('measurement_complete'):
                    continue
                kb = snap['kb_group9']
                expected = _group9_target(result)
                ok = (kb.get('from_flash') == 1 and (kb['k_rad_per_mm'], kb['b_rad']) == expected)
                detail = f'本工件 K={expected[0]:.6f} rad/mm，B={expected[1]:+.6f} rad'
            status = '✓ 手动回读与本工件一致' if ok else '✗ 手动回读与本工件不一致'
        except (OSError, KeyError, TypeError, ValueError, OverflowError, struct.error) as exc:
            status, detail = '✗ 无法核对本工件参数', str(exc)
        values[task] = status, detail
    save_observations(session, values)
