"""实验 2 续测只复用同一轮的位置实测，不复用旧的运行许可。"""
import json
import math

import prod_board_position as board
from prod_motion_origin import within_zero_tolerance


def phase_comp_source(record):
    """Bind an unfinished Flash check to its capture and all 36 board values."""
    from prod_position_protocol import extract_current_comp_groups
    groups, _ = extract_current_comp_groups(record['result'])
    return dict(started=record['started'], groups=[list(groups[g]) for g in (2, 3, 4, 5)])


def hall_source(hall):
    """Identify the exact calibration used to start a new current/Hall scan."""
    result = hall.get('result') or {}
    profile = result.get('profile')
    if not isinstance(profile, dict):
        profile = {}
    return dict(board.identity(result), started=hall.get('started'),
                hall_parameters=[profile.get(k) for k in
                                 ('sin_offset', 'cos_offset', 'sin_amplitude', 'cos_amplitude')])


def pending_handoff(session, saved):
    """A crash may leave the flow file one save behind the workpiece record."""
    records = session.data['measurements']
    hall = records.get('hall') or {}
    source = hall_source(hall)
    if (hall.get('state') != 'completed' or not source['started']
            or saved.get('hall_source', source) != source):
        raise ValueError('实验 1 记录与暂停时的制表记录不符，请核对原工件')
    phase = records.get('phase_hall') or {}
    # Workpiece.start saves the binding before the first attempt. An older
    # category is left alone until the existing archive/replace confirmation.
    return phase.get('hall_source') != source


def position_readback_done(session):
    """Only restrict writes. This evidence alone can never authorize a measurement."""
    hall = session.data['measurements'].get('hall') or {}
    result = hall.get('result') or {}
    if board.CHECK in result or 'board_check_error' in result:
        return True
    # Power can fail after the table readback and before the validation is saved.
    from prod_report import SUMMARY_DIR
    path = session.folder / SUMMARY_DIR / '参数下发Flash校验.json'
    if not path.exists():
        return False
    saved = json.loads(path.read_text('utf-8-sig'))
    lut = saved.get('position_lut_group10') or {}
    return bool(lut.get('verified') and lut.get('source_started')
                and lut['source_started'] == hall.get('started'))


def phase_origin_task(session, task):
    """Find the expected reference even if Restore is clicked before Continue."""
    if task not in (None, 'hall', 'phase_hall'):
        return None
    records = session.data['measurements']
    phase = records.get('phase_hall') or {}
    path = session.folder / '流程状态.json'
    if path.is_file():
        saved = json.loads(path.read_text('utf-8-sig'))
        if (saved.get('current') == saved.get('single_task') == 'hall'
                and saved.get('single_hall_pending') and saved.get('simulated') is False):
            return 'hall'
        if (saved.get('current') == saved.get('single_task') == 'phase_hall'
                and saved.get('single_phase_pending') and saved.get('simulated') is False):
            return 'phase_hall'
        if (saved.get('current') == 'phase_hall' and not saved.get('single_task')
                and saved.get('simulated') is False):
            if saved.get('remeasure_pending') == 'phase_hall' and pending_handoff(session, saved):
                return 'hall'
            return 'phase_hall' if phase else 'hall'
    if (task != 'hall' and not phase.get('standalone')
            and phase.get('state') in ('running', 'failed', 'stopped')):
        return 'phase_hall'
    return None


def check_phase_source(session):
    """Never append captured positions to a replacement experiment 1."""
    records = session.data['measurements']
    hall, phase = records['hall'], records['phase_hall']
    if phase.get('standalone') or session.origin_for('hall') != session.origin_for('phase_hall'):
        raise ValueError('实验 2 断点与实验 1 的来源或工件零点不同，已暂停')
    source = hall_source(hall)
    zero = phase.get('position_datum') or {}
    if zero and zero.get('datum') != source['datum']:
        raise ValueError('实验 2 断点的板端零点与本轮组 10 不符')
    if 'hall_source' in phase:
        if phase['hall_source'] != source:
            raise ValueError('实验 1 已更换，不能将旧实验 2 断点与新位置表混用')
    else:
        # Pre-upgrade checkpoints have no binding. Check their chronology
        # and saved datum as well as the live origin and Flash checks.
        if (not phase.get('started') or not hall.get('started') or phase['started'] < hall['started']):
            raise ValueError('无法确认实验 2 断点属于本轮制表，已暂停')


def check_origin(session, recipe, bench):
    """Check the same live coordinate frame required by a full validation pass."""
    rec = session.data['measurements']['hall']
    folder = session.folder / rec['folder']
    data = json.loads((folder/'原始数据'/'config.json').read_text('utf-8-sig'))
    cfg = data['config']
    origin = dict(reference_mm=bench.reference_mm, axis_sign=bench.axis_sign)
    lut = rec['result']['position_lut']
    proof = getattr(bench, 'position_datum', None) or {}
    if getattr(bench.service, 'stop_unconfirmed', False):
        raise ValueError('台架停止状态尚未确认，已暂停')
    if (data.get('simulated') is not False or session.origin_for('hall') != origin
            or cfg['scale_reference_mm'] != origin['reference_mm'] or cfg['coordinate_sign'] != origin['axis_sign']
            or cfg['can_motor_id'] != recipe['motor_id'] or proof.get('node') != recipe['motor_id']
            or any(proof.get(k) != v for k, v in origin.items())
            or not within_zero_tolerance(proof.get('adc_rebase_at_mm', 0.))
            or (cfg['start_mm'], cfg['end_mm']) != (recipe['start_mm'], recipe['end_mm'])
            or cfg['position_datum'] != lut['datum'] or cfg['position_zero_rad'] != lut['zero_rad']
            or proof.get('datum') != lut['datum'] or proof.get('zero_rad') != lut['zero_rad']):
        raise ValueError('当前工件零点、方向、节点或行程与制表记录不符，请恢复记录零点后再继续')


def passed_validation(record, recipe):
    """Use the saved frame series, never the green status or an old receipt alone."""
    result = record['result']
    if result.get('board_check_error') or not result.get(board.CHECK):
        return False
    v = board.measurement(result)
    if (not v or v.get('source_started') != record.get('started')
            or v.get('serial') != recipe['serial'] or v.get('node') != recipe['motor_id']
            or v.get('stroke') != [recipe['start_mm'], recipe['end_mm']]):
        raise ValueError('已保存的复测与本轮工件、行程、零点或位置表不符，已暂停')
    if v.get('effect_observed') is not True:
        return False
    series = v['series']
    count = v['metrics']['all']['count']
    keys = ('direction', 'position_mm', 'raw_mm', 'corrected_mm', 'hall_seq', 'hall_mono_s', 'joined')
    if not count or any(len(series.get(k) or ()) != count for k in keys):
        raise ValueError('已保存的全行程复测帧数不完整，无法复用')
    legs = {'outbound': [], 'return': []}
    medium = recipe['profile'] == 'medium'
    changed = False
    for leg, pos, raw, actual in zip(*(series[k] for k in keys[:4]), strict=True):
        if leg not in legs or not all(math.isfinite(x) for x in (pos, raw, actual)):
            raise ValueError('已保存的复测帧方向或位置无效')
        legs[leg].append(pos)
        if (not medium or pos <= -15.) and abs(raw-actual) > 1e-5:
            changed = True
    for leg, xs in legs.items():
        xs.sort()
        if (len(xs) < 2 or len(xs) != v['metrics'][leg]['count']
                or any(min(abs(x-edge) for x in xs) > .100001 for edge in v['stroke'])
                or any(b-a > .5 for a,b in zip(xs,xs[1:]))
                or (medium and not (any(-15. < x <= -14.2 for x in xs) and xs[0] <= -15.))):
            raise ValueError('已保存的复测未完整覆盖去回程，请核对实测记录')
    return changed
