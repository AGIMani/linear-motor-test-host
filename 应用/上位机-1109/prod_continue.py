"""Read-only checks for continuing one production node from saved workpiece data.

This module never saves, repairs checkpoints, starts hardware or reconstructs a
live calibration confirmation.  The caller must still check the live origin,
firmware and Flash values before dispatching the existing measurement workers.
"""
from __future__ import annotations

import copy
import csv
import json
import math
from pathlib import Path

from prod_report import category_names
from prod_sequence import AUTO_TASKS, ORDER, result_ready


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _path(root, relative, *, required=True):
    root = Path(root).resolve()
    path = (root / relative).resolve()
    if path == root or not path.is_relative_to(root):
        raise ValueError('记录目录超出当前工件范围')
    if required and (not path.is_file() or not path.stat().st_size):
        raise ValueError('记录文件缺失或为空：' + str(relative))
    return path


def _json(root, relative):
    try:
        value = json.loads(_path(root, relative).read_text(encoding='utf-8-sig'))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError('无法读取记录：' + str(relative)) from exc
    if not isinstance(value, dict):
        raise ValueError('记录格式无效：' + str(relative))
    return value


def _rows(root, relative):
    try:
        with _path(root, relative).open(encoding='utf-8-sig', newline='') as stream:
            rows = list(csv.DictReader(stream))
    except (OSError, csv.Error) as exc:
        raise ValueError('无法读取测点：' + str(relative)) from exc
    if not rows:
        raise ValueError('测点为空：' + str(relative))
    return rows


def _core(recipe):
    keys = ('serial', 'profile', 'motor_id', 'start_mm', 'end_mm')
    if not isinstance(recipe, dict) or any(key not in recipe for key in keys):
        raise ValueError('工件参数不完整')
    if (not isinstance(recipe['serial'], str) or not recipe['serial'].strip()
            or recipe['profile'] not in ('small', 'medium', 'large')
            or not all(_finite(recipe[key]) for key in keys[2:])):
        raise ValueError('工件参数无效')
    return tuple(recipe[key] for key in keys)


def recipe_changes(saved, current):
    """Describe core changes without changing either capture's parameters."""
    _core(saved); _core(current)
    profiles = {'small': '小电机', 'medium': '中电机', 'large': '大电机'}
    changes = []
    if saved['profile'] != current['profile']:
        changes.append(f"电机规格：原 {profiles[saved['profile']]}；当前 {profiles[current['profile']]}")
    if saved['motor_id'] != current['motor_id']:
        changes.append(f"Motor ID：原 {saved['motor_id']:g}；当前 {current['motor_id']:g}")
    if any(saved[key] != current[key] for key in ('start_mm', 'end_mm')):
        changes.append(f"行程：原 {saved['start_mm']:g}～{saved['end_mm']:g} mm；"
                       f"当前 {current['start_mm']:g}～{current['end_mm']:g} mm")
    return changes


def _validate_record_owner(session, recipe, simulated):
    if session.simulate != simulated:
        current = '模拟模式' if simulated else '实机模式'
        saved = '模拟模式' if session.simulate else '实机模式'
        raise ValueError(f'运行模式不一致：当前为{current}，记录为{saved}。请用对应模式打开记录，不能混用。')
    if session.data.get('serial') != recipe['serial']:
        raise ValueError(f"工件编号不一致：记录为 {session.data.get('serial')!r}，当前为 {recipe['serial']!r}。"
                         '请恢复对应编号的记录，或使用新编号新测。')
    saved = session.data.get('recipe')
    _core(saved)
    if saved['serial'] != recipe['serial']:
        raise ValueError('记录内的工件编号与采集参数编号不一致，请先核对记录')


def _capture_recipe(recipe, *, include_force_speed=True):
    recipe = copy.deepcopy(recipe)
    settings = recipe.get('settings', {})
    if not isinstance(settings, dict):
        raise ValueError('采样参数格式无效')
    # This comparison is for origin, firmware confirmation and thrust records.
    # Hall continuation separately checks its starting endpoint in load_resume.
    from prod_dynamic_route import KEY
    settings.pop(KEY, None)
    if not include_force_speed:
        settings.pop('dynamic_force_speed_mm_s', None)
    for key in list(settings):
        if (key.endswith('_auto_zero_reference_by_motor') or
                key in ('auto_zero_reference_requires_confirmation', 'auto_zero_confirmed_nodes')):
            settings.pop(key)
    return recipe


def same_recipe(saved, current, *, include_force_speed=True):
    """Compare capture settings while ignoring UI-only automatic-zero preferences."""
    return (isinstance(saved, dict) and isinstance(current, dict)
            and _capture_recipe(saved, include_force_speed=include_force_speed)
                == _capture_recipe(current, include_force_speed=include_force_speed))


def same_origin_recipe(saved, current):
    """The 0.03 -> 0.05 arrival change does not change a workpiece zero.

    Only origin restoration uses this exception; capture/resume matching stays
    strict, and no saved measurement parameters are rewritten.
    """
    if same_recipe(saved, current, include_force_speed=False):
        return True
    if not isinstance(saved, dict) or not isinstance(current, dict):
        return False
    before, after = saved.get('settings', {}), current.get('settings', {})
    if not isinstance(before, dict) or not isinstance(after, dict):
        return False
    if (before.get('hall_arrival_mm') != .03 or after.get('hall_arrival_mm') != .05
            or before.get('hall_acquisition_mode') != 'continuous_position_trigger'
            or after.get('hall_acquisition_mode') != 'continuous_position_trigger'):
        return False
    adjusted = copy.deepcopy(saved)
    adjusted['settings']['hall_arrival_mm'] = .05
    return same_recipe(adjusted, current, include_force_speed=False)


def _folder(session, task, record):
    relative = record.get('folder')
    if not isinstance(relative, str) or not relative:
        raise ValueError('实验记录缺少目录：' + task)
    root = Path(session.folder).resolve()
    folder = _path(root, relative, required=False)
    if folder.parent != root or not folder.is_dir():
        raise ValueError('实验目录无效：' + task)
    if session.layout == 2 and relative not in category_names(task):
        raise ValueError('实验目录与当前记录结构不一致：' + task)
    return folder


def _origin(session, task):
    origin = session.origin_for(task)
    if (not isinstance(origin, dict) or not _finite(origin.get('reference_mm'))
            or origin.get('axis_sign') not in (-1, 1)):
        raise ValueError('断点缺少有效工件零点：' + task)
    return origin


def _phase_checkpoint(folder, recipe, origin, simulated):
    """Unlike begin(), PhaseHallCheckpoint.__init__(resume=True) is read-only."""
    from prod_phase_checkpoint import PhaseHallCheckpoint
    from prod_phase_hall import phase_hall_positions
    if (folder/'电流霍尔断点.json').exists():
        document = _json(folder, '电流霍尔断点.json')
        context = document.get('context', {})
        config, meta = context.get('config', {}), context.get('meta', {})
        saved_origin = context.get('origin', {})
    else:
        if simulated:
            raise ValueError('旧模拟电流霍尔记录没有完整断点，请重新开始')
        document = _json(folder, 'config.json')
        _path(folder, 'points.csv')
        config, meta = document.get('config', {}), dict(profile=recipe['profile'])
        saved_origin = dict(origin, mechanics=(document.get('position_bench') or {}).get('mechanics'))
        context = dict(simulated=False)
    if (context.get('simulated') is not simulated or config.get('node') != recipe['motor_id']
            or meta.get('profile') != recipe['profile']
            or config.get('positions_mm') != phase_hall_positions(recipe['profile'], recipe['end_mm'])
            or any(saved_origin.get(key) != value for key, value in origin.items())):
        raise ValueError('电流霍尔断点的工件、节点或零点不一致')
    try:
        return PhaseHallCheckpoint(folder, config, meta, saved_origin, simulated, resume=True)
    except (KeyError, TypeError, IndexError) as exc:
        raise ValueError('电流霍尔断点格式损坏') from exc


def _phase_completed(folder, result, recipe, origin, simulated):
    from prod_phase_hall import phase_hall_positions
    from prod_phase_checkpoint import read_points
    if result.get('state') != 'completed':
        raise ValueError('电流对霍尔影响尚未完成')
    for name in ('points.csv', 'current_vs_hall_all.png', 'current_vs_hall_all.svg',
                 'linear_fits.csv', 'linear_fits.json'):
        _path(folder, name)
    _json_list = json.loads((folder/'linear_fits.json').read_text(encoding='utf-8-sig'))
    if not isinstance(_json_list, (dict, list)) or not _json_list:
        raise ValueError('电流霍尔拟合结果缺失')
    rows = read_points(folder/'points.csv')
    positions = phase_hall_positions(recipe['profile'], recipe['end_mm'])
    if (not rows or result.get('points') != len(rows) or result.get('positions') != len(positions)):
        raise ValueError('电流霍尔结果与实际测点数量不一致')
    for index, target in enumerate(positions, 1):
        selected = [row for row in rows if row.get('position_index') == index]
        if not selected or {row.get('phase') for row in selected} != {'A', 'B'}:
            raise ValueError('电流霍尔缺少完整位置或两相测点')
        for row in selected:
            if (row.get('target_position_mm') != target or row.get('ccr_confirmed') is not True
                    or not all(_finite(row.get(key)) for key in ('measured_A', 'hall_sin', 'hall_cos', 'position_mm'))):
                raise ValueError('电流霍尔测点包含无效数值或位置')
    if {row.get('position_index') for row in rows} != set(range(1, len(positions)+1)):
        raise ValueError('电流霍尔测点位置序号异常')
    checkpoint = _phase_checkpoint(folder, recipe, origin, simulated)
    if checkpoint.next_position != len(positions)+1 or len(checkpoint.rows) != len(rows):
        raise ValueError('电流霍尔断点未完成全部位置')
    keys = ('position_index', 'target_position_mm', 'phase', 'leg', 'measured_A', 'hall_sin', 'hall_cos')
    if any(any(a.get(key) != b.get(key) for key in keys) for a, b in zip(checkpoint.rows, rows)):
        raise ValueError('电流霍尔导出测点与断点不一致')


def _completed(session, task, record, recipe, simulated):
    folder = _folder(session, task, record)
    result = _json(folder, '结果.json')
    if task in ('elec_alignment', 'thrust_scan'):
        ready, reason = result_ready(task, result, folder)
        if not ready:
            raise ValueError(reason)
    elif task in ('hall', 'thrust'):
        ready, reason = result_ready(task, result, folder)
        if not ready:
            raise ValueError(reason)
        from prod_calibration import hall_table_filename
        names = ([hall_table_filename(result), '位置误差.csv', '霍尔两路原始ADC.csv'] if task == 'hall' else
                 ['八位置推力系数.csv', '八位置电流档位.csv']+[f'位置{i}/曲线.png' for i in range(1, 9)])
        for name in names+['测量曲线.png', '测量曲线.svg']:
            _path(folder, name)
    elif task == 'phase_hall':
        _phase_completed(folder, result, recipe, _origin(session, task), simulated)
    return folder


def _alignment_ended(session, record):
    folder = _folder(session, 'elec_alignment', record)
    latest = record.get('latest_round')
    if not isinstance(latest, str) or not latest:
        return False
    root = _path(folder, latest, required=False)
    if root.parent != folder or not root.is_dir():
        raise ValueError('电角度轮次目录无效')
    status = _json(root, '轮次状态.json')
    if status.get('state') != 'ended':
        return False
    rows = _rows(root, 'points.csv')
    for row in rows:
        try:
            valid = all(math.isfinite(float(row[key])) for key in
                        ('scale_relative_mm', 'theta_i_unwrapped_deg'))
        except (KeyError, ValueError, TypeError):
            valid = False
        if not valid:
            raise ValueError('已结束的电角度轮次含无效测点')
    return True


def _hall_resume(session, folder, recipe, simulated):
    from prod_workflow import check_hall_node_resume, hall_node_attempt, pending_hall_node_retry
    check_hall_node_resume(folder)
    from prod_hall_setup import validate_params
    from prod_dynamic_resume import load_resume
    from prod_force_sweep import PLAN, resume_source, pass_recipe
    if (folder/PLAN).is_file():
        source = resume_source(folder)
        if source is None:
            return None  # No committed point yet; run the normal Flash and origin checks.
        folder, speed = source
        recipe = pass_recipe(recipe, speed)
    elif (folder/'测试配置.json').is_file():
        speeds, retries = hall_node_attempt(recipe, _json(folder, '测试配置.json'))
        if retries:
            if pending_hall_node_retry(folder):
                return None
            recipe = pass_recipe(recipe, speeds[retries])
    raw = _path(folder, '原始数据', required=False)
    capture = _json(raw, 'config.json')
    profile = capture.get('hall_position', {}).get('profile', {})
    if profile.get('motor_size') != recipe['motor_size'] or profile.get('pitch_mm') != recipe['nominal_pitch_mm']:
        raise ValueError('霍尔断点的电机规格或极距与原工件不一致')
    values = tuple(validate_params([profile[key] for key in
                    ('sin_offset', 'cos_offset', 'sin_amplitude', 'cos_amplitude')], recipe['profile']))
    origin = _origin(session, 'hall')
    expected = dict(start_mm=recipe['start_mm'], end_mm=recipe['end_mm'], cycles=1,
                    step_mm=.3, combined_force_hall=True,
                    speed_mm_s=float(recipe['settings']['dynamic_force_speed_mm_s']))
    from prod_dynamic_route import KEY, start_endpoint
    expected[KEY] = start_endpoint(recipe['settings'])
    if not simulated:
        expected.update(can_motor_id=recipe['motor_id'], motor_size=recipe['motor_size'],
                        scale_reference_mm=origin['reference_mm'], coordinate_sign=origin['axis_sign'],
                        hall_parameters=list(values))
        if capture['config'].get('hall_parameters_source') != 'Flash':
            raise ValueError('霍尔断点未使用已校验的 Flash 参数')
    load_resume(raw, config=expected, simulated=simulated,
                origin=[origin['reference_mm'], origin['axis_sign']] if simulated else None)
    return values


def _thrust_resume(session, folder, recipe, simulated):
    from prod_recipes import thrust_position_plan
    from prod_checkpoint import thrust_level_completed
    data = _json(folder, '推力断点.json')
    origin = _origin(session, 'thrust')
    context = data.get('context', {})
    if (data.get('version') != 3 or _capture_recipe(data.get('recipe', {})) != _capture_recipe(recipe)):
        raise ValueError('推力断点参数或版本不一致')
    if simulated:
        matching = context.get('simulated') is True and context.get('origin') == [origin['reference_mm'], origin['axis_sign']]
    else:
        matching = context.get('simulated') is not True and all(context.get(key) == value for key, value in origin.items())
    if not matching:
        raise ValueError('推力断点的零点或模拟模式不一致')
    plan = thrust_position_plan(recipe['end_mm'])
    positions = data.get('positions')
    if not isinstance(positions, list) or len(positions) > len(plan):
        raise ValueError('推力断点位置数量无效')
    for index, position in enumerate(positions):
        name, target = plan[index]
        levels = position.get('levels', [])
        if position.get('name') != name or position.get('target_mm') != target or len(levels) > len(recipe['iq_levels_A']):
            raise ValueError('推力断点测点顺序不符')
        for level, row in zip(recipe['iq_levels_A'], levels):
            if row.get('iq_set_A') != level or not thrust_level_completed(row):
                raise ValueError('推力断点含无效或不连续的档位')
        if ((position.get('completed') and len(levels) != len(recipe['iq_levels_A']))
                or (index < len(positions)-1 and not position.get('completed'))):
            raise ValueError('推力断点不是连续完整前缀')


def prepare_continue(session, recipe, task, simulated, *, single=False, pending_phase=False):
    """Read a saved recovery intent; ``single`` skips only unrelated prerequisites.

    The caller must establish that single-node continuation was explicitly
    requested or belongs to the saved run. Selected data is still validated.
    """
    if task not in ORDER:
        raise ValueError('未知实验节点')
    identity = _core(recipe)
    outcome = dict(completed=set(), resume=False, hall_parameters=None, stopped_tasks=[])
    if session is None:
        if task != ORDER[0] and not single:
            raise ValueError('请先恢复当前工件的实验记录')
        return outcome
    _validate_record_owner(session, recipe, simulated)
    if pending_phase:
        # Only experiment 1 is from this run. Do not consume an earlier
        # experiment 2 checkpoint or turn older experiments 3/4 green.
        hall = session.data['measurements'].get('hall') or {}
        if (task != 'phase_hall' or single or hall.get('state') != 'completed'
                or _core(session.recipe_for('hall')) != identity):
            raise ValueError('缺少本轮已完成的位置制表记录，无法继续实验 2')
        _completed(session, 'hall', hall, session.recipe_for('hall'), simulated)
        outcome['completed'].add('hall')
        return outcome
    selected_recipe = session.recipe_for(task)
    if _core(selected_recipe) != identity:
        detail = '\n'.join(recipe_changes(selected_recipe, recipe)) or '本项记录的工件编号不一致'
        raise ValueError('当前参数与本项原记录不一致：\n'+detail+
                         '\n断点续测须恢复本项原参数；如需按当前参数从头测量，请选择“单独测量”。')
    records = session.data.get('measurements')
    if not isinstance(records, dict):
        raise ValueError('工件测量记录格式无效')
    if single:
        outcome = prepare_remeasure(session, recipe, task, simulated)
        record = records.get(task)
        if record is not None:
            if not isinstance(record, dict) or _core(session.recipe_for(task)) != identity:
                raise ValueError('已有实验不属于当前工件参数：' + task)
            if record.get('state') == 'completed':
                _completed(session, task, record, session.recipe_for(task), simulated)
                outcome['completed'].add(task)
    else:
        # When resuming a new one-click scan, older experiments 3/4 still on
        # disk cannot be prerequisites or results of this unfinished scan.
        phase = records.get('phase_hall') or {}
        if task == 'phase_hall' and phase.get('hall_source') and phase.get('state') != 'completed':
            outcome['fresh_following'] = True
        for name in AUTO_TASKS:
            if outcome.get('fresh_following') and name not in ('hall', 'phase_hall'):
                continue
            record = records.get(name)
            if record is None:
                continue
            if not isinstance(record, dict) or _core(session.recipe_for(name)) != identity:
                raise ValueError('已有实验不属于当前工件参数：' + name)
            if record.get('state') == 'completed':
                try:
                    _completed(session, name, record, session.recipe_for(name), simulated)
                except (ValueError, OSError, TypeError, KeyError, IndexError):
                    if ORDER.index(name) <= ORDER.index(task):
                        raise
                    # A replacement Hall capture can leave later force results
                    # pending until this resumed 1 mm/s capture finishes.
                    continue
                outcome['completed'].add(name)
        for prior in ORDER[:ORDER.index(task)]:
            if prior not in outcome['completed']:
                from prod_recipes import TASKS
                raise ValueError(f'当前流程的下一项是“{TASKS[prior]}”，请点击该项的“继续”。'
                                 '已完成并通过核验的项目将自动跳过。')
    if task in outcome['completed']:
        return outcome
    record = records.get(task)
    if record is None:
        for name in category_names(task):
            candidate = _path(session.folder, name, required=False)
            if candidate.exists() and (not candidate.is_dir() or any(candidate.iterdir())):
                raise ValueError('实验目录已有未登记数据，请先核对记录，继续操作不会覆盖它')
        return outcome
    if record.get('state') not in ('failed', 'stopped', 'running'):
        raise ValueError('该实验没有可继续的中断记录')
    folder = _folder(session, task, record)
    before, now = session.recipe_for(task), recipe
    if task == 'hall' and (folder/'三档往返.json').is_file():
        from prod_force_sweep import pass_recipe, REFERENCE
        before, now = (pass_recipe(r, REFERENCE) for r in (before, now))
    if not same_recipe(before, now, include_force_speed=task == 'hall'):
        raise ValueError('当前采样参数与原实验不一致，请恢复原参数后续测')
    if task == 'thrust_scan':
        from prod_vector_resume import ATTEMPTS, RAW
        from prod_vector_scan import THRUST_ANGLES
        history = _path(folder, ATTEMPTS, required=False)
        sources = [Path(RAW)]
        if history.is_dir():
            sources.extend(Path(ATTEMPTS)/p.name for p in history.iterdir() if p.is_dir() and p.name.isdecimal())
        for source in sources:
            name = source/'config.json'
            if _path(folder, name, required=False).is_file():
                config = _json(folder, name).get('config')
                if (not isinstance(config, dict) or config.get('experiment') != 'thrust_scan'
                        or config.get('angles_deg') != list(THRUST_ANGLES)):
                    raise ValueError('原推力系数记录的角度计划与当前四角度不一致，请查看原报告，或选择“单独测量”重新采集。')
    if task in ('elec_alignment', 'thrust_scan'):
        # The worker validates offsets and complete round trips against the live recipe and zero.
        outcome['resume'] = True
        if record.get('state') == 'running':
            outcome['stopped_tasks'].append(task)
        return outcome
    try:
        if task == 'hall':
            outcome['hall_parameters'] = _hall_resume(session, folder, recipe, simulated)
        elif task == 'thrust':
            _thrust_resume(session, folder, recipe, simulated)
        else:
            if not single:
                from prod_phase_resume import check_phase_source
                check_phase_source(session)
            if record['state'] in ('running', 'stopped') and not any(folder.iterdir()):
                # Power failed after the category was created but before its first checkpoint.
                return outcome
            checkpoint = _phase_checkpoint(folder, recipe, _origin(session, task), simulated)
            if not checkpoint.config.get('ccr_scan'):
                raise ValueError('固定电流档与 PWM 逐点扫描不能混用断点，请核对原设置')
            # A power cut after the last committed position may leave the
            # export unfinished. The worker skips every committed position.
            outcome['next_position'] = checkpoint.next_position
            outcome['positions'] = len(checkpoint.config['positions_mm'])
    except (KeyError, TypeError, IndexError, json.JSONDecodeError) as exc:
        raise ValueError('实验断点格式损坏') from exc
    outcome['resume'] = True
    if record.get('state') == 'running':
        outcome['stopped_tasks'].append(task)
    return outcome


def prepare_remeasure(session, recipe, task, simulated):
    """Plan an independent measurement without reading or repairing its old data.

    Other results are only checked to restore their green nodes; missing or
    incomplete exports do not block this run. A fresh workpiece is supported.
    Nothing here grants firmware, physical preparation or overwrite permission.
    """
    if task not in ORDER:
        raise ValueError('未知实验节点')
    identity = _core(recipe)
    outcome = dict(completed=set(), resume=False, hall_parameters=None, stopped_tasks=[])
    if session is None:
        return outcome
    _validate_record_owner(session, recipe, simulated)
    # A new capture may deliberately use different settings for this same
    # serial. The UI shows these changes before granting replacement consent;
    # select_recipe/start preserve every other category's original context.
    outcome['recipe_changes'] = recipe_changes(session.recipe_for(task), recipe)
    records = session.data.get('measurements')
    if not isinstance(records, dict):
        raise ValueError('工件测量记录格式无效')
    for name in ORDER:
        if name == task:
            continue  # A damaged selected export/checkpoint is a reason to remeasure.
        try:
            record = records.get(name)
            if not isinstance(record, dict) or record.get('state') != 'completed':
                raise ValueError('实验尚未完成')
            saved_recipe = session.recipe_for(name)
            if _core(saved_recipe) != identity:
                raise ValueError('实验不属于当前工件参数')
            _completed(session, name, record, saved_recipe, simulated)
            outcome['completed'].add(name)
        except (ValueError, OSError, TypeError, KeyError, IndexError, AttributeError):
            pass  # Preserve the original files without falsely marking a node done.
    return outcome
