"""Find matching saved results for display, without changing records or devices.

The returned entries are historical evidence only.  They do not authorize a
measurement, firmware, Flash values, a live zero point or mechanical preparation.
"""
from __future__ import annotations

import copy
import csv
from pathlib import Path
from types import SimpleNamespace

from prod_fixed_angle import VECTOR_SCHEMAS
from prod_continue import _alignment_ended, _completed, _core, _json, _path
from prod_report import SUMMARY_DIR, Workpiece, category_names
from prod_sequence import ORDER


_READ_ERRORS = (OSError, ValueError, TypeError, KeyError, AttributeError, IndexError,
                csv.Error, OverflowError)
_DOCUMENTS = ('测试配置.json', '结果.json', '运行状态.json', '推力断点.json', '电流霍尔断点.json')


def _documents(folder):
    documents = {}
    for name in _DOCUMENTS:
        try:
            documents[name] = _json(folder, name)
        except _READ_ERRORS:
            pass
    return documents


def _matching(saved, recipe):
    try:
        return _core(saved) == _core(recipe)
    except _READ_ERRORS:
        return False


def _consistent(documents, recipe, simulated, task):
    """Reject contradictory capture metadata instead of relabelling old data."""
    for document in documents.values():
        for metadata in (document, document.get('context', {})):
            if not isinstance(metadata, dict):
                continue
            if 'simulated' in metadata and metadata['simulated'] is not simulated:
                return False
            if 'task' in metadata and metadata['task'] != task:
                return False
            if 'recipe' in metadata and not _matching(metadata['recipe'], recipe):
                return False
    return True


def _entry(root, folder, task, record, recipe, origin, simulated, source):
    folder = Path(folder).resolve()
    if not folder.is_relative_to(root) or folder == root or not folder.is_dir():
        return None
    documents = _documents(folder)
    if not _consistent(documents, recipe, simulated, task):
        return None
    record = copy.deepcopy(record)
    # The continue validators expect an immediate category child.  A detached,
    # read-only view lets them validate an archive without moving it into place.
    view = SimpleNamespace(folder=folder.parent, layout=1,
                           origin_for=lambda _task: copy.deepcopy(origin))
    validation_record = dict(record, folder=folder.name)
    result = documents.get('结果.json', record.get('result', {}))
    result = copy.deepcopy(result) if isinstance(result, dict) else {}
    state = record.get('state', 'unknown')
    error = str(record.get('error') or '')
    completed, round_folder = False, None
    try:
        if (task == 'elec_alignment' and result.get('calibration_schema') not in VECTOR_SCHEMAS
                and (record.get('latest_round') or result.get('round_id'))):
            latest = record.get('latest_round') or result.get('round_id')
            validation_record['latest_round'] = latest
            if isinstance(latest, str) and latest:
                candidate = _path(folder, latest, required=False)
                if candidate.parent != folder or not candidate.is_dir():
                    raise ValueError('电角度轮次目录无效')
                round_folder = candidate
                if _alignment_ended(view, validation_record):
                    error = '历史吸附法记录仅含电角度；联合实验还需同轮八位置推力系数。'
            if not error:
                error = '历史电角度轮次未结束，或没有完整有效测点。'
        elif state == 'completed':
            _completed(view, task, validation_record, recipe, simulated)
            completed = True
        elif not error:
            error = '该实验原记录尚未完成'
    except _READ_ERRORS as exc:
        error = str(exc)
    return dict(folder=folder, recipe=copy.deepcopy(recipe), result=result,
                completed=completed, state=state, archived=source != 'active',
                round_folder=round_folder, record=record, source=source, error=error)


def _archive_path(root, relative, task):
    if not isinstance(relative, str) or not relative:
        return None
    try:
        folder = _path(root, relative, required=False)
        history = _path(root, str(Path(SUMMARY_DIR)/'历史'), required=False)
        if (folder.parent == history and folder.name.startswith(tuple(name+'_' for name in category_names(task)))
                and folder.is_dir()):
            return folder
    except _READ_ERRORS:
        pass
    return None


def _legacy_record(folder, task, recipe, simulated):
    documents = _documents(folder)
    if not _consistent(documents, recipe, simulated, task):
        return None
    saved_recipe, saved_mode, origin = None, None, None
    for name in _DOCUMENTS:
        document = documents.get(name, {})
        for metadata in (document, document.get('context', {})):
            if not isinstance(metadata, dict):
                continue
            if _matching(metadata.get('recipe'), recipe):
                saved_recipe = metadata['recipe']
            if type(metadata.get('simulated')) is bool:
                saved_mode = metadata['simulated']
            value = metadata.get('origin')
            if isinstance(value, dict):
                origin = value
            elif isinstance(value, (list, tuple)) and len(value) == 2:
                origin = dict(reference_mm=value[0], axis_sign=value[1])
    # A sampled position list does not establish the original travel endpoint.
    # In particular, do not guess old phase/angle recipes from the last point or
    # the workpiece's current global recipe.
    if saved_recipe is None or saved_mode is not simulated:
        return None
    result = documents.get('结果.json', {})
    state_document = next((documents[name] for name in
                           ('运行状态.json', '结果.json', '推力断点.json', '电流霍尔断点.json')
                           if documents.get(name, {}).get('state')), {})
    return dict(recipe=copy.deepcopy(saved_recipe), origin=copy.deepcopy(origin),
                state=state_document.get('state', 'unknown'),
                error=state_document.get('error', ''), result=copy.deepcopy(result),
                latest_round=result.get('round_id'), folder=folder.name)


def find_saved_results(folder, recipe, simulated):
    """Return the newest matching capture for each task, preferring active data.

    Identity is the workpiece number, motor profile/node, exact signed travel and
    real/simulated mode.  Every task is matched against its own capture recipe.
    Missing/ambiguous old metadata is skipped.  A matching incomplete active
    capture takes precedence over an older complete archive and stays ungreen.
    """
    try:
        _core(recipe)
        if type(simulated) is not bool:
            return {}
        root = Path(folder).resolve()
        _path(root, '工件记录.json')
        session = Workpiece.load(root, refresh=False)
        if (session.data.get('serial') != recipe['serial']
                or session.data.get('simulated') is not simulated
                or session.data['recipe'].get('serial') != recipe['serial']):
            return {}
    except _READ_ERRORS:
        return {}

    found = {}
    for task in ORDER:
        record = session.data['measurements'].get(task)
        if not isinstance(record, dict):
            continue
        try:
            saved_recipe = session.recipe_for(task)
            if not _matching(saved_recipe, recipe):
                continue
            candidate = _path(root, record['folder'], required=False)
            if candidate.parent != root:
                continue
            entry = _entry(root, candidate, task, record, saved_recipe,
                           session.origin_for(task), simulated, 'active')
            if entry:
                found[task] = entry
        except _READ_ERRORS:
            continue

    history = session.data.get('measurement_history', [])
    indexed_paths = set()
    if isinstance(history, list):
        for item in reversed(history):
            if not isinstance(item, dict) or item.get('task') not in ORDER:
                continue
            task = item['task']
            candidate = _archive_path(root, item.get('folder'), task)
            if candidate is None:
                continue
            # Indexed context is authoritative, including when it does not
            # match: don't later reinterpret that capture as a legacy archive.
            indexed_paths.add(candidate)
            if task in found or item.get('simulated') is not simulated:
                continue
            saved_recipe, record = item.get('recipe'), item.get('record')
            if not _matching(saved_recipe, recipe) or not isinstance(record, dict):
                continue
            if record.get('recipe') and not _matching(record['recipe'], saved_recipe):
                continue
            entry = _entry(root, candidate, task, record, saved_recipe,
                           item.get('origin'), simulated, 'index')
            if entry:
                found[task] = entry

    try:
        archive_root = _path(root, str(Path(SUMMARY_DIR)/'历史'), required=False)
        archives = sorted(archive_root.iterdir(), key=lambda path: path.name.partition('_')[2], reverse=True)
    except _READ_ERRORS:
        return found
    for archive in archives:
        for task in ORDER:
            if task in found or not archive.name.startswith(tuple(name+'_' for name in category_names(task))):
                continue
            candidate = _archive_path(root, str(archive.relative_to(root)), task)
            if candidate is None or candidate in indexed_paths:
                continue
            record = _legacy_record(candidate, task, recipe, simulated)
            if record is None:
                continue
            entry = _entry(root, candidate, task, record, record['recipe'],
                           record.get('origin'), simulated, 'legacy_archive')
            if entry:
                found[task] = entry
    return found
