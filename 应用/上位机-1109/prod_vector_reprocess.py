"""Refresh derived vector results from the active workpiece's measured force baseline."""
from __future__ import annotations

from collections import defaultdict
from hashlib import sha256
from pathlib import Path
import json
import os
import shutil
from tempfile import TemporaryDirectory

from prod_angle_resume import capture_dir
from prod_fixed_angle import KB_B_SWEEP_SCHEMA, KB_SWEEP_SCHEMA, SCHEMA as FIXED, FIGURE, TRIALS, VECTOR_SCHEMAS, apply_fit, read_fit
from prod_force_alignment import ALGORITHM, ALIGNMENT_REVISION
from prod_vector_analysis import analyze_vector_scan, save_vector_analysis
from prod_vector_compensation import DIRECTIONAL_RULER, analyze_compensated, read_vector_capture


WAITING = '等待完成同一工件的 1 mm/s 齿槽力、摩擦力测量'
MARKER = '.vector-compensation-in-progress'
CORRECTED_CSV = '校正扫描力.csv'
EXPORTS = ('结果.json', 'fit.json', '推力系数拟合.json', '电角度峰值.csv', '八位置推力系数.csv',
           '八位置去回程峰谷.csv', '八位置推力系数拟合.csv', '扫描力曲线.png', '扫描力曲线.svg',
           '电角度标定_磁栅.png', '电角度标定_磁栅.svg', '电角度拟合残差.png', '电角度拟合残差.svg',
           '位置推力系数.png', '位置推力系数.svg')


def _angle_summary(fit):
    if not fit.get('valid'):
        return '电角度需复核：' + (fit.get('reason') or '缺少有效力峰')
    return (f"电角度 θ(x) = {fit['slope_zeroed_deg_per_mm']:.5g} × x "
            f"{fit['intercept_at_zero_deg']:+.5g}°，电周期 {fit['electrical_period_mm']:.5g} mm，"
            f"RMSE {fit['rmse_deg']:.4g}°")


def pending_vector_result(base_result, reason=WAITING):
    reason = reason or WAITING
    return dict(base_result, force_compensation=dict(state='pending', speed_mm_s=1., reason=reason),
                thrust_points=[], thrust_diagnostics=[],
                thrust_fit=dict(valid=False, curve=[], reason=reason,
                                thrust_formula_version=base_result.get('thrust_formula_version', 2)),
                quality_valid=False, error=reason,
                summary=f'原始力初算。{_angle_summary(base_result["fit"])}。推力系数待校正：{reason}。')


def _preview(rows):
    groups = defaultdict(list)
    for row in rows:
        if row.get('valid') and row.get('kind') == 'excited':
            groups[row['scan_id']].append(row)
    fields = ('command_deg', 'leg', 'position_mm', 'net_force_N')
    return [{k: row[k] for k in fields} for group in groups.values()
            for row in group[::max(1, (len(group) + 279) // 280)]]


def _uses_ruler_inputs(compensation):
    return compensation.get('state') == 'pending' or compensation.get('baseline_mode') == DIRECTIONAL_RULER


def _source_key(vector, hall, record, *, include_ruler=False):
    # Fingerprint the measured inputs, not the report or our own derived outputs.
    digest = sha256(('vector-force-baseline-and-d-axis-plot-v6-gap-skip-period35:' + ALGORITHM).encode())
    raw_vector = capture_dir(vector)
    sources = [vector/'测试配置.json'] + [raw_vector/f for f in
                                    ('points.csv', 'config.json', 'result.json')]
    if (raw_vector/TRIALS).is_file():
        sources.append(raw_vector/TRIALS)
        active_table = (record.get('result') or {}).get('position_lut') or {}
        digest.update(repr(tuple(active_table.get(k) for k in ('datum','zero_rad','crc32'))).encode())
    if hall is not None:
        sources.extend(hall/f for f in ('测试配置.json','原始数据/config.json','原始数据/result.json',
                                         '原始数据/force_points.csv','三档往返.json','本档结果.json',
                                         '力测点速度复核.json'))
        if include_ruler:
            raw = hall/'原始数据'
            digest.update(b'directional-ruler-baseline-v1')
            for capture in (raw, *sorted((raw/'previous_capture').glob('segment_*'))):
                digest.update(capture.relative_to(hall).as_posix().encode('utf-8'))
                sources.extend(capture/name for name in ('config.json', 'segments.json', 'raw_scale.csv'))
        if (hall/'力测点速度复核.json').is_file():
            sources.append(hall/'原始数据/raw_scale.csv')
        if not (hall/'原始数据/force_points.csv').is_file():
            # Archives without the raw CSV may carry previously verified spatial pairs.
            force = (record.get('result') or {}).get('force') or {}
            saved = {key: force.get(key) for key in ('alignment', 'pairs')}
            digest.update(json.dumps(saved, ensure_ascii=False, sort_keys=True).encode('utf-8'))
    for path in sources:
        digest.update(path.name.encode('utf-8'))
        try:
            with path.open('rb') as stream:
                for block in iter(lambda: stream.read(262144), b''):
                    digest.update(block)
        except FileNotFoundError:
            digest.update(b'<missing>')
    return digest.hexdigest()


def _publish(folder, result, rows):
    from prod_report import save_json
    marker = folder / MARKER
    with TemporaryDirectory(dir=folder, prefix='.vector-staging-') as temporary:
        staging = Path(temporary)
        save_vector_analysis(staging, result, simulated=result['simulated'], rows=rows)
        save_json(staging/'结果.json', result)
        names = sorted(f.name for f in staging.iterdir() if f.is_file() and f.name != '结果.json')
        if CORRECTED_CSV not in names and (folder/CORRECTED_CSV).is_file():
            names.append(CORRECTED_CSV)
        names.append('结果.json')  # The durable index changes only after all its data and plots.
        backup = staging/'previous'
        backup.mkdir()
        changed = []
        marker.touch()
        try:
            for name in names:
                old, new = folder/name, staging/name
                if old.is_file():
                    shutil.copy2(old, backup/name)
                if new.is_file():
                    os.replace(new, old)
                elif old.is_file():
                    old.unlink()
                changed.append(name)
        except OSError:
            for name in reversed(changed):
                if (backup/name).is_file():
                    os.replace(backup/name, folder/name)
                else:
                    (folder/name).unlink(missing_ok=True)
            raise
        else:
            marker.unlink(missing_ok=True)


def refresh_vector_compensation(session, *, force=False):
    """Update only derived files and the in-memory entry. The caller owns the workpiece save."""
    records = session.data['measurements']
    vector_record = records.get('elec_alignment') or {}
    previous = vector_record.get('result') or {}
    if vector_record.get('state') != 'completed' or previous.get('calibration_schema') not in VECTOR_SCHEMAS:
        return None
    if previous.get('calibration_schema') in (KB_B_SWEEP_SCHEMA, KB_SWEEP_SCHEMA):
        return previous
    root = Path(session.folder).resolve()
    folder = (root/vector_record['folder']).resolve()
    if folder.parent != root:
        raise ValueError('电角度记录目录与工件不一致')
    hall_record = records.get('hall') or {}
    hall = None
    if hall_record.get('state') == 'completed' and hall_record.get('folder'):
        hall = (root/hall_record['folder']).resolve()
        if hall.parent != root:
            raise ValueError('齿槽力、摩擦力记录目录与工件不一致')
    previous_meta = previous.get('force_compensation') or {}
    # An older measurement with no compatible capture can still be opened as historical data.
    if not previous_meta and (hall is None or not (capture_dir(folder)/'points.csv').is_file()):
        return previous
    include_ruler = _uses_ruler_inputs(previous_meta)
    key = _source_key(folder, hall, hall_record, include_ruler=include_ruler)
    retry_pending = (hall is not None and previous_meta.get('state') == 'pending'
                     and previous_meta.get('alignment_revision') != ALIGNMENT_REVISION)
    fixed = previous.get('calibration_schema') == FIXED
    required = tuple(name.replace('电角度标定_磁栅', FIGURE) for name in EXPORTS) if fixed else EXPORTS
    if (not force and not retry_pending and previous_meta.get('source_sha256') == key and not (folder/MARKER).exists()
            and all((folder/name).is_file() for name in required)
            and (previous_meta.get('state') != 'applied' or (folder/CORRECTED_CSV).is_file())):
        return previous

    reason = WAITING
    result = None
    if hall is not None:
        try:
            result, rows = analyze_compensated(folder, hall, hall_record.get('result'))
        except (OSError, ValueError, KeyError, TypeError, IndexError) as exc:
            reason = '无法使用本工件的 1 mm/s 齿槽力、摩擦力基线：' + str(exc)
    if result is None:
        try:
            rows, config, complete = read_vector_capture(folder)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            rows = []
            reason = '电角度原始往返记录无法核验：' + str(exc)
            raw_result = dict(previous, measurement_complete=False, fit=dict(valid=False, reason=reason),
                              fits_by_leg={}, peaks=[], scans=[])
        else:
            if previous_meta.get('state') == 'pending':
                raw_result = previous
            else:
                raw_result = analyze_vector_scan(rows, config, complete)
                raw_result['measurement_complete'] = previous.get('measurement_complete', False)
        result = pending_vector_result(raw_result, reason)
    else:
        fit = result['thrust_fit']
        point_count = len(result.get('thrust_points') or [])
        thrust_text = (f"{point_count} 个位置，推力系数拟合 RMSE {fit['rmse_N_per_A']:.4g} N/A"
                       if fit['valid'] else fit['reason'])
        compensation = result['force_compensation']
        method = compensation.get('baseline_method') or '已扣除 1 mm/s 去回程力按位置对齐后的齿槽力与同向摩擦力'
        result['summary'] = f"{method}。{_angle_summary(result['fit'])}。{thrust_text}。"
    result.update({k: previous[k] for k in ('raw_folder', 'scan_config', 'force_zero') if k in previous})
    result['simulated'] = bool(session.data.get('simulated'))
    recipe = vector_record.get('recipe') or session.data.get('recipe') or {}
    result['angle_plot_context'] = dict(serial=recipe.get('serial', ''), motor_size=recipe.get('motor_size', ''),
                                        captured_at=vector_record.get('finished') or vector_record.get('started') or '')
    if fixed:
        saved = result['scan_config']['fixed_angle']['position_lut']
        active = (hall_record.get('result') or {}).get('position_lut') or {}
        if hall and any(saved.get(k) != active.get(k) for k in ('datum','zero_rad','crc32')):
            fit = dict(valid=False, method=FIXED, reason='本工件的霍尔零点或位置补偿表已更换，请重新做定点扫角')
        else:
            fit = read_fit(capture_dir(folder), result['scan_config'])
        apply_fit(result, fit)
    result['force_preview'] = _preview(rows)
    if hall is not None and _uses_ruler_inputs(result['force_compensation']) != include_ruler:
        key = _source_key(folder, hall, hall_record, include_ruler=_uses_ruler_inputs(result['force_compensation']))
    result['force_compensation']['source_sha256'] = key
    result['force_compensation']['alignment_revision'] = ALIGNMENT_REVISION
    _publish(folder, result, rows)
    vector_record.update(result=result, quality_valid=bool(result.get('quality_valid')))
    return result
