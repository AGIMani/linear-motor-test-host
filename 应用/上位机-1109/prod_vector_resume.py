"""Recover complete fixed-angle round trips, retaining the raw files of every attempt."""
from __future__ import annotations

from collections import defaultdict
import csv
from datetime import datetime
import json
import math
from pathlib import Path
from shutil import copy2
from tempfile import TemporaryDirectory


ATTEMPTS = '续测记录'
ORIGINAL = '首次采集'
CAPTURE_FILES = ('config.json', 'points.csv', 'result.json')
NUMBERS = ('absolute_position_mm', 'position_mm', 'net_force_N', 'current_A',
           'theta_i_deg', 'force_std_N', 'command_deg', 'force_N')


def read_points(path, scans=None):
    rows = []
    with path.open(encoding='utf-8-sig', newline='') as handle:
        for row in csv.DictReader(handle):
            # An abrupt stop can leave an unfinished row beyond the last committed leg.
            if scans is not None and row.get('scan_id') not in scans:
                continue
            for key in ('valid', 'valid_pair', 'cruise', 'pwm_valid_pair'):
                row[key] = str(row.get(key, '')).lower() in ('true', '1')
            for key in NUMBERS:
                value = row.get(key)
                row[key] = float(value) if value not in ('', None) else None
            row['scan_id'] = int(row['scan_id'])
            row['point_index'] = int(row['point_index'])
            rows.append(row)
    return rows


def completed_angles(rows, scans, config):
    """Use the same two-leg, seven-distinct-cruise-position rule for completion and resume."""
    scans = set(scans)
    angles = config['angles_deg']
    positions = defaultdict(set)
    inconsistent = set()
    for row in rows:
        scan = row['scan_id']
        if scan not in scans or row.get('kind') != 'excited' or not 1 <= scan <= 2*len(angles):
            continue
        index, returning = divmod(scan - 1, 2)
        if row['command_deg'] != angles[index] or row['leg'] != ('reverse' if returning else 'forward'):
            inconsistent.add(index)
        elif (row.get('valid') is True and row.get('cruise') is True
              and all(isinstance(row.get(k), (int, float)) and math.isfinite(row[k]) for k in NUMBERS[:6])
              and row['current_A'] >= config['min_current_A']):
            positions[scan].add(row['absolute_position_mm'])
    return {i for i in range(len(angles)) if i not in inconsistent
            and all(len(positions[s]) >= 7 for s in (2*i+1, 2*i+2))}


def _json(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def _stopped(result):
    return result.get('shutdown_confirmed') is True and result.get('stop_confirmed') is True


def _last_angle(result, angles):
    last = result.get('active_angle_deg')
    if last is None and result.get('segments'):
        last = result['segments'][-1].get('command_deg')
    return angles.index(last) if last in angles else None


def _attempt_folders(raw):
    archive = raw/ATTEMPTS/ORIGINAL
    return [archive if archive.is_dir() else raw, *sorted((raw/ATTEMPTS).glob('轮次_*'))]


def resume_config(raw, current):
    """Keep the original angle order and sampling criteria across software updates."""
    for folder in _attempt_folders(raw):
        if not (folder/'config.json').is_file():
            continue
        saved = _json(folder/'config.json')['config']
        angles = saved['angles_deg']
        if sorted(angles) != sorted(current['angles_deg']):
            raise ValueError('电角度断点的扫描角度集合与当前实验不同')
        settings = dict(current, angles_deg=list(angles))
        for key in ('speed_tolerance', 'velocity_window_s', 'pair_gap_s', 'min_current_A',
                    'angle_p2p_deg', 'current_drift_pct', 'min_prominence_N', 'fit_error_deg'):
            if key in saved:
                settings[key] = saved[key]
        for key in ('force_limit_N', 'current_limit_A', 'excitation_timeout_s', 'point_timeout_s'):
            if key in saved:
                settings[key] = min(settings[key], saved[key])
        return settings
    return current


def _match_config(saved, config, origin, simulated):
    stored = saved['config']
    if bool(saved.get('simulated', False)) != simulated:
        raise ValueError('电角度断点的实测或模拟模式与当前不同')
    keys = ('node', 'angles_deg', 'start_mm', 'end_mm', 'pwm', 'speed_mm_s', 'nominal_period_mm',
            'force_q_sign', 'peak_sign', 'min_current_A', 'accel', 'decel', 'production_mechanics',
            'speed_tolerance', 'velocity_window_s', 'pair_gap_s')
    different = next((k for k in keys if stored.get(k) != config.get(k)), None)
    if different:
        raise ValueError(f'电角度断点的 {different} 与当前配置不一致，请恢复原参数后继续')
    if (stored.get('scale_coordinate_sign') != origin[1] or origin[0] is None
            or not math.isclose(stored['scale_zero_absolute_mm'], origin[0], rel_tol=0, abs_tol=1e-6)):
        raise ValueError('电角度断点的磁栅零点或坐标方向与当前不同，请恢复工件零点')


def _read_attempt(folder, config, origin, simulated):
    path = folder/'result.json'
    if not path.is_file():
        return {}, set(), None
    result = _json(path)
    scans = result.get('complete_scans') or []
    if not scans or not (folder/'points.csv').is_file():
        return result, set(), None
    metadata = _json(folder/'config.json')
    _match_config(metadata, config, origin, simulated)
    rows = read_points(folder/'points.csv', {str(s) for s in scans})
    usable = completed_angles(rows, scans, metadata['config'])
    if result.get('state') in ('failed', 'stopped') and not _stopped(result):
        usable.discard(_last_angle(result, config['angles_deg']))
    return result, usable, metadata


def _save_original(raw, archive):
    # The first attempt predates the retry directories. Keep its exact three files,
    # including the interrupted leg, before publishing the combined acquisition.
    if archive.is_dir():
        return
    with TemporaryDirectory(dir=archive.parent) as tmp:
        copy = Path(tmp)/'snapshot'
        copy.mkdir()
        for name in CAPTURE_FILES:
            if (raw/name).is_file():
                copy2(raw/name, copy/name)
        copy.replace(archive)


def _publish(raw, sources, metadata, results, last):
    """Write original CSV values in scan order. Publish the completion marker last."""
    archive = raw/ATTEMPTS/ORIGINAL
    archive.parent.mkdir(exist_ok=True)
    _save_original(raw, archive)
    chosen = {i: archive if path == raw else path for i, path in sources.items()}
    fields, groups, segments = [], defaultdict(list), []
    for source in dict.fromkeys(chosen.values()):
        with (source/'points.csv').open(encoding='utf-8-sig', newline='') as handle:
            reader = csv.DictReader(handle)
            fields.extend(k for k in reader.fieldnames if k not in fields)
            scans = {str(2*i+leg) for i, path in chosen.items() if source == path for leg in (1, 2)}
            for row in reader:
                if row.get('scan_id') in scans:
                    groups[int(row['scan_id'])].append(row)
        original_path = raw if source == archive and raw in results else source
        segments.extend(dict(s, source=source.relative_to(raw).as_posix())
                        for s in results[original_path].get('segments', []) if str(s.get('scan_id')) in scans)
    complete = sorted(groups)
    segments.sort(key=lambda s: s['scan_id'])
    merged = dict(state='completed', error='', shutdown_confirmed=True, stop_confirmed=True,
                  complete_scans=complete, points=sum(map(len, groups.values())), segments=segments,
                  cruise_points=sum(str(row.get('valid')).lower() in ('true', '1')
                                    for group in groups.values() for row in group),
                  angle_sources={str(metadata['config']['angles_deg'][i]): chosen[i].relative_to(raw).as_posix()
                                 for i in sorted(chosen)},
                  raw_stream_folders={path.relative_to(raw).as_posix(): (
                      '.' if path == archive else path.relative_to(raw).as_posix()) for path in dict.fromkeys(chosen.values())},
                  stop_confirmation_source=(archive if last == raw else last).relative_to(raw).as_posix())
    if metadata.get('simulated'):
        merged['simulated'] = True
    with TemporaryDirectory(dir=raw) as tmp:
        stage = Path(tmp)
        with (stage/'points.csv').open('w', newline='', encoding='utf-8-sig') as handle:
            writer = csv.DictWriter(handle, fieldnames=fields)
            writer.writeheader()
            for scan in complete:
                writer.writerows(groups[scan])
        for name, document in (('config.json', metadata), ('result.json', merged)):
            (stage/name).write_text(json.dumps(document, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')
        # Readers only accept state=completed. An interrupted publication can be
        # rebuilt from the immutable source files on the next Continue.
        marker = stage/'publishing.json'
        marker.write_text('{"state":"assembling","complete_scans":[]}', encoding='utf-8')
        marker.replace(raw/'result.json')
        for name in CAPTURE_FILES:
            (stage/name).replace(raw/name)


def resume_capture(raw, config, simulated, origin, capture, on_status, cancel):
    attempts = raw/ATTEMPTS
    angles = config['angles_deg']
    paths = _attempt_folders(raw)
    sources, results = {}, {}
    metadata = None

    def include(path):
        nonlocal metadata
        result, usable, saved = _read_attempt(path, config, origin, simulated)
        if usable:
            if metadata and (metadata['mechanics'] != saved['mechanics'] or
                             metadata['config']['actual_speed_mm_s'] != saved['config']['actual_speed_mm_s']):
                raise ValueError('电角度各次采集的实测步进参数或驱动指令速度不同，无法合并')
            metadata = saved
            for i in usable:
                sources[i] = path
        results[path] = result

    for path in paths:
        include(path)
    last = paths[-1]
    # A previously unconfirmed final stop requires a freshly acknowledged acquisition.
    if len(sources) == len(angles) and not _stopped(results[last]):
        index = _last_angle(results[last], angles)
        sources.pop(len(angles)-1 if index is None else index)
    missing = [i for i in range(len(angles)) if i not in sources]
    if cancel.is_set():
        raise InterruptedError('用户停止')
    if missing:
        on_status(f'已保留 {len(sources)}/{len(angles)} 个电角度的完整往返，从 {angles[missing[0]]:g}° 开始重测')
        attempts.mkdir(exist_ok=True)
        last = attempts/('轮次_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
        capture(last, missing)
        include(last)
        missing = [i for i in range(len(angles)) if i not in sources]
        if missing:
            raise ValueError(f'{angles[missing[0]]:g}° 往返采样不完整，点击“继续”可重测该角度。每程需至少七个有效匀速位置')
    else:
        on_status('已保留全部电角度的完整往返，正在恢复分析结果')
    if cancel.is_set():
        raise InterruptedError('用户停止')
    if not _stopped(results[last]):
        raise ValueError('本轮缺少停稳和励磁关闭确认')
    scans = set(range(1, 2*len(angles)+1))
    if (raw/'result.json').is_file() and (raw/'points.csv').is_file():
        current = _json(raw/'result.json')
        chosen = {str(angles[i]): source.relative_to(raw).as_posix() for i, source in sources.items()}
        if (current.get('state') == 'completed' and _stopped(current)
                and (all(source == raw for source in sources.values()) or current.get('angle_sources') == chosen)):
            return read_points(raw/'points.csv'), scans, metadata['config']
    _publish(raw, sources, metadata, results, last)
    return read_points(raw/'points.csv'), scans, metadata['config']
