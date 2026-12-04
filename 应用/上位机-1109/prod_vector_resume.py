"""Resume fixed-vector scans at whole round-trip boundaries, keeping the acquisition files."""
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory

from prod_vector_scan import THRUST_SPEED_MM_S, vector_endpoint_config

ATTEMPTS = '角度采集记录'
RAW = '自动往返原始数据'


def acquisition_groups(raw, rows):
    groups = {}
    for row in rows:
        part = str(row.get('capture_part') or '')
        if part and not (part.isascii() and part.isdecimal()):
            raise ValueError('角度采集段编号无效')
        source = raw.parent/ATTEMPTS/part if part else raw
        groups.setdefault(source, []).append(row)
    return groups.items()


def _read(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def _confirmed(receipt):
    return receipt.get('stop_confirmed') is True and receipt.get('shutdown_confirmed') is True


def thrust_continuation_config(cfg, recorded):
    # Keep the original speed when adding points to a retained 1 mm/s production capture.
    if (cfg.get('experiment') == recorded.get('experiment') == 'thrust_scan'
            and cfg['speed_mm_s'] == THRUST_SPEED_MM_S and recorded.get('speed_mm_s') == 1.):
        return dict(cfg, speed_mm_s=1.)
    return cfg


def _angle_prefix(source, cfg, origin, simulated):
    """Read only durable, ordered pairs; older versions saved scan IDs on graceful exit."""
    receipt_path = source/'result.json'
    receipt = _read(receipt_path) if receipt_path.is_file() else {}
    checkpoint = source/'角度断点.json'
    angles = cfg['angles_deg']
    # Validate the recorded plan even when the first stroke was interrupted.
    if (source/'config.json').is_file():
        recorded = _read(source/'config.json')['config']
        if cfg.get('experiment') == 'thrust_scan' and (recorded.get('experiment') != 'thrust_scan'
                or list(recorded.get('angles_deg') or ()) != list(angles)):
            raise ValueError('历史角度计划与当前四角度实验不同，请查看原报告或新建测量')
    if checkpoint.is_file():
        done = _read(checkpoint)['completed_angles']
    else:
        scans = set(receipt.get('complete_scans', ()))
        done = [a for i, a in enumerate(angles) if {2*i+1,2*i+2} <= scans]
        # Older captures credited the primary pass before its current repeat finished.
        segments = receipt.get('segments') or []
        if receipt.get('state') != 'completed' and segments:
            last = segments[-1]
            if last.get('current_attempt') and last['command_deg'] in done:
                done.remove(last['command_deg'])
    if not done:
        return [], None
    metadata = _read(source/'config.json')
    old = metadata['config']
    selected = old.get('resume_angles', angles)
    if done != list(selected[:len(done)]) or old.get('current_attempt_base'):
        raise ValueError('角度断点不是从本次起始角度连续完成的去回程')
    if done == list(selected) and not _confirmed(receipt):
        done = done[:-1]  # The last scan still needs a verified final stop.
    if not done:
        return [], None
    # Old completed strokes retain their measured endpoints. Only the remaining
    # moves use the new arrival tolerance; sample matching must still agree.
    cfg = thrust_continuation_config(cfg, old)
    comparable = old
    if 'sample_position_tolerance_mm' not in old and old.get('arrival_mm') is not None:
        comparable = vector_endpoint_config(old)
    keys = ('node','angles_deg','pwm','speed_mm_s','start_mm','end_mm','experiment','nominal_period_mm',
            'force_q_sign','peak_sign','arrival_mm','sample_position_tolerance_mm','pair_gap_s',
            'velocity_window_s','accel','decel','production_mechanics')
    if (bool(metadata.get('simulated')) != simulated or
            (old.get('scale_zero_absolute_mm'), old.get('scale_coordinate_sign')) != tuple(origin) or
            any(comparable.get(k) != cfg.get(k) for k in keys)):
        raise ValueError('已测角度的工件零点、方向、励磁或采样参数与当前设置不一致')
    # A scan ID alone cannot vouch for a missing or truncated points file.
    directions = set()
    with (source/'points.csv').open(encoding='utf-8-sig', newline='') as stream:
        for row in csv.DictReader(stream):
            if not int(row.get('current_attempt') or 0) and row.get('force_N') not in (None, ''):
                directions.add((int(row['scan_id']), float(row['command_deg']), row['leg']))
    for a in done:
        i = angles.index(a)*2
        if (i+1,a,'forward') not in directions or (i+2,a,'reverse') not in directions:
            raise ValueError(f'{a:g}° 断点缺少已记录的去程或回程力数据')
    return done, metadata


def _publish(raw, angles, sources, part_metadata):
    """Publish a canonical table atomically, keeping every partial raw attempt alongside it."""
    from prod_report import save_json
    with TemporaryDirectory(dir=raw.parent) as temporary:
        stage = Path(temporary)/RAW
        stage.mkdir()
        headers, batches = [], []
        largest = -1
        completed = list(range(1, 2*len(angles)+1))
        for source in dict.fromkeys(sources.values()):
            with (source/'points.csv').open(encoding='utf-8-sig',newline='') as stream:
                reader = csv.DictReader(stream)
                headers.extend(k for k in reader.fieldnames if k not in headers)
                batch = [row for row in reader if sources.get(float(row['command_deg'])) == source]
            ids = [int(row['point_index']) for row in batch]
            if len(set(ids)) != len(ids):
                raise ValueError('同一次角度采集含重复的原始点序号')
            offset = max(0, largest+1-min(ids))
            for row, index in zip(batch, ids):
                row.update(point_index=index+offset, original_point_index=index, capture_part=source.name)
            largest = max(ids)+offset
            batches.append(batch)
        fields = list(dict.fromkeys([*headers, 'original_point_index', 'capture_part']))
        with (stage/'points.csv').open('w',encoding='utf-8-sig',newline='') as stream:
            writer = csv.DictWriter(stream,fields)
            writer.writeheader()
            for batch in batches:
                writer.writerows(batch)
        metadata = part_metadata[sources[angles[-1]]]
        config = {k:v for k,v in metadata['config'].items() if k not in ('resume_angles','resume_mechanics')}
        save_json(stage/'config.json',dict(metadata,config=config))
        save_json(stage/'result.json',dict(state='completed',error='',complete_scans=completed,
            shutdown_confirmed=True,stop_confirmed=True,points=sum(map(len,batches)),
            angle_sources=[dict(command_deg=a, capture_part=sources[a].name,
                                arrival_mm=part_metadata[sources[a]]['config']['arrival_mm']) for a in angles]))
        stage.rename(raw)


def resume_vector_capture(folder, cfg, origin, simulated, capture, status, on_retained=None):
    from prod_vector_compensation import read_vector_capture
    cfg = vector_endpoint_config(cfg)
    raw, history = folder/RAW, folder/ATTEMPTS
    angles = list(cfg['angles_deg'])

    def finished():
        rows, config, complete = read_vector_capture(folder, thrust_scan=cfg['experiment']=='thrust_scan', effective=False)
        return rows, complete, config

    if raw.is_dir():
        receipt = _read(raw/'result.json') if (raw/'result.json').is_file() else {}
        if (receipt.get('state') == 'completed' and _confirmed(receipt)
                and receipt.get('complete_scans') == list(range(1,2*len(angles)+1))):
            _angle_prefix(raw, cfg, origin, simulated)
            return finished()
        _angle_prefix(raw, cfg, origin, simulated)  # Validate before changing the directory layout.
    history.mkdir(exist_ok=True)
    parts = sorted(p for p in history.iterdir() if p.is_dir() and p.name.isdecimal())

    def next_part():
        return history/f'{1+max((int(p.name) for p in parts), default=-1):04d}'

    if raw.is_dir():
        archived = next_part()
        raw.rename(archived)
        parts.append(archived)
    sources, part_metadata = {}, {}

    def include(part):
        done, metadata = _angle_prefix(part, cfg, origin, simulated)
        if not done:
            return
        if part_metadata:
            first = next(iter(part_metadata.values()))
            if (metadata['mechanics'] != first['mechanics'] or
                    metadata['config']['speed_mm_s'] != first['config']['speed_mm_s'] or
                    metadata['config']['actual_speed_mm_s'] != first['config']['actual_speed_mm_s']):
                raise ValueError('各次采集的机构参数或实际下发速度不同')
        part_metadata[part] = metadata
        for a in done:
            sources.setdefault(a,part)

    for part in parts:
        include(part)
    count = len(sources)
    if set(sources) != set(angles[:count]):
        raise ValueError('角度断点中间缺少整组往返记录')
    remaining = angles[count:]
    if remaining:
        if count:
            first_part = part_metadata[sources[angles[0]]]
            cfg = thrust_continuation_config(cfg, first_part['config'])
            cfg = dict(cfg, resume_mechanics=first_part['mechanics'])
        status(f"已保留 {count} 个完整往返角度，从 {remaining[0]:g}° 以 {cfg['speed_mm_s']:g} mm/s 续测", count, len(angles))
        if count and on_retained is not None:
            preview = []
            for source in dict.fromkeys(sources.values()):
                with (source/'points.csv').open(encoding='utf-8-sig', newline='') as stream:
                    for row in csv.DictReader(stream):
                        angle = float(row['command_deg'])
                        if sources.get(angle) == source and row.get('position_mm') and row.get('force_N'):
                            preview.append(dict(command_deg=angle,leg=row['leg'],kind='excited',
                                position_mm=float(row['position_mm']),net_force_N=float(row['force_N'])))
            on_retained(preview)
        next_cfg = dict(cfg, resume_angles=remaining)
        output = next_part()
        capture(next_cfg, output)
        include(output)
    if set(sources) != set(angles):
        raise ValueError('本轮仍有未完成往返的电角度，已保留角度断点')
    _publish(raw, angles, sources, part_metadata)
    return finished()
