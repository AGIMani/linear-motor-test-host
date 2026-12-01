"""Read-only continuous checkpoints, followed by explicit, archived recovery.

A point commits only when its single moving force sample, Hall point and raw
Hall frame are all present. Never retain an incomplete tail or stationary force.
"""
from dataclasses import dataclass, field, asdict
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil

from bench_hall_resume import _read_clean


class DynamicResumeError(ValueError):
    retryable = False


FILES = ('config.json', 'hall_step_points.csv', 'point_hall_samples.csv', 'force_points.csv')


def require_force_response_checkpoint(folder):
    """A previous attempt must finish its response check before real resumption."""
    from bench_force_response import FILTER_DEPTHS

    folder = Path(folder)
    if (folder/'force_response_invalid.json').exists():
        raise DynamicResumeError('上次测力响应检查失败，该轮数据不能续接；请重新测量本项')
    config = json.loads((folder/'config.json').read_text(encoding='utf-8-sig'))['config']
    response = config.get('force_response')
    if response is None:
        return  # The live settings comparison will reject unknown legacy data.
    try:
        proof = json.loads((folder/'force_response_check.json').read_text(encoding='utf-8-sig'))
        depth = response['filter']
        valid = (type(depth) is int and depth in FILTER_DEPTHS
                 and proof.get('postcheck_status') == 'verified'
                 and proof.get('status') in ('completed', 'failed')
                 and proof.get('filter_active') == proof.get('filter_after') == depth
                 and proof.get('rate_raw') == proof.get('rate_after_raw') == response['rate_raw'])
    except (OSError, ValueError, KeyError, TypeError):
        valid = False
    if not valid:
        raise DynamicResumeError('上次采集缺少测后滤波/采样档位校验，不能续接；请重新测量本项')


def _hashes(folder):
    return {name: hashlib.sha256((folder/name).read_bytes()).hexdigest()
            for name in FILES if (folder/name).is_file()}


def _typed(row):
    result = {}
    for key, value in row.items():
        if key is None or value is None:
            raise DynamicResumeError('断点 CSV 行不完整或列数错误')
        if key in ('raw_hex', 'request_hex', 'direction', 'telemetry_format', 'motor_size',
                   'comparison_position_source', 'acquisition_mode', 'force_unit',
                   'error_reason', 'hall_error', 'speed_validation_method'):
            result[key] = value
        elif value in ('True', 'False'):
            result[key] = value == 'True'
        else:
            try:
                number = float(value)
                result[key] = int(number) if number.is_integer() else number
            except ValueError:
                result[key] = value
    return result


def _index(rows, repeated=False):
    result, previous = {}, 0
    for row in rows:
        index = row.get('point_index')
        if (not isinstance(index, int) or isinstance(index, bool) or index < 1
                or index < previous or (not repeated and index == previous)):
            raise DynamicResumeError('断点测点序号重复或顺序损坏，不能混合续测')
        result.setdefault(index, []).append(row)
        previous = index
    return result


@dataclass
class DynamicResume:
    folder: Path
    completed: int
    rows: list
    samples: list
    force_rows: list
    saved_config: dict
    source_hashes: dict
    segment: int
    skipped_points: list = field(default_factory=list)


def load_resume(folder, *, config=None, mechanics=None, profile=None,
                force_zero=None, simulated=None, origin=None):
    """Validate without repairing/writing files or starting any hardware."""
    from prod_dynamic_capture import MODE, dynamic_targets
    folder = Path(folder)
    try:
        if (folder/'force_response_invalid.json').exists():
            raise DynamicResumeError('上次测力响应检查失败，该轮数据不能续接；请重新测量本项')
        saved = json.loads((folder/'config.json').read_text(encoding='utf-8-sig'))
        old = saved['config']
        if old.get('acquisition_mode') != MODE:
            raise DynamicResumeError('旧停稳测点不能续接为连续动摩擦；请重新测量本项')
        if saved.get('resume_version') != 1:
            raise DynamicResumeError('旧记录缺少连续续测校验信息，请保留原记录并重新测量本项')
        if simulated is not None and bool(saved.get('simulated')) != simulated:
            raise DynamicResumeError('模拟与实机记录不能混合续测')
        if origin is not None and saved.get('origin') != list(origin):
            raise DynamicResumeError('续测工件零点或方向与原记录不一致')
        keys = ('start_mm', 'end_mm', 'cycles', 'step_mm', 'acquisition_mode',
                'speed_mm_s', 'actual_speed_mm_s', 'arrival_mm', 'pair_gap_s',
                'speed_tolerance', 'combined_force_hall', 'can_motor_id',
                'motor_size', 'small_firmware', 'scale_reference_mm',
                'coordinate_sign', 'hall_parameters', 'plot_scale_sign', 'board_hall_zero_angle_rad',
                'position_datum', 'position_zero_rad')
        if config is not None:
            if 'force_response' in config and old.get('force_response') != config['force_response']:
                raise DynamicResumeError('测力滤波、采样档位或时间戳口径与原记录不同（未记录时也不能混用），请重新测量本项')
            from prod_dynamic_route import start_endpoint
            if start_endpoint(config) != start_endpoint(old):
                raise DynamicResumeError('续测起始端与原记录不一致，请恢复原测量起点或重新测量')
            for key in keys:
                if key in config and old.get(key) != config[key]:
                    raise DynamicResumeError(f'续测参数 {key} 与原记录不一致，请恢复原参数或重新测量')
        if mechanics is not None and saved.get('mechanics') != asdict(mechanics):
            raise DynamicResumeError('续测机构换算或行程限制与原记录不一致')
        if profile is not None and saved.get('hall_position', {}).get('profile') != asdict(profile):
            raise DynamicResumeError('霍尔偏置、幅值或电机规格与原记录不一致')
        previous = saved.get('bus', {}).get('force_zero', {}).get('offset_N', 0.)
        if not isinstance(previous, (int, float)) or not math.isfinite(previous):
            raise DynamicResumeError('原记录力置零基准无效')
        if force_zero is not None:
            current = force_zero['offset_N']
            if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in (previous, current)) or previous != current:
                raise DynamicResumeError('力置零基准与原记录不一致，不能混合续测')
        targets = dynamic_targets(old)
        data = []
        for name in FILES[1:]:
            path = folder/name
            data.append([_typed(row) for row in _read_clean(path)[0]] if path.is_file() else [])
        points, samples, forces = data
        pm, sm, fm = _index(points), _index(samples, True), _index(forces)
        if any(index > len(targets) for mapping in (pm, sm, fm) for index in mapping):
            raise DynamicResumeError('断点测点超出原往返计划')
        completed = 0
        for index, (cycle, direction, target) in enumerate(targets, 1):
            if index not in pm or index not in fm or len(sm.get(index, [])) != 1:
                break
            point, force, sample = pm[index][0], fm[index][0], sm[index][0]
            for row, key in ((point, 'target_mm'), (force, 'target_stroke_mm')):
                if (row.get('cycle') != cycle or row.get('direction') != direction
                        or row.get('acquisition_mode') != MODE or row.get(key) != target):
                    raise DynamicResumeError(f'第 {index} 点与原往返计划不一致')
            if not (force.get('valid_pair') is True and force.get('stationary') is False
                    and force.get('cruise') is True and force.get('fresh_force') is True
                    and force.get('force_samples') == 1 and point.get('hall_count') == 1):
                break
            original = force.get('force_unzeroed_N')
            if (force.get('force_zero_offset_N') != previous
                    or not isinstance(original, (int, float)) or not math.isfinite(original)
                    or not isinstance(force.get('force_N'), (int, float))
                    or not math.isclose(force['force_N'], original-previous, rel_tol=1e-9, abs_tol=1e-9)):
                raise DynamicResumeError(f'第 {index} 点的力置零基准或原始力值与配置不一致')
            required = [(force, 'force_N'), (force, 'position_mm'),
                        (point, 'magnetic_relative_mm'), (sample, 'sin_raw'), (sample, 'cos_raw'),
                        (sample, 'source_hall_position_mm'), (sample, 'comparison_magnetic_mm')]
            if not all(isinstance(row.get(key), (int, float)) and math.isfinite(row[key]) for row, key in required):
                break
            if any(sample.get(key) != value for key, value in
                   (('cycle', cycle), ('direction', direction))):
                raise DynamicResumeError('霍尔原始帧与测点编号不对应')
            completed = index
        keep = lambda rows: [row for row in rows if row['point_index'] <= completed]
        segments = [int(p.name.split('_')[-1]) for p in (folder/'previous_capture').glob('segment_*')
                    if p.is_dir() and p.name.split('_')[-1].isdigit()]
        return DynamicResume(folder, completed, keep(points), keep(samples), keep(forces),
                             saved, _hashes(folder), max(segments, default=0)+1)
    except DynamicResumeError:
        raise
    except (OSError, ValueError, KeyError, TypeError, OverflowError) as exc:
        raise DynamicResumeError('连续采集断点缺失或损坏：'+str(exc)) from exc


def resume_lead_in(config, completed):
    """Back up along the next leg, within the original travel envelope."""
    from prod_dynamic_capture import cruise_window_s, dynamic_targets
    targets = dynamic_targets(config)
    if completed >= len(targets):
        from prod_dynamic_route import starting_position
        return starting_position(config)
    _, direction, target = targets[completed]
    start, end = float(config['start_mm']), float(config['end_mm'])
    sign = (1 if end > start else -1)*(1 if direction == 'outbound' else -1)
    speed = float(config['actual_speed_mm_s'])
    distance = max(1.2, 2*speed*cruise_window_s(speed)+.05)
    return min(max(target-sign*distance, min(start, end)), max(start, end))


def prepare_files(resume):
    """Archive everything first, then atomically commit the validated prefix."""
    from prod_dynamic_capture import FORCE_FIELDS, DYNAMIC_POINT_FIELDS
    folder = resume.folder
    if _hashes(folder) != resume.source_hashes:
        raise DynamicResumeError('校验后断点文件发生变化，已取消续测，请重新检查记录')
    previous = folder/'previous_capture'/f'segment_{resume.segment}'
    previous.mkdir(parents=True, exist_ok=False)
    for path in folder.iterdir():
        if path.is_file():
            shutil.copy2(path, previous/path.name)
    for name, rows, fields in (
            ('hall_step_points', resume.rows, DYNAMIC_POINT_FIELDS),
            ('force_points', resume.force_rows, FORCE_FIELDS),
            ('point_hall_samples', resume.samples, None)):
        path = folder/(name+'.csv')
        if not rows and fields is None:
            # The archived tail remains available; first new frame sets schema.
            if path.exists():
                path.unlink()
            continue
        if fields is None:
            fields = list(rows[0])
        temporary = path.with_suffix('.csv.tmp')
        with temporary.open('w', encoding='utf-8-sig', newline='') as handle:
            writer = csv.DictWriter(handle, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)
        temporary.replace(path)
    # Every attempt has its own raw timeline; point_index remains global.
    for path in folder.iterdir():
        if path.is_file() and (path.name.startswith('raw_') or path.name in
                ('commands.json', 'segments.json', 'result.json', 'position_arrivals.csv')):
            path.unlink()
    (previous/'resume.json').write_text(json.dumps(dict(completed=resume.completed,
        next_point=resume.completed+1, source_sha256=resume.source_hashes), indent=2), encoding='utf-8')


def append_points(capture):
    for name in ('hall_step_points', 'point_hall_samples', 'force_points'):
        path = capture.folder/(name+'.csv')
        if path.is_file():
            with path.open(encoding='utf-8-sig', newline='') as handle:
                fields = next(csv.reader(handle))
            handle = path.open('a', encoding='utf-8', newline='')
            capture.files[name] = handle
            capture.writers[name] = csv.DictWriter(handle, fieldnames=fields)
