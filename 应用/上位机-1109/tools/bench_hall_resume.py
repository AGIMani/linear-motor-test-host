"""霍尔联测断点：从已完成的停稳测点继续，不重采、不混用旧数据。

断点的唯一依据是采集目录里的三个逐点文件：
  hall_step_points.csv    每个完成测点一行（最后写入）
  point_hall_samples.csv  每个测点的逐帧霍尔样本
  force_points.csv        每个测点的力汇总

断电/失败可能停在三次写入之间，所以续测前要把三个文件裁到同一个完整前缀：
最后一个测点只有在“点行、hall_count 帧、力行”都齐全时才算完成，否则该点重采。
skipped_points.json 单独提交明确跳过的计划点；游标包含有效点及跳过点，原序号不重排。
裁完后 config.json / mechanics / 测点计划必须与本次一致，才允许继续。
"""
from __future__ import annotations

import csv
import hashlib
import io
import json
import math
import shutil
from dataclasses import dataclass, field
from pathlib import Path


class HallResumeError(RuntimeError):
    pass


def _read_clean(path):
    """Read a CSV written incrementally; drop a half-written last line after power loss."""
    data = Path(path).read_bytes()
    dropped = False
    if data and not data.endswith(b"\n"):
        cut = data.rfind(b"\n")
        data = data[:cut+1] if cut >= 0 else b""
        dropped = True
    return list(csv.DictReader(io.StringIO(data.decode("utf-8-sig")))), dropped


def _header(path):
    with Path(path).open(encoding="utf-8-sig", newline="") as handle:
        return next(csv.reader(handle), [])


def _write_csv(path, rows):
    path = Path(path)
    header = _header(path)
    if not header:
        raise HallResumeError(f"{path.name} 没有表头，不能续测")
    temporary = path.with_suffix(path.suffix+".tmp")
    with temporary.open("w", encoding="utf-8-sig", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=header)
        writer.writeheader()
        writer.writerows(rows)
    temporary.replace(path)


def _int(value):
    return int(float(value))


def _float(value):
    text = "" if value is None else str(value).strip()
    return "" if text == "" else float(text)


def _bool(value):
    return str(value).strip().lower() in ("1", "true", "yes", "是")


def _sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


@dataclass
class HallResume:
    folder: Path
    segment: int
    completed: int
    rows: list[dict]
    force_rows: list[dict]
    saved_config: dict
    source_hashes: dict = field(default_factory=dict)
    pending_move_completed: bool = False
    skipped_points: list[dict] = field(default_factory=list)


def read_skipped_points(folder):
    path = Path(folder)/'skipped_points.json'
    if not path.is_file():
        return []
    try:
        rows = json.loads(path.read_text(encoding='utf-8-sig'))
        if not isinstance(rows, list):
            raise ValueError('跳过记录必须是列表')
        previous = 0
        for row in rows:
            index = _int(row['point_index'])
            if index <= previous or float(row['point_index']) != index:
                raise ValueError('跳过点序号须递增且不能重复')
            if (row['reason_code'] != 'position_no_progress' or not row['reason']
                    or _int(row['cycle']) != 1 or row['direction'] not in ('outbound', 'return')):
                raise ValueError('跳过原因或去回程标记无效')
            if not all(math.isfinite(float(row[k])) for k in
                       ('target_mm', 'start_mm', 'end_mm', 'target_error_mm', 'progress_mm', 'host_s')):
                raise ValueError('跳过点位置/时间无效')
            if abs(float(row['end_mm'])-float(row['target_mm'])-float(row['target_error_mm'])) > 1e-6:
                raise ValueError('跳过点误差与位置不一致')
            previous = index
        return rows
    except (ValueError, TypeError, KeyError, OverflowError) as exc:
        raise HallResumeError('跳过测点记录损坏，请保留原数据并检查：'+str(exc)) from exc


def validate_recorded_targets(points, skipped, config, completed):
    """Validate original grid indices, not row offsets in a sparse point CSV."""
    from bench_hall_steps import capture_targets
    targets = capture_targets(config)
    indices = []
    for row in list(points)+list(skipped):
        index = _int(row['point_index'])
        if not 1 <= index <= min(completed, len(targets)):
            raise HallResumeError(f'第 {index} 点超出当前测点计划')
        cycle, direction, target = targets[index-1]
        if (_int(row['cycle']) != cycle or row['direction'] != direction
                or not math.isfinite(float(row['target_mm']))
                or abs(float(row['target_mm'])-target) > 1e-6):
            raise HallResumeError(f'第 {index} 点与当前测点计划不一致；请恢复原参数，或重新开始测量')
        indices.append(index)
    if sorted(indices) != list(range(1, completed+1)):
        raise HallResumeError('有效测点与跳过记录未组成完整计划前缀，不能重新编号或跨点续测')
    return targets


def _normalise_point(row, index):
    row = dict(row)
    if _int(row.get("point_index", 0)) != index:
        raise HallResumeError(f"测点序号不连续：第 {index} 行是 {row.get('point_index')!r}")
    if _int(row.get("cycle", 1)) != 1 or row.get("direction") not in ("outbound", "return"):
        raise HallResumeError(f"第 {index} 点不是一次往返的去/回程记录")
    row["point_index"] = index
    row["cycle"] = 1
    # CSV readers return strings; resumed rows share plotting/analysis with
    # newly captured numeric rows. Preserve labels and optional empty fields.
    from bench_hall_steps import POINT_FIELDS
    labels = {'direction', 'motor_size', 'comparison_position_source'}
    integers = {'point_index', 'cycle', 'magnetic_coordinate_sign', 'plot_scale_sign',
                'hall_count', 'scale_count', 'motor_count', 'first_hall_seq',
                'last_hall_seq', 'motor_id'}
    for key in POINT_FIELDS:
        if key in row and key not in labels:
            row[key] = _int(row[key]) if key in integers and row[key] not in ('', None) else _float(row[key])
    row['target_mm'] = float(row['target_mm'])
    row['magnetic_relative_mm'] = float(row['magnetic_relative_mm'])
    if not math.isfinite(row["target_mm"]) or not math.isfinite(row["magnetic_relative_mm"]):
        raise HallResumeError(f"第 {index} 点位置不是有限数")
    return row


def _normalise_force(row, index):
    row = dict(row)
    row["point_index"] = index
    row["cycle"] = _int(row.get("cycle", 1))
    for key in ("target_stroke_mm", "position_mm", "force_N", "force_std_N", "force_raw",
                "start_mono_s", "end_mono_s"):
        if key in row:
            row[key] = _float(row[key])
    for key in ("valid_pair", "stationary"):
        if key in row:
            row[key] = _bool(row[key])
    if "force_samples" in row:
        row["force_samples"] = _int(row["force_samples"] or 0)
    return row


def _consistent_prefix(points, samples, forces, skipped=()):
    """Prefix of complete point commits or explicit, non-sampled skips."""
    def indexed(rows):
        result = {}
        previous = 0
        for row in rows:
            index = _int(row.get('point_index', 0))
            if index <= previous:
                raise HallResumeError('测点序号重复或顺序异常，禁止混合续测')
            previous = index
            result[index] = row
        return result
    point_map, force_map, skip_map = map(indexed, (points, forces, skipped))
    by_point = {}
    for sample in samples:
        by_point.setdefault(_int(sample["point_index"]), []).append(sample)
    if set(skip_map) & (set(point_map) | set(force_map) | set(by_point)):
        raise HallResumeError('同一测点同时存在跳过与采样记录，禁止混用')
    completed = 0
    for index in range(1, len(point_map)+len(skip_map)+1):
        if index in skip_map:
            completed = index
            continue
        point = point_map.get(index)
        if point is None:
            break
        expected = _int(point.get("hall_count", 0))
        frames = by_point.get(index, [])
        if expected < 5 or len(frames) != expected or index not in force_map:
            break
        force=force_map[index]
        try:
            valid=(_int(force.get('point_index',0))==index and _bool(force.get('valid_pair'))
                   and _bool(force.get('stationary')) and force.get('direction')==point['direction']
                   and _int(force.get('cycle',0))==_int(point['cycle'])
                   and all(math.isfinite(float(force[k])) for k in ('force_N','position_mm','target_stroke_mm'))
                   and abs(float(force['target_stroke_mm'])-float(point['target_mm']))<=1e-6)
        except (ValueError,KeyError,TypeError):
            valid=False
        if not valid:
            break
        completed = index
    return completed


def prepare_resume(folder, config=None, mechanics=None):
    """Load, repair and validate one Hall capture folder; raises before any motion."""
    folder = Path(folder)
    points_file = folder/"hall_step_points.csv"
    samples_file = folder/"point_hall_samples.csv"
    force_file = folder/"force_points.csv"
    config_file = folder/"config.json"
    skipped_file = folder/'skipped_points.json'
    skipped = read_skipped_points(folder)
    for path in (points_file, config_file):
        if not path.is_file():
            raise HallResumeError(f"缺少续测文件：{path.name}；本项不能从断点继续")

    points, drop_points = _read_clean(points_file)
    if points or not skipped:
        for path in (samples_file, force_file):
            if not path.is_file():
                raise HallResumeError(f'缺少续测文件：{path.name}；本项不能从断点继续')
    samples, drop_samples = _read_clean(samples_file) if samples_file.is_file() else ([], False)
    forces, drop_forces = _read_clean(force_file) if force_file.is_file() else ([], False)
    if not points and not skipped:
        raise HallResumeError("上次采集没有完成任何测点，不能从断点继续；请重新开始测量")

    completed = _consistent_prefix(points, samples, forces, skipped)
    if completed <= 0:
        raise HallResumeError("上次采集没有完整测点（点行/霍尔帧/力行不齐），请重新开始测量")
    prefix = lambda rows: [row for row in rows if _int(row['point_index']) <= completed]
    kept_points, kept_forces, kept_samples, kept_skipped = map(prefix, (points, forces, samples, skipped))
    repair = (any(len(a) != len(b) for a, b in ((points, kept_points), (forces, kept_forces),
               (samples, kept_samples), (skipped, kept_skipped))) or drop_points or drop_samples or drop_forces)
    saved = json.loads(config_file.read_text(encoding="utf-8-sig"))
    segment = 1+len(list((folder/"previous_capture").glob("segment_*")))
    # Check the complete prefix and coordinate frame before modifying any CSV.
    rows = [_normalise_point(row, _int(row['point_index'])) for row in kept_points]
    force_rows = [_normalise_force(row, _int(row['point_index'])) for row in kept_forces]
    resume = HallResume(folder=folder, segment=segment, completed=completed,
                        rows=rows, force_rows=force_rows, saved_config=saved, skipped_points=kept_skipped)
    validate_resume_config(resume, config, mechanics)
    previous = folder/"previous_capture"/f"segment_{segment}"
    previous.mkdir(parents=True, exist_ok=True)
    if repair:
        backup=previous/'checkpoint_before_repair'
        backup.mkdir()
        for path in (points_file,samples_file,force_file,config_file,skipped_file):
            if path.is_file():
                shutil.copy2(path,backup/path.name)
        # A crash can leave a point row without its hall frames/force row, a
        # half-written last line, or frames from the point being sampled.
        # Re-measure that point and rewrite all three files to one clean prefix.
        for path, kept in ((points_file, kept_points), (samples_file, kept_samples), (force_file, kept_forces)):
            if path.is_file():
                _write_csv(path, kept)
        if len(kept_skipped) != len(skipped):
            temporary = skipped_file.with_suffix('.json.tmp')
            temporary.write_text(json.dumps(kept_skipped, ensure_ascii=False, indent=2), encoding='utf-8')
            temporary.replace(skipped_file)

    resume.source_hashes={path.name: _sha256(path)
                         for path in (points_file,samples_file,force_file,config_file,skipped_file) if path.is_file()}
    # Keep the interrupted attempt's config even if the resume later aborts
    # before seed_resume_files runs.
    (previous/"config.json").write_text(
        json.dumps(saved, ensure_ascii=False, indent=2), encoding="utf-8")
    return resume


def validate_resume_config(resume, config, mechanics):
    """Reject a checkpoint captured with different mechanics, grid or zero."""
    if config is None:
        return
    saved = (resume.saved_config or {}).get("config", {})
    keys = ("step_mm", "start_mm", "end_mm", "cycles", "combined_force_hall", "arrival_mm",
            "step_settle_s", "step_sample_s", "step_stability_mm", "pair_gap_s", "plot_scale_sign",
            "can_motor_id", "motor_size", "small_firmware", "scale_reference_mm", "coordinate_sign")
    for key in keys:
        if key in config and key in saved and saved[key] != config[key]:
            raise HallResumeError(f"续测参数 {key} 与上次不一致（上次 {saved[key]!r}，本次 {config[key]!r}）；"
                                  "请恢复原设置，或重新开始测量")
    if mechanics is not None and isinstance(resume.saved_config.get("mechanics"), dict):
        old = resume.saved_config["mechanics"]
        for key in ("mm_per_rev", "pulses_per_rev", "direction", "minimum_mm", "maximum_mm"):
            if key in old and old[key] != getattr(mechanics, key):
                raise HallResumeError(f"续测机构参数 {key} 与上次不一致；请恢复原设置，或重新开始测量")
    targets = validate_recorded_targets(resume.rows, resume.skipped_points, config, resume.completed)
    if not 0 < resume.completed < len(targets):
        raise HallResumeError(f"已完成 {resume.completed}/{len(targets)} 点，不需要从断点继续")


def seed_resume_files(capture, resume):
    """Rotate the previous attempt's raw files and append the point-level CSVs.

    Must run before the first new sample is written. The point CSVs were already
    trimmed by prepare_resume, so appending never mixes an incomplete point.
    """
    folder = Path(capture.folder)
    previous = folder/"previous_capture"/f"segment_{resume.segment}"
    previous.mkdir(parents=True, exist_ok=True)
    for name in ("raw_scale.csv", "raw_stepper.csv", "raw_force.csv", "raw_hall.csv",
                 "position_arrivals.csv",
                 "commands.json", "result.json", "通信诊断.json",
                 "hall_step_comparison.svg", "hall_step_comparison.png",
                 "测量曲线.svg", "测量曲线.png"):
        path = folder/name
        if path.is_file():
            path.replace(previous/name)
    (previous/"config.json").write_text(
        json.dumps(resume.saved_config, ensure_ascii=False, indent=2), encoding="utf-8")

    for name in ("point_hall_samples", "force_points"):
        path = folder/(name+".csv")
        if not path.is_file():
            if not resume.rows and resume.skipped_points:
                # No accepted samples yet. The first new point creates the CSV
                # using its real fields, with no synthetic placeholder data.
                continue
            raise HallResumeError(f"缺少续测文件：{name}.csv")
        header = _header(path)
        handle = path.open("a", encoding="utf-8", newline="")
        capture.files[name] = handle
        capture.writers[name] = csv.DictWriter(handle, fieldnames=header)


def validate_resume_live(resume, start, hall_sample, motor, mechanics):
    """Read-only checks after the axis is stopped at the resume position."""
    if motor is None or motor.alarm or motor.state != 2 or abs(motor.speed_rps) > .01:
        raise HallResumeError("续测前步进必须停稳且无报警")
    mechanics.check_position(start.value)
    if hall_sample is None or not math.isfinite(hall_sample.hall_mm):
        raise HallResumeError("续测前没有有效的霍尔帧")
    last = max(resume.rows+resume.skipped_points, key=lambda row: _int(row['point_index']))
    return dict(completed=resume.completed, resumed_from=float(last['target_mm']),
                current_mm=start.value)
