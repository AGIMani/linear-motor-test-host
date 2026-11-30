"""Validate explicitly missing Hall points in a completed continuous capture."""
import math


def _index(value):
    number = float(value)
    if not math.isfinite(number) or number != int(number):
        raise ValueError('连续霍尔测点序号必须为有限整数')
    return int(number)


def missing_hall_points(points, force_rows, config, state):
    """Accept recorded gaps, never unrecorded/truncated/tampered measurement rows."""
    from prod_dynamic_capture import dynamic_targets, MODE
    if config.get('acquisition_mode') != MODE or state.get('state') != 'completed':
        raise ValueError('只有已完成的连续采集可按明确缺点的有效样本拟合')
    targets = dynamic_targets(config)
    count = len(targets)
    if (_index(state['planned_points']) != count
            or _index(state.get('processed_points', -1)) != count
            or _index(state.get('force_points', -1)) != count
            or _index(state.get('points', -1)) != len(points)):
        raise ValueError('连续采集状态、有效点数或完整触发计划不一致')
    if len(force_rows) != count:
        raise ValueError('缺少完整的逐点力/霍尔触发记录，不能确认缺点原因')
    present = {}
    for point in points:
        index = _index(point['point_index'])
        if not 1 <= index <= count or index in present:
            raise ValueError('连续霍尔测点序号超出计划或重复')
        cycle, direction, target = targets[index-1]
        measured_target = float(point['target_mm'])
        if (_index(point['cycle']) != cycle or point['direction'] != direction
                or not math.isfinite(measured_target) or abs(measured_target-target) > 1e-6):
            raise ValueError('连续霍尔测点方向、趟次或位置与原计划不符')
        present[index] = point
    if list(present) != sorted(present):
        raise ValueError('连续霍尔有效测点未按原始计划顺序记录')
    missing = []
    for index, (row, (cycle, direction, target)) in enumerate(zip(force_rows, targets), 1):
        measured_target = float(row['target_stroke_mm'])
        if (_index(row['point_index']) != index or _index(row['cycle']) != cycle
                or row['direction'] != direction or row.get('acquisition_mode') != MODE
                or not math.isfinite(measured_target) or abs(measured_target-target) > 1e-6):
            raise ValueError('逐点触发记录不连续或与原计划不符')
        reason = str(row.get('hall_error') or '').strip()
        if index in present:
            if reason:
                raise ValueError('霍尔有效测点与缺点原因冲突')
        else:
            if not reason:
                raise ValueError(f'第 {index} 点没有明确的霍尔缺点记录，不能忽略文件缺失')
            missing.append(dict(point_index=index, cycle=cycle, direction=direction,
                                target_mm=target, reason=reason,
                                trigger_error=str(row.get('error_reason') or '')))
    return missing
