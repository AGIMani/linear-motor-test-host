"""Subtract the same workpiece's passive 1 mm/s force from fixed-vector scans."""
from __future__ import annotations

from bisect import bisect_left
from dataclasses import dataclass
import math
from pathlib import Path

from prod_calibration import read_csv
from prod_force_alignment import ALGORITHM
from prod_force_sweep import PASS, PLAN, REFERENCE, load_plan, read
from prod_vector_analysis import analyze_vector_scan


DIRECTIONAL_RULER = 'directional_ruler'


@dataclass(frozen=True)
class ForceBaseline:
    positions: tuple
    components: tuple  # One (cogging, signed outbound friction) pair or None per target.
    step_mm: float
    metadata: dict
    break_before: frozenset = frozenset()

    def at(self, x):
        """Interpolate adjacent measured pairs; never cross a missing pair or endpoint."""
        i = bisect_left(self.positions, x)
        if i < len(self.positions) and self.positions[i] == x:
            return self.components[i]
        if i == 0 or i == len(self.positions):
            return None
        a, b = self.components[i-1:i+1]
        gap = self.positions[i] - self.positions[i-1]
        if a is None or b is None or self.positions[i] in self.break_before or gap > self.step_mm + 1e-7:
            return None
        t = (x - self.positions[i-1]) / gap
        return tuple(first + t*(last-first) for first, last in zip(a, b))


def _number(value, name):
    try:
        n = float(value)
    except (TypeError, ValueError, OverflowError):
        n = math.nan
    if not math.isfinite(n):
        raise ValueError('缺少有效的' + name)
    return n


def vector_point_sources(raw, config):
    """Include separately acquired supplements only after confirmed shutdown, with identical coordinates."""
    yield raw/'points.csv'
    for directory in sorted(raw.glob('电流补测_*')):
        if not (directory/'result.json').is_file():
            continue
        receipt = read(directory/'result.json')
        if receipt.get('state') != 'completed' or not all(receipt.get(k) is True for k in ('stop_confirmed','shutdown_confirmed')):
            continue
        metadata = read(directory/'config.json')
        if bool(metadata.get('simulated')) != bool(read(raw/'config.json').get('simulated')):
            raise ValueError('电流补测记录与原测量的实机或模拟模式不同')
        extra = metadata['config']
        selected = extra['retest_angles']
        ids = [2*i+k for i,a in enumerate(config['angles_deg']) if a in selected for k in (1,2)]
        if (not ids or receipt['complete_scans'] != ids or not extra.get('current_attempt_base')
                or any(extra.get(k) != config.get(k) for k in
                       ('node','angles_deg','start_mm','end_mm','pwm','scale_zero_absolute_mm','scale_coordinate_sign',
                        'speed_mm_s','actual_speed_mm_s'))):
            raise ValueError('电流补测的坐标、扫描参数或往返记录与原测量不一致')
        yield directory/'points.csv'


def _read_thrust_capture(vector_folder, effective):
    folder = Path(vector_folder)/'自动往返原始数据'
    config = read(folder/'config.json')['config']
    capture = read(folder/'result.json')
    from prod_vector_scan import THRUST_ANGLES
    if config.get('experiment') != 'thrust_scan' or tuple(config.get('angles_deg') or ()) != THRUST_ANGLES:
        raise ValueError('原始记录不属于当前四角度推力系数实验；其他角度计划可查看历史报告')
    if (capture.get('state') != 'completed' or capture.get('shutdown_confirmed') is not True
            or capture.get('stop_confirmed') is not True or
            sorted(capture.get('complete_scans', [])) != list(range(1, 2 * len(THRUST_ANGLES) + 1))):
        raise ValueError('固定矢量采集缺少完整的往返或停稳、关断确认')
    rows = []
    for source in vector_point_sources(folder, config):
        batch = read_csv(source)
        # Older captures recorded the error but left its interval blank.
        need_gap = [r for r in batch if not r.get('current_A') and not r.get('pwm_gap_ms') and r.get('force_t')]
        from prod_vector_resume import acquisition_groups
        for part, missing in acquisition_groups(source.parent, need_gap):
            pwm = part/'raw_pwm.csv'
            if not pwm.is_file():
                continue
            from bench_current_retest import adc_timestamps
            times = adc_timestamps(pwm)
            for r in missing:
                i = bisect_left(times, float(r['force_t']))
                if 0 < i < len(times):
                    r['pwm_gap_ms'] = (times[i]-times[i-1])*1000
        for row in batch:
            if source.parent != folder and int(row.get('current_attempt') or 0) < 1:
                raise ValueError('独立补测数据缺少补测轮次')
            row['source_run'] = row.get('capture_part') or source.parent.name
            rows.append(row)
    for row in rows:
        for key in ('valid', 'valid_pair', 'cruise', 'pwm_valid_pair'):
            row[key] = str(row.get(key, '')).lower() in ('true', '1')
        for key in ('absolute_position_mm', 'position_mm', 'net_force_N', 'current_A',
                    'theta_i_deg', 'force_std_N', 'command_deg', 'force_N', 'alpha_A', 'beta_A', 'temperature_C', 'force_t'):
            val = row.get(key)
            row[key] = float(val) if val not in ('', None) else None
        for key in ('scan_id', 'point_index'):
            row[key] = int(row[key])
    if effective:
        from bench_current_retest import resolve_currents, position_tolerance
        rows, _ = resolve_currents(rows, position_tolerance(config))
    return rows, config, capture['complete_scans']


def read_vector_capture(vector_folder, *, thrust_scan=False, effective=True):
    if thrust_scan:
        return _read_thrust_capture(vector_folder, effective)
    from prod_angle_resume import capture_dir
    folder = capture_dir(vector_folder)
    config = read(folder/'config.json')['config']
    capture = read(folder/'result.json')
    if (capture.get('state') != 'completed' or capture.get('shutdown_confirmed') is not True
            or capture.get('stop_confirmed') is not True or
            sorted(capture.get('complete_scans', [])) != list(range(1, 17))):
        raise ValueError('电角度采集缺少完整的八矢量往返或停稳、关断确认')
    rows = read_csv(folder/'points.csv')
    for row in rows:
        for key in ('valid', 'valid_pair', 'cruise', 'pwm_valid_pair'):
            row[key] = str(row.get(key, '')).lower() in ('true', '1')
        for key in ('absolute_position_mm', 'position_mm', 'net_force_N', 'current_A',
                    'theta_i_deg', 'force_std_N', 'command_deg', 'force_N'):
            val = row.get(key)
            row[key] = float(val) if val not in ('', None) else None
        for key in ('scan_id', 'point_index'):
            row[key] = int(row[key])
    return rows, config, capture['complete_scans']


def pending_current_record(session, task):
    from bench_current_retest import resolve_currents, position_tolerance
    if session is None or task != 'thrust_scan':
        raise ValueError('请先恢复需要补测电流的工件记录')
    record = session.data['measurements'].get(task) or {}
    if not record.get('folder'):
        raise ValueError('所选工件没有本项的往返采集记录')
    folder = session.folder/record['folder']
    rows, cfg, _ = read_vector_capture(folder, thrust_scan=task == 'thrust_scan', effective=False)
    outstanding = resolve_currents(rows, position_tolerance(cfg))[1]['pending']
    if task == 'thrust_scan':
        from bench_force_coverage import force_coverage, pending_force_angles
        _, intervals = force_coverage(rows, cfg, cfg['angles_deg'])
        outstanding += len(pending_force_angles(intervals))
    previous_audit = (record.get('result') or {}).get('current_retest') or {}
    if (not outstanding and not previous_audit.get('pending') and not record.get('current_retest_active')
            and not (record.get('result') or {}).get('force_retest_angles')):
        raise ValueError('本次记录的力和电流均已测齐' if task == 'thrust_scan' else '本次记录的电流均已测齐')
    return folder, record


def _same_workpiece(first, second):
    return all(first.get(k) is not None and first[k] == second.get(k)
               for k in ('serial', 'profile', 'motor_id'))


def load_force_baseline(hall_folder, recipe, vector_config, *, simulated, force_zero, hall_result=None):
    """Read only the active Hall task's completed reference-speed capture."""
    folder = Path(hall_folder)
    setup = read(folder/'测试配置.json')
    raw = read(folder/'原始数据'/'config.json')
    config = raw['config']
    if (not _same_workpiece(recipe, setup['recipe']) or setup.get('simulated') is not simulated
            or raw.get('simulated') is not simulated):
        raise ValueError('齿槽力、摩擦力基线与当前工件、电机或模拟模式不一致')
    if (read(folder/'原始数据'/'result.json').get('state') != 'completed'
            or config.get('acquisition_mode') != 'continuous_position_trigger'):
        raise ValueError('齿槽力、摩擦力实验缺少完整的动态测力往返')
    if config.get('speed_mm_s') != REFERENCE or vector_config.get('speed_mm_s') != REFERENCE:
        raise ValueError('电角度扫描和齿槽力、摩擦力基线都须使用 1 mm/s 设定速度')
    actual = _number(config.get('actual_speed_mm_s'), '齿槽力、摩擦力实验驱动指令速度')
    if actual <= 0 or ('actual_speed_mm_s' in vector_config and
                        not math.isclose(actual, vector_config['actual_speed_mm_s'], abs_tol=1e-8)):
        raise ValueError('两次往返的驱动指令速度不一致')

    origin = raw.get('origin') or [config.get('scale_reference_mm'), config.get('coordinate_sign')]
    reference = _number(vector_config.get('scale_zero_absolute_mm'), '电角度磁栅零点')
    sign = vector_config.get('scale_coordinate_sign')
    if (sign not in (-1, 1) or len(origin) != 2 or sign != origin[1]
            or not math.isclose(reference, _number(origin[0], '齿槽力、摩擦力实验磁栅零点'), abs_tol=1e-6, rel_tol=0)):
        raise ValueError('两项实验的磁栅零点或坐标正方向不一致')
    hall_stroke = _number(config.get('end_mm'), '基线终点') - _number(config.get('start_mm'), '基线起点')
    vector_stroke = _number(vector_config.get('end_mm'), '扫描终点') - vector_config.get('start_mm', 0.)
    if hall_stroke*vector_stroke <= 0:
        raise ValueError('两项实验的物理去程方向不一致')
    hall_zero = raw.get('bus', {}).get('force_zero') or setup.get('force_zero', {})
    offset = _number(hall_zero.get('offset_N', 0.), '齿槽力、摩擦力实验测力零偏')
    if offset != _number((force_zero or {}).get('offset_N', 0.), '电角度实验测力零偏'):
        raise ValueError('两项实验的测力零偏不一致')

    sweep_id = None
    if (folder/PLAN).is_file():
        plan = load_plan(folder)
        if not any(r['requested_mm_s'] == REFERENCE for r in plan['completed']):
            raise ValueError('齿槽力、摩擦力实验尚未完成本轮 1 mm/s 档')
        entry = read(folder/PASS)
        sweep_id = plan['run_id']
        if (entry['run_id'] != sweep_id or entry['round_trip']['requested_mm_s'] != REFERENCE or
                (hall_result is not None and hall_result.get('speed_sweep', {}).get('run_id') != sweep_id)):
            raise ValueError('1 mm/s 基线与本轮三档记录不一致')
        result, filename = entry['result'], PASS
    else:
        result = hall_result if hall_result is not None else read(folder/'结果.json')
        if result.get('speed_sweep'):
            raise ValueError('三档齿槽力、摩擦力实验缺少本轮速度记录')
        filename = '结果.json'
    if 'recipe' in result and not _same_workpiece(recipe, result['recipe']):
        raise ValueError('齿槽力、摩擦力结果不属于当前工件')
    from prod_workflow import spatial_hall_result
    force = spatial_hall_result(result, folder, recalculate=True)['force']
    alignment = force.get('alignment') or {}
    if alignment.get('algorithm') != ALGORITHM:
        raise ValueError('缺少可核验的去回程力位置对齐结果与原始测力记录')
    step = _number(config.get('step_mm'), '齿槽力、摩擦力实验采样间距')
    if step <= 0:
        raise ValueError('齿槽力、摩擦力实验采样间距必须大于零')
    grid = {}
    break_before = frozenset()
    directional = (alignment.get('status') == 'unreliable'
                   and alignment.get('reason_code') == 'weak_shape_correlation')
    if directional:
        from prod_timed_compensation import verified_directional_force_pairs
        try:
            pairs = verified_directional_force_pairs(folder/'原始数据', config)
        except (OSError, ValueError, KeyError, TypeError, OverflowError) as exc:
            raise ValueError('同向力基线的原始磁栅与读力时标复核未通过：' + str(exc)) from exc
        grid = {p['x']: (p['cogging'], p['friction']) if p['valid'] else None for p in pairs}
        break_before = frozenset(p['x'] for p in pairs if not p['joined'])
    elif alignment.get('status') in ('applied', 'no_shift', 'measured_position'):
        for pair in force['pairs']:
            x = _number(pair.get('target_stroke_mm'), '基线共同位置')
            if x in grid:
                raise ValueError('力基线包含重复共同位置')
            grid[x] = None
            if pair.get('status') == '已配对':
                grid[x] = (_number(pair.get('cogging_force_N'), '齿槽力（N）'),
                           _number(pair.get('friction_force_N'), '有符号摩擦力（N）'))
    else:
        raise ValueError('去回程力位置对齐需复核：' + (alignment.get('reason') or '无法可靠估计位置差'))
    spatial = {key: alignment[key] for key in
               ('algorithm', 'status', 'shift_mm', 'outbound_shift_mm', 'return_shift_mm', 'reason')}
    positions = tuple(sorted(grid))
    good = [x for x in positions if grid[x] is not None]
    if len(good) < 2:
        raise ValueError('1 mm/s 基线有效共同位置不足')
    metadata = dict(state='applied', source=f'{folder.name}/{filename}', speed_mm_s=REFERENCE,
                    actual_speed_mm_s=actual, baseline_points=len(good), min_position_mm=good[0],
                    max_position_mm=good[-1], scale_reference_mm=reference, coordinate_sign=sign,
                    force_offset_N=offset, alignment=spatial, interpolation='相邻有效共同位置线性插值，仅限基线实测范围',
                    friction_convention='去程减去齿槽力与有符号摩擦力之和；回程减去齿槽力与有符号摩擦力之差')
    if directional:
        metadata.update(baseline_mode=DIRECTIONAL_RULER,
                        baseline_method='按原始读力时刻复核磁栅位置，去程扣同位置去程基线，回程扣同位置回程基线，未平移')
    if sweep_id:
        metadata['sweep_id'] = sweep_id
    return ForceBaseline(positions, tuple(grid[x] for x in positions), step, metadata, break_before)


def analyze_compensated(vector_folder, hall_folder, hall_result=None):
    """Replay raw force, keep measured current and refit the eight corrected force peaks."""
    setup = read(Path(vector_folder)/'测试配置.json')
    rows, config, completed = read_vector_capture(vector_folder)
    baseline = load_force_baseline(hall_folder, setup['recipe'], config, simulated=setup['simulated'],
                                   force_zero=setup.get('force_zero'), hall_result=hall_result)
    corrected = []
    for row in rows:
        if (row.get('kind') != 'excited' or row.get('scan_id') not in completed
                or not row['valid'] or not row['cruise']
                or not all(row[k] is not None and math.isfinite(row[k]) for k in
                           ('current_A', 'theta_i_deg', 'force_std_N', 'net_force_N',
                            'absolute_position_mm', 'position_mm', 'command_deg'))
                or row['current_A'] < config['min_current_A']):
            continue
        x = _number(row['position_mm'], '采样位置')
        absolute = _number(row['absolute_position_mm'], '磁栅绝对位置')
        expected_x = (absolute - config['scale_zero_absolute_mm']) * config['scale_coordinate_sign']
        if abs(expected_x - x) > 1e-6:
            raise ValueError('电角度采样位置与磁栅零点不一致')
        components = baseline.at(x)
        if components is None:
            continue
        cog, friction = components
        leg = row['leg']
        if leg not in ('forward', 'reverse'):
            raise ValueError('电角度扫描包含未知去回程方向')
        signed_friction = friction if leg == 'forward' else -friction
        force = _number(row['net_force_N'], '实测力（N）')
        corrected.append(dict(row, original_force_N=force, cogging_force_N=cog,
                              directional_friction_N=signed_friction,
                              net_force_N=force-cog-signed_friction))
    if not corrected:
        raise ValueError('电角度有效匀速数据与齿槽力、摩擦力实验基线没有可配对的位置')
    result = analyze_vector_scan(corrected, config, completed,
                                 position_allowed=lambda pos: baseline.at(pos) is not None)
    if any(baseline.at(point['position_mm']) is None for point in result['thrust_points']):
        raise ValueError('电角度力峰位置不在连续有效的齿槽力、摩擦力基线内')
    result['force_compensation'] = dict(baseline.metadata, valid_samples=len(corrected))
    return result, corrected
