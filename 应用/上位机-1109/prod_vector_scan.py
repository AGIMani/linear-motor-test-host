"""Production fixed-vector round trips, using the force-peak bench protocol."""
from __future__ import annotations

import csv
from contextlib import nullcontext
from dataclasses import asdict
import json
import math
from pathlib import Path
import re


PWM_OFF_UNCONFIRMED = '励磁关闭尚未确认，点击测量时将复核原电机的关断反馈'
STEPPER_STOP_UNCONFIRMED = '步进停止尚未确认，点击测量时将复核台架的停稳反馈'


class VectorStopUnconfirmed(RuntimeError):
    """Output may still be active; propagate both confirmations to the GUI interlock."""

    def __init__(self, error, *, pwm_off, stepper_stopped, channel, node):
        self.stop_errors = []
        self.unconfirmed_pwm_target = None if pwm_off else (str(channel), int(node))
        if not pwm_off:
            self.stop_errors.append(PWM_OFF_UNCONFIRMED)
        if not stepper_stopped:
            self.stop_errors.append(STEPPER_STOP_UNCONFIRMED)
        super().__init__('；'.join(filter(None, (error, *self.stop_errors))))


ANGLES = tuple(range(0, 360, 45))
THRUST_ANGLES = (0, 30, 60, 90)
THRUST_SPEED_MM_S = 3.0
VECTOR_TASKS = ('thrust_scan', 'elec_alignment')
VECTOR_ARRIVAL_MM = .05
VECTOR_ANGLE_WAIT_S = 5.0
SCAN_FIELDS = (
    'angles_deg', 'pwm', 'force_limit_N', 'speed_mm_s', 'end_mm', 'nominal_period_mm',
    'min_prominence_N', 'fit_error_deg', 'current_limit_A',
    'excitation_timeout_s', 'point_timeout_s', 'arrival_mm', 'force_q_sign', 'peak_sign',
)


def _angle_wait_s(task):
    return 0.0 if task == 'thrust_scan' else VECTOR_ANGLE_WAIT_S


def vector_endpoint_config(config):
    # Older captures shared one tolerance for motion and for matching measured samples.
    if config.get('experiment') == 'thrust_scan':
        from prod_thrust_scan import PEAK_WINDOWS_MM
        window = PEAK_WINDOWS_MM.get(config.get('motor_profile'))
        if window is not None:
            start, end = float(config['start_mm']), float(config['end_mm'])
            lo, hi = sorted((start, end))
            if hi < window[0] or lo > window[1]:
                raise ValueError(f'推力系数计划行程 {start:g} 至 {end:g} mm 与该机型取峰范围 '
                                 f'{window[0]:g} 至 {window[1]:g} mm 无重叠，请核对工件行程及方向。')
    effective = dict(config, arrival_mm=VECTOR_ARRIVAL_MM)
    effective.setdefault('sample_position_tolerance_mm', config.get('arrival_mm', .1))
    effective.setdefault('arrival_correction_limit_mm', .5)
    return effective


def vector_scan_config(recipe, bench_cfg, overrides=None, *, task='elec_alignment', preflight_flash=None):
    from bench_force_angle_math import DEFAULTS, validate_config
    from bench_stepper import Mechanics

    angles = {'thrust_scan': THRUST_ANGLES, 'elec_alignment': ANGLES}[task]
    force_limit = bench_cfg.get('force_limit_N')
    speed = THRUST_SPEED_MM_S if task == 'thrust_scan' else 1.
    cfg = dict(DEFAULTS, experiment=task, angles_deg=list(angles), pwm=1400, speed_mm_s=speed, cooldown_s=_angle_wait_s(task),
               sample_position_tolerance_mm=.1, force_q_sign=1, peak_sign=1, temperature_limit_C=None,
               nominal_period_mm=float(recipe['nominal_pitch_mm']),
               force_limit_N=min(88., float(force_limit)) if force_limit else 88.,
               node=int(recipe['motor_id']), start_mm=float(recipe['start_mm']),
               end_mm=float(recipe['end_mm']), accel=int(bench_cfg['accel_rps2']),
               decel=int(bench_cfg['decel_rps2']))
    for key, value in (overrides or {}).items():
        if key == 'temperature_limit_C':
            continue  # Older first-test settings may include the former host limit.
        if key not in SCAN_FIELDS:
            raise ValueError('未知的力峰扫描参数：' + key)
        if key == 'angles_deg':
            if isinstance(value, str):
                value = [v for v in re.split(r'[,，;；\s]+', value.strip()) if v]
            cfg[key] = [float(v) % 360 for v in value]
        elif value is not None and str(value).strip():
            # Legacy overrides also set the position tolerance for matching samples.
            cfg['sample_position_tolerance_mm' if key == 'arrival_mm' else key] = float(value)

    if task == 'thrust_scan':
        cfg['motor_profile'] = recipe.get('profile')
        if (preflight_flash or {}).get('alignment_range'):
            from prod_position_lut import alignment_stroke
            cfg['start_mm'], cfg['end_mm'] = alignment_stroke(recipe, preflight_flash)
            cfg['alignment_range'] = preflight_flash['alignment_range']
        cfg = vector_endpoint_config(cfg)
    else:
        cfg['arrival_mm'] = cfg.pop('sample_position_tolerance_mm')
    if task == 'thrust_scan' and tuple(cfg['angles_deg']) != THRUST_ANGLES:
        raise ValueError('推力系数须依次扫描 0 至 90°，每次增加 30°')
    if task == 'elec_alignment' and (len(cfg['angles_deg']) != 8 or set(cfg['angles_deg']) != set(ANGLES)):
        raise ValueError('电角度标定须各扫描一次 0、45、90、135、180、225、270 和 315°')
    if cfg['force_q_sign'] not in (-1, 1):
        raise ValueError('力传感器极性请选择 +Iq 或 −Iq')
    if force_limit and cfg['force_limit_N'] > float(force_limit):
        raise ValueError('受力停止上限超过台架配置的上限')
    if cfg['end_mm']*recipe['end_mm'] <= 0 or abs(cfg['end_mm']) > abs(recipe['end_mm'])+1e-9:
        raise ValueError('扫描终点必须位于工件零点与工件行程端点之间')
    mechanics = Mechanics(**bench_cfg['mechanics'])
    # At this point no hardware has been touched. The actual reference and
    # the driver's measured pulse count are checked again before motion.
    validate_config(dict(cfg, scale_zero_absolute_mm=0., scale_reference_mm=0.,
                         scale_coordinate_sign=1), mechanics)
    cfg.update(pwm=int(cfg['pwm']), force_q_sign=int(cfg['force_q_sign']),
               peak_sign=int(cfg['peak_sign']), production_mechanics=asdict(mechanics))
    return cfg


def _wait_simulated_angle(seconds, angle, next_angle, cancel, on_status):
    remaining = seconds
    while remaining > 0:
        on_status(f'模拟：{angle:g}° 已完成往返并关闭励磁，距 {next_angle:g}° 还有 {math.ceil(remaining)} 秒')
        interval = min(1., remaining)
        if cancel.wait(interval):
            raise InterruptedError('用户停止')
        remaining -= interval


def simulated_passive_force(position_mm, pitch_mm, outbound):
    phase = 2 * math.pi * position_mm / pitch_mm
    return 1.6 * math.sin(phase) + .3 * math.sin(4 * phase) + (.8 if outbound else -.8)


def _simulate(config, folder, cancel, on_point, on_status, origin, checkpoint=None):
    from bench_force_angle_math import validate_config
    from bench_stepper import Mechanics

    zero, sign = origin if origin is not None else (0., 1)
    config = dict(config, scale_zero_absolute_mm=zero, scale_reference_mm=zero, scale_coordinate_sign=sign)
    mechanics = Mechanics(**config['production_mechanics'])
    _, angles, _, speed = validate_config(config, mechanics)
    config['actual_speed_mm_s'] = speed
    folder.mkdir(parents=True, exist_ok=False)
    (folder/'config.json').write_text(json.dumps(
        dict(config=config, mechanics=asdict(mechanics), simulated=True),
        ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')
    rows, complete = [], set()
    state, error = 'failed', ''
    start, end, period = config['start_mm'], config['end_mm'], config['nominal_period_mm']
    count = max(80, math.ceil(abs(end-start) / (speed*.025)))
    board_temperature_C = 32.
    try:
        if 'fixed_angle' in config:
            from prod_fixed_angle_scan import simulate_stationary
            simulate_stationary(config, folder, cancel, on_status, checkpoint)
        with (folder/'points.csv').open('x', newline='', encoding='utf-8-sig') as stream:
            from prod_angle_resume import PAIRS, scan_ids, typed_vector
            from prod_report import save_json
            writer = None
            if checkpoint:
                for group in checkpoint.vectors.values():
                    for saved in group:
                        if writer is None:
                            writer = csv.DictWriter(stream,fieldnames=list(saved))
                            writer.writeheader()
                        writer.writerow(saved)
                        rows.append(typed_vector(saved))
                complete.update(scan_ids(checkpoint.vectors,angles))
            selected = config.get('resume_angles', config.get('retest_angles', angles))
            is_thrust = config.get('experiment') == 'thrust_scan'
            if is_thrust:
                from bench_force_angle import save_angle_checkpoint
                done = []
                save_angle_checkpoint(folder, done)
            for index, angle in enumerate(angles):
                if angle not in selected:
                    continue
                if checkpoint and angle in checkpoint.vectors:
                    continue
                phi = math.radians(angle)
                current = .72 * config['pwm']/1400 * (1 + .015*math.cos(phi))
                alpha, beta = current*math.cos(phi), current*math.sin(phi)
                if max(abs(alpha), abs(beta)) >= config['current_limit_A']:
                    raise RuntimeError('模拟相电流超过停止上限')
                for reverse, leg in enumerate(('forward', 'reverse')):
                    scan = index*2 + reverse + 1
                    on_status(f'模拟矢量 {index+1}/{len(angles)}：{angle:g}° / ' + ('回程' if reverse else '去程'))
                    for n in range(count+1):
                        if cancel.is_set():
                            raise InterruptedError('用户停止')
                        u = n/count
                        x = start+(end-start)*(1-u if reverse else u)
                        theta = 2*math.pi*x/period - math.radians(112.5)
                        kt = 5.*(1+.015*math.cos(2*math.pi*x/period))
                        force = simulated_passive_force(x, period, not reverse) + current*kt*math.sin(phi-theta)
                        if abs(force) > config['force_limit_N']:
                            raise RuntimeError('模拟受力超过停止上限')
                        cruise = 1 < n < count-1
                        row = dict(kind='excited', scan_id=scan, vector_index=index+1, leg=leg,
                            command_deg=angle, point_index=len(rows)+1, position_mm=x, absolute_position_mm=zero+x*sign,
                            force_N=force, net_force_N=force, force_std_N=0., alpha_A=alpha, beta_A=beta,
                            theta_i_deg=angle, current_A=current, temperature_C=board_temperature_C, valid=cruise,
                            cruise=cruise, valid_pair=True, pwm_valid_pair=True, simulated=True)
                        if is_thrust:
                            row['current_attempt'] = config.get('current_attempt_base', 0)
                        if writer is None:
                            writer = csv.DictWriter(stream, fieldnames=list(row))
                            writer.writeheader()
                        rows.append(row)
                        writer.writerow(row)
                        on_point(dict(row))
                    stream.flush()
                complete.update((scan-1, scan))
                if 'fixed_angle' in config:
                    save_json(folder/PAIRS,dict(complete_scans=sorted(complete)))
                if is_thrust:
                    done.append(angle)
                    save_angle_checkpoint(folder, done)
                if config['cooldown_s'] > 0 and angle != selected[-1]:
                    _wait_simulated_angle(config['cooldown_s'], angle, selected[selected.index(angle)+1], cancel, on_status)
        if cancel.is_set():
            raise InterruptedError('用户停止')
        state = 'completed'
    except InterruptedError as exc:
        state, error = 'stopped', str(exc)
        raise
    except Exception as exc:
        error = str(exc)
        raise
    finally:
        (folder/'result.json').write_text(json.dumps(dict(state=state, error=error, simulated=True,
            shutdown_confirmed=True, stop_confirmed=True, points=len(rows), complete_scans=sorted(complete)),
            ensure_ascii=False, indent=2), encoding='utf-8')
    return rows, complete, config


def capture_vectors(bench, can, config, folder, cancel, *, simulate=False,
                    on_point=lambda row: None, on_status=lambda message: None, simulated_origin=None, checkpoint=None, retest_rows=()):
    """Run synchronously in the test worker; return only fully stopped captures."""
    from bench_force_angle import ForceAngleRun
    from bench_phase_pwm import PwmReceiver

    folder = Path(folder)
    if folder.exists():
        raise FileExistsError('本次扫描需要新的原始数据目录：' + str(folder))
    if cancel.is_set():
        raise InterruptedError('用户停止')
    # A caller may pass a configuration saved by a previous production version.
    if config.get('experiment') == 'thrust_scan':
        config = vector_endpoint_config(config)
        if tuple(config.get('angles_deg', ())) != THRUST_ANGLES:
            raise ValueError('推力系数必须依次测量 0、30、60、90°')
        selected = config.get('resume_angles', config.get('retest_angles', THRUST_ANGLES))
        if not selected or list(selected) != [a for a in THRUST_ANGLES if a in selected]:
            raise ValueError('推力系数续测角度必须是本轮计划中的有序角度')
    config = dict(config, temperature_limit_C=None, cooldown_s=_angle_wait_s(config.get('experiment')))
    if simulate:
        return _simulate(config, folder, cancel, on_point, on_status, simulated_origin, checkpoint)
    service, client = bench.service, can.client
    channel = can.channel

    def check_connections():
        can.check()
        if can.client is not client or can.motor_id != config['node']:
            raise RuntimeError('CAN连接或所选节点已改变')
        if service is None or bench.service is not service or not service.running:
            raise RuntimeError('三设备连接已改变')

    check_connections()
    if bench.reference_mm is None:
        raise RuntimeError('未建立工件磁栅零点，无法自动往返')
    if getattr(service, 'protection_error', ''):
        raise RuntimeError('台架保护尚未解除：' + service.protection_error)
    effective = dict(config, scale_zero_absolute_mm=bench.reference_mm,
                     scale_reference_mm=bench.reference_mm, scale_coordinate_sign=bench.axis_sign)
    receiver = PwmReceiver()
    runner_type, extra = ForceAngleRun, {}
    if 'fixed_angle' in config:
        from prod_fixed_angle import hall_position, verify_datum
        from prod_fixed_angle_scan import FixedAngleRun
        plan = config['fixed_angle']
        verify_datum(plan, getattr(bench, 'position_datum', None), can.position_info(),
                     config['node'], bench.reference_mm, bench.axis_sign)
        check_connections()
        hall_position(plan['position_lut'], can.latest_sample().packet)
        runner_type, extra = FixedAngleRun, dict(can_link=can,checkpoint=checkpoint)
    runner = runner_type(client, receiver, service, bench.mechanics(), effective, folder, cancel,
                         on_point=on_point, on_status=on_status, can_check=check_connections, **extra)
    if config.get('experiment') == 'thrust_scan':
        runner.retest_rows = retest_rows
    can.attach_pwm_receiver(receiver)
    try:
        client.begin_power_session(cancel, vector_scan=True)
        try:
            timing = getattr(service, 'vector_sensor_sampling', nullcontext) if config.get('experiment') == 'thrust_scan' else nullcontext
            with timing():
                runner.execute()
        finally:
            client.end_power_session()
    finally:
        can.detach_pwm_receiver(receiver)
    if not runner.shutdown_confirmed or not runner.stop_confirmed:
        raise VectorStopUnconfirmed(runner.error, pwm_off=runner.shutdown_confirmed,
                                    stepper_stopped=runner.stop_confirmed, channel=channel, node=config['node'])
    if runner.state == 'stopped':
        if getattr(runner,'point_pause',None) is not None:
            raise runner.point_pause
        raise InterruptedError(runner.error or '用户停止')
    if runner.state != 'completed':
        raise RuntimeError(runner.error or '扫描未完成或停机未确认')
    if 'fixed_angle' in config:
        check_connections()
        verify_datum(plan, getattr(bench, 'position_datum', None), can.position_info(),
                     config['node'], bench.reference_mm, bench.axis_sign)
    return runner.rows, runner.complete_scans, runner.config
