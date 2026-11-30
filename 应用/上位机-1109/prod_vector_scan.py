"""Production fixed-vector round trips, using the force-peak bench protocol."""
from __future__ import annotations

import csv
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
VECTOR_ANGLE_WAIT_S = 5.0
SCAN_FIELDS = (
    'angles_deg', 'pwm', 'force_limit_N', 'speed_mm_s', 'end_mm', 'nominal_period_mm',
    'min_prominence_N', 'fit_error_deg', 'current_limit_A',
    'excitation_timeout_s', 'point_timeout_s', 'arrival_mm', 'force_q_sign', 'peak_sign',
)


def vector_scan_config(recipe, bench_cfg, overrides=None):
    from bench_force_angle_math import DEFAULTS, validate_config
    from bench_stepper import Mechanics

    # The reference bench used 1 mm/s, PWM 1400 and 88 N on all three sizes
    # on 2026-11-19. Respect any tighter production-bench force ceiling.
    force_limit = bench_cfg.get('force_limit_N')
    cfg = dict(DEFAULTS, angles_deg=list(ANGLES), pwm=1400, speed_mm_s=1., cooldown_s=VECTOR_ANGLE_WAIT_S,
               arrival_mm=.1, force_q_sign=1, peak_sign=1, temperature_limit_C=None,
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
            cfg[key] = float(value)

    if len(cfg['angles_deg']) != 8 or set(cfg['angles_deg']) != set(ANGLES):
        raise ValueError('联合实验须各扫描一次 0、45、90、135、180、225、270 和 315°')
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


def _simulate(config, folder, cancel, on_point, on_status, origin, scan_indices):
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
    active_angle = None

    def save_state(state, error=''):
        path = folder/'result.json.tmp'
        path.write_text(json.dumps(dict(state=state, error=error, simulated=True,
            shutdown_confirmed=True, stop_confirmed=True, points=len(rows), active_angle_deg=active_angle,
            complete_scans=sorted(complete)),
            ensure_ascii=False, indent=2), encoding='utf-8')
        path.replace(folder/'result.json')

    try:
        with (folder/'points.csv').open('x', newline='', encoding='utf-8-sig') as stream:
            writer = None
            for order, index in enumerate(scan_indices):
                angle = angles[index]
                active_angle = angle
                phi = math.radians(angle)
                current = .72 * config['pwm']/1400 * (1 + .015*math.cos(phi))
                alpha, beta = current*math.cos(phi), current*math.sin(phi)
                if max(abs(alpha), abs(beta)) >= config['current_limit_A']:
                    raise RuntimeError('模拟相电流超过停止上限')
                for reverse, leg in enumerate(('forward', 'reverse')):
                    scan = index*2 + reverse + 1
                    on_status(f'模拟矢量 {index+1}/8：{angle:g}° / ' + ('回程' if reverse else '去程'))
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
                            command_deg=angle, point_index=(scan-1)*(count+1)+n+1, position_mm=x, absolute_position_mm=zero+x*sign,
                            force_N=force, net_force_N=force, force_std_N=0., alpha_A=alpha, beta_A=beta,
                            theta_i_deg=angle, current_A=current, temperature_C=board_temperature_C, valid=cruise,
                            cruise=cruise, valid_pair=True, pwm_valid_pair=True, simulated=True)
                        if writer is None:
                            writer = csv.DictWriter(stream, fieldnames=list(row))
                            writer.writeheader()
                        rows.append(row)
                        writer.writerow(row)
                        on_point(dict(row))
                    stream.flush()
                complete.update((scan-1, scan))
                save_state('running')
                if order + 1 < len(scan_indices):
                    next_angle = angles[scan_indices[order + 1]]
                    _wait_simulated_angle(config['cooldown_s'], angle, next_angle, cancel, on_status)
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
        save_state(state, error)
    return rows, complete, config


def capture_vectors(bench, can, config, folder, cancel, *, simulate=False, resume=False,
                    on_point=lambda row: None, on_status=lambda message: None, simulated_origin=None):
    """Acquire fresh round trips or finish the saved set in its original angle order."""
    from prod_vector_resume import resume_capture, resume_config

    folder = Path(folder)
    config = dict(config, temperature_limit_C=None, cooldown_s=VECTOR_ANGLE_WAIT_S)
    if cancel.is_set():
        raise InterruptedError('用户停止')

    def capture(destination, indices):
        return _capture_attempt(bench, can, config, destination, cancel, simulate, on_point,
                                on_status, simulated_origin, indices)

    if resume and folder.is_dir():
        config = resume_config(folder, config)
        origin = (simulated_origin or (0., 1)) if simulate else (bench.reference_mm, bench.axis_sign)
        return resume_capture(folder, config, simulate, origin, capture, on_status, cancel)
    return capture(folder, tuple(range(len(config['angles_deg']))))


def _capture_attempt(bench, can, config, folder, cancel, simulate, on_point, on_status, simulated_origin, indices):
    from bench_force_angle import ForceAngleRun
    from bench_phase_pwm import PwmReceiver

    if folder.exists():
        raise FileExistsError('本次扫描需要新的原始数据目录：' + str(folder))
    if cancel.is_set():
        raise InterruptedError('用户停止')
    if simulate:
        return _simulate(config, folder, cancel, on_point, on_status, simulated_origin, indices)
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
    runner = ForceAngleRun(client, receiver, service, bench.mechanics(), effective, folder,
                           cancel, on_point=on_point, on_status=on_status, can_check=check_connections,
                           scan_indices=indices)
    can.attach_pwm_receiver(receiver)
    try:
        client.begin_power_session(cancel, vector_scan=True)
        try:
            runner.execute()
        finally:
            client.end_power_session()
    finally:
        can.detach_pwm_receiver(receiver)
    if not runner.shutdown_confirmed or not runner.stop_confirmed:
        raise VectorStopUnconfirmed(runner.error, pwm_off=runner.shutdown_confirmed,
                                    stepper_stopped=runner.stop_confirmed, channel=channel, node=config['node'])
    if runner.state == 'stopped':
        raise InterruptedError(runner.error or '用户停止')
    if runner.state != 'completed':
        raise RuntimeError(runner.error or '扫描未完成或停机未确认')
    return runner.rows, runner.complete_scans, runner.config
