"""Time-aligned moving force/scale/current samples for one fixed-vector leg."""
import math
from bisect import bisect_left

from bench_force_sweep import bracket, pair_force

MOTOR_VELOCITY_WINDOW_S = .35


def motor_window_velocity(motors, t, segment, c, mechanics):
    """Use pulse-position progression; register 119 is erratic at low speed.

    The window only qualifies motion. Force/scale timestamps and positions are
    not filtered or shifted. State, alarm, gaps and direction remain mandatory.
    """
    window = max(MOTOR_VELOCITY_WINDOW_S, c['velocity_window_s'])
    start = max(t-window, segment.get('start_t', -math.inf))
    samples = [s for s in motors if start <= s.t <= t]
    if len(samples) < 3 or samples[-1].t-samples[0].t < window*.6:
        return None, '步进脉冲速度窗口覆盖不足'
    if any(s.state != 3 or s.alarm or not math.isfinite(s.position) for s in samples):
        return None, '步进窗口状态或脉冲位置无效'
    if any(not 0 < b.t-a.t <= c['pair_gap_s'] for a,b in zip(samples,samples[1:])):
        return None, '步进脉冲速度窗口间隔异常'
    travel = (1 if c['end_mm'] > c['start_mm'] else -1)*(1 if segment['leg']=='forward' else -1)
    if any((b.position-a.position)*travel*mechanics.direction < 0
           for a,b in zip(samples,samples[1:])):
        return None, '步进脉冲位置发生反向变化'
    times = [s.t-t for s in samples]
    positions = [s.position-samples[0].position for s in samples]
    mt, mx = sum(times)/len(times), sum(positions)/len(positions)
    velocity = sum((v-mt)*(x-mx) for v,x in zip(times,positions))/sum((v-mt)**2 for v in times)
    return velocity/mechanics.pulses_per_rev*mechanics.mm_per_rev*mechanics.direction, ''


def qualify_motion(row, motors, t, segment, c, mechanics):
    """Cross-check measured scale speed with driver pulse-position speed."""
    velocity, reason = motor_window_velocity(motors,t,segment,c,mechanics)
    result = dict(motor_window_velocity_mm_s=velocity,
                  cruise=False, phase='nonuniform', cruise_error=reason)
    if not row['valid_pair']:
        return dict(result, phase='unpaired', cruise_error=row.get('pair_error',''))
    try:
        a,b,_ = bracket(motors,t,c['pair_gap_s'])
        if a.state != 3 or b.state != 3 or a.alarm or b.alarm:
            raise ValueError('步进双侧样本未处于无报警运行状态')
    except ValueError as exc:
        return dict(result, cruise_error=str(exc))
    if reason:
        return result
    travel = (1 if c['end_mm'] > c['start_mm'] else -1)*(1 if segment['leg']=='forward' else -1)
    speed, tolerance = c['actual_speed_mm_s'], c['actual_speed_mm_s']*c['speed_tolerance']+1e-12
    if abs(velocity*travel-speed) > tolerance:
        return dict(result, cruise_error='步进脉冲窗口速度偏离目标')
    sv = row['scale_window_velocity_mm_s']
    if sv is None:
        return dict(result, cruise_error=row['cruise_error'] or '磁栅速度窗口覆盖不足')
    if abs(sv*travel-speed) > tolerance:
        return dict(result, cruise_error='磁栅窗口速度偏离目标')
    if row['scale_velocity_mm_s'] is None or row['scale_velocity_mm_s']*travel <= 0:
        return dict(result, cruise_error='磁栅相邻样本未沿行程方向移动')
    return dict(result, cruise=True, phase='cruise', cruise_error='')


def window_velocity(scales, t, segment, c):
    """Regression over a short trailing window; leave the position samples intact."""
    start = max(t-c['velocity_window_s'],segment.get('start_t',-math.inf))
    samples = [s for s in scales if start <= s.t <= t]
    if len(samples) < 5 or samples[-1].t-samples[0].t < c['velocity_window_s']*.6:
        return None, '磁栅速度窗口覆盖不足'
    if any(not s.accepted or not math.isfinite(s.value) or
           (s.reference_mm,s.coordinate_sign)!=(c['scale_reference_mm'],c['scale_coordinate_sign']) for s in samples):
        return None, '磁栅速度窗口包含无效读数'
    if any(not 0 < b.t-a.t <= c['pair_gap_s'] for a,b in zip(samples,samples[1:])):
        return None, '磁栅速度窗口间隔异常'
    times = [s.t-t for s in samples]
    mean_t = sum(times)/len(times)
    mean_x = sum(s.value for s in samples)/len(samples)
    denominator = sum((v-mean_t)**2 for v in times)
    velocity = sum((v-mean_t)*(s.value-mean_x) for v,s in zip(times,samples))/denominator
    return velocity, ''


def pair_sample(force, scales, motors, pwm, segment, c, mechanics, *, can_gaps=()):
    # Only fixed-vector acquisitions need PWM/current reconstruction.
    from bench_elec_scale import current_components, unwrap_deg
    from bench_force_angle_math import scan_vector_ccr

    offset = (c['scale_zero_absolute_mm']-c['scale_reference_mm'])*c['scale_coordinate_sign']
    motion_config = dict(c, start_mm=offset+c['start_mm'], end_mm=offset+c['end_mm'])
    row = pair_force(force, scales, motors, segment, motion_config, mechanics)
    row.update(scan_id=segment['scan_id'], kind='excited', leg=segment['leg'],
        command_deg=segment['command_deg'], vector_index=segment['cycle'],
        point_index=force.seq, valid=False, pwm_valid_pair=False, pwm_pair_error='',
        pwm_gap_ms=None, theta_i_deg=None, alpha_A=None, beta_A=None,
        current_A=None, temperature_C=None, force_std_N=0., net_force_N=force.value,
        scale_zero_absolute_mm=c['scale_zero_absolute_mm'], coordinate_sign=c['scale_coordinate_sign'],
        bench_position_mm=row['position_mm'], motion_phase='stroke',
        scale_window_velocity_mm_s=None, cruise_error='')
    if row['absolute_position_mm'] is not None:
        row['position_mm'] = (row['absolute_position_mm']-c['scale_zero_absolute_mm'])*c['scale_coordinate_sign']
    try:
        a, b, _ = bracket(scales, force.t, c['pair_gap_s'])
        if any(not s.accepted or (s.reference_mm, s.coordinate_sign) !=
               (c['scale_reference_mm'], c['scale_coordinate_sign']) for s in (a,b)):
            raise ValueError('磁栅样本无效或零点参考改变')
        if not all(math.isfinite(v) for v in (force.value,a.value,b.value)):
            raise ValueError('力或磁栅样本无效')
    except ValueError as exc:
        row.update(valid_pair=False, cruise=False, phase='unpaired', pair_error=str(exc))
    velocity, reason = window_velocity(scales, force.t, segment, c)
    row.update(scale_window_velocity_mm_s=velocity, cruise_error=reason)
    row.update(qualify_motion(row,motors,force.t,segment,c,mechanics))
    if force.t >= segment.get('correction_start_t',math.inf):
        row.update(cruise=False, phase='endpoint_correction', motion_phase='endpoint_correction',
                   cruise_error='端点补走不参与标定')
    try:
        # Retain measured force/position even when no verified current is
        # available between the last good snapshot and the read-only probe.
        for gap in can_gaps:
            last_good = gap.get('last_valid_pwm_t')
            verified = gap.get('verified_t')
            if last_good is not None and last_good < force.t and (verified is None or force.t < verified):
                raise ValueError('CAN 通信中断期间缺少已核验的矢量电流')
        a, b, u = bracket(pwm, force.t, c['pair_gap_s'])
        expected = scan_vector_ccr(segment['command_deg'], c)
        limit = c['temperature_limit_C']
        for s in (a,b):
            if (s.ccr != expected or not s.active or s.off_mask or s.fault_flags
                    or s.current_loop or s.position_loop or s.watchdog_ms != 500):
                raise ValueError('电流样本不属于当前固定矢量')
            if not math.isfinite(s.temperature_C):
                raise ValueError('电流样本板温无效')
            if limit is not None and s.temperature_C >= limit:
                raise ValueError('电流样本板温超限')
        ca, cb = current_components(a,c), current_components(b,c)
        alpha, beta = [ca[i]+u*(cb[i]-ca[i]) for i in (0,1)]
        angle = unwrap_deg(math.degrees(math.atan2(beta,alpha)),segment['command_deg'])
        if abs(angle-segment['command_deg']) > 15:
            raise ValueError('实测电流矢量偏离指令')
        row.update(pwm_valid_pair=True, pwm_gap_ms=(b.t-a.t)*1000, theta_i_deg=angle,
                   alpha_A=alpha, beta_A=beta, current_A=math.hypot(alpha,beta),
                   temperature_C=max(a.temperature_C,b.temperature_C))
    except ValueError as exc:
        row['pwm_pair_error'] = str(exc)
        i = bisect_left(pwm, force.t, key=lambda s: s.t)
        if 0 < i < len(pwm):
            row['pwm_gap_ms'] = 1000*(pwm[i].t-pwm[i-1].t)
    row['valid'] = row['valid_pair'] and row['cruise'] and row['pwm_valid_pair']
    return row
