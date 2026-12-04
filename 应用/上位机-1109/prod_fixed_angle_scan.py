"""Fixed-position bias sweep using the existing guarded PWM session and bench motion owner."""
from __future__ import annotations

import math
import statistics as st
import time

from bench_force_angle import ForceAngleRun
from bench_phase_pwm import pair_from_diff
from prod_fixed_angle import AnglePaused, TrialQuality, PERIOD_MM, difference, hall_position, positions, scan_offsets
from prod_angle_resume import PAIRS, qualified_pair, scan_ids, typed_vector
from prod_report import save_json


def bridge_vector(a, b):
    # DRV1 IN1/IN2 followed by DRV2 IN2/IN1 on 0x206.
    ap = pair_from_diff(a) if a else (0, 0)
    bp = pair_from_diff(b) if b else (0, 0)
    return ap[0], ap[1], bp[1], bp[0]


def signed_components(sample, idle_limit):
    current = []
    for active, value in ((sample.ccr[0] != sample.ccr[1], sample.ia_A),
                          (sample.ccr[2] != sample.ccr[3], sample.ib_A)):
        if not active and abs(value) > idle_limit:
            raise ValueError('未励磁相电流超限，无法确认电流矢量方向')
        current.append(value if active else 0.)
    return current


class FixedAngleRun(ForceAngleRun):
    def __init__(self, *args, can_link, checkpoint=None, **kwargs):
        super().__init__(*args, **kwargs)
        self.can_link = can_link
        self.checkpoint = checkpoint
        self.point_pause = None
        self.current_goal = checkpoint.current if checkpoint else None
        self.gains = None
        self.station = 0

    def window_at_rest(self, stage):
        self.stage = stage
        self.motion.wait(self.config['dwell_s'], self.position_target)
        start = time.monotonic()
        forces, halls, currents, scales = {}, {}, {}, {}
        initial_motor = self.serial_check()['stepper'].position
        deadline = start + max(2., 4*self.config['freshness_s'])
        while time.monotonic() < deadline:
            d = self.tick()
            f, s, motor = d['force'], d['scale'], d['stepper']
            if (motor.state != 2 or abs(motor.speed_rps) > .01 or abs(motor.position-initial_motor) > 1
                    or abs(motor.position-motor.target) > 1 or abs(s.value-self.position_target) > self.config['arrival_mm']+1e-9):
                raise RuntimeError('定点采样时步进或磁栅位置发生变化')
            if f.t >= start:
                forces[f.seq] = (f.t, f.value)
            if s.t >= start:
                scales[s.seq] = (s.t, s.value)
            h = self.can_link.latest_sample()
            if h and h.t >= start:
                raw, x = hall_position(self.config['fixed_angle']['position_lut'], h.packet)
                halls[h.seq] = (h.t, raw, x)
            pwm = self.latest
            if pwm.t >= start:
                ia, ib = signed_components(pwm, self.config['idle_current_max_A'])
                currents[pwm.sample_seq] = (pwm.t, ia, ib)
            if all(len(v) >= 3 and max(p[0] for p in v.values())-min(p[0] for p in v.values()) >= .2
                   for v in (forces, halls, currents, scales)):
                break
            self.cancel.wait(.01)
        else:
            raise RuntimeError('定点采样超时，未同时取得足够的新鲜力、霍尔、磁栅和相电流样本')
        scale = [p[1] for p in scales.values()]
        if max(scale)-min(scale) > .02+1e-9:
            raise TrialQuality('定点采样期间磁栅变化超过 0.02 mm')
        force = [p[1] for p in forces.values()]
        alpha = [p[1] for p in currents.values()]
        beta = [p[2] for p in currents.values()]
        return dict(raw=st.mean(p[1] for p in halls.values()), x=st.mean(p[2] for p in halls.values()),
                    scale=st.mean(scale), force=st.mean(force), std=st.pstdev(force),
                    force_drift=abs(st.mean(force[:len(force)//2])-st.mean(force[len(force)//2:])),
                    ia=st.mean(alpha), ib=st.mean(beta), current_std=math.hypot(st.pstdev(alpha),st.pstdev(beta)),
                    force_n=len(force), hall_n=len(halls), current_n=len(currents), start_t=start, end_t=time.monotonic())

    def energize(self, a, b):
        if not self.power_active:
            self.manual_override = (0, 0, 0, 0)
            self.excitation_deadline = time.monotonic()+min(20., self.config['excitation_timeout_s'])
            self.stage_send_zero()
        self.stage = '定点励磁'
        self.manual_override = bridge_vector(a, b)
        self.send(1)
        self.wait_ack(1)

    def confirm_off(self):
        sample = super().confirm_off()
        self.excitation_deadline = None
        return sample

    def probe_currents(self):
        limit = self.config['pwm']
        readings = []
        for diff in ((limit, 0), (0, limit)):
            self.energize(*diff)
            w = self.window_at_rest('定点电流幅值探测')
            readings.append(math.hypot(w['ia'], w['ib']))
            self.confirm_off()
        if self.current_goal is None:
            self.current_goal = .85 * min(readings)
        if min(readings) < self.config['min_current_A'] or self.current_goal < self.config['min_current_A']:
            raise ValueError('定点扫角可用的实测矢量电流不足')
        self.gains = [limit/value for value in readings]

    def measure_trial(self, index, target, bias):
        for attempt in range(1,4):
            try:
                return self._measure_once(index,target,bias)
            except TrialQuality as exc:
                if self.power_active or not self.shutdown_confirmed:
                    self.confirm_off()
                if self.cancel.is_set():
                    raise InterruptedError('用户停止') from exc
                message = f'{target:g} mm / {bias:g}°：{exc}'
                if attempt == 3:
                    raise AnglePaused(message+'。该点连续三次未通过，点击“继续”从此偏置续测。') from exc
                self.on_status(message+f'，已关断，正在原位复测（第 {attempt+1}/3 次）')

    def _measure_once(self, index, target, bias):
        if index != self.station:
            # The previous trial and both probe pulses ended with a verified OFF.
            self.position_index = self.station = index
            self.position_target = target
            self.stage = '定点移位'
            self.motion.arrive(target)
        if self.gains is None:
            self.probe_currents()
        off = self.window_at_rest('定点断电基线')
        plan = self.config['fixed_angle']
        theta = (360./plan['period_mm']*off['x'] + bias) % 360.
        phi = math.radians(theta+90.)
        desired = [self.current_goal*math.cos(phi), self.current_goal*math.sin(phi)]
        drive = [gain*amp for gain, amp in zip(self.gains, desired)]
        for attempt in range(4):
            # Both probes and every refinement stay within the configured PWM vector magnitude.
            ratio = min(1., self.config['pwm']/max(1., math.hypot(*drive)))
            a, b = [round(d*ratio) for d in drive]
            self.energize(a, b)
            on = self.window_at_rest('定点通电测力')
            if abs(on['scale']-off['scale']) > .02+1e-9:
                raise TrialQuality('同一角度的通断电磁栅位置相差超过 0.02 mm')
            ia, ib = on['ia'], on['ib']
            measured = (math.degrees(math.atan2(ib, ia))-90.) % 360.
            current = math.hypot(ia, ib)
            if (abs(current-self.current_goal) <= .03*self.current_goal and
                    abs(difference(measured-theta)) <= 2.5 and on['current_std'] <= .03*self.current_goal):
                break
            drive = [d+g*(want-got) for d,g,want,got in zip((a,b), self.gains, desired, (ia,ib))]
        else:
            raise TrialQuality('实测电流幅值或方向未稳定到目标')
        self.confirm_off()
        if max(off['force_drift'], on['force_drift']) > max(self.config['min_prominence_N'],
                                                          .05*abs(on['force']-off['force'])):
            raise TrialQuality('测力窗口仍在漂移')
        return dict(position_mm=off['x'], raw_position_mm=off['raw'], on_position_mm=on['x'],
                    on_raw_position_mm=on['raw'], scale_off_mm=off['scale'], scale_on_mm=on['scale'],
                    command_elec_deg=theta, measured_elec_deg=measured, ia_A=ia, ib_A=ib, current_A=current,
                    target_current_A=self.current_goal, ccr_a=a, ccr_b=b,
                    force_off_N=off['force'], force_on_N=on['force'], off_std_N=off['std'], on_std_N=on['std'],
                    off_samples=off['force_n'], on_samples=on['force_n'], off_start_t=off['start_t'],
                    off_end_t=off['end_t'], on_start_t=on['start_t'], on_end_t=on['end_t'])

    def collect_vectors(self, targets, angles, raw):
        if self.checkpoint:
            for stored in self.checkpoint.vectors.values():
                for row in stored:
                    self.motion._row('points',row)
                    self.rows.append(typed_vector(row))
            self.complete_scans.update(scan_ids(self.checkpoint.vectors,angles))
        next_trial = self.checkpoint.next_offset(self.config) if self.checkpoint else None
        start = targets[0] + next_trial[0] - self.config['start_mm'] if next_trial else targets[0]
        super().collect_vectors(targets,angles,raw,initial_target=start)

    def scan_round_trip(self, targets, vector_index, vector_count):
        if vector_index == 1:
            try:
                scan_offsets(positions(*targets),self.measure_trial,self.folder,self.on_status,self.cancel,
                             saved=self.checkpoint.trials if self.checkpoint else None,config=self.config)
            except AnglePaused as exc:
                self.point_pause = exc
                raise
            self.stage = '定点扫角完成，断电返回起点'
            self.position_target = targets[0]
            self.motion.arrive(targets[0])
            self.motion.wait(self.config['dwell_s'], targets[0])
        if self.checkpoint and self.command_deg in self.checkpoint.vectors:
            self.scan_id = 2*vector_index
            return
        start = len(self.rows)
        super().scan_round_trip(targets, vector_index, vector_count)
        ids = (2*vector_index-1, 2*vector_index)
        rows = (r for r in self.rows[start:] if r['scan_id'] in ids)
        if not qualified_pair(rows,ids,self.command_deg,self.config['min_current_A']):
            self.complete_scans.difference_update(ids)
            self.point_pause = AnglePaused(f'{self.command_deg:g}° 往返的有效匀速位置不足，点击“继续”复测这组往返。')
            raise self.point_pause
        save_json(self.folder/PAIRS,dict(complete_scans=sorted(self.complete_scans)))


def simulate_stationary(config, folder, cancel, status, checkpoint=None):
    """Exercise the same offset plan, Hall lookup and signed selection as a real capture."""
    import numpy as np
    plan = config['fixed_angle']
    table = plan['position_lut']
    raw_knots = (np.arange(len(table['offset_um']))+table['first_index']) * .1
    grid = raw_knots + np.array(table['offset_um'])*.001
    k = 360./PERIOD_MM[plan['profile']]
    def trial(index, target, bias):
        raw = float(np.interp(target, grid, raw_knots))
        raw += target - float(np.interp(raw, raw_knots, grid))
        raw, x = hall_position(table, dict(telemetry_format='TLM3', hall_zero_angle_rad=table['zero_rad'],
                                           hall_raw_position_mm=raw))
        theta = (k*x + bias) % 360.
        phase = math.radians(theta+90.)
        ia, ib = .5*math.cos(phase), .5*math.sin(phase)
        baseline = .8 + 1.2*math.cos(x)
        net = -(3+.35*math.sin(x))*math.cos(math.radians(bias-358.-2.8*math.sin(x)))
        return dict(position_mm=x, raw_position_mm=raw, on_position_mm=x, on_raw_position_mm=raw,
                    scale_off_mm=target, scale_on_mm=target, command_elec_deg=theta, measured_elec_deg=theta,
                    ia_A=ia, ib_A=ib, current_A=.5, target_current_A=.5,
                    force_off_N=baseline, force_on_N=baseline+net, off_std_N=.005, on_std_N=.006)
    scan_offsets(positions(config['start_mm'], config['end_mm']),trial,folder,status,cancel,
                 saved=checkpoint.trials if checkpoint else None,config=config)
