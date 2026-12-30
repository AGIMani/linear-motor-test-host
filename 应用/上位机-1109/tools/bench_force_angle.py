"""Fixed-vector excitation with a mechanically coupled, continuous reciprocating force scan."""
from __future__ import annotations
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, replace
import csv
import json
import math
import time

from bench_current_retest import MAX_CURRENT_RETESTS, position_tolerance, resolve_currents
from bench_force_coverage import force_coverage, pending_force_angles
from bench_force_angle_math import scan_vector_ccr, validate_config
from bench_force_angle_stream import pair_sample, MOTOR_VELOCITY_WINDOW_S
from bench_phase_pwm import PwmAckTimeout, PwmHallRun, PwmSample
from hcanbus_fd import CanTransmitError
from bench_static_capture import StaticCapture, Stopped
from bench_stepper import MotionNotStopped, wait_stopped


class StationaryTimeout(RuntimeError):
    """Fresh feedback never formed the required continuous stationary window."""


def save_angle_checkpoint(folder, completed):
    path = folder/'角度断点.json'
    temporary = path.with_suffix('.json.tmp')
    temporary.write_text(json.dumps({'completed_angles': completed}, allow_nan=False), encoding='utf-8')
    temporary.replace(path)


def stable_scale(service,after=None,check=None,drain=lambda:None,timeout=2,*,
                 stationary_s=.12,target_mm=None,arrival_mm=0.,verify_motor_target=False,
                 on_reset=None, require_new_motor_sample=False):
    """Confirm a continuous stationary window; transients reset it, not its deadline."""
    if not math.isfinite(stationary_s) or stationary_s<.12:
        raise ValueError("连续停稳窗口不得小于0.12 s")
    after=time.monotonic() if after is None else after
    deadline=time.monotonic()+timeout
    window=[];last_seq=None;motor_start=None;motor_sequences=set()
    last_reason="新鲜反馈或连续停稳时间不足"

    def reset(reason):
        nonlocal after,last_seq,motor_start,last_reason
        if on_reset and (window or reason!=last_reason):
            on_reset(reason)
        last_reason=reason
        window.clear();motor_sequences.clear();last_seq=None;motor_start=None
        # Samples from before the interruption cannot start the next window.
        after=time.monotonic()

    while time.monotonic()<deadline:
        if check:
            data=check()
        else:
            data,errors=service.snapshot()
            if errors:raise RuntimeError("三设备读取失败："+str(errors))
        s,m=data.get("scale"),data.get("stepper")
        now=time.monotonic()
        if not s or not m or now-s.t>1 or now-m.t>1:
            raise RuntimeError("磁栅或步进反馈缺失 / 过期")
        if getattr(s, 'filter_state', '') not in ('', 'accepted'):
            reset('磁栅读数尚未确认')
            drain()
            time.sleep(.01)
            continue
        if m.alarm or m.state==1:
            raise RuntimeError(f"磁栅稳定确认遇到步进故障 {m.alarm} / 状态 {m.state}，已禁止继续运动")
        if not math.isfinite(s.value) or not math.isfinite(m.speed_rps):
            raise RuntimeError("磁栅位置或步进速度不是有限数")
        if m.state!=2 or abs(m.speed_rps)>.01:
            # State and speed come from separate Modbus reads. A closed-loop
            # drive may briefly correct its final pulse after reporting STOP.
            # Restart the stationary window; do not relax the speed threshold
            # or turn a normal settling transient into an acquisition fault.
            reset(f"步进状态 {m.state}，速度 {m.speed_rps:+.5f} rps（停稳要求≤0.01 rps）")
            drain()
            time.sleep(.01)
            continue
        if verify_motor_target and abs(m.position-m.target)>1:
            reset(f"步进实际位置与目标相差 {m.position-m.target:+g} 脉冲（要求≤1脉冲）")
            drain();time.sleep(.01)
            continue
        if target_mm is not None and abs(s.value-target_mm)>arrival_mm+1e-9:
            reset(f"磁栅未到位：偏差 {s.value-target_mm:+.6f} mm，容差 ±{arrival_mm:.3f} mm")
            drain();time.sleep(.01)
            continue
        if window and abs(m.position-motor_start)>1:
            reset("停稳窗口内步进位置变化超过1脉冲")
        drain()
        if s.t>after and (not require_new_motor_sample or m.t>after) and s.seq!=last_seq:
            raw_reader = getattr(service, "raw_readings_since", None)
            if window and raw_reader is not None and any(not getattr(r, "accepted", True)
                                                        for r in raw_reader("scale", window[-1].seq)):
                reset("停稳窗口内出现被拒绝的磁栅读数")
                continue
            last_seq=s.seq
            if window and (s.reference_mm,s.coordinate_sign)!=(window[0].reference_mm,window[0].coordinate_sign):
                reset("停稳窗口内磁栅坐标参考发生变化")
                continue
            if window and max([s.value]+[x.value for x in window])-min([s.value]+[x.value for x in window])>.02+1e-9:
                reset("停稳窗口内磁栅变化超过0.02 mm")
                continue
            if not window:motor_start=m.position
            window.append(s);motor_sequences.add(m.seq)
            if (len(window)>=3 and len(motor_sequences)>=2 and s.t-window[0].t>=stationary_s
                    and time.monotonic()<deadline):
                return s
        time.sleep(.01)
    raise StationaryTimeout(f"未获得新鲜停稳磁栅窗口（至少3条磁栅、2帧步进、连续{stationary_s:g} s、变化≤0.02 mm）；"
                            f"最后一次中断原因：{last_reason}；未继续运动")


class _Motion(StaticCapture):
    STATIONARY_RETRY_S = 5.

    def __init__(self, owner):
        super().__init__(owner.service, lambda:[], lambda:None, lambda:None,
                         owner.mechanics, owner.config, owner.folder, owner.on_status)
        self.owner = owner
        self.cancel = owner.cancel

    def check(self):
        return self.owner.tick()

    def drain_raw(self):
        self.owner.drain()

    def wait(self, seconds, target=None, *, countdown_label=None):
        """Maintain live supervision and qualify standstill before moving again."""
        required = max(.12, seconds)
        started = time.monotonic()
        timeout = required+self.STATIONARY_RETRY_S
        # The inter-angle rest is elapsed off-time. Keep the existing final
        # two-second standstill check without requiring 20 s of uninterrupted encoder precision.
        stationary_s = min(2., required) if countdown_label else required
        last_second = None
        offset = ((self.config['scale_zero_absolute_mm']-self.config['scale_reference_mm'])
                  *self.config['scale_coordinate_sign'])
        record = dict(host_s=time.time(), stage=self.owner.stage, scan_id=self.owner.scan_id,
            start_t=started, end_t=None, required_s=required, timeout_s=timeout,
            elapsed_s=0., reset_count=0, completed=False,
            target_position_mm=target-offset if target is not None else None,
            position_mm=None, last_reset_reason='', error='')
        latest = None

        def checked():
            nonlocal latest, last_second
            latest = self.check()
            record['position_mm'] = latest['scale'].value-offset
            if countdown_label:
                left = max(0, math.ceil(started + required - time.monotonic()))
                if left != last_second:
                    self.owner.on_status(f'{countdown_label}，励磁已关闭，距切换下一角度 {left} 秒' if left
                                         else f'{countdown_label}，正在确认起点停稳')
                    last_second = left
            return latest

        def reset(reason):
            record['reset_count'] += 1
            record['last_reset_reason'] = reason
            if record['reset_count'] == 1:
                self.owner.on_status(f'等待连续停稳 {stationary_s:g} s（最多额外等待{self.STATIONARY_RETRY_S:g} s）：{reason}')

        try:
            if countdown_label:
                qualify_at = started + required - stationary_s
                while time.monotonic() < qualify_at:
                    checked()
                    self.cancel.wait(min(.02, max(0., qualify_at - time.monotonic())))
            stable_scale(self.service, check=checked, drain=self.drain_raw, timeout=max(0., started + timeout - time.monotonic()),
                stationary_s=stationary_s, target_mm=target, arrival_mm=self.config['arrival_mm'],
                verify_motor_target=True, on_reset=reset, require_new_motor_sample=self.config.get('experiment') == 'thrust_scan')
            record['completed'] = True
            if record['reset_count']:
                self.owner.on_status(f'已重新连续停稳 {stationary_s:g} s，继续运行')
        except StationaryTimeout as exc:
            detail = ''
            if latest is not None:
                m, s = latest['stepper'], latest['scale']
                detail = f'；当前步进状态 {m.state}，速度 {m.speed_rps:+.5f} rps，磁栅（本页零点）{s.value-offset:+.6f} mm'
                if target is not None:
                    detail += f'，目标 {target-offset:+.6f} mm，偏差 {s.value-target:+.6f} mm'
            record['error'] = f'连续停稳确认超时（要求连续{stationary_s:g} s，最多额外等待{self.STATIONARY_RETRY_S:g} s）{detail}；{exc}'
            raise RuntimeError(record['error']) from exc
        except Exception as exc:
            record['error'] = str(exc)
            raise
        finally:
            record['end_t'] = time.monotonic()
            record['elapsed_s'] = record['end_t']-started
            self.owner.stationary_waits.append(record)
            self._row('stationary_waits', record)

    def _try_start(self, pulses, start):
        try:
            self.service.move_pulses(pulses, self.mechanics, start.value, self.config['arrival_mm'])
        except MotionNotStopped as exc:
            # Only the serial owner's pre-write refusal guarantees no motion command was sent.
            return str(exc)
        return None

    def arrive(self, target, segment=None):
        """Verify pulses and stationary scale, then correct the remaining endpoint error.

        A new correction is allowed only after a fully acknowledged/completed move.
        A communication/write failure, pulse mismatch or no progress never retries.
        """
        c = self.config
        self.mechanics.check_position(target)
        deadline = time.monotonic()+c['point_timeout_s']
        corrections, total_correction, gain = 0, 0., 1.
        is_thrust = c.get('experiment') == 'thrust_scan'
        retry_until = None
        offset = (c['scale_zero_absolute_mm']-c['scale_reference_mm'])*c['scale_coordinate_sign']

        def checked():
            if retry_until is not None and time.monotonic() >= retry_until:
                raise RuntimeError('启动前等待步进重新停稳超时，本步位移指令尚未发送')
            if time.monotonic() >= deadline:
                raise RuntimeError('对拖到位确认超时，已停止；未重发运动命令')
            return self.check()

        while True:
            start = stable_scale(self.service, check=checked, drain=self.drain_raw,
                                 timeout=max(0., deadline-time.monotonic()), verify_motor_target=True, require_new_motor_sample=is_thrust)
            before = checked()['stepper']
            if abs(start.value-target) <= c['arrival_mm']+1e-9:
                return start
            commanded_target = start.value+(target-start.value)*gain
            pulses = self.mechanics.bounded_pulses(start.value, commanded_target)
            if not pulses:
                raise RuntimeError('端点剩余距离不足一个可达脉冲，未继续运动')
            if corrections and not is_thrust:
                distance = abs(pulses)*self.mechanics.mm_per_rev/self.mechanics.pulses_per_rev
                if total_correction+distance > c['arrival_correction_limit_mm']+1e-9:
                    raise RuntimeError('补走脉冲量化后超出累计距离上限，未继续运动')
                total_correction += distance
            refused = self.owner.call_with_poll(lambda: self._try_start(pulses, start))
            if refused is not None:
                if not is_thrust:
                    raise MotionNotStopped(refused)
                if retry_until is None:
                    retry_until = min(deadline, time.monotonic()+self.STATIONARY_RETRY_S)
                    self.owner.on_status('启动前速度反馈变化，正在重新确认步进和磁栅停稳')
                if segment is not None:
                    segment['pre_start_waits'] = segment.get('pre_start_waits', 0)+1
                    segment['pre_start_last_reason'] = refused
                continue
            retry_until = None
            launched = time.monotonic()
            previous = None
            while True:
                data = checked()
                motor = data['stepper']
                if motor.seq > before.seq and motor.t > launched+.1 and motor.state == 2 and abs(motor.speed_rps) <= .01:
                    if previous and motor.seq > previous.seq and abs(motor.position-previous.position) <= 1:
                        expected = before.position+pulses
                        if abs(motor.position-expected) > 1 or abs(motor.target-expected) > 1:
                            raise RuntimeError(f'步进脉冲未到位：期望 {expected}，实际 {motor.position}，'
                                               f'驱动器目标 {motor.target}；禁止补走，请检查限位或机械阻挡')
                        end = stable_scale(self.service, after=motor.t, check=checked, drain=self.drain_raw,
                                           timeout=max(0., deadline-time.monotonic()), verify_motor_target=True, require_new_motor_sample=is_thrust)
                        break
                    if previous is None or motor.seq > previous.seq:
                        previous = motor
                else:
                    previous = None
                self.cancel.wait(.01)
            remaining = target-end.value
            record = dict(scan_id=segment['scan_id'] if segment else 0, host_s=time.time(),
                correction_index=corrections, target_position_mm=target-offset,
                position_mm=end.value-offset, absolute_position_mm=end.absolute_mm,
                start_position_mm=start.value-offset, remaining_mm=remaining,
                tolerance_mm=c['arrival_mm'], commanded_pulses=pulses,
                motor_start_pulse=before.position, motor_end_pulse=motor.position, motor_target_pulse=motor.target)
            self.owner.arrivals.append(record)
            self._row('position_arrivals', record)
            if abs(remaining) <= c['arrival_mm']+1e-9:
                return end
            detail = (f'目标 {target-offset:+.6f} mm，磁栅实测 {end.value-offset:+.6f} mm，'
                      f'偏差 {end.value-target:+.6f} mm（容差 ±{c["arrival_mm"]:.3f} mm）')
            intended = target-start.value
            progress = abs(intended)-abs(remaining)
            if intended*remaining <= 0:
                gain = max(.125, gain*.5)
            elif progress < max(.002, self.mechanics.mm_per_rev/self.mechanics.pulses_per_rev):
                raise RuntimeError('磁栅位移没有向目标收敛；'+detail+'；已停止补走')
            step = abs(remaining)*gain
            if not is_thrust and (corrections >= c['arrival_correction_attempts']
                    or abs(remaining) > c['arrival_correction_limit_mm']
                    or total_correction+step > c['arrival_correction_limit_mm']):
                raise RuntimeError('端点偏差超过补走上限；'+detail+
                    f'；最多 {c["arrival_correction_attempts"]} 次 / 累计 {c["arrival_correction_limit_mm"]:g} mm')
            if corrections >= c['arrival_correction_attempts']:
                raise RuntimeError(f'端点已补走 {corrections} 次，仍未到位；'+detail)
            checked()
            corrections += 1
            if segment is not None:
                segment.setdefault('correction_start_t', time.monotonic())
            self.owner.stage = 'endpoint_correction'
            self.owner.on_status(f'端点补走 {corrections}/{c["arrival_correction_attempts"]}：'+detail)


class ForceAngleRun(PwmHallRun):

    def __init__(self, client, receiver, service, mechanics, config, folder, cancel,
                 on_point=lambda _:None, on_status=lambda _:None, can_check=lambda:None):
        validate_config(config, mechanics)
        transport = dict(config, minimum_ccr=-1, maximum_ccr=1, step_ccr=1,
                         phases=(1, 2), reverse=False, motor_present=False, settle_s=.1, sample_s=.1)
        super().__init__(client, receiver, transport, folder, cancel, on_point, on_status)
        self.service, self.mechanics, self.can_check = service, mechanics, can_check
        self.motion = _Motion(self)
        self.scan_id, self.leg, self.kind, self.command_deg = 0, 'forward', 'excited', 0.
        self.excitation_deadline = None
        self.reference = (config['scale_reference_mm'], config['scale_coordinate_sign'])
        self.error_baseline = service.error_totals()
        self.last_serial_seq, self.serial_files, self.serial_writers = {}, {}, {}
        self.complete_scans = set()
        self.current_attempt = 0
        self.current_retest_log = []
        self.retest_rows = ()
        self.segments = []
        self.arrivals = []
        self.stationary_waits = []
        self.buffers = {role:deque() for role in ('scale','stepper','force','pwm')}
        self.stop_confirmed = False
        self.pool = None
        self.sensor_timing_parameters = []
        self.can_recovery = []
        self._closing_pwm = False
        self._next_can_tx = 0.

    def read_sensor_timing_parameters(self):
        """Record fresh timing-related settings while excitation/motion are off.

        Read failures remain explicit unknowns; no filter settings are changed
        and no latency value is inferred from a vendor filter-depth number.
        """
        self.on_status('准备：读取测力滤波、采样档位和零跟踪参数…')
        for key in ('filter','rate','zero_range','zero_time'):
            self.can_check()
            if self.cancel.is_set():
                raise InterruptedError('准备已停止')
            result = self.service.read_device_parameter('force',key)
            self.sensor_timing_parameters.append(result)
            self.drain()
        (self.folder/'sensor_timing.json').write_text(json.dumps(
            self.sensor_timing_parameters,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf8')
        failed = [r['key'] for r in self.sensor_timing_parameters if r.get('status') != 'ok']
        if failed:
            self.on_status('测力参数读取失败，已按未知留档：'+', '.join(failed))

    def serial_check(self):
        self.can_check()
        if self.cancel.is_set():
            raise InterruptedError('用户停止')
        if self.service.motion_inhibit.is_set():
            raise InterruptedError('对拖运动被停止或保护触发')
        data = self.service._guard_check()
        if any(n > self.error_baseline.get(role, 0) for role, n in self.service.error_totals().items()):
            raise RuntimeError('本轮发生RS485通信错误，已停止')
        scale = data['scale']
        reference = (scale.reference_mm, scale.coordinate_sign)
        if not scale.accepted or (self.reference is not None and reference != self.reference):
            raise RuntimeError('磁栅读数被拒绝或坐标参考改变')
        for role in ('scale', 'force', 'stepper'):
            if not 0 <= time.monotonic()-data[role].t <= self.config['freshness_s']:
                raise RuntimeError({'scale':'磁栅','force':'力传感器','stepper':'对拖'}[role]+'数据过期')
        return data

    def check(self, sample):
        self.serial_check()
        super().check(sample)
        if not math.isfinite(sample.temperature_C):
            raise RuntimeError('无效板温')
        if self.excitation_deadline is not None and time.monotonic() >= self.excitation_deadline:
            raise RuntimeError('超过每矢量往返励磁时限，已停止')
        if self.power_active and sample.ccr != self.output_ccr():
            raise RuntimeError('固定矢量CCR读回不一致')
        if not self.power_active and (sample.active or sample.off_mask != 3):
            raise RuntimeError('关断状态异常，禁止继续对拖')

    def _wait_can_slot(self):
        # The last poll in a motion stage and the first write of the next stage
        # can otherwise reach the adapter in the same millisecond.
        delay = self._next_can_tx - time.monotonic()
        if delay > 0:
            if self._closing_pwm:
                time.sleep(delay)  # An operator stop still needs real OFF readback.
            elif self.cancel.wait(delay):
                raise InterruptedError('用户停止')

    def send(self, command, new=True):
        self._wait_can_slot()
        if command == 1:
            self.serial_check()
            if self.latest is None or time.monotonic()-self.latest.t > .4 or time.monotonic()-self.adc_changed_at > .4:
                raise RuntimeError('励磁前PWM/ADC数据过期')
            if not new and time.monotonic() >= self.heartbeat + .25:
                raise RuntimeError('固定矢量续期已超时，停止本程')
            if not math.isfinite(self.latest.temperature_C):
                raise RuntimeError('励磁前板温无效')
            limit = self.config['temperature_limit_C']
            if limit is not None and self.latest.temperature_C >= limit:
                raise RuntimeError('励磁前板温达到本轮停止上限')
            if self.excitation_deadline is not None and time.monotonic() >= self.excitation_deadline:
                raise RuntimeError('超过每矢量往返励磁时限')
        try:
            return super().send(command, new, query_after_write=False)
        finally:
            self._next_can_tx = time.monotonic() + .020

    def wait_ack(self, command, timeout=1.2):
        # A missing acknowledgement must not re-enable an unverified bridge.
        if command == 1:
            return super().wait_ack(1, min(timeout, .25), query_only=True)
        return super().wait_ack(command, timeout, query_only=True)

    def segment_at(self, t):
        return next((s for s in reversed(self.segments) if s['start_t'] <= t and
                     (s['end_t'] is None or t <= s['end_t'])), None)

    def drain(self, final=False):
        fresh = super().drain()
        self.buffers['pwm'].extend(fresh)
        if self._closing_pwm:
            # A failed RS485 port must never block a CAN-only OFF acknowledgement.
            return fresh
        for role in ('scale', 'stepper', 'force'):
            # Production may expose a standstill-only filtered scale stream.
            # Capture all original replies and let the bracket qualify each pair.
            reader = getattr(self.service, 'raw_readings_since', self.service.readings_since)
            batch = reader(role, self.last_serial_seq.get(role))
            for s in batch:
                self.last_serial_seq[role] = s.seq
                self.buffers[role].append(s)
                if role in self.serial_writers:
                    segment = self.segment_at(s.t)
                    self.serial_writers[role].writerow(dict(asdict(s), scan_id=segment['scan_id'] if segment else 0, stage=self.stage))
            if batch and role in self.serial_files:
                self.serial_files[role].flush()
        pending = self.buffers['force']
        while pending:
            f = pending[0]
            ready = all(self.buffers[k] and self.buffers[k][-1].t >= f.t for k in ('scale','stepper','pwm'))
            if not ready and not final and time.monotonic()-f.t < self.config['pair_gap_s']:
                break
            pending.popleft()
            segment = self.segment_at(f.t)
            if segment:
                row = pair_sample(f, *[list(self.buffers[k]) for k in ('scale','stepper','pwm')],
                                  segment, self.config, self.mechanics, can_gaps=self.can_recovery)
                if self.config.get('experiment') == 'thrust_scan':
                    row['current_attempt'] = segment.get('current_attempt', 0)
                self.rows.append(row)
                self.motion._row('points', row)
                self.on_point(dict(row))
        cutoff = (pending[0].t if pending else time.monotonic())-max(
            self.config['pair_gap_s'], self.config['velocity_window_s'], MOTOR_VELOCITY_WINDOW_S)-.05
        for key in ('scale','stepper','pwm'):
            buffer = self.buffers[key]
            while len(buffer) > 2 and buffer[1].t < cutoff:
                buffer.popleft()
        return fresh

    def _verify_after_tx_failure(self, command, error):
        """Use read-only probes until new feedback confirms the same active vector."""
        started = time.monotonic()
        previous = self.latest
        deadline = started + .20
        if self.power_active:
            # heartbeat is due 100 ms after the start of the last successful write.
            # End probing by 350 ms, ahead of the board's 500 ms watchdog.
            deadline = min(deadline, self.heartbeat + .25)
        event = dict(stage=self.stage, scan_id=self.scan_id, command=command, t=started,
                     last_valid_pwm_t=previous.t, error=str(error), recovered=False,
                     probe_attempts=0, probe_errors=[])
        self.can_recovery.append(event)
        next_query = started + .02
        expected_seq = (self.sequence + 1) & 0xffff
        try:
            while time.monotonic() < deadline:
                for sample in self.drain():
                    self.check(sample)
                s = self.latest
                self.check(s)
                now = time.monotonic()
                if now >= deadline:
                    break
                if (event['probe_attempts'] and s.t >= event['first_probe_t'] and s.command_seq == expected_seq
                        and 0 < (s.sample_seq - previous.sample_seq) % (1 << 32) < (1 << 31)
                        and (s.device_ms - previous.device_ms) % (1 << 32) < (1 << 31)):
                    if (s.fault_history_present and previous.fault_history_present
                            and s.fault_sequence != previous.fault_sequence):
                        raise RuntimeError('通信中断期间板端记录了新的保护动作')
                    if command == 1:
                        # Repeat an uncertain renewal only once and only after verification.
                        if now < self.poll_at:
                            self.cancel.wait(min(.005, self.poll_at - now))
                            continue
                        self.send(1, new=False)
                    event.update(recovered=True, verified_t=s.t, sample_seq=s.sample_seq,
                                 elapsed_s=time.monotonic()-started)
                    return
                if now >= next_query and event['probe_attempts'] < 4:
                    first = event['probe_attempts'] == 0
                    event['probe_attempts'] += 1
                    if first:
                        event['first_probe_t'] = now
                    try:
                        self.send(2, new=first)  # reuse the probe's sequence for late replies
                    except CanTransmitError as exc:
                        event['probe_errors'].append(str(exc))
                    last_probe = time.monotonic()
                    self.poll_at = last_probe + .02
                    next_query = last_probe + .025
                self.cancel.wait(.005)
            raise RuntimeError('续期窗口内未取得匹配的新鲜 PWM/ADC 状态')
        except InterruptedError:
            raise
        except Exception as exc:
            event['probe_error'] = str(exc)
            raise RuntimeError(f'{error}；复核失败：{exc}') from exc

    def tick(self):
        self.drain()
        self.check(self.latest)
        now = time.monotonic()
        if self.power_active and now >= self.heartbeat + .25:
            raise RuntimeError('已超过固定矢量的安全续期窗口，停止本程')
        if now < self.poll_at:
            return self.serial_check()
        if self.power_active and now >= self.heartbeat:
            command = 1
        elif self.power_active and self.heartbeat - now < .02:
            return self.serial_check()  # leave a bus interval before the renewal
        else:
            command = 2
        try:
            self.send(command, new=False)
            if (self.config.get('experiment') == 'thrust_scan' and command == 1 and self.power_active and self.latest is not None
                    and time.monotonic()-self.adc_changed_at >= self.config.get('pair_gap_s', .2)*.4):
                # Renewals alone do not request an ADC snapshot. After a slow host tick,
                # reserve the next separate bus slot for a read-only current query.
                command = 2
                self.send(command, new=False)
        except CanTransmitError as exc:
            self._verify_after_tx_failure(command, exc)
        return self.serial_check()

    def call_with_poll(self, action):
        future = self.pool.submit(action)
        try:
            while not future.done():
                self.tick()
                self.cancel.wait(.01)
            return future.result()
        except Exception:
            self.service.stop_motion()
            future.cancel()
            raise

    def shutdown(self):
        self.stage = 'stop'
        self.shutdown_confirmed = False
        self.power_active = True  # Preserve the existing UI interlock until ALL OFF calls succeed.
        self._closing_pwm = True
        try:
            try:
                self.send(0)
                self.wait_ack(0)
            finally:
                self._wait_can_slot()
                try:
                    self.client.send_motor_pwr(False)
                finally:
                    self._next_can_tx = time.monotonic() + .020
            self.shutdown_confirmed = True
            self.power_active = False
        finally:
            self._closing_pwm = False

    def confirm_off(self):
        # OFF is allowed after cancellation. Require a subsequent independent
        # ADC sample at idle current as well as the matching disabled CCR state.
        self.shutdown()
        first_adc = self.latest.sample_seq
        self._closing_pwm = True
        self.shutdown_confirmed = False
        try:
            deadline = time.monotonic()+1.2
            while time.monotonic() < deadline:
                self.sequence = (self.sequence+1) & 0xffff
                s = self.wait_ack(0, deadline-time.monotonic())
                if (s.sample_seq != first_adc and max(s.ia_raw,s.ib_raw)*s.a_per_count
                        <= self.config['idle_current_max_A']):
                    self.shutdown_confirmed = True
                    return s
            raise RuntimeError('关断后新鲜实测相电流未降至待机上限内')
        finally:
            self._closing_pwm = False

    def _confirm_off_at_stop(self):
        try:
            self.confirm_off()
            return
        except (CanTransmitError, PwmAckTimeout) as exc:
            event = dict(stage='stop', scan_id=self.scan_id, t=time.monotonic(),
                         error=str(exc), recovered=False)
            self.can_recovery.append(event)
        self.on_status('已请求台架停止，正在原 CAN 通道恢复通信并核验励磁关闭…')
        try:
            self.client.bus.recover_canfd()
        except Exception as exc:
            event['adapter_error'] = str(exc)
        # The only messages sent here are DRVOFF, PWM OFF and snapshot queries.
        # A successful adapter reset, an elapsed watchdog, or a successful
        # host send is never evidence that the board has actually turned off.
        for delay in (.10, .25):
            time.sleep(delay)  # OFF must still be attempted if the user pressed Stop.
            try:
                self.confirm_off()
                event.update(recovered=True, off_sample_seq=self.latest.sample_seq)
                return
            except (CanTransmitError, PwmAckTimeout) as exc:
                event['last_error'] = str(exc)
        raise RuntimeError(event['last_error'])

    def stop_outputs(self):
        """Inhibit motion immediately and try both shutdowns even if one fails."""
        self.excitation_deadline = None
        self.stop_confirmed = False
        stop = None
        errors = []
        try:
            stop = self.service.stop_motion()
        except Exception as exc:
            errors.append('对拖停止命令失败：'+str(exc))
        try:
            self._confirm_off_at_stop()
        except Exception as exc:
            errors.append('励磁关闭未确认，请人工切断驱动功率：'+str(exc))
        if self.pool is not None:
            # Let an in-flight write finish before releasing the shared transport.
            self.pool.shutdown(wait=True, cancel_futures=True)
            self.pool = None
        try:
            if stop is None:
                raise RuntimeError('未发出停止命令')
            stop.result(2)
            wait_stopped(self.service, allow_disabled=True)
            self.stop_confirmed = True
        except Exception as exc:
            self.service.stop_unconfirmed = True
            errors.append('对拖停止未确认：'+str(exc))
        if errors:
            raise RuntimeError('；'.join(errors))

    def scan_round_trip(self, targets, vector_index, vector_count):
        self.manual_override = (0, 0, 0, 0)
        self.stage_send_zero()
        self.motion.wait(.2, targets[0])
        self.manual_override = scan_vector_ccr(self.command_deg, self.config)
        self.excitation_deadline = time.monotonic()+self.config['excitation_timeout_s']
        self.stage = 'fixed_vector'
        self.send(1)
        self.wait_ack(1)
        self.motion.wait(.3, targets[0])
        scans = []
        # Keep exactly this vector through the turn-around and return to the start.
        for self.leg, direction, target in (('forward','outbound',targets[1]), ('reverse','return',targets[0])):
            self.scan_id += 1
            self.stage = self.leg
            self.position_target = target
            segment = dict(scan_id=self.scan_id, leg=self.leg, direction=direction,
                cycle=vector_index, command_deg=self.command_deg, start_t=time.monotonic(), end_t=None,
                current_attempt=self.current_attempt)
            self.segments.append(segment)
            self.on_status(f"矢量 {vector_index}/{vector_count}：{self.command_deg:g}° / "
                           f"{'去程' if self.leg == 'forward' else '回程'}，运动中连续采集…")
            try:
                self.motion.arrive(target, segment)
            finally:
                segment['end_t'] = time.monotonic()
            self.stage = 'turnaround' if self.leg == 'forward' else 'returned'
            self.motion.wait(self.config['dwell_s'], target)
            scans.append(self.scan_id)
        # Partial round trips remain visible but cannot contribute calibration peaks.
        self.complete_scans.update(scans)
        self.excitation_deadline = None
        self.confirm_off()
        if self.config.get('experiment') != 'thrust_scan' and vector_index < vector_count:
            self._wait_between_round_trips(targets[0], f'矢量 {vector_index}/{vector_count}：{self.command_deg:g}° 往返完成')

    def _wait_between_round_trips(self, start, label):
        seconds = self.config['cooldown_s']
        if seconds > 0:
            self.stage = 'cooldown'
            self.motion.wait(seconds, start, countdown_label=label)

    def write_result(self):
        result = dict(state=self.state, error=self.error, shutdown_confirmed=self.shutdown_confirmed,
                      stop_confirmed=self.stop_confirmed, complete_scans=sorted(self.complete_scans),
                      points=len(self.rows), cruise_points=sum(r['valid'] for r in self.rows),
                      segments=self.segments, arrivals=self.arrivals, stationary_waits=self.stationary_waits,
                      can_recovery=self.can_recovery, current_retests=self.current_retest_log)
        pending = self.folder/'result.json.tmp'
        pending.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf8')
        pending.replace(self.folder/'result.json')

    def collect_vectors(self, targets, angles, raw, *, initial_target=None):
        is_thrust = self.config.get('experiment') == 'thrust_scan'
        if is_thrust:
            completed_angles = []
            save_angle_checkpoint(self.folder, completed_angles)
        selected = self.config.get('resume_angles', self.config.get('retest_angles', angles))
        self.confirm_off()
        if self.cancel.is_set():
            raise InterruptedError('准备已停止')
        if getattr(self.service, 'protection_error', ''):
            raise RuntimeError('台架保护尚未解除：' + self.service.protection_error)
        self.service.arm(self.mechanics, self.config['force_limit_N'], stale_s=self.config['freshness_s'])
        self.serial_check()
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='force-angle-rs485')
        self.stage = 'return_to_start'
        self.motion.wait(.12)
        self.service.set_temporary_speed(raw, self.config['accel'], self.config['decel'])
        start = targets[0] if initial_target is None else initial_target
        self.on_status('励磁已关闭，移动到工件零点…' if start == targets[0] else f'励磁已关闭，移动到断点位置 {start:g} mm…')
        self.motion.arrive(start)
        self.motion.wait(self.config['dwell_s'],start)
        for index, angle in enumerate(angles, start=1):
            self.command_deg = angle
            if not is_thrust:
                self.scan_round_trip(targets, index, len(angles))
                continue
            if angle not in selected:
                continue
            base = self.config.get('current_attempt_base', 0)
            self.current_attempt = base
            original = [r for r in self.retest_rows if r['command_deg'] == angle]
            first = len(self.rows)
            self.scan_id = (index-1)*2
            self.scan_round_trip(targets, index, len(angles))
            for n in range(1, MAX_CURRENT_RETESTS + (0 if base else 1)):
                sampled = original + self.rows[first:]
                _, audit = resolve_currents(sampled, position_tolerance(self.config))
                _, intervals = force_coverage(sampled, self.config, (angle,))
                if not audit['pending'] and not pending_force_angles(intervals):
                    break
                issues = []
                if audit['pending']:
                    issues.append(f"{audit['pending']} 个原测位置缺电流")
                for event in intervals:
                    if event['attempt'] is None or event.get('current_pending'):
                        leg = '去程' if event['leg'] == 'forward' else '回程'
                        channel = '力' if event['attempt'] is None else '补点电流'
                        issues.append(f"{leg} {event['lo_mm']:.3f} 至 {event['hi_mm']:.3f} mm 缺{channel}")
                self.current_retest_log.append(dict(command_deg=angle, attempt=base+n, pending=audit['pending'],
                                                     reasons=audit['reasons'], force_intervals=intervals))
                self.on_status(f"{angle:g}° {'，'.join(issues)}，开始第 {base+n} 次同角度往返补测")
                self._wait_between_round_trips(targets[0], '本角度往返补测')
                self.current_attempt = base+n
                self.scan_id = (index-1)*2
                self.scan_round_trip(targets, index, len(angles))
            completed_angles.append(angle)
            save_angle_checkpoint(self.folder, completed_angles)
            if angle != selected[-1]:
                self._wait_between_round_trips(targets[0], f'矢量 {index}/{len(angles)}：{angle:g}° 往返完成')

    def execute(self):
        # The caller owns a fresh output directory; never overwrite an existing run.
        self.folder.mkdir(parents=True, exist_ok=False)
        self.state = 'running'
        try:
            self.receiver.clear()
            self.raw_file = (self.folder/'raw_pwm.csv').open('x', newline='', encoding='utf-8-sig')
            fields = list(PwmSample.__dataclass_fields__)+['stage','step','position_index','target_position_mm','ia_A','ib_A']
            self.raw_writer = csv.DictWriter(self.raw_file, fields)
            self.raw_writer.writeheader()
            for role in ('scale','force','stepper'):
                s = self.service.snapshot()[0].get(role)
                if s is None:
                    raise RuntimeError(role+'尚无有效读数')
                f = (self.folder/('raw_'+role+'.csv')).open('x', newline='', encoding='utf-8-sig')
                self.serial_files[role] = f
                self.serial_writers[role] = csv.DictWriter(f, list(asdict(s))+['scan_id','stage'])
                self.serial_writers[role].writeheader()
                self.last_serial_seq[role] = s.seq
                if role != 'force':
                    self.buffers[role].append(s)
            # Negotiate only while commanding OFF, before any movement or
            # excitation. Older test images may recognize only the literal PWC1.
            self.config['snapshot_request_format'] = 'host_tag_1'
            try:
                self.confirm_off()
            except PwmAckTimeout:
                self.client.use_legacy_vector_readback()
                self.config['snapshot_request_format'] = 'PWC1'
                self.confirm_off()
            self.read_sensor_timing_parameters()
            params = self.service.parameters()
            self.mechanics = replace(self.mechanics, pulses_per_rev=params[242])
            self.motion.mechanics = self.mechanics
            if 'resume_mechanics' in self.config and asdict(self.mechanics) != self.config['resume_mechanics']:
                raise ValueError('步进实测脉冲数或机构参数与角度断点不同')
            targets, angles, raw, actual = validate_config(self.config, self.mechanics)
            if params[296] != 1:
                raise ValueError('对拖须为内部脉冲模式1，请核对驱动器配置')
            if raw < max(params[301], params[302]):
                if self.cancel.is_set():
                    raise InterruptedError('准备已停止')
                # Same stopped-only, readback-verified EEPROM change as production continuous capture.
                change = self.service.ensure_start_stop_speed(raw)
                self.config['start_stop_speed_adjustment'] = change
                params.update(change['after'])
                self.on_status(f"起停速度已调整并回读 301/302={params[301]}/{params[302]}")
            if self.cancel.is_set():
                raise InterruptedError('准备已停止')
            self.config['actual_speed_mm_s'] = actual
            self.config['vector_can_timing'] = 'separate_pwm_renewal_and_readback_v2'
            self.on_status(f"请求速度 {self.config['speed_mm_s']:g} mm/s，实际下发 {actual:g} mm/s")
            (self.folder/'config.json').write_text(json.dumps(dict(config=self.config, mechanics=asdict(self.mechanics),
                devices=self.service.metadata(), reference=self.reference,
                stepper_parameters=params, sensor_timing_parameters=self.sensor_timing_parameters,
                method=('Four fixed direct-PWM angles. Record original ruler positions. Analysis checks bidirectional force alignment before averaging.'
                        if self.config.get('experiment') == 'thrust_scan' else
                        'Stationary offset sweeps for electrical calibration, followed by fixed-vector round trips for thrust coefficient.'
                        if 'fixed_angle' in self.config else
                        'One fixed direct-PWM vector per continuous out-and-back stroke; measured current angle at force extrema.'),
                formula=('Kt = ((Fforward(x)+Freverse(x))/2) / Imean(x) at the selected peak'
                         if self.config.get('experiment') == 'thrust_scan' else
                         'theta_e = atan2(Ibeta,Ialpha) - 90 deg at min(F_on - F_off); theta_e = (360/period)*x_Hall_LUT + b'
                         if 'fixed_angle' in self.config else
                         'theta_e = theta_i - peak_sign * force_q_sign * 90 deg; alpha=DRV1/A; beta=DRV2/B'),
                force='Signed production sensor force; software tare, if any, is held constant across all vectors.',
                synchronization='Force transaction midpoint bracketed by scale, motor and PWM timestamps; no extrapolation.',
                motion_qualification=dict(method='scale and stepper pulse-position window speeds',
                    motor_window_s=MOTOR_VELOCITY_WINDOW_S, scale_window_s=self.config['velocity_window_s'],
                    speed_register_119='recorded for diagnosis, not used as instantaneous cruise veto'),
                position='position_mm = (absolute_position_mm - scale_zero_absolute_mm) * scale_coordinate_sign',
                limitation=('Raw data retain all force samples without sensor-delay correction. See force_alignment in the analysis result for any position shifts.'
                            if self.config.get('experiment') == 'thrust_scan' else
                            'Internal sensor delays are not corrected; acceleration/deceleration retained but excluded from peaks.')),
                ensure_ascii=False, indent=2, allow_nan=False), encoding='utf8')
            self.collect_vectors(targets, angles, raw)
            self.state = 'completed'
        except (InterruptedError, Stopped) as exc:
            self.state, self.error = 'stopped', str(exc)
        except Exception as exc:
            self.state, self.error = 'failed', str(exc)
        finally:
            try:
                self.stop_outputs()
            except Exception as exc:
                self.state = 'failed'
                self.error += '；'+str(exc)
            try:
                self.drain(final=True)
            except Exception as exc:
                self.error += '；原始记录保存失败：'+str(exc)
                self.state = 'failed'
            finally:
                self.raw_writer = None
                if self.raw_file:
                    self.raw_file.close()
                    self.raw_file = None
                for f in list(self.serial_files.values())+list(self.motion.files.values()):
                    f.close()
                self.serial_writers.clear()
                self.serial_files.clear()
            try:
                (self.folder/'commands.json').write_text(json.dumps(dict(pwm=self.commands, motion=self.service.command_log), ensure_ascii=False, indent=2), encoding='utf8')
                self.write_result()
            except Exception as exc:
                self.state = 'failed'
                self.error += '；结果保存失败：'+str(exc)
        return self
