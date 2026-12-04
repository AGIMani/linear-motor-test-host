"""Run the production scanner against virtual 0x206/PWC1 and RS485 endpoints."""
from concurrent.futures import Future
from contextlib import nullcontext
from dataclasses import replace
import json
import math
from pathlib import Path
import struct
import sys
import tempfile
import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from hcanbus_fd import CanMessage, CanTransmitError
from bench_rs485 import Reading
from bench_stepper import Mechanics, StepperReading
from prod_protocol import MotorCtrlClient
from prod_vector_scan import capture_vectors, vector_scan_config, VectorStopUnconfirmed


class Clock:
    def __init__(self, cancel_at=None):
        self.t = 100.
        self.cancel_at = cancel_at

    def sleep(self, seconds):
        self.t += max(seconds, .0001)

    def is_set(self):
        return self.cancel_at is not None and self.t >= self.cancel_at

    def wait(self, seconds):
        self.sleep(seconds)
        return self.is_set()


class Bus:
    def __init__(self, clock, hot_at, lose_off, residual_A, firmware_overtemp_at, node):
        self.clock = clock
        self.hot_at, self.lose_off, self.residual_A = hot_at, lose_off, residual_A
        self.firmware_overtemp_at = firmware_overtemp_at
        self.receiver = None
        self.active = False
        self.ccr = (0, 0, 0, 0)
        self.commands = []
        self.sequence = 0
        self.tx_fault = None
        self.node = node
        self.fd_frames = []
        self.send_times = []
        self.recoveries = 0
        self.legacy_queries_only = False

    def send_fd(self, can_id, payload, *, timeout_ms):
        assert 0 < timeout_ms <= 50
        self.fd_frames.append((can_id, bytes(payload)))
        self.send_times.append(self.clock.t)
        if can_id == 0x206:
            if payload[1] == 2:
                assert len(payload) == 16 and payload[10:14] in (b'\x01WC1', b'PWC1')
                if self.legacy_queries_only and payload[10] == 1:
                    return
            else:
                assert len(payload) == 12 and payload[10] == 1
        if can_id == 0x221:
            assert payload[1:4] == bytes((2, 3, 1))
        if self.tx_fault and self.tx_fault(self, can_id, payload):
            self.clock.sleep(timeout_ms / 1000)
            raise CanTransmitError(0, can_id, payload, timeout_ms, 0, ' TEC=248 REC=0')
        self.send(CanMessage(can_id, payload))

    def recover_canfd(self):
        self.recoveries += 1

    def send(self, message):
        data = bytes(message.data)
        if message.arbitration_id == 0x221:
            if data[1] == 2:
                self.active = False
            return
        assert message.arbitration_id == 0x206 and data[0] == self.node
        if data[1] in (0, 1):
            self.active = bool(data[1])
            self.ccr = struct.unpack_from('<4H', data, 2) if self.active else (0,0,0,0)
            self.commands.append((self.active, self.ccr))
            return
        if self.lose_off and not self.active:
            return
        self.sequence += 1
        pwm = bytearray(64)
        pwm[:4] = b'PWC1'
        struct.pack_into('<II', pwm, 4, int.from_bytes(data[14:16],'little'), self.sequence)
        pwm[12], pwm[15] = int(self.active), 0 if self.active else 3
        struct.pack_into('<4H', pwm, 16, *self.ccr)
        a, b, c, d = self.ccr
        idle_raw=0 if self.active else round(self.residual_A/.001)
        struct.pack_into('<4H', pwm, 24, max(idle_raw,round(abs(a-b)/2)),round(abs(c-d)/2),2100,2300)
        temp = 80.5 if self.hot_at is not None and self.clock.t >= self.hot_at else 28.
        flags = 2 if self.firmware_overtemp_at is not None and self.clock.t >= self.firmware_overtemp_at else 0
        struct.pack_into('<ffIIIII',pwm,32,temp,.001,flags,int(self.clock.t*1000),1,500,4199)
        self.receiver.note(pwm)


class ImmediatePool:
    def __init__(self,**kwargs): pass
    def submit(self,fn):
        f = Future()
        try: f.set_result(fn())
        except Exception as exc: f.set_exception(exc)
        return f
    def shutdown(self,**kwargs): pass


class Service:
    def __init__(self,clock,client,freeze=None,overforce=None):
        self.clock,self.client,self.freeze,self.overforce = clock,client,freeze,overforce
        self.running=True; self.x=0.; self.histories={r:[] for r in ('scale','force','stepper')}
        self.motion_inhibit=threading.Event(); self.stop_unconfirmed=False; self.moves=[]; self.command_log=[]
        self.motion=None; self.speed=1.; self.position_reference_mm=10000.
        self.motor_position=self.motor_target=self.motor_origin=0
        self.diagnostic_reads=[]
    def fresh(self):
        t = self.clock.t-.002
        if self.histories['stepper'] and t-self.histories['stepper'][-1].t < .019: return
        speed=0.; state=2
        if self.motion:
            origin,target,started=self.motion
            distance=abs(target-origin); sign=1 if target>origin else -1
            travelled=min(distance,max(0,t-started)*self.speed)
            self.x=origin+sign*travelled
            fraction=travelled/distance if distance else 1.
            self.motor_position=round(self.motor_origin+(self.motor_target-self.motor_origin)*fraction)
            if travelled<distance:
                state=3; speed=sign*self.speed/6
                if travelled<.05 or distance-travelled<.05: speed*=.5
            else:
                self.motion=None
        i=len(self.histories['stepper'])+1
        s=Reading('scale',i,t,t+1000,t+1000,t+1000,round(self.x*1000),self.x,'mm','','',
                  absolute_mm=10000+self.x,reference_mm=self.position_reference_mm)
        phi=math.degrees(math.atan2(self.client.ccr[3]-self.client.ccr[2],self.client.ccr[0]-self.client.ccr[1]))
        net=4*math.sin(math.radians(phi-180*self.x-13)) if any(self.client.ccr) else 0
        force=40. if self.overforce and t>=self.overforce else 5+net
        self.histories['force'].append(replace(s,role='force',value=force,raw=force,unit='N',unit_code=1))
        self.histories['stepper'].append(StepperReading('stepper',i,s.t,s.host_s,s.request_host_s,s.receive_host_s,
            0,state,self.motor_position,self.motor_target,speed,'',''))
        if self.freeze is None or t<self.freeze: self.histories['scale'].append(s)
    def snapshot(self):
        self.fresh(); return {r:h[-1] for r,h in self.histories.items()},{}
    def readings_since(self,role,seq):
        self.fresh(); return [s for s in self.histories[role] if seq is None or s.seq>seq]
    def error_totals(self): return {}
    def metadata(self): return dict(simulated=True)
    def parameters(self): return {242:4000,296:1,301:1,302:1}
    def read_device_parameter(self,role,key):
        assert not any(self.client.ccr) and self.motion is None
        self.diagnostic_reads.append((role,key,len(self.moves)))
        return dict(role=role,key=key,status='ok',raw=1,value='1')
    def set_temporary_speed(self,raw,*args): self.speed=raw/100*6
    def arm(self,mechanics,limit,stale_s=1): self.motion_inhibit.clear(); self.limit=limit
    def _guard_check(self):
        data=self.snapshot()[0]
        if abs(data['force'].value)>self.limit: raise RuntimeError('受力超过上限')
        return data
    def move_pulses(self,pulses,mechanics,expected_start_mm,tolerance_mm,on_start=None):
        target=self.x+pulses*mechanics.mm_per_rev/mechanics.pulses_per_rev*mechanics.direction
        self.moves.append((target,self.client.ccr,len(self.client.commands)))
        self.motor_origin=self.motor_position
        self.motor_target=self.motor_position+pulses
        self.motion=(self.x,target,self.clock.t)
        if on_start: on_start()
        return pulses
    def stop_motion(self):
        self.fresh(); self.motion=None
        self.motor_target=self.motor_position  # Y2SD2 reports the stopped position as its new target.
        self.motion_inhibit.set(); f=Future(); f.set_result(None); return f


class TransportTests(unittest.TestCase):
    def capture(self, *, cancel_at=None, hot_at=None, overforce=None, freeze=None,
                lose_off=False, residual_A=0., firmware_overtemp_at=None, tx_fault=None, legacy_queries_only=False,
                node=6, pwm=800, production_wait=False, task='elec_alignment', resume_angles=None):
        clock = Clock(cancel_at)
        bus = Bus(clock, hot_at, lose_off, residual_A, firmware_overtemp_at, node)
        self.bus = bus
        bus.tx_fault = tx_fault
        bus.legacy_queries_only = legacy_queries_only
        client = MotorCtrlClient(bus, node)
        service = Service(clock, bus, freeze, overforce)
        mechanics = Mechanics(6,4000,1,-5,5,10)
        bench = NS(service=service, reference_mm=10000., axis_sign=1, mechanics=lambda:mechanics)
        can = NS(client=client, channel='0', motor_id=node, check=lambda:None,
                 attach_pwm_receiver=lambda r:setattr(bus,'receiver',r),
                 detach_pwm_receiver=lambda r:setattr(bus,'receiver',None))
        bench_cfg = dict(accel_rps2=100, decel_rps2=100, mechanics=vars(mechanics))
        cfg = vector_scan_config(dict(nominal_pitch_mm=2., motor_id=node,start_mm=0.,end_mm=2.4),bench_cfg,task=task)
        self.assertIsNone(cfg['temperature_limit_C'])
        cfg.update(pwm=pwm, cooldown_s=5. if task == 'thrust_scan' else .1, force_limit_N=30.)
        if resume_angles is not None:
            cfg['resume_angles'] = resume_angles
        with tempfile.TemporaryDirectory() as d:
            dest=Path(d)/'capture'
            error=None
            rows=[]
            # Legacy eight-angle tests can shorten their wait. Thrust captures also
            # receive a saved five-second value to exercise the production override.
            duration = nullcontext() if production_wait else patch('prod_vector_scan.VECTOR_ANGLE_WAIT_S', .1)
            with duration, patch('time.monotonic',side_effect=lambda:clock.t),patch('time.sleep',clock.sleep), \
                 patch('bench_force_angle.ThreadPoolExecutor',ImmediatePool):
                try:
                    rows, complete, _ = capture_vectors(bench,can,cfg,dest,clock)
                except (RuntimeError,InterruptedError) as exc:
                    error=exc
            result = json.loads((dest/'result.json').read_text(encoding='utf-8'))
        if task == 'thrust_scan' and error is None:
            self.assertAlmostEqual(service.speed, 3.)
            self.assertNotIn('cooldown', [wait['stage'] for wait in result['stationary_waits']])
        if result['shutdown_confirmed']:
            self.assertFalse(bus.active)
        self.assertIsNone(bus.receiver)
        self.assertIsNone(client._power_cancel)
        self.assertTrue(service.motion_inhibit.is_set())
        self.assertTrue(result['stop_confirmed'])
        return error,rows,service.moves,result

    def test_four_thrust_vectors_command_the_same_ccr_on_both_legs(self):
        from bench_elec_scale import vector_ccr
        from prod_vector_scan import THRUST_ANGLES
        error, rows, moves, result = self.capture(task='thrust_scan', production_wait=True)
        self.assertIsNone(error, error)
        self.assertEqual(result['complete_scans'], list(range(1, 9)))
        self.assertEqual(len(moves), 8)
        for index, angle in enumerate(THRUST_ANGLES):
            expected = vector_ccr(angle, 800, step_deg=30)
            self.assertEqual([move[1] for move in moves[2*index:2*index+2]], [expected, expected])
            self.assertTrue(any(r['command_deg'] == angle and r['current_A'] for r in rows))
        self.assertTrue(result['shutdown_confirmed'] and result['stop_confirmed'])
        segments = result['segments']
        for returned, outbound in zip(segments[1::2], segments[2::2]):
            start, end = returned['end_t'], outbound['start_t']
            self.assertLess(end - start, 5.)
            commands = [payload[1] for t, (arb, payload) in zip(self.bus.send_times, self.bus.fd_frames)
                        if start <= t <= end and arb == 0x206]
            self.assertIn(0, commands)
            self.assertIn(1, commands[commands.index(0)+1:])

    def test_force_gap_with_complete_current_repeats_only_the_affected_angle(self):
        from bench_force_angle_stream import pair_sample
        def interrupted(*args, **kwargs):
            row = pair_sample(*args, **kwargs)
            segment = args[4]
            if (segment['leg'] == 'reverse' and not segment['current_attempt']
                    and row['position_mm'] is not None and .65 < row['position_mm'] < 1.25):
                row['position_mm'] = None
            return row
        with patch('bench_force_angle.pair_sample', side_effect=interrupted):
            error, rows, moves, receipt = self.capture(task='thrust_scan', resume_angles=[60])
        self.assertIsNone(error, error)
        self.assertEqual(len(moves), 4)
        event, = receipt['current_retests']
        self.assertEqual((event['command_deg'], event['pending']), (60,0))
        self.assertEqual(event['force_intervals'][0]['leg'], 'reverse')
        self.assertTrue(any(r['current_attempt'] == 1 for r in rows))

    def test_resumed_transport_starts_on_sixty_degree_outbound(self):
        from bench_force_angle_math import scan_vector_ccr
        angles = [60, 90]
        error, rows, moves, result = self.capture(task='thrust_scan',resume_angles=angles)
        self.assertIsNone(error,error)
        self.assertEqual(result['complete_scans'],list(range(5, 9)))
        self.assertEqual([(s['command_deg'],s['leg']) for s in result['segments']],
                         [(a,leg) for a in angles for leg in ('forward','reverse')])
        config = dict(experiment='thrust_scan',pwm=800)
        self.assertEqual([ccr for _,ccr,_ in moves],[scan_vector_ccr(a,config) for a in angles for _ in range(2)])
        self.assertEqual({r['command_deg'] for r in rows},set(angles))

    def test_eight_vectors_share_ccr_through_each_out_and_back_at_high_temperature(self):
        error,rows,moves,result=self.capture(hot_at=102.5)
        self.assertIsNone(error,error)
        self.assertEqual(result['complete_scans'],list(range(1,17)))
        self.assertEqual(len(moves),16)
        for outbound,back in zip(moves[::2],moves[1::2]):
            self.assertEqual((round(outbound[0],3),round(back[0],3)),(2.4,0.))
            self.assertEqual(outbound[1],back[1])
            self.assertTrue(any(outbound[1]))
        self.assertTrue(result['shutdown_confirmed'])
        self.assertTrue(all(p[10:14] == b'\x01WC1' for arb, p in self.bus.fd_frames if arb == 0x206 and p[1] == 2))
        self.assertGreater(len(rows),1000)
        self.assertTrue(any(r['valid'] and r['temperature_C'] == 28. for r in rows))
        hot_scans = {r['scan_id'] for r in rows if r['valid'] and r['current_A'] > 0 and r['temperature_C'] == 80.5}
        self.assertEqual(hot_scans, set(range(1, 17)))

        # Initial enables need immediate confirmation. An unchanged active vector
        # is renewed without immediately bursting another read into the adapter.
        previous = None
        renewed_at = None
        gaps = []
        for t, (arb, payload) in zip(self.bus.send_times, self.bus.fd_frames):
            if arb != 0x206:
                continue
            command = payload[1]
            if command == 1:
                ccr = struct.unpack_from('<4H', payload, 2)
                renewed_at = t if ccr == previous and any(ccr) else None
                previous = ccr
            elif command == 2 and renewed_at is not None:
                gaps.append(t - renewed_at)
                renewed_at = None
            elif command == 0:
                previous = renewed_at = None
        self.assertGreater(len(gaps), 16)
        self.assertGreaterEqual(min(gaps), .015 - 1e-8)
        # Includes the return-to-start query -> zero-PWM enable, each new
        # fixed vector, and the PWM OFF / readback / both-bridges OFF path.
        slots = self.bus.send_times
        self.assertGreaterEqual(min(b-a for a,b in zip(slots,slots[1:])), .020-1e-8)

    def test_initial_zero_write_failure_never_replays_an_uncertain_enable(self):
        failed = []
        def fail_first_on(bus, arb, payload):
            if not failed and arb == 0x206 and payload[1] == 1:
                failed.append(len(bus.fd_frames)-1)
                return True
            return False
        error, _, _, result = self.capture(tx_fault=fail_first_on)
        self.assertIsNotNone(error)
        self.assertEqual(len(failed), 1)
        self.assertTrue(result['shutdown_confirmed'])
        self.assertTrue(result['stop_confirmed'])
        boundary = failed[0]
        self.assertEqual(self.bus.fd_frames[boundary-1][1][1], 2)
        self.assertGreaterEqual(self.bus.send_times[boundary]-self.bus.send_times[boundary-1], .020-1e-8)
        self.assertTrue(all(payload[1] != 1 for _,payload in self.bus.fd_frames[boundary+1:]))

    def test_seven_unpowered_intervals_between_eight_round_trips(self):
        error, _, moves, result = self.capture(production_wait=True)
        self.assertIsNone(error, error)
        self.assertEqual(len(moves), 16)
        waits = [w for w in result['stationary_waits'] if w['required_s'] == 5.]
        self.assertEqual([w['scan_id'] for w in waits], list(range(2, 15, 2)))

        output_writes = [(t, p[1]) for t, (arb, p) in zip(self.bus.send_times, self.bus.fd_frames)
                         if arb == 0x206 and p[1] in (0, 1)]
        segments = result['segments']
        for wait, returned, outbound in zip(waits, segments[1::2], segments[2::2]):
            start, end = wait['start_t'], wait['end_t']
            self.assertTrue(wait['completed'])
            self.assertAlmostEqual(wait['position_mm'], 0., places=3)
            self.assertGreaterEqual(end-start, 5.)
            self.assertGreaterEqual(start, returned['end_t'])
            self.assertLessEqual(end, outbound['start_t'])
            self.assertEqual([cmd for t, cmd in output_writes if t <= start][-1], 0)
            self.assertFalse(any(cmd == 1 and start <= t < end for t, cmd in output_writes))
        self.assertLess(segments[0]['start_t'] - self.bus.send_times[0], 5.)
        self.assertLess(self.bus.clock.t - segments[-1]['end_t'], 5.)

    def test_cancel_during_first_interval_leaves_next_vector_off(self):
        stop_after = []
        def cancel_in_wait(bus, can_id, payload):
            if not stop_after and can_id == 0x206 and payload[1] == 0 and bus.active and any(bus.ccr):
                stop_after.append(bus.clock.t)
                bus.clock.cancel_at = bus.clock.t + 2.
            return False
        error, _, moves, result = self.capture(production_wait=True, tx_fault=cancel_in_wait)
        self.assertIsInstance(error, InterruptedError)
        self.assertEqual(len(moves), 2)
        self.assertEqual(result['complete_scans'], [1, 2])
        self.assertTrue(result['shutdown_confirmed'] and result['stop_confirmed'])
        self.assertLess(self.bus.clock.t - stop_after[0], 10.)
        self.assertFalse(any(t > stop_after[0] and arb == 0x206 and payload[1] == 1
                             for t, (arb, payload) in zip(self.bus.send_times, self.bus.fd_frames)))

    def test_stop_stale_overload_and_firmware_fault_close_both_outputs(self):
        for opts,kind,text in [({'cancel_at':104},InterruptedError,'用户停止'),
                ({'freeze':104},RuntimeError,'磁栅'),({'overforce':104},RuntimeError,'受力'),
                ({'hot_at':103, 'firmware_overtemp_at':104},RuntimeError,'MCU过温')]:
            with self.subTest(opts=opts):
                error,_,moves,result=self.capture(**opts)
                self.assertIsInstance(error,kind)
                self.assertIn(text,str(error))
                self.assertTrue(result['shutdown_confirmed'])
                self.assertLess(len(moves),16)
                self.assertEqual(result['complete_scans'],[])

    def test_older_board_selects_legacy_snapshot_while_off(self):
        error, _, moves, result = self.capture(legacy_queries_only=True)
        self.assertIsNone(error, error)
        frames = self.bus.fd_frames
        first_on = next(i for i, (arb, p) in enumerate(frames) if arb == 0x206 and p[1] == 1)
        def markers(subset):
            return [p[10:14] for arb,p in subset if arb == 0x206 and p[1] == 2]
        self.assertIn(b'\x01WC1', markers(frames[:first_on]))
        self.assertIn(b'PWC1', markers(frames[:first_on]))
        self.assertEqual(set(markers(frames[first_on:])), {b'PWC1'})
        self.assertEqual(len(moves), 16)
        self.assertTrue(result['shutdown_confirmed'])

    def test_isolated_read_or_renewal_failure_verifies_new_adc_before_continuing(self):
        for dropped in (2, 1):
            with self.subTest(command=dropped):
                failed = []
                def fault(bus, can_id, payload):
                    if (not failed and bus.clock.t >= 104 and bus.active and
                            can_id == 0x206 and payload[1] == dropped):
                        failed.append(len(bus.fd_frames) - 1)
                        return True
                    return False
                error, rows, moves, result = self.capture(tx_fault=fault)
                self.assertIsNone(error, error)
                self.assertEqual(result['complete_scans'], list(range(1,17)))
                self.assertEqual(len(moves), 16)
                self.assertEqual(len(result['can_recovery']), 1)
                event = result['can_recovery'][0]
                self.assertTrue(event['recovered'])
                self.assertGreater(event['sample_seq'], 0)
                self.assertEqual(self.bus.recoveries, 0)
                frames = self.bus.fd_frames
                self.assertEqual(frames[failed[0]+1][1][1], 2)
                if dropped == 1:
                    self.assertEqual(frames[failed[0]+2], frames[failed[0]])

    def test_short_readback_outage_then_fresh_match_completes_medium_and_large_scans(self):
        for node, probe_failures in ((2, 1), (3, 2)):
            with self.subTest(node=node, probe_failures=probe_failures):
                failed = []
                def fault(bus, can_id, payload):
                    if (can_id != 0x206 or payload[1] != 2 or not bus.active
                            or bus.clock.t < 104 or len(failed) >= 1 + probe_failures):
                        return False
                    failed.append(len(bus.fd_frames)-1)
                    return True
                error, _, moves, result = self.capture(node=node, pwm=1400, tx_fault=fault)
                self.assertIsNone(error, error)
                self.assertEqual(result['complete_scans'], list(range(1,17)))
                self.assertEqual(len(moves), 16)
                self.assertEqual(len(failed), 1 + probe_failures)
                frames = self.bus.fd_frames
                first_match = failed[-1] + 1
                self.assertTrue(all(a == 0x206 and p[1] == 2
                                    for a, p in frames[failed[0]:first_match+1]))
                renewals = [self.bus.send_times[i] for i, (a, p) in enumerate(frames)
                            if a == 0x206 and p[1] == 1]
                probe = self.bus.send_times[first_match]
                previous = max(t for t in renewals if t < self.bus.send_times[failed[0]])
                self.assertLess(min(t for t in renewals if t >= probe) - previous, .5)
                self.assertEqual(len(result['can_recovery']), 1)
                self.assertTrue(result['can_recovery'][0]['recovered'])
                self.assertEqual(self.bus.recoveries, 0)

    def test_no_matching_fresh_probe_stops_without_another_on(self):
        for mode in ('stalled_adc', 'missing', 'board_fault'):
            with self.subTest(mode=mode):
                failure = []
                def fault(bus, can_id, payload):
                    if failure or bus.clock.t < 104 or can_id != 0x206 or payload[1] != 1:
                        return False
                    failure.append(len(bus.fd_frames))
                    previous_adc = bus.sequence
                    deliver = bus.receiver.note
                    def feedback(data):
                        if data[12]:
                            if mode == 'missing':
                                return
                            if mode == 'stalled_adc':
                                struct.pack_into('<I', data, 8, previous_adc)
                            if mode == 'board_fault':
                                struct.pack_into('<I', data, 40, 8)
                        deliver(data)
                    bus.receiver.note = feedback
                    return True
                error, _, moves, result = self.capture(tx_fault=fault)
                self.assertIn('复核失败', str(error))
                self.assertTrue(result['shutdown_confirmed'])
                self.assertLess(len(moves), 16)
                self.assertTrue(failure)
                self.assertFalse(any(a == 0x206 and p[1] == 1 for a, p in self.bus.fd_frames[failure[0]:]))

    def test_link_loss_recovers_for_off_only_or_latches_original_node(self):
        for returns in (True, False):
            with self.subTest(link_restored=returns):
                failed = []
                def fault(bus, can_id, payload):
                    if not failed and bus.clock.t >= 104 and bus.active:
                        failed.append(len(bus.fd_frames))
                    return bool(failed) and not (returns and bus.recoveries)
                error, _, moves, result = self.capture(tx_fault=fault)
                self.assertTrue(failed)
                self.assertIn('TEC=248', str(error))
                self.assertEqual(self.bus.recoveries, 1)
                self.assertTrue(result['stop_confirmed'])
                self.assertEqual(result['shutdown_confirmed'], returns)
                self.assertLess(len(moves), 16)
                self.assertEqual(result['complete_scans'], [])
                self.assertFalse(any(arb == 0x206 and p[1] == 1 for arb,p in self.bus.fd_frames[failed[0]:]))
                if not returns:
                    self.assertIsInstance(error, VectorStopUnconfirmed)
                    self.assertEqual(error.unconfirmed_pwm_target, ('0', 6))

    def test_unacknowledged_off_latches_fault_without_motion(self):
        for opts in ({'lose_off':True},{'residual_A':.15}):
            with self.subTest(opts=opts):
                error,_,moves,result=self.capture(**opts)
                self.assertIsInstance(error,VectorStopUnconfirmed)
                self.assertTrue(error.stop_errors)
                self.assertFalse(result['shutdown_confirmed'])
                self.assertEqual(moves,[])


if __name__=='__main__':
    unittest.main()
