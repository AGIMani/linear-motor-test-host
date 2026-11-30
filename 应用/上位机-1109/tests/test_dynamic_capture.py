"""No hardware: crossing deadlines, one-shot force reads and finite round trips."""
from collections import deque
from concurrent.futures import Future
from contextlib import nullcontext
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS
import math
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from bench_rs485 import Reading
from bench_static_capture import HallSample
from bench_stepper import Mechanics, StepperReading
from prod_dynamic_capture import (CrossingGrid, DynamicCombinedCapture, MODE,
                                  cruise_velocity, cruise_window_s, dynamic_targets,
                                  validate_dynamic_config)

MECHANICS = Mechanics(6., 4000, -1, -25., 25., 60.)


def scale(x, seq=1, t=100.):
    return Reading('scale', seq, t, t+1000, t+999.999, t+1000.001,
                   x*1000, x, 'mm', '', '', absolute_mm=x+1000,
                   reference_mm=1000., coordinate_sign=1, filter_state='unchecked')


def config(end=1.5):
    return dict(start_mm=0., end_mm=end, cycles=1, step_mm=.3, speed_mm_s=6.,
        actual_speed_mm_s=6., dwell_s=0., arrival_mm=.03, point_timeout_s=2.,
        pair_gap_s=.2, speed_tolerance=.1, stale_s=1., combined_force_hall=True,
        power_supply_on_confirmed=True, drive_output_disabled_verified=True,
        scale_reference_mm=1000., coordinate_sign=1, plot_scale_sign=1,
        can_motor_id=3, small_firmware=False, verify_board_angle=False,
        step_stability_mm=.02)


def motor(x, seq, t, direction=1, state=3):
    pulse = round(x/6*4000*-1)
    return StepperReading('stepper', seq, t, t+1000, t+1000, t+1000,
                          0, state, pulse, pulse, -direction if state==3 else 0., '', '')


class FakeService:
    def __init__(self):
        self.histories = {'scale':[], 'stepper':[], 'force':[]}
        self.motion_inhibit = threading.Event()
        self.command_log = []
        self.stop_unconfirmed = False
        self.reads = 0
        self.force_factory = lambda: Future()

    def error_totals(self): return {}
    def metadata(self): return {'simulated':True}
    def snapshot(self): return {key:values[-1] for key,values in self.histories.items() if values}, {}
    def _guard_check(self): return self.snapshot()[0]
    def readings_since(self, role, seq): return [s for s in self.histories[role] if seq is None or s.seq > seq]
    raw_readings_since = readings_since
    def read_force_now(self):
        self.reads += 1
        return self.force_factory()
    def stop_motion(self):
        self.motion_inhibit.set()
        f = Future(); f.set_result(None); return f
    def scale_jump_filter(self, mechanics): return nullcontext()
    def scale_position_trigger(self, callback):
        self.callback = callback
        return nullcontext()


class CrossingTests(unittest.TestCase):
    def test_same_absolute_grid_both_directions_and_remainder(self):
        for end in (1.5, -1.5, 1.6, -1.6):
            plan = dynamic_targets(config(end))
            out = [x for _,d,x in plan if d=='outbound']
            back = [x for _,d,x in plan if d=='return']
            self.assertEqual(out, back[::-1])
            self.assertTrue(all(0 < abs(x) < abs(end) for x in out))
            self.assertTrue(all(abs(abs(x/.3)-round(abs(x/.3))) < 1e-8 for x in out))

    def test_crossings_have_no_duplicate_from_jitter_or_skipped_sequence(self):
        grid = CrossingGrid([(1,1,'outbound',.3),(2,1,'outbound',.6)],1,scale(0.),.2)
        self.assertEqual(grid.feed(scale(.29,2,100.02)), [])
        self.assertEqual(len(grid.feed(scale(.31,3,100.04))),1)
        self.assertEqual(grid.feed(scale(.28,4,100.06)), [])
        self.assertEqual(grid.feed(scale(.32,5,100.08)), [])
        self.assertEqual(len(grid.feed(scale(.61,6,100.10))),1)

    def test_multiple_crossings_mark_old_points_missed(self):
        grid = CrossingGrid([(i,1,'outbound',i*.3) for i in range(1,4)],1,scale(0.),.2)
        rows = grid.feed(scale(.91,2,100.1))
        self.assertEqual(len(rows),3)
        self.assertTrue(rows[0][2]); self.assertTrue(rows[1][2]); self.assertFalse(rows[2][2])

    def test_negative_return_and_frame_change(self):
        grid = CrossingGrid([(1,1,'return',-.6),(2,1,'return',-.3)],1,scale(-.9),.2)
        self.assertEqual(grid.feed(scale(-.59,2,100.03))[0][0][3],-.6)
        with self.assertRaisesRegex(RuntimeError,'零点'):
            grid.feed(replace(scale(-.29,3,100.06),reference_mm=2000))

    def test_validation_has_zero_settle_and_quantized_speed(self):
        c = config(); raw, actual = validate_dynamic_config(c,MECHANICS)
        self.assertEqual((raw,actual),(100,6.))
        self.assertEqual(c['step_settle_s'],0.)
        self.assertEqual(c['step_sample_s'],0.)
        self.assertEqual(c['planned_points'],8)


class CaptureTests(unittest.TestCase):
    def make_run(self, path):
        service=FakeService()
        run=DynamicCombinedCapture(service,MECHANICS,config(),path,lambda:[],lambda:None,lambda:None)
        return run,service

    def test_read_requested_at_crossing_before_any_drain_or_wait(self):
        with tempfile.TemporaryDirectory() as d:
            run,service=self.make_run(Path(d))
            run._grid=CrossingGrid([(1,1,'outbound',.3),(2,1,'outbound',.6)],1,scale(0.),.2)
            run._scale_trigger(scale(.31,2,100.01))
            self.assertEqual(service.reads,1)
            self.assertFalse(run._events[0]['future'].done())
            self.assertFalse(run.files)
            run._scale_trigger(scale(.61,3,100.06))
            self.assertEqual(service.reads,1)
            self.assertIn('尚未结束',run._events[1]['reason'])
            self.assertIsNone(run._events[1]['future'])

    def test_single_force_actual_position_and_no_static_or_duplicate_samples(self):
        with tempfile.TemporaryDirectory() as d:
            run,service=self.make_run(Path(d))
            service.histories['stepper']=[motor(.30,1,100.),motor(.42,2,100.02)]
            scales=[scale(.3+6*offset,i,100.+offset)
                    for i,offset in enumerate((-.08,-.06,-.04,-.02,0.,.02,.04,.06,.08,.10),1)]
            event=dict(target=(1,1,'outbound',.3),scale=scales[4],reason='',request_mono_s=100.,request_host_s=1100.)
            force=Reading('force',1,100.01,1100.01,1100.001,1100.019,2.3,2.3,'N','','',unit_code=1)
            row=run._force_row(event,force,scales)
            self.assertTrue(row['valid_pair'])
            self.assertEqual(row['force_samples'],1)
            self.assertEqual(row['force_std_N'],'')
            self.assertFalse(row['stationary'])
            self.assertAlmostEqual(row['position_mm'],.36)
            self.assertFalse(run._force_row(event,force,scales)['valid_pair'])
            service.histories['stepper']=[replace(m,state=2,speed_rps=0.) for m in service.histories['stepper']]
            stopped=run._force_row(event,replace(force,seq=2),scales)
            self.assertFalse(stopped['valid_pair'])
            self.assertIn('起停',stopped['error_reason'])

    def test_delayed_force_and_missing_scale_bracket_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            run,service=self.make_run(Path(d))
            event=dict(target=(1,1,'outbound',.3),scale=scale(.3),reason='',request_mono_s=100.,request_host_s=1100.)
            force=Reading('force',1,100.1,1100.1,1100.09,1100.11,2.,2.,'N','','',unit_code=1)
            row=run._force_row(event,force,[scale(.3,1,100.),scale(.9,2,100.1)])
            self.assertFalse(row['valid_pair']);self.assertIn('下一测点',row['error_reason'])
            row=run._force_row(event,replace(force,seq=2),[scale(.3)])
            self.assertFalse(row['valid_pair']);self.assertIn('双侧',row['error_reason'])

    def test_hall_frame_cannot_be_reused_at_two_targets(self):
        with tempfile.TemporaryDirectory() as d:
            run,service=self.make_run(Path(d))
            hall=HallSample(100.01,1100.01,2056,2419,.3,'',10,'TLM3',0.,0.,0.,0.,0,0)
            run.calculated.append((hall,dict(source_hall_position_mm=.3)))
            run._used_hall_keys.add((hall.t,hall.seq))
            event=dict(target=(2,1,'outbound',.6),scale=scale(.6),reason='',request_mono_s=100.)
            with self.assertRaisesRegex(ValueError,'已用于另一测点'):
                run._hall_row(event,100.01,[scale(.3,1,100.),scale(.42,2,100.02)])

    def test_missed_force_still_notifies_display_without_fabricating_hall(self):
        with tempfile.TemporaryDirectory() as d:
            run,service=self.make_run(Path(d))
            previews=[];run.on_point=previews.append
            run._events.append(dict(target=(1,1,'outbound',.3),scale=scale(.31),
                reason='上一测点力查询尚未结束',request_mono_s=100.,request_host_s=1100.,future=None))
            run._process_events(final=True)
            self.assertEqual(len(previews),1)
            self.assertEqual(previews[0]['point_index'],1)
            self.assertEqual(len(run.force_rows),1)
            self.assertEqual(run.rows,[])
            self.assertEqual(run.preview_samples,[])
            self.assertFalse(run.force_rows[0]['valid_pair'])
            self.assertNotIn('hall_step_points',run.files)
            for handle in run.files.values():handle.close()

    def test_complete_roundtrip_sends_only_two_finite_moves_and_preserves_single_values(self):
        with tempfile.TemporaryDirectory() as d:
            run,service=self.make_run(Path(d)/'capture')
            run.config.update(speed_mm_s=1.,actual_speed_mm_s=1.02)
            halls=[]
            run.hall_history=lambda:halls
            now=[time.monotonic()]
            direction=[1]
            def publish(x,state=3):
                now[0]+=.01/1.02
                n=len(service.histories['scale'])+1
                s=scale(x,n,now[0]);service.histories['scale'].append(s)
                service.histories['stepper'].append(motor(x,n,now[0],direction[0],state))
                p=run.decoder.profile
                angle=p.angle_sign*x*2*math.pi/p.pitch_mm
                halls.append(HallSample(now[0],time.time(),round(p.sin_offset+p.sin_amplitude*math.sin(angle)),
                    round(p.cos_offset+p.cos_amplitude*math.cos(angle)),x,'',n,'TLM3',angle,0.,0.,0.,0,0))
                if hasattr(service,'callback'):service.callback(s)
                return s
            publish(0.,2)
            def force_read():
                s=service.histories['scale'][-1]
                n=len(service.histories['force'])+1
                force=Reading('force',n,s.t+.001,time.time(),time.time(),time.time(),
                              2*s.value+direction[0]*.8,2*s.value+direction[0]*.8,'N','','',unit_code=1)
                service.histories['force'].append(force)
                f=Future();f.set_result(force);return f
            service.force_factory=force_read
            moves=[]
            def leg(capture,target,start=None,**_arrival_options):
                moves.append(target)
                direction[0]=1 if target>start.value else -1
                for k in range(1,151):
                    publish(start.value+(target-start.value)*k/150)
                    capture.drain_raw()
                publish(target,2);capture.drain_raw()
                return service.histories['scale'][-1]
            with patch('prod_dynamic_capture.stable_scale',side_effect=lambda *a,**kw:service.histories['scale'][-1]), \
                 patch('prod_dynamic_capture.ManualMove._arrive_once',new=leg), \
                 patch('prod_dynamic_capture.wait_stopped'), \
                 patch.object(run,'check',side_effect=lambda:service.snapshot()[0]):
                run.execute()
            self.assertEqual(run.state,'completed',run.error)
            self.assertEqual(moves,[1.5,0.])
            self.assertEqual(service.reads,8)
            self.assertEqual(len(run.force_rows),8)
            self.assertEqual(len(run.rows),8)
            self.assertTrue(all(r['force_samples']==1 for r in run.force_rows))
            self.assertTrue(all(r['hall_count']==1 for r in run.rows))
            self.assertTrue(all(r['valid_pair'] for r in run.force_rows))
            self.assertTrue(service.motion_inhibit.is_set())
            self.assertTrue((run.folder/'force_points.csv').is_file())
            self.assertTrue((run.folder/'point_hall_samples.csv').is_file())


class CruiseQualificationTests(unittest.TestCase):
    make_run = CaptureTests.make_run
    # These fixtures replay the observed mismatch: register 119 is quantized or
    # zero while ruler displacement confirms continuous motion at 1.02 mm/s.
    def fixture(self, path, speed=1.02, sign=1):
        run,service=self.make_run(path)
        run.config.update(speed_mm_s=1.,actual_speed_mm_s=1.02,end_mm=sign*1.5)
        scales=[scale(sign*(.3+speed*(i*.03-.09)),i+1,100.+i*.03) for i in range(7)]
        event=dict(target=(1,1,'outbound',sign*.3),scale=scales[3],reason='',
                   request_mono_s=100.09,request_host_s=1100.09)
        force=Reading('force',1,100.1,1100.1,1100.095,1100.105,-3.7,-3.7,'N','','',unit_code=1)
        service.histories['stepper']=[motor(sign*.3,1,100.09),motor(sign*.3306,2,100.12)]
        return run,service,event,force,scales

    def test_zero_and_quantized_driver_speed_do_not_erase_measured_force(self):
        for sign in (1,-1):
            for feedback in ((0.,0.),(0.,.12),(.12,.18),(.18,.24)):
                with self.subTest(sign=sign,feedback=feedback),tempfile.TemporaryDirectory() as d:
                    run,service,event,force,scales=self.fixture(Path(d),sign=sign)
                    service.histories['stepper']=[replace(m,speed_rps=v) for m,v in zip(service.histories['stepper'],feedback)]
                    row=run._force_row(event,force,scales)
                    self.assertTrue(row['valid_pair'],row['error_reason'])
                    self.assertEqual(row['force_N'],-3.7)
                    self.assertEqual(row['force_samples'],1)
                    self.assertEqual(row['force_std_N'],'')
                    self.assertAlmostEqual(row['scale_cruise_velocity_mm_s'],sign*1.02)
                    self.assertTrue(row['speed_validation_method'])

    def test_actual_slow_or_fast_motion_is_still_rejected(self):
        for speed in (.6,1.5):
            with self.subTest(speed=speed),tempfile.TemporaryDirectory() as d:
                run,service,event,force,scales=self.fixture(Path(d),speed=speed)
                row=run._force_row(event,force,scales)
                self.assertFalse(row['valid_pair'])
                self.assertIn('速度偏离',row['error_reason'])
                self.assertEqual(row['force_N'],force.value)

    def test_low_speed_qualifies_motion_over_half_a_grid_without_changing_the_force(self):
        self.assertAlmostEqual(cruise_window_s(.48), .3125)
        self.assertAlmostEqual(cruise_window_s(.06), .32)
        self.assertAlmostEqual(cruise_window_s(1.02), .15)
        self.assertAlmostEqual(cruise_window_s(3.), .15)
        for sign in (-1, 1):
            with self.subTest(sign=sign), tempfile.TemporaryDirectory() as d:
                run, service, event, force, _ = self.fixture(Path(d), sign=sign)
                run.config.update(speed_mm_s=.5, actual_speed_mm_s=.48)
                # A small position ripple in continuous travel biases a short slope fit.
                scales = []
                for i in range(-17, 18):
                    t = i * .01
                    x = .31 + .48*t + .0035*math.sin(2*math.pi*t/.3)
                    scales.append(scale(sign*x, i+18, force.t+t))
                event['scale'] = scales[16]
                short_config = dict(run.config, actual_speed_mm_s=1.02)
                self.assertGreater(abs(cruise_velocity(scales, force.t, sign, short_config)), .48*1.1)
                future = Future()
                future.set_result(force)
                event['future'] = future
                run._events.append(event)
                service.histories['scale'] = scales[:27]
                hall = HallSample(100.12, 1100.12, 2056, 2419, sign*.33, '', 10, 'TLM3', 0.,0.,0.,0.,0,0)
                run.calculated.append((hall, dict(source_hall_position_mm=sign*.33)))
                try:
                    with patch('prod_dynamic_capture.time.monotonic', return_value=force.t+.1):
                        run._process_events()
                        self.assertFalse(run.force_rows)
                        service.histories['scale'] = scales
                        run._process_events()
                    row, = run.force_rows
                    self.assertTrue(row['valid_pair'], row['error_reason'])
                    self.assertEqual(row['speed_validation_method'], 'scale_position_regression_312.5ms')
                    self.assertEqual((row['force_N'], row['force_samples']), (force.value, 1))
                    self.assertEqual(service.reads, 0)
                finally:
                    for handle in run.files.values():
                        handle.close()

                # Even outside the old window a pause invalidates the point.
                scales[30] = replace(scales[30], value=scales[29].value)
                with self.assertRaisesRegex(ValueError, '停稳或换向'):
                    cruise_velocity(scales, force.t, sign, run.config)

    def test_motion_window_cannot_cross_stop_reversal_or_bad_ruler_frames(self):
        for defect in ('stop','reverse','sequence','reference','rejected','nonfinite'):
            with self.subTest(defect=defect),tempfile.TemporaryDirectory() as d:
                run,service,event,force,scales=self.fixture(Path(d))
                # Corrupt an earlier frame outside the immediate force bracket:
                # the extra velocity check must still discover it.
                if defect=='stop':scales[2]=replace(scales[2],value=scales[1].value)
                elif defect=='reverse':scales[2]=replace(scales[2],value=scales[1].value-.005)
                elif defect=='sequence':scales[1]=replace(scales[1],seq=100)
                elif defect=='reference':scales[1]=replace(scales[1],reference_mm=2000.)
                elif defect=='rejected':scales[1]=replace(scales[1],accepted=False)
                else:scales[1]=replace(scales[1],value=math.nan)
                row=run._force_row(event,force,scales)
                self.assertFalse(row['valid_pair'])
                self.assertIn('磁栅速度窗口',row['error_reason'])

    def test_sparse_or_short_ruler_window_does_not_confirm_cruise(self):
        # The four-point case has a sufficient 90 ms span, but the future
        # half-window is not complete and may still contain an upcoming stop.
        for indices in ((3,4),(2,3,4),(1,2,3,4)):
            with self.subTest(indices=indices),tempfile.TemporaryDirectory() as d:
                run,service,event,force,scales=self.fixture(Path(d))
                row=run._force_row(event,force,[scales[i] for i in indices])
                self.assertFalse(row['valid_pair'])
                self.assertIn('磁栅速度窗口',row['error_reason'])

    def test_stopped_faulted_or_nonfinite_drive_is_still_rejected(self):
        for updates in (dict(state=2),dict(alarm=1),dict(speed_rps=math.nan)):
            with self.subTest(updates=updates),tempfile.TemporaryDirectory() as d:
                run,service,event,force,scales=self.fixture(Path(d))
                service.histories['stepper'][0]=replace(service.histories['stepper'][0],**updates)
                row=run._force_row(event,force,scales)
                self.assertFalse(row['valid_pair'])
                self.assertIn('起停',row['error_reason'])

    def test_six_mm_s_sample_near_endpoint_keeps_force_but_rejects_stop_window(self):
        with tempfile.TemporaryDirectory() as d:
            run,service,event,force,scales=self.fixture(Path(d),speed=6.)
            run.config.update(actual_speed_mm_s=6.,speed_mm_s=6.)
            # A 0.3 mm remaining stroke takes only 50 ms at 6 mm/s. The window
            # includes subsequent standstill, so cannot certify cruise here.
            scales[-2]=replace(scales[-2],value=scales[-3].value)
            row=run._force_row(event,force,scales)
            self.assertFalse(row['valid_pair'])
            self.assertIn('停稳或换向',row['error_reason'])
            self.assertEqual(row['force_N'],force.value)

    def test_post_read_velocity_confirmation_does_not_request_another_force(self):
        with tempfile.TemporaryDirectory() as d:
            run,service,event,force,scales=self.fixture(Path(d))
            future=Future();future.set_result(force)
            event['future']=future
            run._events.append(event)
            service.histories['scale']=scales[:5]
            hall=HallSample(100.12,1100.12,2056,2419,.33,'',10,'TLM3',0.,0.,0.,0.,0,0)
            run.calculated.append((hall,dict(source_hall_position_mm=.33)))
            try:
                with patch('prod_dynamic_capture.time.monotonic',return_value=100.14):
                    run._process_events()
                    self.assertTrue(future.done())
                    self.assertEqual(run.force_rows,[])
                    service.histories['scale']=scales
                    run._process_events()
                self.assertEqual(len(run.force_rows),1)
                self.assertTrue(run.force_rows[0]['valid_pair'],run.force_rows[0]['error_reason'])
                self.assertEqual(run.force_rows[0]['force_N'],force.value)
                self.assertEqual(service.reads,0)
            finally:
                for handle in run.files.values():handle.close()


if __name__=='__main__': unittest.main()
