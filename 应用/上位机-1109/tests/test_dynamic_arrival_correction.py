"""Exercise the real moving capture and arrival loops with virtual bench I/O.

No movement/arrival functions are mocked: only the clock and physical devices.
Set HALL_ARRIVAL_TEST_OUTPUT to retain raw CSV/JSON from each scenario.
"""
from concurrent.futures import Future
from contextlib import contextmanager, nullcontext
from dataclasses import replace
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
from bench_rs485 import Reading
from bench_static_capture import HallSample
from bench_stepper import StepperReading
from prod_dynamic_capture import DynamicCombinedCapture
from prod_dynamic_resume import load_resume, resume_lead_in
from test_dynamic_capture import config, MECHANICS


class Clock:
    def __init__(self, start=1000.):
        self.t, self.tick = start, lambda: None

    def sleep(self, seconds):
        until = self.t + max(0., seconds)
        while self.t < until - 1e-10:
            self.t = min(until, self.t+.01)
            self.tick()


class Cancel:
    def __init__(self, clock):
        self.clock, self.flag = clock, False

    def is_set(self): return self.flag
    def set(self): self.flag = True
    def wait(self, seconds): self.clock.sleep(seconds); return self.flag


class VirtualBench:
    def __init__(self, clock, ends=None, *, fail_write=None, bad_pulses=False,
                 cancel_correction=False, change_zero=False, freeze_scale=False):
        self.clock, self.ends = clock, ends or {}
        self.fail_write, self.bad_pulses = fail_write, bad_pulses
        self.cancel_correction, self.change_zero = cancel_correction, change_zero
        self.freeze_scale = freeze_scale
        self.value, self.position, self.target, self.sign = 0., 0, 0, 1
        self.motion, self.capture, self.callback = None, None, None
        self.histories = {name: [] for name in ('scale', 'stepper', 'force')}
        self.halls, self.moves, self.requests, self.command_log = [], [], [], []
        self.motion_inhibit = threading.Event()
        self.stop_unconfirmed = False
        self.zero_offset_N = 5.
        self.reference_mm = 1000.
        clock.tick = self.publish

    def error_totals(self): return {}
    def metadata(self): return dict(simulated=True, force_zero=dict(offset_N=self.zero_offset_N))
    def snapshot(self): return {k: v[-1] for k, v in self.histories.items() if v}, {}
    def _guard_check(self): return self.snapshot()[0]
    def readings_since(self, role, seq):
        return self.histories[role][seq or 0:]
    raw_readings_since = readings_since

    def scale_jump_filter(self, mechanics): return nullcontext()

    @contextmanager
    def scale_position_trigger(self, callback):
        self.callback = callback
        try: yield
        finally: self.callback = None

    def validate_motion_reference(self, scale, motor, mechanics):
        mechanics.check_position(scale.value)

    def publish(self):
        t, moving = self.clock.t, False
        if self.motion is not None:
            m = self.motion
            fraction = min(1., (t-m['t'])/m['duration'])
            self.value = m['start']+(m['end']-m['start'])*fraction
            self.position = m['pulse_start']+round(m['pulses']*fraction)
            moving = fraction < 1.-1e-8
            if not moving:
                self.motion = None
                if self.bad_pulses: self.position += 10
                if self.change_zero: self.reference_mm += 1.
        n = len(self.histories['stepper'])+1
        self.histories['stepper'].append(StepperReading('stepper', n, t, t+1000., t+1000., t+1000.,
            0, 3 if moving else 2, self.position, self.target,
            -self.sign*1.02/6 if moving else 0., '', ''))
        if not (self.freeze_scale and self.moves):
            nscale = len(self.histories['scale'])+1
            s = Reading('scale', nscale, t, t+1000., t+999.999, t+1000.001,
                round((self.value+self.reference_mm)*1000), self.value, 'mm', '', '',
                absolute_mm=self.value+self.reference_mm, reference_mm=self.reference_mm,
                coordinate_sign=1, accepted=True, filter_state='accepted')
            self.histories['scale'].append(s)
        profile = self.capture.decoder.profile
        angle = profile.angle_sign*self.value*2*math.pi/profile.pitch_mm
        self.halls.append(HallSample(t, t+1000.,
            round(profile.sin_offset+profile.sin_amplitude*math.sin(angle)),
            round(profile.cos_offset+profile.cos_amplitude*math.cos(angle)),
            self.value, '', n, 'TLM3', angle, 0., 0., 0., 0, 0))
        if self.callback and not (self.freeze_scale and self.moves):
            self.callback(self.histories['scale'][-1])

    def read_force_now(self):
        t, x = self.clock.t+.001, self.value
        if self.motion is not None:
            x += self.sign*1.02*.001
        value = 2*x+self.sign*.8
        row = Reading('force', len(self.histories['force'])+1, t, t+1000.,
            self.clock.t+1000., t+1000., value, value-self.zero_offset_N,
            'N', '', '', unit_code=1, force_unzeroed_N=value, force_zero_offset_N=self.zero_offset_N)
        self.histories['force'].append(row)
        self.requests.append(dict(t=t, move=len(self.moves), grid=self.capture._grid is not None))
        future = Future(); future.set_result(row); return future

    def move_pulses(self, pulses, mechanics, start, tolerance):
        assert not self.motion_inhibit.is_set()
        assert self.motion is None
        n = len(self.moves)+1
        record = dict(index=n, pulses=pulses, start_mm=start, tolerance_mm=tolerance,
                      measuring=self.capture._grid is not None, t=self.clock.t)
        self.moves.append(record); self.command_log.append(dict(record))
        if self.fail_write == n:
            raise RuntimeError('模拟串口写入失败')
        ideal = start+pulses*mechanics.mm_per_rev/mechanics.pulses_per_rev*mechanics.direction
        end = self.ends.get(n, ideal)
        self.sign = 1 if end > start else -1
        self.target = self.position+pulses
        self.motion = dict(t=self.clock.t, start=start, end=end,
            duration=max(.01, abs(end-start)/1.02), pulses=pulses, pulse_start=self.position)
        if self.cancel_correction and n == 2:
            self.capture.cancel.set()

    def stop_motion(self):
        self.motion = None
        self.motion_inhibit.set()
        self.command_log.append(dict(stop=True, t=self.clock.t))
        future = Future(); future.set_result(None); return future


class DynamicArrivalTests(unittest.TestCase):
    @contextmanager
    def folder(self, suffix=''):
        output = os.environ.get('HALL_ARRIVAL_TEST_OUTPUT')
        if output:
            folder = Path(output)/(self._testMethodName+suffix)
            folder.mkdir(parents=True, exist_ok=False)
            yield folder
        else:
            with tempfile.TemporaryDirectory() as name:
                yield Path(name)

    def run_capture(self, folder, *, end=-16.95, ends=None, resume=None,
                    stop_point=None, point_timeout=45., **options):
        clock = Clock(2000. if resume else 1000.)
        bench = VirtualBench(clock, ends, **options)
        cfg = config(end)
        cfg.update(speed_mm_s=1., actual_speed_mm_s=1.02, arrival_mm=.05,
                   point_timeout_s=point_timeout)
        run = DynamicCombinedCapture(bench, MECHANICS, cfg, folder,
            lambda: bench.halls, lambda: None, lambda: None, resume=resume)
        bench.capture = run
        run.cancel = Cancel(clock)
        if stop_point is not None:
            run.on_point = lambda row: run.cancel.set() if row['point_index'] == stop_point else None
        bench.publish()
        with patch('time.monotonic', side_effect=lambda: clock.t), \
             patch('time.time', side_effect=lambda: clock.t+1000.), \
             patch('time.sleep', side_effect=clock.sleep):
            run.execute()
        return run, bench

    def assert_complete(self, run, bench, points):
        self.assertEqual(run.state, 'completed', run.error)
        self.assertEqual([r['point_index'] for r in run.force_rows], list(range(1, points+1)))
        self.assertTrue(all(r['force_samples'] == 1 for r in run.force_rows))
        self.assertTrue(all(not r['stationary'] for r in run.force_rows))
        self.assertTrue(all(r['force_zero_offset_N'] == 5. for r in run.force_rows))
        self.assertTrue(all(abs(s['arrival_error_mm']) <= .05+1e-9 for s in run.segments))
        self.assertEqual(run.config['arrival_mm'], .05)
        self.assertIsNone(bench.motion)

    def test_full_medium_roundtrip_corrects_both_endpoints_and_keeps_single_force(self):
        with self.folder() as folder:
            run, bench = self.run_capture(folder/'capture', ends={1:-16.888, 3:-.063})
            self.assert_complete(run, bench, 112)
            self.assertEqual([m['measuring'] for m in bench.moves], [True,False,True,False])
            self.assertEqual(len(bench.requests), 112)
            self.assertTrue(all(r['move'] in (1,3) for r in bench.requests))
            self.assertTrue(all(r['valid_pair'] for r in run.force_rows))
            self.assertAlmostEqual(run.segments[0]['arrival_corrections'][0]['requested_delta_mm'], -.062)
            self.assertAlmostEqual(run.segments[1]['arrival_corrections'][0]['requested_delta_mm'], .063)
            saved = json.loads((run.folder/'result.json').read_text(encoding='utf8'))
            self.assertEqual(len(saved['arrival_correction_history']), 2)

    def test_positive_stroke_overshoot_reverses_without_collecting_correction(self):
        with self.folder() as folder:
            run, bench = self.run_capture(folder/'capture', end=1.5, ends={1:1.563})
            self.assert_complete(run, bench, 8)
            self.assertLess(bench.moves[0]['pulses']*bench.moves[1]['pulses'], 0)
            self.assertFalse(bench.moves[1]['measuring'])
            self.assertTrue(all(r['move'] != 2 for r in bench.requests))
            self.assertAlmostEqual(run.segments[0]['arrival_corrections'][0]['requested_delta_mm'], -.0315)

    def test_tolerance_boundary_does_not_add_motion(self):
        for deviation in (.049, .05):
            with self.subTest(deviation=deviation), self.folder(str(deviation)) as folder:
                run, bench = self.run_capture(folder/'capture', end=1.5, ends={1:1.5-deviation})
                self.assert_complete(run, bench, 8)
                self.assertEqual(len(bench.moves), 2)
                self.assertEqual(run.config['arrival_correction_history'], [])

    def test_missing_grid_is_not_filled_by_corrective_motion(self):
        with self.folder() as folder:
            run, bench = self.run_capture(folder/'capture', end=1.5, ends={1:1.18})
            self.assertEqual(run.state, 'completed', run.error)
            missed = run.force_rows[3]
            self.assertEqual(missed['target_stroke_mm'], 1.2)
            self.assertFalse(missed['valid_pair'])
            self.assertEqual(missed['force_samples'], 0)
            self.assertIn('未到达', missed['error_reason'])
            self.assertEqual(len(bench.requests), 7)
            self.assertTrue(all(r['move'] != 2 for r in bench.requests))

    def test_resume_leadin_replays_screenshot_shortfall_and_retains_points(self):
        with self.folder() as folder:
            raw = folder/'capture'
            first, _ = self.run_capture(raw, stop_point=55)
            self.assertEqual(first.state, 'stopped', first.error)
            resume = load_resume(raw, simulated=False)
            self.assertEqual(resume.completed, 55)
            self.assertAlmostEqual(resume_lead_in(first.config, 55), -15.6)
            original = (raw/'force_points.csv').read_bytes()
            values = [r['force_N'] for r in first.force_rows[:55]]
            run, bench = self.run_capture(raw, resume=resume, ends={1:-15.537})
            self.assert_complete(run, bench, 112)
            self.assertEqual([m['measuring'] for m in bench.moves], [False,False,True,True])
            self.assertEqual(abs(bench.moves[1]['pulses']), 42)
            self.assertEqual([r['force_N'] for r in run.force_rows[:55]], values)
            self.assertTrue(all(r['move'] >= 3 for r in bench.requests))
            self.assertEqual((raw/'previous_capture/segment_1/force_points.csv').read_bytes(), original)

    def test_cancel_during_correction_stops_without_starting_return(self):
        with self.folder() as folder:
            run, bench = self.run_capture(folder/'capture', end=1.5,
                ends={1:1.437}, cancel_correction=True)
            self.assertEqual(run.state, 'stopped', run.error)
            self.assertEqual(len(bench.moves), 2)
            self.assertIsNone(bench.motion)
            self.assertEqual(len(run.segments), 1)

    def test_no_magnetic_progress_still_stops(self):
        with self.folder() as folder:
            run, bench = self.run_capture(folder/'capture', end=1.5, ends={1:1.437,2:1.437})
            self.assertEqual(run.state, 'failed')
            self.assertIn('未向目标产生足够位移', run.error)
            self.assertEqual(len(bench.moves), 2)

    def test_write_failure_and_bad_pulse_feedback_are_not_retried(self):
        for name, options, count in (('write', dict(fail_write=2), 2),
                                     ('pulse', dict(bad_pulses=True), 1)):
            with self.subTest(name=name), self.folder(name) as folder:
                run, bench = self.run_capture(folder/'capture', end=1.5, ends={1:1.437}, **options)
                self.assertEqual(run.state, 'failed')
                self.assertEqual(len(bench.moves), count)
                self.assertIn('写入失败' if name=='write' else '位移回读不符', run.error)

    def test_coordinate_change_and_stale_scale_stop_without_correction(self):
        for name, options in (('zero', dict(change_zero=True)), ('stale', dict(freeze_scale=True))):
            with self.subTest(name=name), self.folder(name) as folder:
                run, bench = self.run_capture(folder/'capture', end=1.5, ends={1:1.437}, **options)
                self.assertEqual(run.state, 'failed')
                self.assertEqual(len(bench.moves), 1)

    def test_correction_distance_count_and_timeout_limits_remain(self):
        cases = (
            ('distance', -16.95, {1:-13.}, 45., '累计2 mm', 1),
            ('count', 1.5, {i:1.5+(.06 if i%2 else -.06) for i in range(1,12)},45.,'10次',11),
            ('timeout', 1.5, {1:1.437}, 1., '超时', 1),
        )
        for name, end, ends, timeout, error, count in cases:
            with self.subTest(name=name), self.folder(name) as folder:
                run, bench = self.run_capture(folder/'capture', end=end, ends=ends, point_timeout=timeout)
                self.assertEqual(run.state, 'failed')
                self.assertIn(error, run.error)
                self.assertEqual(len(bench.moves), count)
                self.assertIsNone(bench.motion)


if __name__ == '__main__': unittest.main(verbosity=2)
