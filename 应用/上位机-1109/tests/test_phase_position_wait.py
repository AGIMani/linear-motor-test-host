"""Real PWM scan control and simulation timing; no hardware is opened."""
import copy
from dataclasses import replace
import json
import os
from pathlib import Path
import struct
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from bench_phase_pwm import PwmHallRun, PwmSample, validate_config
from prod_phase_checkpoint import PhaseHallCheckpoint, compatible_config
from prod_phase_hall import SimPhaseHallJob, phase_hall_defaults


class ClockEvent:
    def __init__(self):
        self.now = 100.
        self.cancelled = False
        self.cancel_at = float('inf')

    def is_set(self):
        return self.cancelled

    def set(self):
        self.cancelled = True

    def wait(self, seconds):
        if not self.cancelled:
            self.now += seconds
            self.cancelled = self.now >= self.cancel_at
        return self.cancelled


class BoardFixture:
    def __init__(self, folder, *, start=1, failure=None, precheck=False):
        self.clock = ClockEvent()
        self.active, self.ccr, self.sequence, self.adc = False, (0, 0, 0, 0), 0, 0
        self.sent, self.moves, self.points, self.statuses, self.completed, self.prechecks = [], [], [], [], [], []
        self.failure = failure
        config, meta = phase_hall_defaults('large', node=3, travel_mm=-19.)
        config['positions_mm'] = meta['positions_mm'] = [0., -3., -6.]
        config.update(settle_s=.1, sample_s=.1, precheck_enabled=precheck)
        positioner = NS(prepare=lambda _: None, move=self.move, check=self.check,
                        begin_window=lambda _: None, point_metadata=self.point_metadata,
                        metadata=lambda: {}, finish=lambda: None)
        receiver = NS(history=self.history, clear=lambda: None, error='')
        client = NS(send_pwm_direct=self.pwm, _send=self.query, send_motor_pwr=self.power)
        self.run = PwmHallRun(client, receiver, config, folder, self.clock,
                              positioner=positioner, on_status=self.status,
                              on_point=lambda row: self.points.append((self.clock.now, dict(row))))
        self.run.start_position_index = start
        self.run.on_position_complete = lambda index, _: self.completed.append(index)
        original = self.run.precheck_bridge
        def precheck_bridge():
            self.prechecks.append((self.clock.now, self.run.position_index))
            return original()
        self.run.precheck_bridge = precheck_bridge

    def pwm(self, enabled, *ccr):
        self.active = bool(enabled)
        self.ccr = tuple(ccr) if enabled else (0, 0, 0, 0)
        self.sent.append(dict(t=self.clock.now, enabled=bool(enabled), ccr=self.ccr,
                              position=self.run.position_index, stage=self.run.stage))

    def query(self, arb, payload):
        self.sequence = struct.unpack_from('<H', payload, 14)[0]

    def power(self, enabled):
        if not enabled:
            self.active, self.ccr = False, (0, 0, 0, 0)

    def history(self):
        self.clock.now += .001
        waiting = self.run.stage == 'position_wait'
        if not (waiting and self.failure == 'stale_adc'):
            self.adc += 1
        a, b = self.ccr[0]-self.ccr[1], self.ccr[3]-self.ccr[2]
        sample = PwmSample(self.clock.now, self.clock.now+1000., self.sequence, self.adc,
            int(self.active), 0, 0, 0 if self.active else 3, self.ccr,
            int(round(abs(a)*.8)), int(round(abs(b)*.6)),
            2048+int(a*.02), 2050+int(b*.02), 30., .001,
            1 if waiting and self.failure == 'fault' else 0, self.adc, 500, 4199, '')
        if waiting and self.failure == 'unexpected_on':
            sample = replace(sample, active=1, off_mask=0)
        return [sample]

    def move(self, index, target, off):
        assert not self.active and off.off_mask == 3
        self.clock.now += .25
        self.moves.append((index, self.clock.now))

    def check(self):
        if self.run.stage == 'position_wait' and self.failure == 'position':
            raise RuntimeError('模拟等待期间位置偏移')

    def point_metadata(self):
        position = self.run.position_target
        return dict(position_mm=position, position_std_mm=0., position_min_mm=position,
                    position_max_mm=position, position_samples=10, position_anchor_mm=position,
                    scale_reference_mm=100., coordinate_sign=1, motor_present=True)

    def status(self, message):
        self.statuses.append((self.clock.now, self.run.position_index, message))
        if '剩余 20 秒' in message and self.failure == 'cancel':
            self.clock.cancel_at = self.clock.now + 5.

    def execute(self):
        with patch('bench_phase_pwm.time.monotonic', side_effect=lambda: self.clock.now), \
             patch('bench_phase_pwm.time.sleep', side_effect=lambda dt: setattr(self.clock, 'now', self.clock.now+dt)), \
             patch('bench_phase_hall_fit.export_fits'), patch('bench_phase_hall_plot.export_plots'):
            self.run.execute()


class PositionWaitTests(unittest.TestCase):
    def folder(self):
        retained = os.environ.get('PHASE_WAIT_TEST_OUTPUT')
        if retained:
            path = Path(retained)/self._testMethodName
            path.mkdir(parents=True, exist_ok=False)
            return path
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        return Path(directory.name)

    def assert_timing(self, fixture, start):
        run = fixture.run
        self.assertEqual(run.state, 'completed', run.error)
        evidence = []
        for index, arrived in fixture.moves:
            first_on = next(entry['t'] for entry in fixture.sent
                            if entry['enabled'] and entry['position'] == index)
            delay = first_on-arrived
            if index == start:
                self.assertLess(delay, 1., 'initial/resume position must not wait 20 seconds')
            else:
                self.assertGreaterEqual(delay, 20.)
                self.assertLess(delay, 21.)
                self.assertTrue(any(position == index and '剩余 20 秒' in text
                                    for _, position, text in fixture.statuses))
            self.assertFalse(any(row['position_index'] == index and t < first_on
                                 for t, row in fixture.points))
            evidence.append(dict(position=index, arrived_s=arrived, first_on_s=first_on, delay_s=delay))
        self.assertFalse(any(entry['enabled'] and entry['stage'] == 'position_wait' for entry in fixture.sent))
        (run.folder/'等待时序验证.json').write_text(json.dumps(evidence, ensure_ascii=False, indent=2), encoding='utf8')

    def test_real_scan_starts_first_position_immediately_then_waits_once_per_move(self):
        fixture = BoardFixture(self.folder())
        fixture.execute()
        self.assert_timing(fixture, 1)
        self.assertEqual(fixture.completed, [1, 2, 3])
        self.assertEqual(len(fixture.run.rows), 156)

    def test_real_resume_starts_its_first_position_immediately_then_waits(self):
        fixture = BoardFixture(self.folder(), start=2)
        fixture.execute()
        self.assert_timing(fixture, 2)
        self.assertEqual(fixture.completed, [2, 3])
        self.assertEqual(len(fixture.run.rows), 104)

    def test_precheck_cannot_energize_before_the_position_wait(self):
        fixture = BoardFixture(self.folder(), precheck=True)
        fixture.execute()
        self.assert_timing(fixture, 1)
        for t, index in fixture.prechecks:
            arrived = dict(fixture.moves)[index]
            self.assertGreaterEqual(t-arrived, 20. if index > 1 else 0.)

    def test_cancellation_during_wait_keeps_the_next_position_unmeasured(self):
        fixture = BoardFixture(self.folder(), failure='cancel')
        fixture.execute()
        self.assertEqual(fixture.run.state, 'stopped', fixture.run.error)
        self.assertEqual(fixture.completed, [1])
        self.assertEqual({row['position_index'] for row in fixture.run.rows}, {1})
        self.assertFalse(any(entry['enabled'] and entry['position'] == 2 for entry in fixture.sent))
        self.assertLess(fixture.clock.now-dict(fixture.moves)[2], 6.)
        self.assertTrue(fixture.run.shutdown_confirmed)

    def test_live_fault_and_output_guards_remain_active_during_wait(self):
        folder = self.folder()
        for failure in ('stale_adc', 'fault', 'unexpected_on', 'position'):
            with self.subTest(failure=failure):
                fixture = BoardFixture(folder/failure, failure=failure)
                fixture.execute()
                self.assertEqual(fixture.run.state, 'failed', fixture.run.error)
                self.assertEqual(fixture.completed, [1])
                self.assertFalse(any(entry['enabled'] and entry['position'] == 2 for entry in fixture.sent))
                self.assertTrue(fixture.run.shutdown_confirmed)

    def test_defaults_and_invalid_wait_values(self):
        for profile in ('large', 'medium', 'small'):
            config, _ = phase_hall_defaults(profile, node=3)
            self.assertEqual(config['position_wait_s'], 20.)
            validate_config(config)
        for invalid in (-1., float('nan'), float('inf'), True, '20'):
            with self.subTest(invalid=invalid), self.assertRaisesRegex(ValueError, '到位等待'):
                validate_config(dict(config, position_wait_s=invalid))
        legacy = dict(config)
        legacy.pop('position_wait_s')
        validate_config(legacy)
        self.assertNotIn('position_wait_s', legacy)

    def test_only_the_wait_upgrade_is_allowed_for_older_checkpoints(self):
        config, meta = phase_hall_defaults('large', node=3)
        old = dict(config)
        old.pop('position_wait_s')
        self.assertTrue(compatible_config(old, config))
        for changed in (dict(config, position_wait_s=10.), dict(config, node=4),
                        dict(config, current_limit_A=4.)):
            self.assertFalse(compatible_config(old, changed))
        folder = self.folder()
        context = dict(reference_mm=100., axis_sign=1)
        previous = PhaseHallCheckpoint(folder, old, meta, context, simulated=True)
        previous.begin()
        current = PhaseHallCheckpoint(folder, config, meta, context, simulated=True, resume=True)
        current.begin()
        change = current.data['config_changes'][-1]
        self.assertNotIn('position_wait_s', change['previous'])
        self.assertEqual(change['current']['position_wait_s'], 20.)

    def run_simulation(self, folder, config, meta, checkpoint, clock, stop_on_second=False):
        events = []
        def emit(kind, value):
            events.append((clock.now, kind, copy.deepcopy(value) if isinstance(value, dict) else value))
            if stop_on_second and kind == 'phase_status' and '模拟位置2' in value and '剩余 20 秒' in value:
                clock.cancel_at = clock.now+5.
        job = SimPhaseHallJob(config, folder, emit, profile_meta=meta, checkpoint=checkpoint)
        job.cancel = clock
        with patch('bench_phase_hall_fit.export_fits'), patch('bench_phase_hall_plot.export_plots'):
            job.run()
        return job, events

    def test_simulation_stop_and_resume_skip_the_resume_start_wait(self):
        folder = self.folder()
        config, meta = phase_hall_defaults('large', node=3)
        config['positions_mm'] = meta['positions_mm'] = [0., -3., -6.]
        context = dict(reference_mm=100., axis_sign=1)
        checkpoint = PhaseHallCheckpoint(folder, config, meta, context, simulated=True)
        clock = ClockEvent()
        job, events = self.run_simulation(folder, config, meta, checkpoint, clock, True)
        self.assertEqual(job.state, 'stopped', job.error)
        self.assertEqual(checkpoint.next_position, 2)
        self.assertEqual(len(checkpoint.rows), 52)
        self.assertEqual(next(t for t, kind, _ in events if kind == 'phase_point'), 100.)
        self.assertFalse(any(kind == 'phase_point' and value['position_index'] == 2 for _, kind, value in events))
        retained = checkpoint.rows
        resumed = PhaseHallCheckpoint(folder, config, meta, context, simulated=True, resume=True)
        clock = ClockEvent()
        job, events = self.run_simulation(folder, config, meta, resumed, clock)
        self.assertEqual(job.state, 'completed', job.error)
        self.assertEqual(resumed.rows[:len(retained)], retained)
        self.assertEqual(len(resumed.rows), 156)
        points = [(t, value['position_index']) for t, kind, value in events if kind == 'phase_point']
        self.assertEqual(points[0], (100., 2))
        self.assertFalse(any(kind == 'phase_status' and '模拟位置2' in value and '剩余' in value for _, kind, value in events))
        first_third = next(t for t, position in points if position == 3)
        last_second = max(t for t, position in points if position == 2)
        self.assertGreaterEqual(first_third-last_second, 20.)


if __name__ == '__main__':
    unittest.main()
