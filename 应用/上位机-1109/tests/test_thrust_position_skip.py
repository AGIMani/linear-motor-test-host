"""Offline checks for one-position/one-current drift skipping; no hardware opens."""
from contextlib import contextmanager
import copy
import json
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP / 'tools')]

from prod_config import DEFAULTS, load_config
from prod_thrust import ThrustRun, ThrustPositionDrift
from prod_thrust_diagnostics import ThrustDiagnosticError


class FakeBench:
    """Exercise production orchestration with fake I/O and acquisition windows."""
    def __init__(self, folder, faults=None, *, off_failure=False, arrival_failure=False):
        self.readings = dict(scale=NS(seq=1, value=0., reference_mm=0., coordinate_sign=1),
                             force=NS(seq=1, value=0.),
                             stepper=NS(seq=1, state=2, speed_rps=0., alarm=0))
        self.events, self.commits, self.points = [], [], []
        self.faults = faults or {}
        self.off_failure, self.arrival_failure = off_failure, arrival_failure
        self.drifted = False
        service = NS(position_reference_mm=0., position_axis_sign=1, error_totals=lambda: {},
                     metadata=lambda: {}, snapshot=lambda: (self.readings, {}), command_log=[],
                     stop_motion=lambda: NS(result=lambda timeout: None),
                     _guard_check=lambda: self.readings, motion_inhibit=threading.Event())
        mechanics = NS(mm_per_rev=6., pulses_per_rev=4000, direction=-1,
                       minimum_mm=-25., maximum_mm=25., validate=Mock(),
                       check_position=Mock(), speed=Mock())
        self.run = ThrustRun(service, mechanics, dict(load_config()[0]['thrust_test']), folder,
                             client=object(), can_check=Mock(),
                             on_level=self.commit, on_row=lambda row: self.points.append(dict(row)))
        self.run.arrive = self.arrive
        self.run.shutdown_and_verify = self.off
        self.run.sample_level_force = self.sample
        self.run.send = self.send

    def commit(self, levels, position, off):
        assert self.run.power_active is False, 'A level was committed before output OFF'
        self.events.append(('commit', levels[-1]['iq_set_A']))
        self.commits.append(copy.deepcopy(levels))

    def send(self, name, *args):
        if name == 'send_iq_direct' and args[0]:
            self.events.append(('enable', self.run.iq_A))

    def off(self):
        self.events.append(('off', self.run.iq_A))
        if self.off_failure and self.drifted:
            raise ThrustDiagnosticError('关闭后零电流未确认')
        self.run.power_active = False
        self.run.iq_A = 0.
        self.run.drive_off_state = '已确认关闭'

    def arrive(self, target):
        assert self.run.power_active is False, 'Positioning attempted while output is active'
        self.events.append(('arrive', target))
        if self.arrival_failure and self.drifted:
            raise RuntimeError('重新定位失败')
        self.readings['scale'].value = target

    def sample(self, phase, baseline=None):
        current = self.run.baseline_for_current
        self.events.append((phase, current))
        fault = self.faults.get(current)
        if fault and (phase == 'powered' or current == 0.):
            if fault == 'drift':
                self.drifted = True
                self.readings['scale'].value = self.run.target_mm + .06
            elif fault == 'alarm':
                self.readings['stepper'].alarm = 1
            elif fault == 'stop':
                self.run.cancel.set()
            else:
                raise fault
        self.run.check()
        row = dict(iq_measured_A=self.run.iq_A, force_N=10. + self.run.iq_A * 10.,
                   iq_reference_matches=True, can_samples=100,
                   position_mm=self.readings['scale'].value,
                   sample_start_host_s=100., sample_end_host_s=101.,
                   folder=str(self.run.folder))
        if baseline is not None:
            row['baseline_force_N'] = baseline['force_N']
        self.run.rows.append(row)
        return row

    def execute(self, levels=(0., 1., 2., 3.), previous=None):
        with patch('prod_thrust.stable_scale', return_value=self.readings['scale']), \
                patch('prod_thrust.wait_stopped'):
            self.run.run_position('位置1', 0., list(levels), previous_levels=previous)
        return self.run


@contextmanager
def fake_bench(faults=None, **kwargs):
    with tempfile.TemporaryDirectory(prefix='codex_thrust_skip_') as folder:
        yield FakeBench(Path(folder) / 'position', faults, **kwargs)


class ThrustPositionSkipTests(unittest.TestCase):
    def test_zero_reference_and_zero_current_across_powered_window_pauses_after_off(self):
        with fake_bench() as bench:
            run = bench.run
            with patch('prod_thrust.current_sample', side_effect=lambda pair, _: pair), \
                    patch('bench_rated_thrust.current_sample', side_effect=lambda pair, _: pair):
                quiet = [(0., 0.)]*100
                feedback = run.telemetry(quiet, 1.)
                self.assertTrue(feedback['iq_output_not_established'])
                self.assertFalse(run.telemetry(quiet, 0.)['iq_output_not_established'])
                self.assertFalse(run.telemetry(quiet[:4], 1.)['iq_output_not_established'])
                self.assertFalse(run.telemetry(quiet+[(.5, 0.)], 1.)['iq_output_not_established'])
            def sample(phase, baseline=None):
                row = bench.sample(phase, baseline)
                if phase == 'powered':
                    row.update(feedback, can_motor_id=5)
                return row
            run.sample_level_force = sample
            bench.execute()
            self.assertFalse(run.retryable)
            self.assertFalse(run.power_active)
            self.assertEqual([levels[-1]['iq_set_A'] for levels in bench.commits], [0.])
            self.assertIn('Motor 5 的 100 帧', run.error)

    def test_live_and_default_tolerance_are_005_only_for_thrust(self):
        self.assertEqual(DEFAULTS['thrust_test']['arrival_mm'], .05)
        self.assertEqual(load_config()[0]['thrust_test']['arrival_mm'], .05)
        self.assertEqual(DEFAULTS['force_test']['arrival_mm'], .03)

    def test_screenshot_deviation_and_exact_boundary_are_accepted(self):
        with fake_bench() as bench:
            run = bench.run
            run.target_mm = -.004
            for actual in (.032, .046, -.054):
                with self.subTest(actual=actual):
                    bench.readings['scale'].value = actual
                    run.check()
            bench.readings['scale'].value = .047
            with self.assertRaises(ThrustPositionDrift) as error:
                run.check()
            self.assertAlmostEqual(error.exception.deviation_mm, .051)

    def test_alarm_nonfinite_and_can_faults_are_not_position_skips(self):
        with fake_bench() as bench:
            run = bench.run
            run.target_mm = 0.
            bench.readings['scale'].value = .06
            for issue in ('alarm', 'nan', 'can'):
                with self.subTest(issue=issue):
                    bench.readings['stepper'].alarm = 1 if issue == 'alarm' else 0
                    bench.readings['force'].value = float('nan') if issue == 'nan' else 0.
                    run.can_check.side_effect = ThrustDiagnosticError('CAN 遥测过期') if issue == 'can' else None
                    with self.assertRaises(RuntimeError) as error:
                        run.check()
                    self.assertNotIsInstance(error.exception, ThrustPositionDrift)

    def test_drift_skips_only_one_current_and_next_currents_measure_new_baselines(self):
        with fake_bench({1.: 'drift'}) as bench:
            run = bench.execute()
            self.assertEqual(run.state, 'completed', run.error)
            self.assertEqual([x['iq_set_A'] for x in run.level_rows], [0., 1., 2., 3.])
            self.assertEqual([x['iq_set_A'] for x in run.level_rows if x.get('skipped')], [1.])
            self.assertEqual([e[1] for e in bench.events if e[0] == 'enable'], [1., 2., 3.])
            self.assertEqual([e[1] for e in bench.events if e[0] == 'baseline'], [0., 1., 2., 3.])
            skipped = run.level_rows[1]
            self.assertIs(skipped['valid'], False)
            self.assertIs(skipped['shutdown_verified'], True)
            self.assertEqual(skipped['skip_reason'], 'position_drift')
            for field in ('iq_A', 'force_N', 'baseline_force_N', 'delta_force_N', 'baseline_iq_A'):
                self.assertEqual(skipped[field], '')
            self.assertEqual(len(run.rows), 6)  # Four F0 rows, only two accepted powered rows.
            self.assertFalse(any(x.get('skipped') for x in run.rows))
            # Commit happens after the failing point is turned OFF. The next
            # baseline follows repositioning to the original target, still OFF.
            fault_index = bench.events.index(('powered', 1.))
            suffix = bench.events[fault_index:]
            self.assertLess(suffix.index(('off', 1.)), suffix.index(('commit', 1.)))
            self.assertLess(suffix.index(('commit', 1.)), suffix.index(('arrive', 0.)))
            self.assertLess(suffix.index(('arrive', 0.)), suffix.index(('baseline', 2.)))
            self.assertEqual(len(bench.points), 4)
            self.assertFalse(run.power_active)
            saved = json.loads((run.folder / '结果.json').read_text(encoding='utf-8'))
            self.assertEqual(saved['skipped_levels'], [skipped])

    def test_last_current_skip_completes_position_without_remeasurement(self):
        with fake_bench({3.: 'drift'}) as bench:
            run = bench.execute()
            self.assertEqual(run.state, 'completed', run.error)
            self.assertEqual([e for e in bench.events if e == ('enable', 3.)], [('enable', 3.)])
            self.assertTrue(run.level_rows[-1]['skipped'])

    def test_zero_and_all_other_currents_can_be_skipped_with_finite_progress(self):
        with fake_bench(dict.fromkeys((0., 1., 2., 3.), 'drift')) as bench:
            run = bench.execute()
            self.assertEqual(run.state, 'completed', run.error)
            self.assertEqual(len(run.level_rows), 4)
            self.assertTrue(all(x.get('skipped') for x in run.level_rows))
            self.assertEqual([e[1] for e in bench.events if e[0] == 'baseline'], [0., 1., 2., 3.])
            self.assertEqual(len(bench.commits), 4)

    def test_off_failure_stops_without_committing_skip_or_enabling_next_level(self):
        with fake_bench({1.: 'drift'}, off_failure=True) as bench:
            run = bench.execute()
            self.assertEqual(run.state, 'failed')
            self.assertFalse(run.retryable)
            self.assertIn('关闭后零电流未确认', run.error)
            self.assertEqual(len(bench.commits), 1)
            self.assertFalse(any(x.get('skipped') for x in run.level_rows))
            self.assertNotIn(('enable', 2.), bench.events)

    def test_reposition_failure_does_not_skip_following_current(self):
        with fake_bench({1.: 'drift'}, arrival_failure=True) as bench:
            run = bench.execute()
            self.assertEqual(run.state, 'failed')
            self.assertIn('重新定位失败', run.error)
            self.assertEqual([r['iq_set_A'] for r in run.level_rows], [0., 1.])
            self.assertNotIn(('baseline', 2.), bench.events)

    def test_stop_or_can_loss_during_drift_shutdown_prevents_skip_commit(self):
        for issue in ('stop', 'can'):
            with self.subTest(issue=issue), fake_bench({1.: 'drift'}) as bench:
                original_off = bench.off
                def off():
                    original_off()
                    if bench.drifted:
                        if issue == 'stop':
                            bench.run.cancel.set()
                        else:
                            bench.run.can_check.side_effect = ThrustDiagnosticError('CAN 遥测过期')
                bench.run.shutdown_and_verify = off
                run = bench.execute()
                self.assertEqual(run.state, 'stopped' if issue == 'stop' else 'failed')
                self.assertEqual(len(bench.commits), 1)
                self.assertFalse(any(row.get('skipped') for row in run.level_rows))
                self.assertNotIn(('enable', 2.), bench.events)

    def test_other_faults_and_operator_stop_are_not_swallowed(self):
        for fault, expected in ((ThrustDiagnosticError('CAN 遥测过期'), 'failed'),
                                (RuntimeError('采样窗口内受力超限'), 'failed'),
                                (RuntimeError('台架偏离已确认位置：未知来源'), 'failed'),
                                ('alarm', 'failed'), ('stop', 'stopped')):
            with self.subTest(fault=fault), fake_bench({1.: fault}) as bench:
                run = bench.execute()
                self.assertEqual(run.state, expected)
                self.assertFalse(any(r.get('skipped') for r in run.level_rows))
                self.assertNotIn(('enable', 2.), bench.events)

    def test_resume_retains_skip_and_starts_at_next_unfinished_current(self):
        with fake_bench({1.: 'drift', 2.: ThrustDiagnosticError('CAN 遥测过期')}) as first:
            first.execute()
            previous = copy.deepcopy(first.commits[-1])
            self.assertEqual([r['iq_set_A'] for r in previous], [0., 1.])
            self.assertTrue(previous[-1]['skipped'])
        with fake_bench() as second:
            run = second.execute(previous=previous)
            self.assertEqual(run.state, 'completed', run.error)
            self.assertEqual([e[1] for e in second.events if e[0] == 'baseline'], [2., 3.])
            self.assertEqual([e[1] for e in second.events if e[0] == 'enable'], [2., 3.])
            self.assertEqual(run.level_rows[:2], previous)


if __name__ == '__main__':
    unittest.main()
