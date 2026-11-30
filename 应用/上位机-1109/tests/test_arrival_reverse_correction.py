"""Offline arrival checks with scripted ruler feedback; never opens hardware."""
from pathlib import Path
import sys
import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP/'tools'))
from bench_stepper import Mechanics
from bench_travel import ManualMove, PositionShortfall, Stopped


class FakeBench:
    def __init__(self, start, ends, *, mount='mover', write_error=None, bad_pulses=False):
        self.value, self.ends = start, iter(ends)
        self.scale_mount = mount
        self.clock, self.seq, self.position, self.target = 100., 0, 0, 0
        self.motion_inhibit = threading.Event()
        self.moves, self.samples = [], []
        self.write_error, self.bad_pulses = write_error, bad_pulses

    def error_totals(self):
        return {}

    def _guard_check(self):
        self.clock += .06
        self.seq += 1
        scale = NS(value=self.value, reference_mm=100., coordinate_sign=1,
                   seq=self.seq, t=self.clock, accepted=True)
        motor = NS(position=self.position, target=self.target, state=2,
                   speed_rps=0., alarm=0, seq=self.seq, t=self.clock)
        self.samples.append((self.seq, self.value))
        return dict(scale=scale, stepper=motor)

    def validate_motion_reference(self, scale, motor, mechanics):
        mechanics.check_position(scale.value)
        if (scale.reference_mm, scale.coordinate_sign) != (100., 1):
            raise RuntimeError('coordinate changed')

    def move_pulses(self, pulses, mechanics, start, tolerance):
        self.moves.append(dict(pulses=pulses, start=start, tolerance=tolerance))
        if self.write_error:
            raise self.write_error
        self.target = self.position+pulses
        self.position = self.target+(10 if self.bad_pulses else 0)
        self.value = next(self.ends)


class ReverseCorrectionTests(unittest.TestCase):
    def harness(self, start, ends, **options):
        bench = FakeBench(start, ends, **options)
        mechanics = Mechanics(6., 4000, -1, -25., 25., 60.)
        run = ManualMove(bench, mechanics,
                         dict(allow_arrival_correction=True, point_timeout_s=120., arrival_mm=.03),
                         Path('.'))
        run.drain_raw = lambda: None
        run.arrivals = []
        run._row = lambda name, row: run.arrivals.append(dict(row))
        run.cancel = NS(is_set=lambda:False, wait=lambda dt:setattr(bench, 'clock', bench.clock+dt))
        return run, bench

    def arrive(self, run, bench, target):
        # Feed already confirmed stable windows; pulse completion, fresh
        # stepper readback, correction direction and bounds use production code.
        def stable(_service, **kw):
            return kw['check']()['scale']
        with patch('bench_travel.time.monotonic', side_effect=lambda:bench.clock), \
             patch('bench_travel.stable_scale', side_effect=stable):
            return run.arrive(target)

    def test_initial_overshoot_reverses_and_reaches_target(self):
        run, bench = self.harness(0., [-1.15, -1.02])
        end = self.arrive(run, bench, -1.)
        self.assertAlmostEqual(end.value, -1.02)
        self.assertEqual(len(bench.moves), 2)
        self.assertLess(bench.moves[0]['pulses']*bench.moves[1]['pulses'], 0)
        self.assertAlmostEqual(run.config['arrival_corrections'][0]['requested_delta_mm'], .075)
        self.assertEqual([r['correction_index'] for r in run.arrivals], [0, 1])

    def test_shrinking_overshoot_over_point_three_is_allowed(self):
        for mount in ('mover', 'stepper'):
            with self.subTest(mount=mount):
                run, bench = self.harness(0., [-1.4, -1.01], mount=mount)
                self.arrive(run, bench, -1.)
                self.assertEqual(len(bench.moves), 2)
                self.assertAlmostEqual(run.config['arrival_corrections'][0]['requested_delta_mm'], .2)

    def test_one_micron_error_improvement_allows_reverse(self):
        run, bench = self.harness(1.1, [.901, .999])
        self.arrive(run, bench, 1.)
        self.assertEqual(len(bench.moves), 2)
        self.assertAlmostEqual(run.config['arrival_corrections'][0]['requested_delta_mm'], .0495)

    def test_equal_or_growing_overshoot_reverses_and_reaches_target(self):
        for end in (-9.062, -9.074):
            with self.subTest(end=end):
                run, bench = self.harness(-8.938, [end, -9.01])
                result = self.arrive(run, bench, -9.)
                self.assertAlmostEqual(result.value, -9.01)
                self.assertEqual(len(bench.moves), 2)
                self.assertLess(bench.moves[0]['pulses']*bench.moves[1]['pulses'], 0)
                self.assertAlmostEqual(run.config['arrival_corrections'][0]['requested_delta_mm'],
                                       (-9.-end)*.5)

    def test_recorded_growing_overshoot_after_forward_corrections(self):
        # Workpiece 201: a 0.062 mm remaining error became a 0.074 mm
        # overshoot. This must now issue a reverse correction, then accept
        # only a newly verified position inside the original 0.03 mm tolerance.
        run, bench = self.harness(0., [-8.811, -8.938, -9.074, -9.01])
        result = self.arrive(run, bench, -9.)
        self.assertAlmostEqual(result.value, -9.01)
        self.assertEqual(len(bench.moves), 4)
        self.assertTrue(all(move['pulses']>0 for move in bench.moves[:3]))
        self.assertLess(bench.moves[-1]['pulses'], 0)
        self.assertAlmostEqual(run.config['arrival_corrections'][-1]['requested_delta_mm'], .037)

    def test_persistent_growing_overshoot_stops_at_correction_limit(self):
        run, bench = self.harness(.04, [(-1)**i*(.04+.001*i) for i in range(1,20)])
        with self.assertRaisesRegex(RuntimeError, '10次 / 累计2 mm'):
            self.arrive(run, bench, 0.)
        self.assertEqual(len(bench.moves), 11)
        self.assertEqual(len(run.config['arrival_corrections']), 10)
        for before, after in zip(bench.moves, bench.moves[1:]):
            self.assertLess(before['pulses']*after['pulses'], 0)

    def test_repeated_converging_crossings_shrink_reverse_steps(self):
        run, bench = self.harness(1., [-.4, .15, -.05, 0.])
        self.arrive(run, bench, 0.)
        self.assertEqual(len(bench.moves), 4)
        for before, after in zip(bench.moves, bench.moves[1:]):
            self.assertLess(before['pulses']*after['pulses'], 0)
            self.assertLess(abs(after['pulses']), abs(before['pulses']))
        for row, expected in zip(run.config['arrival_corrections'], (.2, -.0375, .00625)):
            self.assertAlmostEqual(row['requested_delta_mm'], expected)

    def test_arrival_tolerance_needs_no_extra_move(self):
        for end in (-.03, .03, 0.):
            with self.subTest(end=end):
                run, bench = self.harness(1., [end])
                self.arrive(run, bench, 0.)
                self.assertEqual(len(bench.moves), 1)
                self.assertEqual(run.config['arrival_corrections'], [])

    def test_disabled_correction_and_stalled_forward_move_still_stop(self):
        run, bench = self.harness(0., [-1.15])
        run.config['allow_arrival_correction'] = False
        with self.assertRaises(PositionShortfall):
            self.arrive(run, bench, -1.)
        self.assertEqual(len(bench.moves), 1)
        for end in (.999, 1.2):
            with self.subTest(end=end):
                run, bench = self.harness(1., [end])
                with self.assertRaisesRegex(RuntimeError, '未向目标产生足够位移'):
                    self.arrive(run, bench, 0.)
                self.assertEqual(len(bench.moves), 1)

    def test_count_and_total_distance_limits_remain(self):
        run, bench = self.harness(1., [(-1)**i*.9**i for i in range(1, 20)])
        with self.assertRaisesRegex(RuntimeError, '10次 / 累计2 mm'):
            self.arrive(run, bench, 0.)
        self.assertEqual(len(bench.moves), 11)  # Initial move plus ten corrections.
        for start in (20., .1):
            with self.subTest(start=start):
                run, bench = self.harness(start, [-5.])
                with self.assertRaisesRegex(RuntimeError, '10次 / 累计2 mm'):
                    self.arrive(run, bench, 0.)
                self.assertEqual(len(bench.moves), 1)

    def test_failed_write_or_wrong_pulse_feedback_never_retries(self):
        for options, message in ((dict(write_error=RuntimeError('serial timeout')), 'serial timeout'),
                                 (dict(bad_pulses=True), '步进位移回读不符')):
            with self.subTest(options=options):
                run, bench = self.harness(0., [-1.15], **options)
                with self.assertRaisesRegex(RuntimeError, message):
                    self.arrive(run, bench, -1.)
                self.assertEqual(len(bench.moves), 1)

    def test_stop_target_limit_and_timeout_remain(self):
        run, bench = self.harness(0., [-1.15])
        bench.motion_inhibit.set()
        with self.assertRaises(Stopped):
            self.arrive(run, bench, -1.)
        self.assertFalse(bench.moves)
        run, bench = self.harness(0., [])
        with self.assertRaises(ValueError):
            self.arrive(run, bench, -26.)
        self.assertFalse(bench.moves)
        run, bench = self.harness(0., [-1.15])
        run.config['point_timeout_s'] = .3
        with self.assertRaisesRegex(RuntimeError, '超时'):
            self.arrive(run, bench, -1.)
        self.assertLessEqual(len(bench.moves), 1)


if __name__ == '__main__':
    unittest.main(verbosity=2)
