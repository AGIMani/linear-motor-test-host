"""Exercise a 0.06 mm/s full stroke using real acquisition loops and virtual I/O."""
from dataclasses import replace
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
import test_dynamic_arrival_correction as virtual
from test_dynamic_capture import config, MECHANICS
from prod_dynamic_capture import DynamicCombinedCapture
from prod_dynamic_speed import position_timeout_s


class SlowBench(virtual.VirtualBench):
    speed = .06

    def move_pulses(self, *args):
        super().move_pulses(*args)
        self.motion['duration'] = max(.01, abs(self.motion['end']-self.motion['start'])/self.speed)

    def publish(self):
        super().publish()
        old = self.histories['stepper'][-1]
        self.histories['stepper'][-1] = replace(old, speed_rps=old.speed_rps*self.speed/1.02)

    def read_force_now(self):
        future = super().read_force_now()
        if self.motion is not None:
            old = future.result()
            delta = 2*self.sign*(self.speed-1.02)*.001
            row = replace(old, raw=old.raw+delta, value=old.value+delta,
                          force_unzeroed_N=old.force_unzeroed_N+delta)
            self.histories['force'][-1] = row
            future = type(future)(); future.set_result(row)
        return future


class MinimumSpeedTests(unittest.TestCase):
    def test_full_medium_stroke_takes_more_than_old_timeout_and_keeps_one_sample_per_point(self):
        clock = virtual.Clock()
        bench = SlowBench(clock)
        cfg = config(-16.95)
        cfg.update(speed_mm_s=.06, actual_speed_mm_s=.06, arrival_mm=.05,
                   point_timeout_s=position_timeout_s(-16.95, .06, 120.))
        with tempfile.TemporaryDirectory() as directory:
            # Model the production CAN ring buffer, keeping the last second.
            run = DynamicCombinedCapture(bench, MECHANICS, cfg, Path(directory)/'capture',
                                         lambda:bench.halls[-100:], lambda:None, lambda:None)
            bench.capture = run
            run.cancel = virtual.Cancel(clock)
            bench.publish()
            with patch('time.monotonic', side_effect=lambda:clock.t), \
                 patch('time.time', side_effect=lambda:clock.t+1000.), \
                 patch('time.sleep', side_effect=clock.sleep):
                run.execute()
            self.assertEqual(run.state, 'completed', run.error)
            self.assertEqual(len(bench.moves), 2)
            self.assertEqual(len(run.force_rows), 112)
            self.assertEqual(len(bench.requests), 112)
            self.assertTrue(all(r['valid_pair'] and not r['stationary'] and r['force_samples'] == 1
                                for r in run.force_rows))
            self.assertTrue(all(r['force_zero_offset_N'] == 5. for r in run.force_rows))
            self.assertTrue(all(s['end_mono_s']-s['start_mono_s'] > 282. for s in run.segments))
            self.assertEqual(cfg['point_timeout_s'], 326.)
            self.assertEqual(MECHANICS.direction, -1)
            if os.environ.get('FORCE_SPEED_COMPARISON_OUTPUT'):
                path = Path(os.environ['FORCE_SPEED_COMPARISON_OUTPUT'])/'最低速度完整往返验证.json'
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(json.dumps(dict(virtual_devices_only=True, requested_mm_s=.06,
                    actual_mm_s=.06, travel_mm=16.95, old_timeout_s=120., timeout_s=326.,
                    state=run.state, segments=run.segments, valid_force_points=112,
                    one_read_per_point=True, no_dwell=True), ensure_ascii=False, indent=2), encoding='utf8')


if __name__ == '__main__':
    unittest.main()
