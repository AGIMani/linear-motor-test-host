"""PWM pairing across a verified interruption in an otherwise valid cruise leg."""
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP / 'tools')]
from bench_elec_scale import vector_ccr
from bench_force_angle_math import DEFAULTS
from bench_force_angle_stream import pair_sample


class CanGapPairingTests(unittest.TestCase):
    def setUp(self):
        self.config = dict(DEFAULTS, scale_zero_absolute_mm=10., scale_reference_mm=10.,
                           scale_coordinate_sign=1, start_mm=0., end_mm=2., actual_speed_mm_s=1., pwm=1400)
        self.segment = dict(scan_id=1, leg='forward', direction='outbound', cycle=1, command_deg=0., start_t=0.)
        self.mechanics = SimpleNamespace(direction=1, mm_per_rev=1., pulses_per_rev=1000)
        self.scales, self.motors = [], []
        for i in range(71):
            t = i / 100
            self.scales.append(SimpleNamespace(t=t, seq=i, value=t, absolute_mm=10.+t,
                                               reference_mm=10., coordinate_sign=1, accepted=True))
            self.motors.append(SimpleNamespace(t=t, state=3, speed_rps=1., position=10*i, alarm=0))
        self.pwm = [SimpleNamespace(t=t, ccr=vector_ccr(0,1400), active=1, off_mask=0,
                                   fault_flags=0, current_loop=0, position_loop=0, watchdog_ms=500,
                                   temperature_C=40., ib_raw=900, ia_raw=0, a_per_count=.001,
                                   ib_A=.9, ia_A=0.) for t in (.45, .55, .65)]

    def pair(self, t, events):
        force = SimpleNamespace(t=t, seq=12, host_s=t, raw=123, unit='N', value=4.)
        return pair_sample(force, self.scales, self.motors, self.pwm, self.segment, self.config,
                           self.mechanics, can_gaps=events)

    def test_short_gap_excludes_only_unverified_current(self):
        closed = [dict(stage='stop'), dict(last_valid_pwm_t=.45, verified_t=.55)]
        self.assertTrue(self.pair(.50, ())['valid'])
        for gap in (closed, [dict(last_valid_pwm_t=.45)]):
            row = self.pair(.50, gap)
            self.assertFalse(row['valid'])
            self.assertFalse(row['pwm_valid_pair'])
            self.assertIsNone(row['current_A'])
            self.assertIn('CAN', row['pwm_pair_error'])
            self.assertTrue(row['cruise'] and row['valid_pair'])
            self.assertAlmostEqual(row['position_mm'], .50)
            self.assertEqual((row['force_N'],row['force_raw']), (4.,123))
        for t in (.45, .55, .60):
            self.assertTrue(self.pair(t, closed)['valid'])
        self.assertFalse(self.pair(.60, [dict(last_valid_pwm_t=.45)])['valid'])


if __name__ == '__main__':
    unittest.main()
