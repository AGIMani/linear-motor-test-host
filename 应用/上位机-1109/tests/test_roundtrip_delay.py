"""Offline delay estimation for two independently measured round-trip features."""
import copy
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from prod_roundtrip_delay import estimate_common_delay


def trip(force_shift=.45, hall_shift=.20, travel=-1, start='outbound', speed=1.2):
    rows, hall = [], []
    for leg in (start, 'return' if start == 'outbound' else 'outbound'):
        sign = 1 if leg == 'outbound' else -1
        steps = range(1,64) if sign==1 else reversed(range(1,64))
        for j in steps:
            i = len(rows)+1
            x = travel*j*.3
            xf = x+sign*force_shift/2
            xh = x+sign*hall_shift/2
            rows.append(dict(direction=leg, point_index=i, acquisition_mode='continuous_position_trigger',
                             target_stroke_mm=x, position_mm=x, force_samples=1, valid_pair=True,
                             force_N=3*math.sin(xf*1.45)+.6*math.sin(.4*xf)+3*sign,
                             scale_cruise_velocity_mm_s=travel*sign*speed, step_mm=.3,
                             force_mono_s=i*.3/speed))
            hall.append(dict(direction=leg, point_index=i, target_mm=x, magnetic_relative_mm=x,
                             sin_raw=round(2040+400*math.sin(xh*.6)),
                             cos_raw=round(2040+400*math.cos(xh*.6))))
    return rows,hall


class CommonDelayTests(unittest.TestCase):
    def test_signed_speeds_and_compromise_in_both_travel_directions(self):
        for travel, start, speed in ((-1,'outbound',1.2),(1,'return',2.25)):
            with self.subTest(travel=travel,start=start,speed=speed):
                force,hall=trip(travel=travel,start=start,speed=speed)
                original=copy.deepcopy((force,hall))
                result=estimate_common_delay(force,hall)
                self.assertEqual('applied',result['status'],result['reason'])
                dv=-2*travel*speed
                theoretical=(2*.45*.2/(.45+.2))/dv
                self.assertAlmostEqual(result['delay_s'],theoretical,delta=.003)
                self.assertAlmostEqual(result['force_residual_mm']/result['force_shift_mm'],
                                       -result['hall_residual_mm']/result['hall_shift_mm'],places=10)
                self.assertEqual((force,hall),original)

    def test_no_simultaneous_improvement(self):
        for fs,hs,expected in ((.45,-.2,'unreliable'),(.45,0.,'no_shift'),(0.,.2,'no_shift')):
            with self.subTest(force_shift=fs,hall_shift=hs):
                res=estimate_common_delay(*trip(fs,hs))
                self.assertEqual(res['status'],expected,res['reason'])
                self.assertEqual(res['delay_s'],0.)

    def test_flat_unobservable_force_or_hall(self):
        for flat in ('force','hall'):
            with self.subTest(flat=flat):
                force,hall=trip()
                if flat=='force':
                    for row in force: row['force_N']=1.
                else:
                    for row in hall: row.update(sin_raw=2048,cos_raw=2048)
                res=estimate_common_delay(force,hall)
                self.assertEqual(res['status'],'unreliable',res['reason'])
                self.assertEqual(res['delay_s'],0.)

    def test_out_of_search_position_and_bad_adc(self):
        force,hall=trip(hall_shift=1.8)
        self.assertIn('边界',estimate_common_delay(force,hall)['reason'])
        force,hall=trip()
        hall[1]['raw_hex']='00'
        self.assertEqual(estimate_common_delay(force,hall)['status'],'unreliable')
        hall[1].pop('raw_hex')
        hall[0]['sin_raw']=4096
        self.assertIn('ADC',estimate_common_delay(force,hall)['reason'])

    def test_missing_points_reset_edges_and_velocities_can_come_from_positions(self):
        force,hall=trip()
        for row in force: row.pop('scale_cruise_velocity_mm_s')
        hall=[h for h in hall if h['point_index'] not in (11,12,49,50,70)]
        res=estimate_common_delay(force,hall)
        self.assertEqual(res['status'],'applied',res['reason'])
        self.assertAlmostEqual(res['velocity_difference_mm_s'],2.4,places=8)
        self.assertAlmostEqual(res['hall_shift_mm'],.20,delta=.008)

    def test_untrusted_phase_and_impossible_velocity_do_not_shift(self):
        force,hall=trip()
        for row in force: row['scale_cruise_velocity_mm_s']=abs(row['scale_cruise_velocity_mm_s'])
        self.assertIn('相反',estimate_common_delay(force,hall)['reason'])
        fake=dict(status='unreliable',reason='相似性不足',estimated_shift_mm=1.2)
        self.assertEqual(estimate_common_delay(force,hall,force_alignment=fake)['reason'],'相似性不足')


if __name__ == '__main__':
    unittest.main()
