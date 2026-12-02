"""Regression cases for an ambiguous scalar Hall position and independent two-channel validation."""
import csv
import math
from pathlib import Path
import tempfile
import unittest

from prod_hall_adc_path import position_from_adc, valid_path
from prod_position_lut import TAG, make_result


class AdcPathTests(unittest.TestCase):
    def make_capture(self, root, sign=1, return_offset=0, ambiguous=False):
        rows = []
        for leg in ('outbound', 'return'):
            for j in range(401):
                u = j/200 if leg == 'outbound' else (400-j)/200
                raw = u if u <= 1.4 else 1.4-(u-1.4)*.4
                signal = raw if ambiguous else u
                rows.append(dict(direction=leg, raw_mm=sign*raw, truth_mm=sign*u,
                                 sin_raw=1500+200*signal+(return_offset if leg == 'return' else 0),
                                 cos_raw=2100+30*math.sin(signal), t=len(rows)*.01, seq=len(rows)+1))
        with (root/'position_lut_samples.csv').open('w', encoding='utf8', newline='') as out:
            writer=csv.DictWriter(out,fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
        return dict(simulated=True, config=dict(position_datum=TAG+1, position_zero_rad=.2,
                    can_motor_id=5, start_mm=0., end_mm=sign*2.))

    def test_fold_uses_outbound_adc_only_in_both_directions_of_travel(self):
        for sign in (1, -1):
            with self.subTest(sign=sign), tempfile.TemporaryDirectory() as name:
                folder=Path(name)
                settings=dict(passive_current_limit_counts=30)
                result=make_result(folder,self.make_capture(folder,sign),{},settings)
                self.assertNotIn('position_lut',result)
                self.assertTrue(valid_path(result['host_adc_path']))
                self.assertLess(result['metrics']['return_validation']['after']['rmse_mm'],.1)
                altered=make_result(folder,self.make_capture(folder,sign,return_offset=3),{},settings)
                self.assertEqual(altered['host_adc_path'],result['host_adc_path'])
                self.assertGreater(altered['metrics']['return_validation']['after']['rmse_mm'],
                                   result['metrics']['return_validation']['after']['rmse_mm'])
                with self.assertRaisesRegex(ValueError,'回程验证超限'):
                    make_result(folder,self.make_capture(folder,sign,return_offset=80),{},settings)
                with self.assertRaisesRegex(ValueError,'回程验证超限'):
                    make_result(folder,self.make_capture(folder,sign,return_offset=3),{},
                                dict(settings,hall_validation_rmse_mm=.002))

    def test_two_real_branches_of_adc_path_cannot_advance(self):
        with tempfile.TemporaryDirectory() as name:
            folder=Path(name)
            with self.assertRaisesRegex(ValueError,'重叠|无法区分'):
                make_result(folder,self.make_capture(folder,ambiguous=True),{},
                            dict(passive_current_limit_counts=30))

    def test_projected_position_needs_only_the_two_adc_values(self):
        table=dict(version=1,step_mm=.1,datum=TAG+1,zero_rad=0.,node=5,
                   position_mm=[0.,.1,.2],adc=[[1500,1600],[1600,1610],[1700,1620]],
                   outbound_counts=[10,10,10])
        self.assertAlmostEqual(position_from_adc(table,[[1550,1605]])[0],.05)
        with self.assertRaises(ValueError):
            position_from_adc(table,[[float('nan'),1605]])

