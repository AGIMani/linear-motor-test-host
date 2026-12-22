"""Offline Hall zero crossing and the two experiment 1 upload paths."""
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
import prod_cos_lut as cos
from prod_position_lut import checked_position_pairs, make_result, zero_crossing_notes
from prod_stage_flash import POSITION_BLOCKED, verify_stage
import test_position_1218 as samples
import test_single_hall_1218 as single


class ZeroCrossingTests(unittest.TestCase):
    def test_paired_boundary_both_directions_and_mixed_frames(self):
        for sign in (-1, 1):
            with self.subTest(sign=sign):
                edge = float(np.float32(.05))
                beyond = float(np.nextafter(np.float32(.05), np.float32(1)))
                pairs = dict(raw_mm=[0., -sign * edge, sign * 9.],
                             position_mm=[0., -sign * .05, sign * 9.1])
                notes = zero_crossing_notes(pairs, sign)
                self.assertEqual(len(notes), 1)
                self.assertIn('1 帧轻微越零', notes[0])
                pairs['raw_mm'].extend([-sign * beyond, -sign * .001])
                pairs['position_mm'].extend([0., sign * .050001])
                notes = zero_crossing_notes(pairs, sign)
                self.assertIn('2 帧反向越零', notes[0])
                self.assertIn('1 帧轻微越零', notes[1])

    def test_incomplete_or_nonfinite_pairs_do_not_pass(self):
        with self.assertRaisesRegex(ValueError, '缺少'):
            checked_position_pairs(None)
        for ruler in ([], [float('nan')], [0., 0.]):
            with self.assertRaisesRegex(ValueError, '不完整'):
                checked_position_pairs(dict(raw_mm=[.001], position_mm=ruler))

    def test_full_and_folded_tables_keep_all_samples(self):
        clean = [(i / 10, i / 10) for i in range(171)]
        for size in ('大电机', '中电机', '小电机'):
            for folded in (False, True):
                with self.subTest(size=size, folded=folded), tempfile.TemporaryDirectory() as tmp:
                    outgoing = clean if not folded else clean[:161] + [(i/10, (320-i)/10) for i in range(161,171)]
                    def build(point):
                        return make_result(*samples.MediumCosBranchTests.scan(
                            Path(tmp), [outgoing[0], point] + outgoing[1:], clean, size))
                    reference = build((.006, .004))
                    result = build((.006, -.004))
                    self.assertTrue(result['quality_valid'])
                    self.assertEqual('alignment_range' in result['position_lut'], folded)
                    self.assertEqual(result['position_lut']['codes'], reference['position_lut']['codes'])
                    self.assertEqual(result['position_lut']['crc32'], reference['position_lut']['crc32'])
                    self.assertEqual(len(result['series']['raw_mm']), 343)
                    self.assertEqual(result['series']['raw_mm'][1], .004)
                    self.assertIn('1 帧轻微越零', ' '.join(result['notes']))
                    for point, source in (((.051, -.004), '同步磁栅'), ((.002, -.051), '原始霍尔'),
                                          ((.06, -.102), '原始霍尔、同步磁栅')):
                        over = build(point)
                        self.assertTrue(over['quality_valid'])
                        self.assertIn('首帧超差项为' + source, ' '.join(over['notes']))
                        self.assertEqual(over['series']['raw_mm'][1], -point[1])
                        self.assertEqual(over['series']['position_mm'][1], -point[0])
                        self.assertEqual(over['position_lut']['codes'], reference['position_lut']['codes'])
                        self.assertEqual(over['position_lut'].get('alignment_range'),
                                         reference['position_lut'].get('alignment_range'))

    def test_overshoot_does_not_replace_required_zero_or_real_knots(self):
        clean = [(i / 10, i / 10) for i in range(171)]
        with tempfile.TemporaryDirectory() as tmp:
            for points, message in (([(.002, -.09)] + clean[1:], '零点'),
                                    (clean[:3] + clean[4:], '缺少同步测量')):
                args = samples.MediumCosBranchTests.scan(Path(tmp), points, clean, '大电机')
                with self.assertRaisesRegex(ValueError, message):
                    make_result(*args)

    def test_jitter_does_not_erase_other_quality_diagnostics(self):
        clean = [(i / 10, i / 10) for i in range(171)]
        with tempfile.TemporaryDirectory() as tmp:
            returning = [(.006, -.104)] + clean[:5] + [(.5, .51)] + clean[6:]
            args = samples.MediumCosBranchTests.scan(Path(tmp), clean, returning, '大电机')
            args[-1]['hall_validation_max_mm'] = .001
            result = make_result(*args)
            self.assertFalse(result['quality_valid'])
            self.assertIn('回程验证超过门限', ' '.join(result['notes']))
            self.assertIn('1 帧反向越零', ' '.join(result['notes']))

    def test_single_and_automatic_only_require_complete_pairs_not_crossing_limits(self):
        for size in ('large', 'medium', 'small'):
            for alone in (False, True):
                with self.subTest(size=size, standalone=alone):
                    case = single.SingleHallTests()
                    self.addCleanup(case.doCleanups)
                    h, rec, _, _ = case.measurement(size)
                    rec['standalone'] = alone
                    result = rec['result']
                    series = result['series']
                    def run(progress):
                        return verify_stage('phase_hall', h.session, h.recipe(), can=h.can,
                                            simulated_flash=None, standalone_hall=alone, progress=progress)

                    series.update(raw_mm=[.051], position_mm=[])
                    progress = {}
                    with self.assertRaisesRegex(ValueError, '采样不完整'):
                        run(progress)
                    self.assertEqual(progress['hall'][0], POSITION_BLOCKED)
                    h.can.save_position_table.assert_not_called()
                    h.can.ensure_cos_table.assert_not_called()
                    # Old checkpoints can have both flags false and no table on the board.
                    result.update(hall_quality_valid=False, quality_valid=False)
                    h.can.read_position_table.return_value = dict(count=0, enable=0)
                    h.can.save_position_table.return_value = dict(result['position_lut'], verified=True)
                    for raw, ruler in ((.051, -.002), (.004, -.051), (.205, -.08), (.003085, -.006)):
                        series.update(raw_mm=[raw], position_mm=[ruler])
                        h.can.reset_mock()
                        with patch.object(cos, 'expected', return_value=result.get('position_cos_lut')):
                            receipt = run({})
                        self.assertTrue(receipt['verified'])
                        h.can.save_position_table.assert_called_once()
                        self.assertEqual(h.can.ensure_cos_table.called, size == 'medium')
                        self.assertFalse(result['hall_quality_valid'])


if __name__ == '__main__':
    unittest.main()
