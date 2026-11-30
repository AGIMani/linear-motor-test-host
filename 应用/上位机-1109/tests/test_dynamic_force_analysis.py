"""Offline checks of dynamic position alignment and single real Hall frames."""
import copy
import math
from pathlib import Path
import sys
import unittest

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from prod_analysis import roundtrip_pairs, STATUS_PAIRED, STATUS_OUTSIDE_COMMON
from prod_calibration import prepare_points, hall_adc_series

MODE = 'continuous_position_trigger'


def forces(sign=1, delay=.05):
    grid = [round(sign*i*.3, 9) for i in range(1, 5)]
    rows = []
    for direction, targets, leg in (('outbound', grid, 1), ('return', grid[::-1], -1)):
        for target in targets:
            position = target+sign*leg*delay
            rows.append(dict(point_index=len(rows)+1, cycle=1, direction=direction,
                target_stroke_mm=target, position_mm=position, force_N=2*position+leg*.8,
                force_samples=1, force_seq=len(rows)+100, valid_pair=True,
                acquisition_mode=MODE, step_mm=.3, stationary=False))
    return rows


def point_and_frame():
    phi = .4
    frame = dict(point_index=1, sin_raw=2048+500*math.sin(phi),
                 cos_raw=2048+480*math.cos(phi), source_hall_angle_rad=phi,
                 source_hall_position_mm=4., comparison_magnetic_mm=.3,
                 iq_meas=0., iq_ref=0., ia_counts=0., ib_counts=0.)
    point = dict(point_index=1, cycle=1, direction='outbound', target_mm=.3,
                 magnetic_relative_mm=.3, comparison_magnetic_mm=.3, plot_scale_sign=1,
                 source_hall_position_mm=4., hall_count=1,
                 hall_sin_raw_mean=frame['sin_raw'], hall_cos_raw_mean=frame['cos_raw'])
    profile = dict(sin_offset=2048., cos_offset=2048., sin_amplitude=500.,
                   cos_amplitude=480., angle_sign=1)
    return point, frame, profile


class DynamicForceAnalysisTests(unittest.TestCase):
    def test_delayed_signed_readings_align_both_travel_signs_without_extrapolation(self):
        for sign in (1, -1):
            rows = forces(sign)
            original = copy.deepcopy(rows)
            result = roundtrip_pairs(rows)
            good = [p for p in result if p['status'] == STATUS_PAIRED]
            self.assertEqual(len(good), 2)
            for pair in good:
                self.assertAlmostEqual(pair['cogging_force_N'], 2*pair['target_stroke_mm'])
                self.assertAlmostEqual(pair['friction_force_N'], .8)
                self.assertEqual(len(pair['interpolation_sources']['forward']), 2)
                self.assertNotEqual(pair['forward_raw_position_mm'], pair['aligned_position_mm'])
                self.assertAlmostEqual(pair['forward_raw_force_N'],
                    2*pair['forward_raw_position_mm']+.8)
            for pair in result:
                if abs(pair['target_stroke_mm']) in (.3, 1.2):
                    self.assertEqual(pair['status'], STATUS_OUTSIDE_COMMON)
                    self.assertEqual(pair['friction_force_N'], '')
            self.assertEqual(rows, original)

    def test_exact_samples_keep_all_points_and_formula(self):
        result = roundtrip_pairs(forces(delay=0))
        self.assertTrue(all(p['status'] == STATUS_PAIRED for p in result))
        self.assertTrue(all(len(p['interpolation_sources']['forward']) == 1 for p in result))
        self.assertAlmostEqual(result[0]['friction_force_N'], .8)

    def test_invalid_trigger_blocks_itself_and_adjacent_interpolation(self):
        rows = forces()
        rows[1].update(valid_pair=False, error_reason='missed trigger')
        result = {p['target_stroke_mm']: p for p in roundtrip_pairs(rows)}
        for target in (.6, .9):
            self.assertNotEqual(result[target]['status'], STATUS_PAIRED)
            self.assertEqual(result[target]['cogging_force_N'], '')
        self.assertIn('missed trigger', result[.6]['note'])

    def test_missing_trigger_cannot_be_filled_even_with_two_step_gap(self):
        rows = forces()
        rows = [row for row in rows if row['point_index'] != 2]
        result = {p['target_stroke_mm']: p for p in roundtrip_pairs(rows)}
        self.assertNotEqual(result[.6]['status'], STATUS_PAIRED)
        self.assertNotEqual(result[.9]['status'], STATUS_PAIRED)

    def test_bad_boundary_is_invalid_not_an_overlap_exclusion(self):
        rows = forces()
        rows[0]['valid_pair'] = False
        result = {p['target_stroke_mm']: p for p in roundtrip_pairs(rows)}
        self.assertNotEqual(result[.3]['status'], STATUS_OUTSIDE_COMMON)
        self.assertNotEqual(result[.6]['status'], STATUS_OUTSIDE_COMMON)

    def test_sequence_gap_rejects_interpolation(self):
        rows = forces()
        rows[0]['point_index'] = -10
        result = {p['target_stroke_mm']: p for p in roundtrip_pairs(rows)}
        self.assertNotEqual(result[.6]['status'], STATUS_PAIRED)
        self.assertEqual(result[.9]['status'], STATUS_PAIRED)

    def test_large_actual_position_gap_rejects_interpolation(self):
        rows = forces()
        rows[0]['position_mm'] = -.1
        result = {p['target_stroke_mm']: p for p in roundtrip_pairs(rows)}
        self.assertNotEqual(result[.6]['status'], STATUS_PAIRED)

    def test_csv_false_is_not_truthy_and_multiple_force_samples_are_rejected(self):
        for field, value in (('valid_pair', 'False'), ('force_samples', 2)):
            rows = forces(delay=0)
            rows[1][field] = value
            result = {p['target_stroke_mm']: p for p in roundtrip_pairs(rows)}
            self.assertNotEqual(result[.6]['status'], STATUS_PAIRED)

    def test_duplicate_or_mixed_modes_rejected(self):
        rows = forces()
        with self.assertRaisesRegex(ValueError, '重复'):
            roundtrip_pairs(rows+[dict(rows[0])])
        rows[0].pop('acquisition_mode')
        with self.assertRaisesRegex(ValueError, '混用'):
            roundtrip_pairs(rows)

    def test_legacy_pairing_still_uses_tolerance_and_native_readings(self):
        rows = forces(delay=.01)
        for row in rows:
            row.pop('acquisition_mode')
        pairs = roundtrip_pairs(rows)
        self.assertTrue(all(p['status'] == STATUS_PAIRED for p in pairs))
        self.assertAlmostEqual(pairs[0]['forward_force_N'], rows[0]['force_N'])
        self.assertNotIn('interpolation_sources', pairs[0])


class DynamicHallAnalysisTests(unittest.TestCase):
    def test_single_frame_allowed_only_in_dynamic_mode(self):
        point, frame, profile = point_and_frame()
        with self.assertRaisesRegex(ValueError, '5 帧'):
            prepare_points([point], [frame], profile)
        matrix, truth, _, _ = prepare_points([point], [frame], profile, acquisition_mode=MODE)
        self.assertEqual(matrix.shape, (1, 6))
        self.assertAlmostEqual(truth[0], .3)
        with self.assertRaises(ValueError):
            hall_adc_series([point], [frame])
        adc = hall_adc_series([point], [frame], acquisition_mode=MODE)
        self.assertEqual(adc['sin_raw'], [frame['sin_raw']])

    def test_single_frame_retains_adc_current_angle_and_raw_packet_checks(self):
        point, frame, profile = point_and_frame()
        for field, value in (('sin_raw', 5000.), ('ia_counts', 31.),
                             ('source_hall_angle_rad', 1.), ('cos_raw', float('nan'))):
            with self.subTest(field=field), self.assertRaises(ValueError):
                prepare_points([point], [dict(frame, **{field:value})], profile,
                               acquisition_mode=MODE)
        with self.assertRaisesRegex(ValueError, '原始霍尔帧'):
            prepare_points([point], [frame], profile, acquisition_mode=MODE, require_raw_frames=True)

    def test_zero_frames_and_summary_mismatch_never_fabricated(self):
        point, frame, profile = point_and_frame()
        with self.assertRaises(ValueError):
            prepare_points([dict(point, hall_count=0)], [], profile, acquisition_mode=MODE)
        with self.assertRaises(ValueError):
            prepare_points([dict(point, hall_count=2)], [frame], profile, acquisition_mode=MODE)
        with self.assertRaises(ValueError):
            hall_adc_series([dict(point, hall_sin_raw_mean=1.)], [frame], acquisition_mode=MODE)


if __name__ == '__main__':
    unittest.main()
