"""Offline regression tests for experiment 4, including raw-coordinate provenance."""
import copy
import csv
from tempfile import TemporaryDirectory
from unittest.mock import patch
import math
from pathlib import Path
import sys
import unittest

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from prod_thrust_scan import (FORCE_PLOT, PEAK_FILE, analyze_thrust_scan, refresh_force_samples,
                              save_peak_outputs, thrust_plots)
from prod_thrust_alignment import PER_ANGLE_ALGORITHM, angle_alignment, has_applied_shift, alignment_caption
from prod_vector_scan import THRUST_ANGLES


def measurement(shifts, profile='medium', curve=None):
    cfg = dict(motor_profile=profile, angles_deg=list(THRUST_ANGLES), start_mm=0., end_mm=-16.,
               scale_zero_absolute_mm=1350., scale_coordinate_sign=-1,
               pair_gap_s=.1, speed_mm_s=3.)
    if curve is None:
        def curve(x):
            return 5*math.exp(-((x+4)/.45)**2) + math.sin(1.8*x) + .35*math.cos(3*x)
    rows = []
    for i, (angle, delta) in enumerate(zip(THRUST_ANGLES, shifts, strict=True)):
        for j, leg in enumerate(('forward', 'reverse')):
            sign = 1 if j == 0 else -1
            for k in (range(321) if j == 0 else reversed(range(321))):
                x = -k/20
                force = curve(x+sign*delta/2) - sign*.8 + (1. if angle == 30 else 0.)
                rows.append(dict(kind='excited', scan_id=i*2+j+1, point_index=len(rows),
                                 position_mm=x, absolute_position_mm=1350.-x, force_N=force, leg=leg,
                                 command_deg=angle, current_A=(2.+.08*x if j == 0 else 3.+.05*x)))
    return rows, cfg, list(range(1, 9))


class ThrustForceAlignmentTests(unittest.TestCase):
    def test_both_signs_all_profiles_and_original_current_coordinates(self):
        for profile, shift in [('large', .5), ('medium', -.4), ('small', .3)]:
            with self.subTest(profile=profile):
                args = measurement([shift]*4, profile)
                original = copy.deepcopy(args)
                result, pairs = analyze_thrust_scan(*args)
                self.assertEqual(args, original)
                align = result['force_alignment']
                self.assertEqual(align['status'], 'applied', align)
                self.assertEqual(align['algorithm'], PER_ANGLE_ALGORITHM)
                self.assertEqual([r['shift_mm'] for r in align['angles']], [shift]*4)
                self.assertTrue(result['measurement_complete'])
                self.assertEqual(result['selected_peak']['command_deg'], 30)
                self.assertIn('已自动水平对齐', result['summary'])
                for p in pairs:
                    x = p['position_mm']
                    self.assertAlmostEqual(p['forward_force_position_mm'], x-shift/2)
                    self.assertAlmostEqual(p['reverse_force_position_mm'], x+shift/2)
                    self.assertGreaterEqual(x, -16.+abs(shift)/2-1e-10)
                    self.assertLessEqual(x, -abs(shift)/2+1e-10)
                    self.assertAlmostEqual(p['reverse_force_N']-p['forward_force_N'], 1.6)
                    self.assertAlmostEqual(p['forward_current_A'], 2.+.08*x)
                    self.assertAlmostEqual(p['reverse_current_A'], 3.+.05*x)
                for p in result['angle_peaks']:
                    self.assertAlmostEqual(p['kt_N_per_A'], p['mean_force_N']/(2.5+.065*p['position_mm']))
                # No second shift when a new result or a saved, unshifted v1 report is viewed.
                for saved in (result, {k: v for k, v in result.items() if k != 'force_alignment'}):
                    self.assertIs(refresh_force_samples(None, saved, profile), saved)

    def test_each_angle_uses_its_own_signed_shift_for_force_only(self):
        for shifts in ([.4, .45, .50, .60], [.5, .5, -.5, -.5], [-.6, .0, .45, .90]):
            with self.subTest(shifts=shifts):
                result, pairs = analyze_thrust_scan(*measurement(shifts))
                align = result['force_alignment']
                self.assertEqual(align['status'], 'applied', align)
                self.assertTrue(result['quality_valid'])
                self.assertNotIn('shift_mm', align)
                expected = dict(zip(THRUST_ANGLES, shifts))
                for angle, shift in expected.items():
                    row = angle_alignment(align, angle)
                    self.assertEqual(row['status'], 'applied' if shift else 'no_shift')
                    self.assertEqual(row['estimated_shift_mm'], shift)
                    self.assertEqual(row['shift_mm'], shift)
                    self.assertEqual(row['forward_shift_mm'], shift/2)
                    self.assertEqual(row['reverse_shift_mm'], -shift/2)
                    self.assertAlmostEqual(row['correlation_after'], row['best_correlation'])
                for p in pairs:
                    shift = expected[p['command_deg']]
                    x = p['position_mm']
                    self.assertAlmostEqual(p['forward_force_position_mm'], x-shift/2)
                    self.assertAlmostEqual(p['reverse_force_position_mm'], x+shift/2)
                    self.assertAlmostEqual(p['forward_current_A'], 2.+.08*x)
                    self.assertAlmostEqual(p['reverse_current_A'], 3.+.05*x)
                    self.assertAlmostEqual(p['reverse_force_N']-p['forward_force_N'], 1.6)

    def test_bad_match_cannot_change_the_other_three_angles(self):
        ok, base = analyze_thrust_scan(*measurement([.4, .45, .5, .6]))
        bad, pairs = analyze_thrust_scan(*measurement([.4, 1.2, .5, .6]))
        align = bad['force_alignment']
        self.assertEqual(align['status'], 'unreliable')
        self.assertTrue(has_applied_shift(align))
        self.assertFalse(bad['quality_valid'])
        self.assertIn('30° 水平对齐待复核', bad['summary'])
        self.assertEqual(angle_alignment(align, 30)['shift_mm'], 0.)
        for angle in (0, 60, 90):
            self.assertEqual(angle_alignment(align, angle), angle_alignment(ok['force_alignment'], angle))
        self.assertEqual([p for p in pairs if p['command_deg'] != 30], [p for p in base if p['command_deg'] != 30])

    def test_peak_csv_shows_actual_shift_including_skipped_or_uncertain(self):
        result, pairs = analyze_thrust_scan(*measurement([.4, .0, -.5, 1.2]))
        with TemporaryDirectory() as folder, patch('prod_thrust_scan.thrust_plots'):
            save_peak_outputs(Path(folder), result, pairs)
            with (Path(folder)/PEAK_FILE).open(encoding='utf-8-sig', newline='') as stream:
                rows = list(csv.DictReader(stream))
        self.assertEqual([float(p['实际相对位移mm']) for p in rows], [.4, 0., -.5, 0.])
        self.assertEqual([float(p['去程平移mm']) for p in rows], [.2, 0., -.25, 0.])
        self.assertEqual([float(p['回程平移mm']) for p in rows], [-.2, 0., .25, 0.])
        self.assertIn('待复核', rows[-1]['对齐状态'])
        self.assertEqual(float(rows[-1]['估计相对错位mm']), 1.2)

    def test_native_curves_follow_individual_shifts_during_partial_review(self):
        args = measurement([.4, .0, -.5, 1.2])
        result, pairs = analyze_thrust_scan(*args)
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            raw = folder/'自动往返原始数据'
            raw.mkdir()
            with (raw/'points.csv').open('w', encoding='utf-8-sig', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=list(args[0][0]))
                writer.writeheader()
                writer.writerows(args[0])
            panels = thrust_plots(folder, result, pairs, models_only=True, force_only=True)[FORCE_PLOT]['panels']
        for panel, delta in zip(panels, [.4, 0., -.5, 0.], strict=True):
            lines = {t['label']: t['points'] for t in panel['traces']}
            self.assertAlmostEqual(lines['去程力'][0][0], delta/2)
            self.assertAlmostEqual(lines['回程力'][0][0], -16.-delta/2)
        self.assertIn('+0.400 mm', panels[0]['title'])
        self.assertIn('无需平移', panels[1]['title'])
        self.assertIn('-0.500 mm', panels[2]['title'])
        self.assertIn('待复核', panels[3]['title'])

    def test_previously_saved_common_shift_is_not_replaced_by_estimates(self):
        old = dict(algorithm='thrust_symmetric_median_v1', status='applied', shift_mm=.475,
                   forward_shift_mm=.2375, reverse_shift_mm=-.2375,
                   angles=[dict(command_deg=a, estimated_shift_mm=d)
                           for a,d in zip(THRUST_ANGLES, [.4, .45, .5, .6])])
        self.assertTrue(has_applied_shift(old))
        self.assertIn('+0.2375 mm', alignment_caption(old))
        for angle in THRUST_ANGLES:
            self.assertEqual(angle_alignment(old, angle)['shift_mm'], .475)

    def test_zero_shift_and_unreliable_matches_are_not_forced(self):
        cases = [([0.]*4, None, 'no_shift'),
                 ([.015]*4, None, 'no_shift'),
                 ([1.2]*4, None, 'unreliable'),
                 ([.4]*4, lambda x: 1.+.1*x, 'unreliable'),
                 ([.3]*4, lambda x: math.cos(math.tau*x/.8), 'unreliable')]
        for shifts, curve, expected in cases:
            with self.subTest(shifts=shifts, curve=curve):
                result, pairs = analyze_thrust_scan(*measurement(shifts, curve=curve))
                meta = result['force_alignment']
                self.assertEqual(meta['status'], expected, meta)
                self.assertEqual([r['shift_mm'] for r in meta['angles']], [0.]*4)
                if expected == 'unreliable':
                    self.assertFalse(result['quality_valid'])
                else:
                    self.assertTrue(result['quality_valid'])
                self.assertIn('按原磁栅位置配对', result['summary'])
                for p in pairs:
                    self.assertEqual(p['forward_force_position_mm'], p['position_mm'])
                    self.assertEqual(p['reverse_force_position_mm'], p['position_mm'])

    def test_unresolved_gap_is_not_bridged_and_repaired_capture_is_refit(self):
        rows, cfg, ids = measurement([.5]*4)
        incomplete = [r for r in rows if not (r['scan_id'] == 3 and -8. < r['position_mm'] < -7.)]
        pending, pairs = analyze_thrust_scan(incomplete, cfg, ids)
        self.assertEqual(pending['force_retest_angles'], [30])
        self.assertEqual([r['shift_mm'] for r in pending['force_alignment']['angles']], [.5, 0., .5, .5])
        self.assertFalse(any(-8. < p['position_mm'] < -7. for p in pairs if p['command_deg'] == 30))
        repair = [dict(r, current_attempt=1, source_run='retest') for r in rows if r['scan_id'] == 3]
        fixed, pairs = analyze_thrust_scan(incomplete+repair, cfg, ids)
        self.assertFalse(fixed['force_retest_angles'])
        self.assertEqual(fixed['force_alignment']['status'], 'applied')
        self.assertEqual([r['shift_mm'] for r in fixed['force_alignment']['angles']], [.5]*4)
        self.assertTrue(any(p['forward_force_attempt'] == 1 for p in pairs))

    def test_missing_current_at_aligned_peak_stays_pending(self):
        rows, cfg, ids = measurement([.5]*4)
        peak = analyze_thrust_scan(rows, cfg, ids)[0]['selected_peak']
        for row in rows:
            if row['scan_id'] == 3 and abs(row['position_mm']-peak['position_mm']) < .08:
                row.update(current_A=None, pwm_valid_pair=False)
        result, pairs = analyze_thrust_scan(rows, cfg, ids)
        self.assertEqual(result['force_alignment']['status'], 'applied')
        self.assertGreater(result['current_retest']['pending'], 0)
        self.assertIsNone(result['selected_peak']['kt_N_per_A'])
        self.assertFalse(result['measurement_complete'])


if __name__ == '__main__':
    unittest.main()
