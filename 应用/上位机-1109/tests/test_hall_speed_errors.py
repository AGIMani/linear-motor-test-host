"""Regression tests for shared (single-fit) Hall position verification across speeds."""
import csv
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
import numpy as np

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from prod_calibration import NAMES
from prod_dynamic_capture import dynamic_targets
from prod_force_sweep import PASS, PLAN, SPEEDS, pass_folder
from prod_hall_speed_errors import _replay, position_error_runs


def save(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False), encoding='utf-8')


def write_rows(path, rows):
    with path.open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


class PositionErrorRunsTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name)/'六参数数据'
        self.profile = dict(pitch_mm=13., angle_sign=-1, sin_offset=2050., cos_offset=2050.,
                            sin_amplitude=400., cos_amplitude=400.)
        self.model = dict(parameter_reference=dict(input='workpiece_relative_raw', raw_offset_mm=4.),
                          firmware_coefficients=dict(zip(NAMES, (0., 1., .1, 0., 0., 0.))),
                          profile=self.profile)
        self.items = [dict(requested_mm_s=speed, actual_mm_s=speed) for speed in SPEEDS]
        for item in self.items:
            speed = item['requested_mm_s']
            folder = pass_folder(self.base, speed)
            raw = folder/'原始数据'
            raw.mkdir(parents=True)
            cfg = dict(acquisition_mode='continuous_position_trigger', speed_mm_s=speed,
                       actual_speed_mm_s=speed, end_mm=-2.1, start_mm=0., step_mm=.3)
            save(raw/'config.json', dict(config=cfg, origin=[1500., 1], simulated=True,
                                         hall_position=dict(profile=self.profile)))
            truth, source, corrected, directions = [], [], [], []
            points, frames = [], []
            for index, (cycle, direction, target) in enumerate(dynamic_targets(cfg), 1):
                x = target + .01
                pos = x + 4. + (.2 if speed == .5 else .03 if speed == 3. else 0.)
                phi = -2*math.pi*pos/13.
                point = dict(point_index=index, direction=direction, cycle=cycle, target_mm=target,
                             magnetic_relative_mm=x, comparison_magnetic_mm=x, source_hall_position_mm=pos,
                             capture_segment=int(index >= 4), hall_count=1, plot_scale_sign=1)
                frame = dict(point, sin_raw=2050.+400*math.sin(phi), cos_raw=2050.+400*math.cos(phi),
                             source_hall_angle_rad=phi, iq_ref=0., iq_meas=0., ia_counts=0., ib_counts=0.)
                points.append(point)
                frames.append(frame)
                truth.append(x); source.append(pos-4.); corrected.append(pos-4.+.1*math.sin(2*phi))
                directions.append(direction)
            write_rows(raw/'hall_step_points.csv', points)
            write_rows(raw/'point_hall_samples.csv', frames)
            save(raw/'result.json', dict(state='completed', planned_points=len(points)))
            if speed == 1.:
                self.model['series'] = dict(position_mm=truth, raw_mm=source, corrected_mm=corrected,
                                             direction=directions, fit_mask=[True]*len(points))
            save(folder/PASS, dict(run_id='current', round_trip=item, result=self.model if speed == 1. else {}))
        self.sweep = dict(run_id='current', runs=self.items, hall_reference_speed_mm_s=1.)
        save(self.base/PLAN, dict(run_id='current', completed=self.items))

    def test_one_set_of_parameters_and_one_zero_for_every_speed(self):
        runs = position_error_runs(self.base, dict(self.model, speed_sweep=self.sweep))
        self.assertEqual([r['requested_mm_s'] for r in runs], list(SPEEDS))
        self.assertFalse(any(r['reason'] for r in runs))
        for run, delta in zip(runs, (.2, 0., .03)):
            s = run['series']
            for x, raw, corrected in zip(s['position_mm'], s['raw_mm'], s['corrected_mm']):
                self.assertAlmostEqual(raw-x, delta)
                self.assertAlmostEqual(corrected, raw+.1*math.sin(-4*math.pi*(raw+4.)/13.))
            self.assertAlmostEqual(run['metrics']['return_validation']['before']['rmse_mm'], delta)
            self.assertFalse(s['joined'][3])  # First point acquired after resume.

    def test_missing_and_mismatched_passes_are_explicit_and_isolated(self):
        saved = pass_folder(self.base, .5)/PASS
        other = json.loads(saved.read_text(encoding='utf-8'))
        save(saved, dict(other, run_id='older'))
        (pass_folder(self.base, 3.)/'原始数据/hall_step_points.csv').unlink()
        runs = position_error_runs(self.base, dict(self.model, speed_sweep=self.sweep))
        self.assertIn('不属于', runs[0]['reason'])
        self.assertIn('缺少', runs[2]['reason'])
        self.assertTrue(runs[1]['series'])
        self.assertEqual(runs[0]['series'], {})
        self.assertEqual(runs[2]['series'], {})

    def test_partial_reference_applies_only_within_its_selected_ranges(self):
        self.model['hall_partial_fit'] = True
        series = self.model['series']
        series['fit_mask'] = [x > -1.5 for x in series['position_mm']]
        save(self.base/PASS, dict(run_id='current', round_trip=self.items[1], result=self.model))
        runs = position_error_runs(self.base, dict(self.model, speed_sweep=self.sweep))
        for run in runs:
            self.assertEqual(run['series']['fit_mask'], series['fit_mask'])

    def test_recorded_board_zero_conversion_preserves_native_data_and_checks_turn(self):
        x = np.asarray([-.3, -.3])
        directions = np.asarray(['outbound', 'return'])
        ref_matrix = np.zeros((2, 6))
        ref_matrix[:, 1] = x + 4.
        reference = (ref_matrix, x, directions, [False, False], np.zeros(2), ())
        # A 0.4 rad board-zero shift changes the stored position even though
        # the unwrapped Hall angle at each position has stayed the same.
        matrix = ref_matrix.copy()
        matrix[:, 1] -= .4 * 13 / (2*math.pi)
        inputs = (matrix, x, directions, [False, False], np.full(2, .4), ())
        original = matrix.copy()
        output = _replay(inputs, reference, self.model, None, False)
        np.testing.assert_allclose(output['series']['raw_mm'], x)
        np.testing.assert_array_equal(matrix, original)
        self.assertIn('零角', output['note'])
        matrix[:, 1] += 13.
        with self.assertRaisesRegex(ValueError, '整周'):
            _replay(inputs, reference, self.model, None, False)


if __name__ == '__main__':
    unittest.main()
