"""Position-aligned production results and explicit original-coordinate views."""
import copy
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
from prod_analysis import roundtrip_pairs
from prod_calibration import read_csv
from prod_config import DEFAULTS
from prod_force_alignment import auto_align_force
from prod_force_speed_comparison import collect_runs
from prod_recipes import make_recipe
from prod_report import csv_rows, save_json
from prod_workflow import force_result, unaligned_hall_result, SimMeasurements, TestJob
import test_force_speed_comparison as comparison_fixture


def delayed_rows(sign=-1, lag_mm=.3):
    grid = [round(sign*i*.3, 9) for i in range(1, 64)]
    rows = []
    for direction, targets, leg in (('outbound', grid, 1), ('return', list(reversed(grid)), -1)):
        for target in targets:
            position = target+sign*leg*.03
            force = 4*math.sin((position-sign*leg*lag_mm)*math.pi/1.65)+leg*.8
            rows.append(dict(point_index=len(rows)+1, cycle=1, direction=direction,
                target_stroke_mm=target, position_mm=position, force_N=force,
                valid_pair=True, stationary=False, cruise=True, fresh_force=True,
                force_samples=1, acquisition_mode='continuous_position_trigger',
                step_mm=.3, capture_segment=0))
    return rows


def hall_record(force):
    return dict(force=force, acquisition_mode='continuous_position_trigger',
        hall_fitted=True, hall_quality_valid=True, quality_valid=force['quality_valid'],
        firmware_coefficients=dict(C0_MM=.1, C1=1.001, A2_MM=.02, B2_MM=-.01),
        series=dict(direction=['outbound', 'return'], position_mm=[0., 1.], raw_mm=[.02, 1.03],
                    corrected_mm=[.001, 1.002]),
        hall_adc=dict(direction=['outbound', 'return'], position_mm=[0., 1.],
                      sin_raw=[2048., 2100.], cos_raw=[2090., 2040.]),
        notes=['霍尔原始说明']+['力测量：'+note for note in force.get('notes', [])],
        summary=force['summary']+'\n霍尔原始拟合摘要',
        sampling_coverage=dict(sufficient=True, minimum_fraction=.9,
            planned_per_leg=63, force_valid_per_leg=dict(outbound=63, **{'return':63}),
            valid_pairs=force['counts']['paired'], pair_denominator=61,
            hall_recorded=126, hall_planned=126))


class ManualForceDefaultsTests(unittest.TestCase):
    def test_explicit_original_view_calculates_pairs_without_alignment(self):
        rows = delayed_rows()
        original = copy.deepcopy(rows)
        with patch('prod_force_alignment.auto_align_force', side_effect=AssertionError('manual action required')):
            result = force_result(rows, expected=63, align=False)
        self.assertNotIn('alignment', result)
        self.assertNotIn('raw_pairs', result)
        self.assertEqual(result['pairs'], roundtrip_pairs(rows))
        self.assertNotIn('水平对齐', result['summary'])
        self.assertEqual(rows, original)

    def test_default_uses_the_estimator_and_does_not_change_input(self):
        rows = delayed_rows()
        original = copy.deepcopy(rows)
        with patch('prod_force_alignment.auto_align_force', wraps=auto_align_force) as estimator:
            result = force_result(rows, expected=63)
        estimator.assert_called_once_with(rows)
        self.assertEqual(result['alignment']['status'], 'applied')
        self.assertAlmostEqual(result['alignment']['shift_mm'], .6, delta=.04)
        self.assertLess(abs(result['friction_mean_abs_N']-.8), .05)
        self.assertEqual(result['raw_pairs'], roundtrip_pairs(rows))
        self.assertEqual(rows, original)

    def test_complete_simulated_measurement_exports_alignment(self):
        settings = copy.deepcopy(DEFAULTS)
        settings.setdefault('production', {})['dynamic_start_endpoint'] = 'end'
        recipe = make_recipe(settings, 'large', 3, 'manual-default-sim', -19.)
        engine = SimMeasurements(settings, delay=0.)
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            job = TestJob(engine, 'hall', recipe, folder, lambda *_:None)
            with patch('prod_report.plot_result'):
                job.run()
            self.assertEqual(job.state, 'completed', job.error)
            self.assertIn('alignment', job.result['force'])
            rows = read_csv(folder/'原始数据/force_points.csv')
            expected_pairs = auto_align_force(rows)['pairs']
            self.assertEqual(len(job.result['force']['pairs']), len(expected_pairs))
            for measured, expected in zip(job.result['force']['pairs'], expected_pairs):
                self.assertEqual(measured['status'], expected['status'])
                for key in ('target_stroke_mm', 'forward_force_N', 'return_force_N',
                            'cogging_force_N', 'friction_force_N'):
                    self.assertEqual(measured[key], expected[key])
            self.assertTrue(job.result['hall_fitted'])
            self.assertTrue(job.result['sampling_coverage']['sufficient'])
            self.assertTrue((folder/'去回程力_水平对齐对比.png').exists())
            self.assertTrue((folder/'力曲线水平对齐.json').exists())

    def test_old_aligned_record_restores_raw_pairs_without_modifying_hall_or_record(self):
        rows = delayed_rows()
        raw = force_result(rows, expected=63, align=False)
        source = hall_record(force_result(rows, expected=63, align=True))
        original = copy.deepcopy(source)
        with patch('prod_force_alignment.auto_align_force', side_effect=AssertionError('manual action required')):
            restored = unaligned_hall_result(source)
        self.assertEqual(restored['force'], raw)
        self.assertNotIn('alignment', restored['force'])
        self.assertEqual(restored['summary'], raw['summary']+'\n霍尔原始拟合摘要')
        self.assertEqual(restored['notes'], ['霍尔原始说明']+['力测量：'+note for note in raw['notes']])
        self.assertEqual(restored['sampling_coverage']['valid_pairs'], raw['counts']['paired'])
        self.assertEqual(restored['sampling_coverage']['pair_denominator'], 63-raw['boundary_excluded_points'])
        for key in ('firmware_coefficients', 'series', 'hall_adc'):
            self.assertEqual(restored[key], source[key])
        self.assertEqual(source, original)
        restored['hall_adc']['sin_raw'][0] = -1.
        restored['force']['pairs'][1]['forward_force_N'] = 999.
        self.assertEqual(source, original)

    def test_existing_unaligned_record_is_a_nonaliasing_noop(self):
        source = hall_record(force_result(delayed_rows(), expected=63, align=False))
        with patch('prod_force_alignment.auto_align_force', side_effect=AssertionError('manual action required')):
            restored = unaligned_hall_result(source)
        self.assertEqual(restored, source)
        restored['force']['pairs'][1]['forward_force_N'] = 999.
        self.assertNotEqual(restored['force']['pairs'], source['force']['pairs'])

    def test_raw_csv_takes_precedence_over_saved_derived_pairs_and_files_are_read_only(self):
        rows = delayed_rows()
        source = hall_record(force_result(rows, expected=63, align=True))
        for pair in source['force']['raw_pairs']:
            if pair['status'] == '已配对':
                pair.update(forward_force_N=999., return_force_N=-999., cogging_force_N=0., friction_force_N=999.)
        original = copy.deepcopy(source)
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder/'原始数据').mkdir()
            csv_rows(folder/'原始数据/force_points.csv', rows)
            save_json(folder/'结果.json', source)
            before = {str(path.relative_to(folder)):path.read_bytes() for path in folder.rglob('*') if path.is_file()}
            expected = force_result(read_csv(folder/'原始数据/force_points.csv'), 63, align=False)
            with patch('prod_force_alignment.auto_align_force', side_effect=AssertionError('manual action required')):
                restored = unaligned_hall_result(source, folder)
            self.assertEqual(restored['force'], expected)
            self.assertEqual(before, {str(path.relative_to(folder)):path.read_bytes() for path in folder.rglob('*') if path.is_file()})
        self.assertEqual(source, original)

    def test_missing_original_force_cannot_silently_display_an_aligned_record(self):
        source = hall_record(force_result(delayed_rows(), expected=63, align=True))
        source['force'].pop('raw_pairs')
        original = copy.deepcopy(source)
        with tempfile.TemporaryDirectory() as directory, self.assertRaisesRegex(ValueError, '原始力数据'):
            unaligned_hall_result(source, Path(directory))
        self.assertEqual(source, original)

    def test_previous_alignment_quality_failure_does_not_taint_original_force_quality(self):
        source = hall_record(force_result(delayed_rows(), expected=63, align=True))
        source['quality_valid'] = False
        source['force']['quality_valid'] = False
        source['force']['alignment'].update(status='unreliable', reason='旧对齐未通过')
        restored = unaligned_hall_result(source)
        self.assertTrue(restored['force']['quality_valid'])
        self.assertTrue(restored['quality_valid'])
        self.assertTrue(restored['sampling_coverage']['sufficient'])

    def test_default_speed_comparison_uses_spatial_pairs_and_preserves_files(self):
        fixture = comparison_fixture.ComparisonTests()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        expected = {}
        for speed, align in ((1., True), (2., False)):
            folder, recipe, _, _ = fixture.capture(speed)
            rows = delayed_rows(lag_mm=.3 if align else .1)
            result = hall_record(force_result(rows, 63, align=align))
            csv_rows(folder/'原始数据/force_points.csv', rows)
            save_json(folder/'结果.json', dict(result, recipe=recipe, simulated=True, task='hall'))
            expected[speed] = force_result(rows, 63)['pairs']
        before = {str(path):path.read_bytes() for path in fixture.work.folder.rglob('*') if path.is_file()}
        runs = collect_runs(fixture.work.folder, recipe, True)
        self.assertEqual([run['requested_mm_s'] for run in runs], [1., 2.])
        for run in runs:
            fields = ('target_stroke_mm', 'status', 'forward_force_N', 'return_force_N',
                      'cogging_force_N', 'friction_force_N')
            self.assertEqual([[p[k] for k in fields] for p in run['pairs']],
                             [[p[k] for k in fields] for p in expected[run['requested_mm_s']]])
            self.assertEqual(run['alignment']['status'], 'applied')
        self.assertEqual(before, {str(path):path.read_bytes() for path in fixture.work.folder.rglob('*') if path.is_file()})


if __name__ == '__main__':
    unittest.main()
