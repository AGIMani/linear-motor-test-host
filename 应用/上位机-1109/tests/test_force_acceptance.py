"""Interval/threshold boundaries and report-only behavior during a single-item retest."""
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from prod_force_acceptance import experiment_force_assessment
from prod_report import CATEGORY, SUMMARY_DIR, Workpiece


SMALL = dict(profile='small', motor_size='小电机', motor_id=1, serial='F1-record', start_mm=0, end_mm=-12.4)


def pair(x, friction, cogging=0, status='已配对'):
    return dict(target_stroke_mm=x, friction_force_N=friction, cogging_force_N=cogging, status=status)


def assess(rows, **recipe):
    return experiment_force_assessment(dict(SMALL, **recipe), {'force': {'pairs': rows}}, CATEGORY['hall'])


class ForceAcceptanceTests(unittest.TestCase):
    def test_model_uses_capture_size_and_node_together_even_if_serial_starts_with_f1(self):
        for profile, node, model, end, peak, mean, cend, limit in [
                ('small', 1, 'F1/F1L', 11, 3, 2, 9, 2), ('small', 2, 'F1/F1L', 11, 3, 2, 9, 2),
                ('medium', 2, 'F2', 12.5, 3, 2.5, 12.5, 3), ('medium', 5, 'F2', 12.5, 3, 2.5, 12.5, 3),
                ('large', 3, 'F3', 12.5, 5.5, 4, 12.5, 3.5), ('large', 6, 'F3', 12.5, 5.5, 4, 12.5, 3.5),
                ('small', 4, 'F4', 11.5, 3, 2.5, 9, 3)]:
            with self.subTest(profile=profile, node=node):
                result = assess([], profile=profile, motor_id=node)
                self.assertEqual(result['model'], model)
                self.assertEqual(result['limits'], dict(friction_end_mm=end, friction_peak_N=peak,
                                     friction_mean_N=mean, cogging_end_mm=cend, cogging_limit_N=limit))
        self.assertEqual(assess([], profile=None, motor_id='4')['model'], 'F4')
        self.assertIsNone(assess([], profile='medium', motor_id=4)['passed'])

    def test_exact_endpoints_different_windows_and_signed_coordinates(self):
        result = assess([pair(-.99, 90, 90), pair(-1, -3, -2), pair(-9, -2, 2),
                         pair(-11, 1, -90), pair(-11.01, 90, 90), pair(2, 90, 90)])
        run = result['runs'][0]
        self.assertTrue(result['passed'])
        self.assertEqual((run['friction']['valid_points'], run['friction']['mean_abs_N']), (3, 2))
        self.assertEqual((run['cogging']['valid_points'], run['cogging']['min_N'], run['cogging']['max_N']),
                         (2, -2, 2))
        positive = assess([pair(3, -2, -2), pair(11, -1, 2), pair(13, 0, 90), pair(1, 90, 90)],
                          start_mm=2, end_mm=14.4)['runs'][0]
        self.assertEqual(positive['friction']['valid_points'], 3)
        self.assertEqual(positive['cogging'], run['cogging'])
        self.assertTrue(positive['passed'])

    def test_f4_uses_its_own_average_negative_limit_and_11_5_mm_endpoint(self):
        rows = [pair(-1, -2.5, -3), pair(-9, 2.5, 3), pair(-11.5, -2.5, 20),
                pair(-11.51, 20, 20)]
        check = assess(rows, motor_id=4)
        self.assertTrue(check['passed'])
        self.assertEqual(check['runs'][0]['friction']['valid_points'], 3)
        self.assertEqual(check['runs'][0]['cogging']['valid_points'], 2)
        other = assess(rows)['runs'][0]
        self.assertFalse(other['friction']['passed'])
        self.assertFalse(other['cogging']['passed'])

    def test_exact_ten_percent_peak_and_mean_limits_are_inclusive(self):
        rows = [pair(-i, -1) for i in range(1, 10)] + [pair(-10, -4)]
        run = assess(rows)['runs'][0]
        self.assertTrue(run['passed'])
        self.assertEqual(run['friction']['exceed_count'], 1)
        self.assertEqual(run['friction']['peak_abs_N'], 4)
        self.assertFalse(assess(rows[1:])['runs'][0]['friction']['exceed_ok'])
        run = assess([pair(-1, -2.6, -2.01)])['runs'][0]
        self.assertFalse(run['friction']['mean_ok'])
        self.assertTrue(run['friction']['exceed_ok'])
        self.assertFalse(run['cogging']['min_ok'])
        self.assertTrue(run['cogging']['max_ok'])
        self.assertFalse(assess([pair(-1, -2, 2.01)])['runs'][0]['cogging']['max_ok'])

    def test_invalid_missing_or_nonfinite_values_do_not_count_as_zero_or_pass(self):
        rows = [pair(-2, 50, -50, '数据无效'), pair(-3, 'nan', None), pair(-4, 2, float('inf'))]
        result = assess(rows)
        run = result['runs'][0]
        self.assertTrue(run['friction']['passed'])
        self.assertEqual((run['friction']['valid_points'], run['friction']['grid_points']), (1, 3))
        self.assertIsNone(run['cogging']['passed'])
        self.assertIsNone(result['passed'])
        self.assertIsNone(assess([pair(-2, 0)], end_mm=-8)['passed'])
        json.dumps(result, allow_nan=False)

    def test_sweep_grades_each_pass_and_never_fills_a_missing_speed_from_history(self):
        plan = [dict(requested_mm_s=s, actual_mm_s=s) for s in (.5, 1, 3)]
        result = dict(speed_sweep=dict(run_id='new', runs=plan), force=dict(pairs=[pair(-2, 10)]))
        runs = [dict(spec, sweep_id='new', pairs=[pair(-2, 1)]) for spec in plan]
        runs[2].update(sweep_id='old')
        check = experiment_force_assessment(SMALL, result, CATEGORY['hall'], runs)
        self.assertEqual([r['passed'] for r in check['runs']], [True, True, None])
        self.assertIsNone(check['passed'])
        runs[2].update(sweep_id='new', pairs=[pair(-2, 10)])
        check = experiment_force_assessment(SMALL, result, CATEGORY['hall'], runs)
        self.assertEqual([r['passed'] for r in check['runs']], [True, True, False])
        self.assertFalse(check['passed'])

    def test_single_capture_uses_its_saved_pairs_and_names_reference_curve(self):
        force = dict(pairs=[pair(-1, 10)], raw_pairs=[pair(-1, 2)], alignment={'status': 'unreliable'})
        runs = [dict(source='历史/其他记录', requested_mm_s=3, pairs=[pair(-1, 20)])]
        check = experiment_force_assessment(SMALL, {'force': force}, CATEGORY['hall'], runs)
        self.assertTrue(check['passed'])
        self.assertIn('原始位置', check['runs'][0]['basis'])
        runs.append(dict(source=CATEGORY['hall'], requested_mm_s=1, pairs=[pair(-1, 20)],
                         raw_pairs=[pair(-1, 2)], alignment={'status': 'applied'}))
        check = experiment_force_assessment(SMALL, {'force': force}, CATEGORY['hall'], runs)
        self.assertTrue(check['passed'])
        self.assertEqual(check['runs'][0]['requested_mm_s'], 1)

    def test_report_failure_keeps_completed_state_and_allows_next_task_and_retest(self):
        with tempfile.TemporaryDirectory() as directory:
            workpiece = Workpiece(directory, dict(SMALL, motor_id=4))
            workpiece.start('hall')
            job = SimpleNamespace(task='hall', state='completed', error='',
                                  result=dict(quality_valid=True, force=dict(pairs=[pair(-2, -4, -4)])))
            workpiece.complete(job)
            workpiece.select_recipe(dict(SMALL))
            workpiece.write_html()
            summary = workpiece.folder/SUMMARY_DIR/'汇总.json'
            hall = json.loads(summary.read_text(encoding='utf-8'))['measurements']['hall']
            self.assertEqual((hall['state'], hall['quality_valid']), ('completed', True))
            self.assertEqual(hall['parameters']['force_acceptance']['model'], 'F4')
            self.assertFalse(hall['parameters']['force_acceptance']['passed'])
            self.assertNotIn('force_acceptance', job.result)
            self.assertIn('实验 1 齿槽力与摩擦力判定 · F4', workpiece.report_path().read_text(encoding='utf-8'))
            self.assertTrue(workpiece.start('elec_alignment').is_dir())
            self.assertTrue(workpiece.start('hall').is_dir())
            hall = json.loads(summary.read_text(encoding='utf-8'))['measurements']['hall']
            self.assertEqual(hall['state'], 'running')
            self.assertNotIn('force_acceptance', hall['parameters'])
            self.assertNotIn('id="experiment-1-force-acceptance"', workpiece.report_path().read_text(encoding='utf-8'))
