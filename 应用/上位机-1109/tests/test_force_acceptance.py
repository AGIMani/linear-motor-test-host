"""Interval/threshold boundaries and report-only behavior during a single-item retest."""
import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from prod_force_acceptance import experiment_force_assessment, force_acceptance_html
from prod_report import CATEGORY, SUMMARY_DIR, Workpiece


SMALL = dict(profile='small', motor_size='小电机', motor_id=1, serial='F1-record', start_mm=0, end_mm=-12.4)


def pair(x, friction, cogging=0, status='已配对'):
    return dict(target_stroke_mm=x, friction_force_N=friction, cogging_force_N=cogging, status=status)


def assess(rows, **recipe):
    return experiment_force_assessment(dict(SMALL, **recipe), {'force': {'pairs': rows}}, CATEGORY['hall'])


class ForceAcceptanceTests(unittest.TestCase):
    def test_model_uses_capture_size_and_node_together_even_if_serial_starts_with_f1(self):
        for profile, node, model, end, pa, ma, pb, mb, cend, limit in [
                ('small', 1, 'F1', 11, 2, 1.2, 3, 2, 9, 2), ('small', 2, 'F1', 11, 2, 1.2, 3, 2, 9, 2),
                ('medium', 2, 'F2', 12.5, 2.5, 1.6, 3, 2.5, 12.5, 3),
                ('medium', 5, 'F2', 12.5, 2.5, 1.6, 3, 2.5, 12.5, 3),
                ('large', 3, 'F3', 12.5, 5, 3.5, 5.5, 4, 12.5, 3.5),
                ('large', 6, 'F3', 12.5, 5, 3.5, 5.5, 4, 12.5, 3.5),
                ('small', 4, 'F1', 11, 2, 1.2, 3, 2, 9, 3)]:
            with self.subTest(profile=profile, node=node):
                result = assess([], profile=profile, motor_id=node)
                self.assertEqual(result['model'], model)
                self.assertEqual(result['limits'], dict(friction_start_mm=0, friction_end_mm=end,
                                     friction_peak_a_N=pa, friction_mean_a_N=ma,
                                     friction_peak_b_N=pb, friction_mean_b_N=mb,
                                     cogging_start_mm=1, cogging_end_mm=cend, cogging_limit_N=limit))
        self.assertEqual(assess([], profile=None, motor_id='4')['model'], 'F1')
        self.assertIsNone(assess([], profile='medium', motor_id=4)['passed'])

    def test_exact_endpoints_different_windows_and_signed_coordinates(self):
        result = assess([pair(0, -2, 90), pair(-.99, 2, 90), pair(-1, -3, -2), pair(-9, -2, 2),
                         pair(-11, 1, -90), pair(-11.01, 90, 90), pair(2, 90, 90)])
        run = result['runs'][0]
        self.assertTrue(result['passed'])
        self.assertEqual((run['friction']['valid_points'], run['friction']['mean_abs_N']), (5, 2))
        self.assertEqual(run['friction']['grade'], 'B')
        self.assertEqual((run['cogging']['valid_points'], run['cogging']['min_N'], run['cogging']['max_N']),
                         (2, -2, 2))
        positive = assess([pair(2, .5, 90), pair(3, -2, -2), pair(11, -1, 2), pair(13, 0, 90), pair(1, 90, 90)],
                          start_mm=2, end_mm=14.4)['runs'][0]
        self.assertEqual(positive['friction']['valid_points'], 4)
        self.assertEqual(positive['friction']['grade'], 'A')
        self.assertEqual(positive['cogging'], run['cogging'])
        self.assertTrue(positive['passed'])

    def test_node_4_has_f1_friction_and_keeps_its_own_cogging_limits(self):
        rows = [pair(0, -2, -20), pair(-1, -1, -3), pair(-9, 1, 3),
                pair(-11, -.5, 20), pair(-11.01, 20, 20)]
        check = assess(rows, motor_id=4)
        self.assertTrue(check['passed'])
        self.assertEqual(check['friction_grade'], 'A')
        self.assertEqual(check['runs'][0]['friction']['valid_points'], 4)
        self.assertEqual(check['runs'][0]['cogging']['valid_points'], 2)
        other = assess(rows)['runs'][0]
        self.assertEqual(other['friction'], check['runs'][0]['friction'])
        self.assertFalse(other['cogging']['passed'])
        self.assertFalse(assess([pair(-1, 2.01)], motor_id=4)['passed'])

    def test_all_models_grade_peak_and_mean_independently_without_rounding(self):
        for profile, node, end, a_peak, a_mean, b_peak, b_mean in [
                ('small', 1, 11, 2, 1.2, 3, 2), ('medium', 5, 12.5, 2.5, 1.6, 3, 2.5),
                ('large', 6, 12.5, 5, 3.5, 5.5, 4)]:
            recipe = dict(profile=profile, motor_id=node, end_mm=-end)
            for peak, expected in [(a_peak, 'A'), (math.nextafter(a_peak, math.inf), 'B'),
                                   (b_peak, 'B'), (math.nextafter(b_peak, math.inf), '不合格')]:
                with self.subTest(profile=profile, peak=peak):
                    # One outlier in 21 points at either endpoint must determine the peak grade.
                    for endpoint in (0, -end):
                        rows = [pair(-i/2, .5) for i in range(1, 21)]
                        rows.extend([pair(endpoint, -peak), pair(-end-.01, 90), pair(.01, 90)])
                        check = assess(rows, **recipe)
                        fr = check['runs'][0]['friction']
                        self.assertEqual((fr['peak_grade'], fr['mean_grade']), (expected, 'A'))
                        self.assertEqual(check['friction_grade'], expected)
                        self.assertEqual(check['passed'], expected != '不合格')
            for value, expected in [(a_mean, 'A'), (math.nextafter(a_mean, math.inf), 'B'),
                                    (b_mean, 'B'), (math.nextafter(b_mean, math.inf), '不合格')]:
                with self.subTest(profile=profile, mean=value):
                    check = assess([pair(0, value), pair(-1, -value), pair(-end, value)], **recipe)
                    fr = check['runs'][0]['friction']
                    self.assertEqual(fr['mean_abs_N'], value)
                    self.assertEqual(fr['mean_grade'], expected)
                    self.assertEqual(fr['grade'], expected)
                    self.assertEqual(check['passed'], expected != '不合格')

    def test_report_shows_grade_and_both_limits_with_no_percentage_allowance(self):
        check = assess([pair(0, -2.1), pair(-1, 0)])
        self.assertEqual(check['grade'], 'B')
        html = force_acceptance_html(check)
        for text in ('0～11 mm', '1～9 mm', 'A类 ≤ 2 N', 'B类 ≤ 3 N', 'A类 ≤ 1.2 N', 'B类 ≤ 2 N',
                     'A类（正常品）', 'B类（缺陷品）'):
            self.assertIn(text, html)
        self.assertNotIn('占比', html)
        self.assertNotIn('%', html)
        self.assertNotIn('max_exceed_percent', check)

    def test_cogging_can_fail_independently(self):
        check = assess([pair(-1, -1, -2.01)])
        run = check['runs'][0]
        self.assertEqual(check['friction_grade'], 'A')
        self.assertFalse(check['passed'])
        self.assertEqual(check['grade'], '不合格')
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
        for check in (assess([pair(-2, 0)], end_mm=-8), assess(rows[:2]), assess([])):
            self.assertIsNone(check['passed'])
            self.assertIsNone(check['friction_grade'])
            self.assertIsNone(check['runs'][0]['friction']['grade'])
        json.dumps(result, allow_nan=False)

    def test_sweep_grades_each_pass_and_never_fills_a_missing_speed_from_history(self):
        plan = [dict(requested_mm_s=s, actual_mm_s=s) for s in (.5, 1, 3)]
        result = dict(speed_sweep=dict(run_id='new', runs=plan), force=dict(pairs=[pair(-2, 10)]))
        runs = [dict(spec, sweep_id='new', pairs=[pair(-2, 1)]) for spec in plan]
        runs[2].update(sweep_id='old')
        check = experiment_force_assessment(SMALL, result, CATEGORY['hall'], runs)
        self.assertEqual([r['passed'] for r in check['runs']], [True, True, None])
        self.assertIsNone(check['passed'])
        self.assertIsNone(check['friction_grade'])
        runs[2].update(sweep_id='new', pairs=[pair(-2, 1.5)])
        check = experiment_force_assessment(SMALL, result, CATEGORY['hall'], runs)
        self.assertEqual(check['friction_grade'], 'B')
        self.assertEqual([r['friction']['grade'] for r in check['runs']], ['A', 'A', 'B'])
        runs[2].update(sweep_id='new', pairs=[pair(-2, 10)])
        check = experiment_force_assessment(SMALL, result, CATEGORY['hall'], runs)
        self.assertEqual([r['passed'] for r in check['runs']], [True, True, False])
        self.assertEqual(check['friction_grade'], '不合格')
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
            self.assertEqual(hall['parameters']['force_acceptance']['model'], 'F1')
            self.assertEqual(hall['parameters']['force_acceptance']['limits']['cogging_limit_N'], 3)
            self.assertEqual(hall['parameters']['force_acceptance']['friction_grade'], '不合格')
            self.assertFalse(hall['parameters']['force_acceptance']['passed'])
            self.assertNotIn('force_acceptance', job.result)
            self.assertIn('实验 1 齿槽力与摩擦力判定 · F1', workpiece.report_path().read_text(encoding='utf-8'))
            self.assertTrue(workpiece.start('elec_alignment').is_dir())
            self.assertTrue(workpiece.start('hall').is_dir())
            hall = json.loads(summary.read_text(encoding='utf-8'))['measurements']['hall']
            self.assertEqual(hall['state'], 'running')
            self.assertNotIn('force_acceptance', hall['parameters'])
            self.assertNotIn('id="experiment-1-force-acceptance"', workpiece.report_path().read_text(encoding='utf-8'))
