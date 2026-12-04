"""Fault-injected real-data structure checks and sampling-capacity regressions."""
from collections import deque
import copy
from dataclasses import replace, asdict
import hashlib
import json
import math
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
from prod_config import DEFAULTS
from prod_recipes import make_recipe
from prod_workflow import SimMeasurements, TestJob, combined_result
from prod_calibration import analyze_capture, read_csv
from prod_report import csv_rows, save_json
from prod_dynamic_sampling import (capacity_report, available_speed, require_speed,
    measure_capacity, coverage, load_report, save_report, read_analysis_force_rows)
from prod_dynamic_speed import resolve_speed
from test_dynamic_capture import MECHANICS, scale
from bench_stepper import MotionBench
from bench_rs485 import Endpoint
import test_dynamic_force_bus as memory_bus


class ArchivedSpeedReviewTests(unittest.TestCase):
    def test_verified_speed_changes_only_motion_flags_and_stale_review_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            raw = folder/'原始数据'
            raw.mkdir()
            file = raw/'force_points.csv'
            row = dict(point_index='2', direction='return', position_mm='-3.07', force_N='6.21',
                       valid_pair='False', fresh_force='True', force_samples='1', cruise='False',
                       error_reason='磁栅实测速度偏离设定速度，非确认匀速段')
            csv_rows(file, [row])
            scale = raw/'raw_scale.csv'
            scale.write_bytes(b'seq,t,value')
            save_json(raw/'config.json', dict(config=dict(start_mm=0., end_mm=-6., actual_speed_mm_s=.48, speed_tolerance=.1)))
            self.assertEqual(read_analysis_force_rows(file), [row])
            review = dict(version=1, method='scale_position_regression_312.5ms',
                          recovered=[dict(point_index=2, scale_cruise_velocity_mm_s=.49)],
                          force_csv_sha256=hashlib.sha256(file.read_bytes()).hexdigest(),
                          raw_scale_sha256=hashlib.sha256(scale.read_bytes()).hexdigest())
            review_path = folder/'力测点速度复核.json'
            save_json(review_path, review)
            verified, = read_analysis_force_rows(file)
            self.assertEqual((verified['valid_pair'], verified['force_N'], verified['position_mm']),
                             ('True', row['force_N'], row['position_mm']))
            self.assertEqual(read_csv(file), [row])
            review['recovered'][0]['scale_cruise_velocity_mm_s'] = -.49
            save_json(review_path, review)
            with self.assertRaisesRegex(ValueError, '不符合条件'):
                read_analysis_force_rows(file)
            scale.write_bytes(b'changed')
            with self.assertRaisesRegex(ValueError, '不一致'):
                read_analysis_force_rows(file)


class HallGapsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix='hall_gaps_base_')
        cls.addClassCleanup(cls.temp.cleanup)
        cls.base = Path(cls.temp.name)
        config = copy.deepcopy(DEFAULTS)
        cls.recipe = make_recipe(config, 'large', 3, 'gaps-test', 19.)
        job = TestJob(SimMeasurements(config, delay=0), 'hall', cls.recipe, cls.base, lambda *_:None)
        with patch('prod_report.plot_result'):
            job.run()
        assert job.state == 'completed', job.error
        raw = cls.base/'原始数据'
        state = json.loads((raw/'result.json').read_text(encoding='utf-8'))
        state.update(processed_points=126, force_points=126, points=126)
        save_json(raw/'result.json', state)
        forces = read_csv(raw/'force_points.csv')
        for row in forces:
            row.setdefault('hall_error', '')
        csv_rows(raw/'force_points.csv', forces)

    def setUp(self):
        temp = tempfile.TemporaryDirectory(prefix='hall_gaps_')
        self.addCleanup(temp.cleanup)
        self.raw = Path(temp.name)/'raw'
        shutil.copytree(self.base/'原始数据', self.raw)

    def fit(self):
        return analyze_capture(self.raw, 'hall', self.recipe['settings'])

    def remove(self, ids, explicit=True):
        for name in ('hall_step_points', 'point_hall_samples'):
            rows = read_csv(self.raw/(name+'.csv'))
            csv_rows(self.raw/(name+'.csv'), [r for r in rows if int(r['point_index']) not in ids])
        if explicit:
            forces = read_csv(self.raw/'force_points.csv')
            for row in forces:
                if int(row['point_index']) in ids:
                    row['hall_error'] = '该测点未取得独立即时力值，不补填霍尔测点'
                    row['error_reason'] = '上一测点力查询尚未结束'
                    row['valid_pair'] = 'False'
            csv_rows(self.raw/'force_points.csv', forces)
        state = json.loads((self.raw/'result.json').read_text(encoding='utf-8'))
        state['points'] = 126-len(ids)
        save_json(self.raw/'result.json', state)

    def test_complete_and_explicit_gaps_fit_real_remaining_points_without_filling(self):
        complete = self.fit()
        self.assertTrue(complete['hall_capture_complete'])
        self.remove({25, 79})
        before = {p.name:p.read_bytes() for p in self.raw.iterdir() if p.is_file()}
        result = self.fit()
        self.assertEqual(result['hall_missing_count'], 2)
        self.assertEqual(result['hall_recorded_points'], 124)
        self.assertEqual(result['series']['position_mm'], complete['series']['position_mm'])
        self.assertGreater(len(result['series']['position_mm']), result['hall_recorded_points'])
        self.assertFalse(result['quality_valid'])
        self.assertEqual([p['point_index'] for p in result['hall_missing_points']], [25, 79])
        self.assertEqual(before, {p.name:p.read_bytes() for p in self.raw.iterdir() if p.is_file()})

    def test_silent_csv_loss_is_not_accepted_as_recorded_missing_sample(self):
        self.remove({25}, explicit=False)
        with self.assertRaisesRegex(ValueError, '没有明确'):
            self.fit()

    def test_truncated_force_ledger_and_corrupt_targets_are_rejected(self):
        self.remove({25})
        rows = read_csv(self.raw/'force_points.csv')
        csv_rows(self.raw/'force_points.csv', rows[:-1])
        with self.assertRaisesRegex(ValueError, '完整'):
            self.fit()
        rows[50]['target_stroke_mm'] = '0.123'
        csv_rows(self.raw/'force_points.csv', rows)
        with self.assertRaisesRegex(ValueError, '计划'):
            self.fit()

    def test_few_points_and_interruption_cannot_claim_valid_hall_fit(self):
        self.remove(set(range(8, 60)))
        result = self.fit()
        self.assertEqual(result['hall_missing_count'], 52)
        self.assertFalse(result['quality_valid'])
        state = json.loads((self.raw/'result.json').read_text(encoding='utf-8'))
        state['state'] = 'stopped'
        save_json(self.raw/'result.json', state)
        with self.assertRaisesRegex(ValueError, '未完整完成'):
            self.fit()

    def test_sparse_force_does_not_block_hall_math_but_fails_sampling_coverage(self):
        self.remove({25, 79})
        forces = read_csv(self.raw/'force_points.csv')
        for row in forces[10:50]:
            row['valid_pair'] = 'False'
            row['error_reason'] = '读取超过下一测点'
        result = combined_result(self.raw, self.recipe['settings'], forces, 63, .05)
        self.assertTrue(result['hall_fitted'])
        self.assertFalse(result['sampling_coverage']['sufficient'])
        self.assertIn('数据不足', result['summary'])
        self.assertFalse(result['quality_valid'])


class CapacityTests(unittest.TestCase):
    def setUp(self):
        self.endpoints = copy.deepcopy(DEFAULTS['bench']['devices'])
        self.mechanics = asdict(MECHANICS)

    def report(self):
        return capacity_report(self.endpoints, [.034]*20, [.018]*20, [.024]*20, 'offline fixture')

    def test_speed_range_accounts_for_position_latency_and_reserves_double_time(self):
        report = self.report()
        maximum = available_speed(self.mechanics, self.endpoints, report)
        self.assertAlmostEqual(maximum, 3.54)
        for speed in (.06, 1., 3., maximum):
            selected = resolve_speed(speed, self.mechanics)
            require_speed(selected, maximum)
            self.assertGreaterEqual(selected['trigger_interval_s'], 2*(.024+.018))
        for speed in (3.6, 5., 10., 60.):
            with self.assertRaisesRegex(ValueError, '采样'):
                require_speed(resolve_speed(speed, self.mechanics), maximum)

    def test_slow_measurement_decreases_range_and_bad_timing_is_rejected(self):
        report = capacity_report(self.endpoints, [.16]*20, [.08]*20, [.06]*20, 'slow')
        self.assertLess(available_speed(self.mechanics, self.endpoints, report), 1.)
        for timing in ([.01]*4, [float('nan')]*20, [0.]*20):
            with self.assertRaises(ValueError):
                capacity_report(self.endpoints, timing, [.01]*20, [.01]*20, 'bad')

    def test_cached_capacity_matches_endpoint_identity_and_format(self):
        with tempfile.TemporaryDirectory() as name:
            path = Path(name)/'report.json'
            save_report(self.report(), path)
            self.assertIsNotNone(load_report(self.endpoints, path))
            for key, value in [('baud',115200), ('port','OTHER'), ('address',12), ('period_s',.1)]:
                other = copy.deepcopy(self.endpoints)
                other[0][key] = value  # choose force below if default order changes
                for e in other:
                    if e['role'] == 'force': e[key] = value
                self.assertIsNone(load_report(other, path))

    def test_preflight_uses_existing_serial_owners_and_cleans_trigger_on_cancel(self):
        fixture = memory_bus.DynamicForceBusTests()
        fixture.setUp()
        self.addCleanup(fixture.tearDown)
        bench = fixture.bench
        original = bench._exchange
        functions = []
        def exchange(port, endpoint, request, read_count=None):
            functions.append(request[1])
            return original(port, endpoint, request, read_count)
        with patch.object(bench, '_exchange', side_effect=exchange):
            report = measure_capacity(bench, lambda:None, count=32)
        self.assertEqual(report['force_reads'], 32)
        self.assertTrue(functions and all(value == 3 for value in functions))
        self.assertIsNone(bench._position_trigger)
        calls = [0]
        def cancel():
            calls[0] += 1
            if calls[0] > 2: raise RuntimeError('cancelled')
        with self.assertRaisesRegex(RuntimeError, 'cancelled'):
            measure_capacity(bench, cancel)
        self.assertIsNone(bench._position_trigger)


class FeedbackWindowTests(unittest.TestCase):
    def test_bounded_history_preserves_rejected_readings_and_metadata(self):
        endpoints = [Endpoint('scale','S',19200,2), Endpoint('force','F',19200,3),
                     Endpoint('stepper','M',19200,1,status_register=108)]
        bench = MotionBench(endpoints)
        history = deque([scale(i*.01, i, 100+i*.01) for i in range(20000)], maxlen=20000)
        history[-2] = replace(history[-2], accepted=False, rejection_reason='jump')
        bench.histories['scale'] = history
        expected = [s for s in history if 299.90 <= s.t <= 299.99]
        self.assertEqual(bench.raw_readings_window('scale',299.90,299.99), expected)
        self.assertFalse(bench.raw_readings_window('scale',299.90)[-2].accepted)
        self.assertIn('force_zero', bench.metadata())
        self.assertTrue(bench.metadata()['position_trigger_transport']['force_unit_verified_every_read'])


class RealSpeedUITests(unittest.TestCase):
    def test_real_ui_accepts_ten_mm_s_without_using_a_cached_sampling_limit(self):
        import test_sequence_power_consent as ui_fixture
        fixture = ui_fixture.SequencePowerConsentTests()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        app = fixture.app
        original = copy.deepcopy(app.config_data)
        with patch.object(app, 'simulate', False), \
             patch('prod_dynamic_sampling.load_report', side_effect=AssertionError('unexpected cached limit')), \
             patch('prod_dynamic_speed_ui.save_config') as save:
            app.dynamic_speed_var.set('10')
            self.assertIn('待应用', app.dynamic_speed_preview.get())
            app.dynamic_speed_apply.invoke()
            self.assertEqual(app.recipe()['settings']['dynamic_force_speed_mm_s'], 10.)
            self.assertIn('已应用 · 指令 10.02 mm/s', app.dynamic_speed_preview.get())
            self.assertNotIn('采样上限', app.dynamic_speed_preview.get())
            labels = [str(w.cget('text')) for w in app.dynamic_speed_row.winfo_children()
                      if w.winfo_class() == 'TLabel']
            self.assertFalse(any('可调范围' in label for label in labels))
            original['production']['dynamic_force_speed_mm_s'] = 10.
            self.assertEqual(app.config_data, original)
            save.assert_not_called()

    def test_incomplete_dynamic_result_cannot_advance_automatic_sequence(self):
        from prod_sequence import result_ready
        with tempfile.TemporaryDirectory() as folder:
            ready, message = result_ready('hall', {'sampling_coverage':{'sufficient':False}}, folder)
            self.assertFalse(ready)
            self.assertIn('数据不足', message)


if __name__ == '__main__':
    unittest.main()
