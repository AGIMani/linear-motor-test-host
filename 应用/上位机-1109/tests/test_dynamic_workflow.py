"""Offline integration checks for the continuous production measurement."""
import copy
from contextlib import nullcontext
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch, MagicMock

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]

from prod_config import DEFAULTS
from prod_recipes import make_recipe, production_config
from prod_workflow import RealMeasurements, SimMeasurements, TestJob, Cancelled, combined_result, force_result
from prod_hall_preview import live_preview
from prod_calibration import read_csv
from prod_continue import _hall_resume

MODE = 'continuous_position_trigger'


class ContinuousWorkflowTests(unittest.TestCase):
    def config(self):
        return copy.deepcopy(DEFAULTS)

    def test_continuous_speed_is_independent_and_grid_fixed(self):
        config = self.config()
        config['production'] = {'hall_step_mm': .15, 'dynamic_force_speed_mm_s': 1.5}
        recipe = make_recipe(config, 'large', 3, 'offline', 19.)
        self.assertEqual(recipe['settings']['hall_step_mm'], .3)
        self.assertEqual(recipe['settings']['dynamic_force_speed_mm_s'], 1.5)
        self.assertEqual(config['bench']['move_speed_mm_s'], 6.)
        self.assertEqual(production_config({})['dynamic_force_speed_mm_s'], 1.)
        for speed in (0., -1., float('nan'), 61.):
            config['production']['dynamic_force_speed_mm_s'] = speed
            with self.subTest(speed=speed), self.assertRaises(ValueError):
                make_recipe(config, 'large', 3, 'offline', 19.)

    def test_live_continuous_path_opts_in_and_records_persistent_speed_adjustment(self):
        from bench_stepper import Mechanics
        from bench_hall_position import source_profile
        config = self.config()
        recipe = make_recipe(config, 'large', 3, 'speed-offline', 19.)
        mechanics = Mechanics(**config['bench']['mechanics'])
        profile = source_profile(3, False)
        adjustment = dict(before={301:100,302:100}, after={301:17,302:17},
                          changed=True,persistent=True)
        bench = MagicMock(reference_mm=100., axis_sign=1)
        bench.mechanics.return_value = mechanics
        bench.prepare_motion.return_value = (mechanics,1.02)
        bench.last_start_stop_adjustment = adjustment
        can = MagicMock()
        bench.position_datum = dict(node=3, reference_mm=100., axis_sign=1, datum=0x4C550001, zero_rad=0.)
        can.position_info.return_value = dict(datum=0x4C550001, zero_rad=0.)
        can.read_hall_parameters.return_value = ([profile.sin_offset,profile.cos_offset,
                                                   profile.sin_amplitude,profile.cos_amplitude],1)
        can.hall_history.return_value = [object()]
        engine = RealMeasurements(config,bench,can)
        capture = MagicMock(state='completed',force_rows=[])
        with tempfile.TemporaryDirectory() as name:
            job = TestJob(engine,'hall',recipe,Path(name),lambda *event:None,fixed_hall_speed=True)
            with patch.object(engine,'_move') as move, patch('bench_hall_position.SourceHallPosition'), \
                 patch('prod_motion_origin.motion_origin',return_value={'motor_pulse':0}), \
                 patch('bench_travel.stable_scale',return_value=SimpleNamespace(value=0.,reference_mm=100.,coordinate_sign=1)), \
                 patch('prod_dynamic_capture.DynamicCombinedCapture',return_value=capture) as factory, \
                 patch('prod_dynamic_sampling.measure_capacity',side_effect=[
                     {'maximum_speed_mm_s':4.18}, {'maximum_speed_mm_s':.9}, {'maximum_speed_mm_s':4.18}]), \
                 patch('prod_dynamic_sampling.save_report'), \
                 patch('bench_force_response.capture_force_response',side_effect=lambda *args,**kwargs:
                       nullcontext(dict(filter_active=25,rate_raw=640,status='active'))) as response_check, \
                 patch('prod_workflow.combined_result',return_value={'offline':True}):
                engine._hall(job)
                bench.prepare_motion.assert_called_once_with(1.,allow_lower_start_stop=True)
                move.reset_mock(); bench.prepare_motion.reset_mock()
                with self.assertRaisesRegex(ValueError, '采样'):
                    engine._hall(job)
                move.assert_not_called()
                bench.prepare_motion.assert_not_called()
                recipe['settings']['dynamic_force_speed_mm_s'] = 10.
                manual = TestJob(engine,'hall',recipe,Path(name),lambda *event:None)
                bench.prepare_motion.return_value = (mechanics,mechanics.speed(10.)[1])
                engine._hall(manual)
                move.assert_called_once()
                bench.prepare_motion.assert_called_once_with(10.,allow_lower_start_stop=True)
                self.assertEqual(capture.execute.call_count,2)
                self.assertEqual(response_check.call_count,3)
                self.assertIs(response_check.call_args.args[0],bench.service)
            saved = factory.call_args.args[2]
            self.assertEqual(saved['start_stop_adjustment'],adjustment)
            self.assertIsNot(saved['start_stop_adjustment'],adjustment)
            self.assertEqual(saved['speed_mm_s'],10.)
            self.assertAlmostEqual(saved['actual_speed_mm_s'],10.02)
            self.assertAlmostEqual(saved['nominal_trigger_period_s'],.3/10.02)
            self.assertEqual(saved['sampling_capacity'],{'maximum_speed_mm_s':4.18})
            self.assertEqual(saved['force_response'],dict(version=1,filter=25,rate_raw=640,
                timestamp_policy='continuous_wire_midpoint_v1'))

    @staticmethod
    def delayed_force_rows(count=7):
        rows=[]
        grid=[round(i*.3,9) for i in range(1,count+1)]
        for direction, targets, sign in (('outbound',grid,1),('return',grid[::-1],-1)):
            for target in targets:
                position=target+sign*.05
                rows.append(dict(point_index=len(rows)+1,cycle=1,direction=direction,
                    target_stroke_mm=target,position_mm=position,force_N=2*position+sign*.8,
                    force_samples=1,valid_pair=True,acquisition_mode=MODE,step_mm=.3))
        return rows

    def test_normal_unshared_boundary_is_excluded_without_claiming_full_range(self):
        # Use enough common positions to qualify the automatic spatial alignment.
        result=force_result(self.delayed_force_rows(21),expected=21)
        self.assertTrue(result['quality_valid'])
        self.assertEqual(result['boundary_excluded_points'],2)
        self.assertEqual(result['effective_range_mm'],[.6,6.])
        self.assertEqual(result['counts']['paired'],19)
        self.assertAlmostEqual(result['friction_mean_abs_N'],.8)
        self.assertIn('不外推',result['notes'][0])
        self.assertFalse(any('需复测' in note for note in result['notes']))

    def test_internal_missed_point_is_not_treated_as_normal_boundary(self):
        rows=self.delayed_force_rows()
        rows[2].update(valid_pair=False,error_reason='missed trigger')
        result=force_result(rows,expected=7)
        self.assertFalse(result['quality_valid'])
        self.assertEqual(result['boundary_excluded_points'],2)
        self.assertTrue(any('需复测' in note for note in result['notes']))
        pair=next(row for row in result['pairs'] if row['target_stroke_mm']==.9)
        self.assertEqual(pair['friction_force_N'],'')
        self.assertIn('missed trigger',pair['note'])
        self.assertFalse(force_result(self.delayed_force_rows(),expected=8)['quality_valid'])

    def test_resume_still_requires_live_connection_before_motion(self):
        engine = RealMeasurements({}, SimpleNamespace(running=False), None)
        job = SimpleNamespace(task='hall', resume=True, retryable=True)
        with self.assertRaisesRegex(RuntimeError, '连接台架'):
            engine.measure(job)
        self.assertFalse(job.retryable)

    def test_invalid_force_marker_reaches_pairing_preview(self):
        rows = [dict(point_index=1, force=dict(acquisition_mode=MODE, cycle=1,
                    direction='outbound', target_stroke_mm=.6, position_mm='',
                    force_N='', valid_pair=False, error_reason='missed'))]
        with patch('prod_hall_preview.roundtrip_pairs', return_value=[]) as pairing:
            preview = live_preview(rows)
        self.assertEqual(len(pairing.call_args.args[0]), 1)
        self.assertFalse(pairing.call_args.args[0][0]['valid_pair'])
        self.assertFalse(preview['force_series'][0]['points'])

    def test_missing_hall_files_preserve_completed_force_result(self):
        rows = [dict(point_index=i, acquisition_mode=MODE, step_mm=.3, cycle=1,
                     direction=direction, target_stroke_mm=x, position_mm=x,
                     force_N=1.+sign*2., force_samples=1, valid_pair=True)
                for i,(direction,sign,x) in enumerate((('outbound',1,.3),('outbound',1,.6),
                                                       ('return',-1,.6),('return',-1,.3)),1)]
        with tempfile.TemporaryDirectory() as folder:
            with patch('prod_workflow.analyze_capture', side_effect=FileNotFoundError('no Hall frames')):
                sparse = combined_result(Path(folder), {}, rows, 2, .03)
                result = combined_result(Path(folder), {}, self.delayed_force_rows(21), 21, .03)
        self.assertEqual(sparse['force']['counts']['paired'], 2)
        self.assertFalse(sparse['force']['quality_valid'])
        self.assertFalse(result['hall_fitted'])
        self.assertTrue(result['force']['quality_valid'])
        self.assertEqual(result['force']['counts']['paired'], 19)
        self.assertIn('no Hall frames', result['summary'])

    def test_cancel_preserves_single_sample_and_resumes_without_duplicate(self):
        with tempfile.TemporaryDirectory() as name:
            config = self.config()
            recipe = make_recipe(config, 'large', 3, 'continuous-cancel', 19.)
            folder = Path(name)
            engine = SimMeasurements(config, delay=0)
            def emit(event, payload):
                if event == 'point':
                    job.cancel.set()
            job = TestJob(engine, 'hall', recipe, folder, emit)
            with self.assertRaises(Cancelled):
                engine.measure(job)
            raw = folder/'原始数据'
            self.assertEqual(len(read_csv(raw/'force_points.csv')), 1)
            self.assertEqual(len(read_csv(raw/'point_hall_samples.csv')), 1)
            self.assertEqual(json.loads((raw/'result.json').read_text(encoding='utf-8'))['state'], 'stopped')
            before = (raw/'force_points.csv').read_bytes()
            job = TestJob(engine, 'hall', recipe, folder, lambda *_:None, resume=True)
            result = engine.measure(job)
            self.assertEqual(len(read_csv(raw/'force_points.csv')), 126)
            self.assertEqual((raw/'previous_capture/segment_1/force_points.csv').read_bytes(), before)
            self.assertEqual(result['force']['counts']['paired'], 63)

    def test_positive_and_negative_simulations_single_samples_and_results(self):
        for end in (19., -19.):
            with self.subTest(end=end), tempfile.TemporaryDirectory() as name:
                config = self.config()
                recipe = make_recipe(config, 'large', 3, 'continuous-sim', end)
                folder = Path(name)
                events = []
                engine = SimMeasurements(config, delay=0)
                job = TestJob(engine, 'hall', recipe, folder, lambda *event:events.append(event))
                result = engine.measure(job)
                raw = folder/'原始数据'
                points = read_csv(raw/'hall_step_points.csv')
                forces = read_csv(raw/'force_points.csv')
                frames = read_csv(raw/'point_hall_samples.csv')
                self.assertEqual(len(points), 126)
                self.assertEqual(len(frames), len(points))
                self.assertEqual(len(forces), len(points))
                self.assertTrue(all(int(row['hall_count']) == 1 for row in points))
                self.assertTrue(all(int(row['force_samples']) == 1 for row in forces))
                self.assertTrue(all(row['stationary'] == 'False' for row in forces))
                self.assertTrue(all(row['acquisition_mode'] == MODE for row in forces))
                self.assertEqual(len({row['force_seq'] for row in forces}), len(forces))
                self.assertTrue(all(0 < abs(float(row['target_mm'])) < abs(end) for row in points))
                outbound = [float(row['target_mm']) for row in points if row['direction'] == 'outbound']
                returning = [float(row['target_mm']) for row in points if row['direction'] == 'return']
                self.assertEqual(outbound, list(reversed(returning)))
                self.assertAlmostEqual(abs(outbound[1]-outbound[0]), .3)
                self.assertEqual(engine.position, 0.)
                self.assertFalse(job.retryable)
                self.assertEqual(result['acquisition_mode'], MODE)
                self.assertEqual(result['force']['counts']['paired'], 63)
                self.assertAlmostEqual(result['force']['friction_mean_abs_N'], .8)
                self.assertTrue(result['hall_fitted'], result['summary'])
                self.assertNotIn('preview_error', next(event[1]['row'] for event in events if event[0] == 'point'))
                saved = json.loads((raw/'config.json').read_text(encoding='utf-8'))
                self.assertEqual(saved['config']['acquisition_mode'], MODE)
                self.assertEqual(saved['config']['speed_mm_s'], 1.)
                self.assertAlmostEqual(saved['config']['actual_speed_mm_s'], 1.02)
                self.assertAlmostEqual(saved['config']['nominal_trigger_period_s'], .3/1.02)

    def test_simulated_job_exports_dynamic_labels_and_force_table(self):
        with tempfile.TemporaryDirectory() as name:
            config = self.config()
            recipe = make_recipe(config, 'large', 3, 'continuous-export', 19.)
            folder = Path(name)
            job = TestJob(SimMeasurements(config, delay=0), 'hall', recipe, folder, lambda *event:None)
            job.run()
            self.assertEqual(job.state, 'completed', job.error)
            result = json.loads((folder/'结果.json').read_text(encoding='utf-8'))
            self.assertEqual(result['acquisition_mode'], MODE)
            self.assertIn('即时', result['measurement_mode'])
            adc = json.loads((folder/'霍尔ADC重要参数.json').read_text(encoding='utf-8'))
            self.assertIn('连续采集单帧', adc['definition'])
            self.assertNotIn('停稳窗口', adc['definition'])
            self.assertEqual(len(read_csv(folder/'齿槽力_摩擦力.csv')), 63)
            self.assertIn('Sin原始counts', read_csv(folder/'霍尔两路原始ADC.csv')[0])
            self.assertFalse(any('图表生成失败' in note for note in result['notes']))


if __name__ == '__main__':
    unittest.main()
