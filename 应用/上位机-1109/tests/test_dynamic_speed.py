"""Speed quantization, single-speed UI selection, acquisition and checkpoint compatibility."""
import copy
import json
import math
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
from bench_stepper import Mechanics
from prod_config import DEFAULTS
from prod_dynamic_speed import resolve_speed, speed_limits, position_timeout_s, reference_text
from prod_recipes import make_recipe
from prod_force_speed_comparison import collect_runs, RELATIVE_PNG, ZERO_COLOR
import test_sequence_power_consent as ui_fixture


class SpeedSettingsTests(unittest.TestCase):
    def test_manual_bounds_and_same_quantization_as_driver(self):
        mechanics = DEFAULTS['bench']['mechanics']
        limits = speed_limits(mechanics)
        self.assertEqual(limits['minimum_mm_s'], .06)
        self.assertEqual(limits['maximum_mm_s'], 60.)
        self.assertEqual(limits['driver_maximum_mm_s'], 300.)
        for value in (.06, .12, .3, .5, 1., 2., 3., 6., 12., 60.):
            with self.subTest(value=value):
                selected = resolve_speed(value, mechanics)
                raw, actual = Mechanics(**mechanics).speed(value)
                self.assertEqual((selected['register'], selected['actual_mm_s']), (raw, actual))
                self.assertAlmostEqual(selected['required_reads_per_s'], actual/.3)
                self.assertAlmostEqual(selected['trigger_interval_s']*actual, .3)
        self.assertEqual(resolve_speed(1., mechanics)['actual_mm_s'], 1.02)

    def test_invalid_and_out_of_range_values_are_rejected_in_ui_and_recipe(self):
        for value in ('', 'x', True, 0., -.1, .05, 60.01, math.nan, math.inf):
            with self.subTest(value=value), self.assertRaises(ValueError):
                resolve_speed(value, DEFAULTS['bench']['mechanics'])
        for value in (.05, 60.01, math.nan):
            config = copy.deepcopy(DEFAULTS)
            config['production'] = {'dynamic_force_speed_mm_s':value}
            with self.subTest(recipe_value=value), self.assertRaises(ValueError):
                make_recipe(config, 'large', 3, 'speed-validation', -19.)

    def test_limits_follow_actual_mechanics_and_reference_distinguishes_sampling(self):
        mechanics = dict(DEFAULTS['bench']['mechanics'], mm_per_rev=2., maximum_speed_mm_s=10.01)
        limits = speed_limits(mechanics)
        self.assertEqual(limits['minimum_mm_s'], .02)
        self.assertAlmostEqual(limits['maximum_mm_s'], 10.)
        self.assertEqual(limits['driver_maximum_mm_s'], 100.)
        text = reference_text(DEFAULTS['bench']['mechanics'])
        for phrase in ('0.06～60', '0.06～300', '0.3', '3 mm/s', '1.25 kHz', '未回读', '通信', '滤波'):
            self.assertIn(phrase, text)

    def test_slow_motion_timeout_covers_full_leg_and_bounded_corrections(self):
        slow = position_timeout_s(-16.95, .06, 120.)
        self.assertGreater(slow, (16.95+2.)/.06)
        self.assertEqual(position_timeout_s(-16.95, 1.02, 120.), 120.)
        self.assertEqual(position_timeout_s(-16.95, 60., 120.), 120.)


class SpeedUITests(unittest.TestCase):
    def setUp(self):
        self.fixture = ui_fixture.SequencePowerConsentTests()
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.app = self.fixture.app
        self.assertEqual(float(self.app.dynamic_speed_var.get()), 1.)
        self.assertEqual(self.app.recipe()['settings']['dynamic_force_speed_mm_s'], 1.)
        self.finished = self.fixture.stack.enter_context(patch.object(
            self.app, '_sequence_job_finished', wraps=self.app._sequence_job_finished))

    def test_apply_changes_only_this_speed_and_preserves_setup_and_consent(self):
        app = self.app
        before = copy.deepcopy(app.config_data)
        app.sequence_power.set(True)
        app.engine.force_zero_offset_N = 5.
        app.dynamic_speed_var.set('2')
        self.assertIn('待应用', app.dynamic_speed_preview.get())
        self.assertEqual(app.recipe()['settings']['dynamic_force_speed_mm_s'], 1.)
        app.dynamic_speed_apply.invoke()
        self.assertEqual(app.recipe()['settings']['dynamic_force_speed_mm_s'], 2.)
        self.assertIn('1.98 mm/s', app.dynamic_speed_preview.get())
        self.assertIn('设定 2 mm/s', app.views['hall']['recipe'].get())
        self.assertTrue(app.zero_ready)
        self.assertTrue(app.workpiece_ready.get())
        self.assertTrue(app.sequence_power.get())
        self.assertEqual(app.engine.force_zero_offset_N, 5.)
        expected = copy.deepcopy(before)
        expected.setdefault('production', {})['dynamic_force_speed_mm_s'] = 2.
        self.assertEqual(app.config_data, expected)

    def test_speed_beyond_wire_capacity_has_visible_sampling_warning(self):
        self.app.dynamic_speed_var.set('30')
        self.assertIn('无法每 0.3 mm 完整采样', self.app.dynamic_speed_preview.get())
        self.assertIn('11.25', self.app.dynamic_speed_preview.get())
        self.assertEqual(str(self.app.dynamic_speed_preview_label.cget('foreground')), '#b3261e')
        self.assertEqual(self.app.recipe()['settings']['dynamic_force_speed_mm_s'], 1.)
        self.assertTrue(self.app.apply_dynamic_speed())
        self.assertEqual(self.app.recipe()['settings']['dynamic_force_speed_mm_s'], 30.)
        self.app.dynamic_speed_var.set('5')
        self.assertNotIn('无法每 0.3 mm', self.app.dynamic_speed_preview.get())

    def test_invalid_or_running_changes_do_not_save_or_change_applied_speed(self):
        app = self.app
        before = copy.deepcopy(app.config_data)
        with patch('prod_dynamic_speed_ui.save_config') as save:
            for value in ('0', '.05', '61', 'nan', 'oops'):
                app.dynamic_speed_var.set(value)
                self.assertFalse(app.apply_dynamic_speed())
                self.assertEqual(app.config_data, before)
            app.dynamic_speed_var.set('2')
            app.sequence.start_single('hall')
            app._sequence_render()
            self.assertTrue(app.dynamic_speed_entry.instate(['disabled']))
            self.assertTrue(app.dynamic_speed_apply.instate(['disabled']))
            self.assertFalse(app.apply_dynamic_speed())
            self.assertEqual(app.config_data, before)
            app._sequence_cancel('test pause')
            self.assertFalse(app.dynamic_speed_entry.instate(['disabled']))
            save.assert_not_called()

    def test_preset_selection_applies_without_saving_a_startup_default(self):
        app = self.app
        with patch.object(app, 'simulate', False), patch('prod_dynamic_speed_ui.save_config') as save:
            self.assertTrue({'0.5', '1', '3'}.issubset(app.dynamic_speed_entry.cget('values')))
            app.dynamic_speed_entry.set('3')
            app.dynamic_speed_entry.event_generate('<<ComboboxSelected>>')
            self.assertEqual(app.recipe()['settings']['dynamic_force_speed_mm_s'], 3.)
            save.assert_not_called()

    def test_new_session_defaults_to_one_even_with_legacy_saved_speed(self):
        from prod_app import ProductionApp
        config = copy.deepcopy(self.app.config_data)
        config.setdefault('production', {})['dynamic_force_speed_mm_s'] = 3.
        with tempfile.TemporaryDirectory() as directory:
            fresh = ProductionApp(config=config, simulate=True, results=Path(directory))
            try:
                fresh.serial.set('speed-default')
                self.assertEqual(float(fresh.dynamic_speed_var.get()), 1.)
                self.assertEqual(fresh.recipe()['settings']['dynamic_force_speed_mm_s'], 1.)
            finally:
                for timer in fresh.tk.call('after', 'info'):
                    fresh.after_cancel(timer)
                fresh.destroy()

    def test_simulated_measurements_record_applied_speed_and_actual_instruction(self):
        app = self.app
        app.sequence_power.set(True)
        live_seen = []
        original_live = app.draw_live_hall
        def observe_live(rows):
            original_live(rows)
            live_seen.append({item.get('actual_speed_mm_s') for item in app.views['hall']['force_chart'].series})
        self.fixture.stack.enter_context(patch.object(app, 'draw_live_hall', side_effect=observe_live))
        expected_speeds = set()
        for value in (1., 2., .06, 1.01, 10.):
            with self.subTest(speed=value):
                live_seen.clear()
                app.dynamic_speed_var.set(str(value))
                app.sequence_remeasure_buttons['hall'].invoke()
                self.fixture.finish()
                record = app.session.data['measurements']['hall']
                folder = app.session.folder/record['folder']
                raw = json.loads((folder/'原始数据/config.json').read_text(encoding='utf8'))['config']
                actual = resolve_speed(value, app.config_data['bench']['mechanics'])['actual_mm_s']
                self.assertEqual(raw['speed_mm_s'], value)
                self.assertEqual(raw['cycles'], 1)
                self.assertNotIn('speed_sweep', record['result'])
                self.assertFalse((folder/'三档往返.json').exists())
                self.assertFalse((folder/'分速度测量').exists())
                self.assertEqual(raw['actual_speed_mm_s'], actual)
                self.assertAlmostEqual(raw['nominal_trigger_period_s'], .3/actual)
                job = self.finished.call_args.args[0]
                self.assertFalse(job.fixed_hall_speed)
                self.assertEqual(job.recipe['settings']['dynamic_force_speed_mm_s'], value)
                self.assertEqual(job.state, 'completed', job.error)
                self.assertFalse(any('图表生成失败' in note for note in job.result.get('notes', [])))
                retained = expected_speeds-{actual}
                if retained:
                    self.assertTrue(any(retained.issubset(seen) for seen in live_seen),
                                    'old speeds must remain visible while measuring the new speed')
                expected_speeds.add(actual)
                runs = collect_runs(app.session.folder, app.recipe(), True)
                self.assertEqual({r['actual_mm_s'] for r in runs}, expected_speeds)
                self.assertEqual(next(r for r in runs if r['actual_mm_s'] == actual)['requested_mm_s'], value)
                chart = app.views['hall']['force_chart']
                self.assertEqual({r['actual_speed_mm_s'] for r in chart.series}, expected_speeds)
                self.assertEqual(len([r for r in chart.series if r['name']]), 2*len(expected_speeds)+2)
                self.assertEqual([r['name'].split(' · ')[0] for r in chart.series[:2]],
                                 ['去程力（对齐后）', '回程力（对齐后）'])
                self.assertEqual({r['actual_speed_mm_s'] for r in chart.series[:2]}, {actual})
                self.assertTrue(chart.include_zero)
                self.assertEqual(chart.zero_color, ZERO_COLOR)
                exported = json.loads((app.session.folder/RELATIVE_PNG).with_suffix('.json').read_text(encoding='utf8'))
                self.assertEqual({r['actual_mm_s'] for r in exported['runs']}, expected_speeds)
        self.assertEqual(len(expected_speeds), 4, 'same quantized speed must replace its previous curve')
        self.assertEqual(len(app.session.data['measurement_history']), 4)
        html = app.session.report_path().read_text(encoding='utf8')
        self.assertIn('不同速度的齿槽力与摩擦力对比', html)
        self.assertIn('data:image/png;base64,', html)
        self.assertIn('速度对比数据', html)
        app._force_comparison_key = None
        self.assertEqual({r['actual_mm_s'] for r in app._force_speed_runs()}, expected_speeds)

    def test_resume_rejects_changed_speed_then_accepts_restored_speed(self):
        app = self.app
        app.sequence_power.set(True)
        calls = [0]
        wait = app.engine._wait
        def stop(job):
            calls[0] += 1
            if calls[0] == 9:
                job.cancel.set()
            return wait(job)
        # This deliberate interruption has the existing error/pause notice.
        with patch.object(app.engine, '_wait', side_effect=stop):
            app.remeasure_experiment('hall')
            deadline = time.monotonic()+10.
            while time.monotonic() < deadline:
                if app.sequence.phase in ('waiting', 'retry'):
                    app._sequence_tick()
                app._poll_impl(); self.fixture.cancel_timers()
                if app.sequence.phase == 'error' and not app.busy:
                    break
                time.sleep(.005)
        job = self.finished.call_args.args[0]
        self.assertEqual(job.state, 'stopped', job.error)
        folder = job.folder
        raw = folder/'原始数据/force_points.csv'
        original = raw.read_bytes()
        previous_count = self.finished.call_count
        app.dynamic_speed_var.set('2')
        self.assertTrue(app.apply_dynamic_speed())
        self.fixture.errors.reset_mock(); self.fixture.warnings.reset_mock()
        app.hall_resume_button.invoke()
        self.assertEqual(raw.read_bytes(), original)
        self.assertEqual(self.finished.call_count, previous_count)
        self.assertIn('无法继续', app.sequence_status.get())
        app.dynamic_speed_var.set('1')
        self.assertTrue(app.apply_dynamic_speed())
        self.fixture.errors.reset_mock(); self.fixture.warnings.reset_mock()
        app.hall_resume_button.invoke()
        self.fixture.finish()
        job = self.finished.call_args.args[0]
        self.assertEqual(job.folder, folder)
        self.assertEqual(job.state, 'completed', job.error)
        self.assertEqual((folder/'原始数据/previous_capture/segment_1/force_points.csv').read_bytes(), original)


if __name__ == '__main__':
    unittest.main()
