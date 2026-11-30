"""Button-only analysis, reversible views and hardware-free Tk integration."""
import copy
import csv
import hashlib
import json
from html import escape
from pathlib import Path
import sys
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]

import test_sequence_power_consent as ui_fixture
from test_force_alignment import rows
from prod_workflow import force_result
from prod_manual_force_alignment import calculate_manual_alignment
from prod_report import hall_report_run_token


class ManualForceAlignmentUITests(unittest.TestCase):
    def setUp(self):
        self.fixture = ui_fixture.SequencePowerConsentTests()
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.app = self.fixture.app
        self.app.positioning.connected = False
        self.app.sim_can_connected = False
        self.data = rows(.6)
        self.folder = self.app.results_root/'offline-capture'
        raw = self.folder/'原始数据'
        raw.mkdir(parents=True)
        with (raw/'force_points.csv').open('w', encoding='utf-8-sig', newline='') as handle:
            writer = csv.DictWriter(handle, fieldnames=list(self.data[0]))
            writer.writeheader()
            writer.writerows(self.data)
        (raw/'result.json').write_text(json.dumps(dict(state='completed')), encoding='utf-8')
        force = force_result(self.data)
        self.result = dict(force=force, summary=force['summary'], hall_quality_valid=True,
                           quality_valid=force['quality_valid'])
        (self.folder/'结果.json').write_text(json.dumps(self.result), encoding='utf-8')
        self.entry = dict(folder=self.folder, recipe=self.app.recipe(), result=self.result,
                          completed=True, state='completed', archived=False, round_folder=None)
        self.app.saved_result_views['hall'] = self.entry
        self.before = self.hash_originals()
        self.comparison = patch.object(self.app, '_force_speed_result_series', return_value=[])
        self.comparison_mock = self.comparison.start()
        self.addCleanup(self.comparison.stop)
        self.app._display_saved_result('hall', self.entry)
        self.app._sync_manual_force_controls()

    def hash_originals(self):
        return {str(p.relative_to(self.folder)):hashlib.sha256(p.read_bytes()).hexdigest()
                for p in self.folder.rglob('*') if p.is_file() and '手动对齐结果' not in p.parts}

    def finish_background(self):
        deadline = time.monotonic()+20
        while self.app.busy and time.monotonic() < deadline:
            self.app._poll_impl()
            self.fixture.cancel_timers()
            time.sleep(.005)
        self.assertFalse(self.app.busy, self.app.manual_force_status.get())
        self.fixture.errors.assert_not_called()

    def attach_active_compensation_report(self):
        recipe = self.entry['recipe']
        record = dict(state='completed', folder=self.folder.name, started='2026-11-20T09:43:41',
                      attempts=2, result=self.result)
        root = self.folder.parent
        report = root/'重要数据汇总'/'测试报告.html'
        report.parent.mkdir(exist_ok=True)
        token = escape(hall_report_run_token(record), quote=True)
        report.write_text(f'<meta name="hall-time-compensation-run" content="{token}">',
                          encoding='utf-8')
        self.app.session = SimpleNamespace(layout=2, folder=root, report_path=lambda:report,
            recipe_for=lambda task:recipe, data=dict(simulated=True, serial=recipe['serial'],
                                                     measurements=dict(hall=record)))
        self.entry['record'] = copy.deepcopy(record)
        self.app._sync_manual_force_controls()
        return report

    def test_compensation_report_opens_matching_generation_only(self):
        report = self.attach_active_compensation_report()
        button = self.app.time_compensation_report_button
        self.assertEqual(str(button['state']), 'normal')
        self.assertEqual(self.app.manual_force_align_button['text'], '重新对齐去回程力')
        with patch('prod_manual_force_alignment.webbrowser.open', return_value=True) as opened:
            button.invoke()
            opened.assert_called_once_with(report.resolve().as_uri()+'#time-compensation')
            opened.reset_mock()
            self.app._measurement_view_generation += 1
            self.app.open_time_compensation_report()
            opened.assert_not_called()
        with patch.object(self.app,'open_path') as normal:
            self.app.open_report()
            normal.assert_called_once_with(report)

    def test_different_workpiece_archive_old_report_and_replaced_attempt_are_disabled(self):
        report = self.attach_active_compensation_report()
        button = self.app.time_compensation_report_button
        def disabled():
            self.app._sync_manual_force_controls()
            self.assertEqual(str(button['state']), 'disabled')
            button.invoke()
            self.app.open_time_compensation_report()
        with patch('prod_manual_force_alignment.webbrowser.open') as opened:
            with patch.object(self.app,'recipe',return_value=dict(self.entry['recipe'],serial='OTHER')):
                disabled()
            with patch.dict(self.entry,{'archived':True}):
                disabled()
            with patch.dict(self.entry,{'folder':report.parent/'历史'/self.folder.name}):
                disabled()
            with patch.dict(self.entry['record'],{'attempts':1}):
                disabled()
            with patch.dict(self.app.session.data,{'simulated':False}):
                disabled()
            with patch.dict(self.app.session.data['measurements']['hall'],{'state':'running'}):
                disabled()
            report.write_text('<button id="force-align">旧报告</button>',encoding='utf-8')
            disabled()
            opened.assert_not_called()

    def test_default_reuses_official_spatial_pairs_without_refitting(self):
        old = copy.deepcopy(self.result)
        old['force'] = force_result(self.data, align=True)
        self.entry['result'] = old
        with patch('prod_force_alignment.auto_align_force', side_effect=AssertionError('must be explicit')):
            self.app._display_saved_result('hall', self.entry)
            shown = self.app._hall_result_for_display(old)
        self.assertEqual(shown['force']['alignment'], old['force']['alignment'])
        self.assertIsNone(self.app._manual_force_result)
        self.assertIn('各平移 50%', self.app.views['hall']['force_chart'].chart_title)
        self.assertEqual([s['name'].split(' · ')[0] for s in self.app.views['hall']['force_chart'].series][:2],
                         ['去程力（对齐后）', '回程力（对齐后）'])
        self.assertFalse((self.folder/'手动对齐结果').exists())
        self.assertEqual(self.hash_originals(), self.before)
        self.app.saved_result_views.clear()
        with patch.object(self.app, 'recipe', side_effect=ValueError('workpiece input is incomplete')):
            self.app.draw_result('hall', self.result)
        self.assertIn('各平移 50%', self.app.views['hall']['force_chart'].chart_title)

    def test_click_recalculates_once_per_click_from_raw_and_restore_preserves_files(self):
        from prod_force_alignment import auto_align_force
        self.comparison_mock.return_value = [dict(name='历史速度', color='#126bb0', points=[(0., 1.), (1., 2.)])]
        self.app.draw_result('hall', self.result)
        self.app.manual_force_restore_button.invoke()
        raw_curves = copy.deepcopy(self.app.views['hall']['force_chart'].series)
        self.comparison_mock.side_effect = AssertionError('manual view must not load speed comparisons')
        with patch('prod_force_alignment.auto_align_force', wraps=auto_align_force) as algorithm:
            self.app.manual_force_align_button.invoke()
            self.finish_background()
            first = copy.deepcopy(self.app._manual_force_result)
            self.assertEqual(algorithm.call_count, 1)
            self.assertAlmostEqual(first['force']['alignment']['shift_mm'], .6, delta=.015)
            self.assertNotEqual(self.app.views['hall']['force_chart'].series, raw_curves)
            self.assertIn('各平移 50%', self.app.views['hall']['force_chart'].chart_title)
            self.assertEqual(len(self.app.views['hall']['force_chart'].series), 4)
            self.assertNotIn('历史速度', [s['name'] for s in self.app.views['hall']['force_chart'].series])
            self.app.manual_force_align_button.invoke()
            self.finish_background()
            self.assertEqual(algorithm.call_count, 2)
            self.assertEqual(first, self.app._manual_force_result)
            self.comparison_mock.side_effect = None
            self.app.manual_force_restore_button.invoke()
            self.assertEqual(algorithm.call_count, 2)
        self.assertNotIn('alignment', self.app._manual_force_result['force'])
        self.assertEqual(self.app.views['hall']['force_chart'].series, raw_curves)
        self.assertEqual(self.app.views['hall']['force_chart'].zero_color, '#d62728')
        output = self.folder/'手动对齐结果'
        self.assertTrue((output/'结果.json').is_file())
        self.assertTrue((output/'去回程力_水平对齐对比.png').is_file())
        self.assertTrue((output/'齿槽力_摩擦力_对齐后.csv').is_file())
        self.assertEqual(self.hash_originals(), self.before)
        self.assertIn('alignment', self.entry['result']['force'])
        self.assertFalse(self.app.positioning.connected)
        self.assertFalse(self.app.sim_can_connected)
        self.assertIsNone(self.app.job)
        self.assertEqual(self.app.sequence.phase, 'idle')

    def test_active_or_incomplete_measurement_cannot_start_analysis(self):
        with patch('prod_manual_force_alignment.calculate_manual_alignment',
                   side_effect=AssertionError('locked analysis')) as analysis:
            for lock in ('busy', 'sequence'):
                if lock == 'busy':self.app.lock(True)
                else:self.app.sequence.phase = 'running'
                self.app._sync_manual_force_controls()
                self.assertEqual(str(self.app.manual_force_align_button['state']), 'disabled')
                self.app.manual_force_align_button.invoke()
                self.app.align_force_manually()  # Direct callbacks obey the same guard.
                self.app.busy = False
                self.app.sequence.phase = 'idle'
            self.entry.update(completed=False, state='stopped')
            self.app._sync_manual_force_controls()
            self.assertEqual(str(self.app.manual_force_align_button['state']), 'disabled')
            self.app.manual_force_align_button.invoke()
            analysis.assert_not_called()

    def test_old_background_result_cannot_replace_new_workpiece_view(self):
        pending = []
        with patch.object(self.app, '_background', side_effect=lambda action, done:pending.append((action,done))):
            self.app.manual_force_align_button.invoke()
        old_callback = pending[0][1]
        with patch('prod_manual_force_alignment.write_force_alignment'):
            value = pending[0][0]()
        self.app._clear_measurement_display()
        self.app.views['hall']['result'].set('new workpiece')
        old_callback(value, None)
        self.assertIsNone(self.app._manual_force_result)
        self.assertEqual(self.app.views['hall']['result'].get(), 'new workpiece')

    def test_new_run_and_changed_recipe_clear_manual_selection(self):
        with patch('prod_manual_force_alignment.write_force_alignment'):
            value = calculate_manual_alignment(self.folder, self.app.recipe(), self.result, True)
        self.app._manual_force_result = value['result']
        self.app._manual_force_key = self.app._manual_force_identity(self.app._manual_force_source())
        self.app._show_manual_force_result(self.result)
        with patch.object(self.app, 'recipe', return_value=dict(self.app.recipe(), serial='CHANGED')):
            self.app._sync_manual_force_controls()
            self.assertIsNone(self.app._manual_force_result)
            self.assertIn('各平移 50%', self.app.views['hall']['force_chart'].chart_title)
        self.app._manual_force_result = value['result']
        self.app._manual_force_key = self.app._manual_force_identity(self.app._manual_force_source())
        self.app._measurement_emitter('hall')
        self.assertIsNone(self.app._manual_force_result)
        self.assertNotIn('hall', self.app.saved_result_views)


if __name__ == '__main__':
    unittest.main()
