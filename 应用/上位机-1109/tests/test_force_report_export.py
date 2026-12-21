"""Exercise the report buttons and their real offline rendering process in the portable app."""
import hashlib
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from prod_force_acceptance import REPORT_ANCHOR
from prod_report import CURVE_VIEWER_META, FORCE_REPORT_META, REPORT_LAYOUT_META, SUMMARY_DIR, Workpiece, save_json
from prod_force_report_export import current_report, export_batch
import test_sequence_power_consent as ui_fixture


class ForceReportButtonsTests(unittest.TestCase):
    def setUp(self):
        self.fixture = ui_fixture.SequencePowerConsentTests()
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.app = self.fixture.app
        self.recipe = self.app.recipe()
        session = Workpiece(self.app.results_root, self.recipe, simulate=True)
        self.app.session = self.session = session
        folder = session.start('hall')
        x = self.recipe['start_mm'] + (2 if self.recipe['end_mm'] > self.recipe['start_mm'] else -2)
        self.result = dict(quality_valid=True, summary='模拟实验 1',
                           force=dict(pairs=[dict(status='已配对', target_stroke_mm=x,
                                                  friction_force_N=-20, cogging_force_N=.5)]))
        save_json(folder/'结果.json', self.result)
        session.complete(SimpleNamespace(task='hall', state='completed', error='', result=self.result))
        self.app._sync_manual_force_controls()

    def wait_export(self):
        deadline = time.monotonic() + 30.
        while self.app._report_exports and time.monotonic() < deadline:
            self.app._poll_impl()
            self.fixture.cancel_timers()
            time.sleep(.01)
        self.assertFalse(self.app._report_exports)

    def test_current_legacy_and_batch_report_buttons_use_only_saved_data(self):
        app, session = self.app, self.session
        button = app.force_acceptance_report_button
        self.assertEqual(str(button['state']), 'normal')
        report = session.report_path()
        self.assertIn('实验 1 齿槽力与摩擦力判定', report.read_text(encoding='utf-8'))
        with patch('prod_app.webbrowser.open', return_value=True) as opened:
            button.invoke()
            opened.assert_called_once_with(report.resolve().as_uri()+'#'+REPORT_ANCHOR)
            opened.reset_mock()
            report.write_text('<html><meta name="experiment-1-force-report" content="1">'
                              + CURVE_VIEWER_META + REPORT_LAYOUT_META + '旧版超限占比</html>', encoding='utf-8')
            self.assertFalse(current_report(report, session.folder/'工件记录.json'))
            files = [p for p in session.folder.rglob('*') if p.is_file()]
            before = {p: hashlib.sha256(p.read_bytes()).digest() for p in files}
            button.invoke()
            self.assertFalse(app.busy)
            self.wait_export()
            upgraded = report.with_name('含实验1判定_测试报告.html')
            opened.assert_called_once_with(upgraded.resolve().as_uri()+'#'+REPORT_ANCHOR)
            self.assertTrue(current_report(upgraded, session.folder/'工件记录.json'))
            new_html = upgraded.read_text(encoding='utf-8')
            self.assertIn(FORCE_REPORT_META, new_html)
            self.assertIn('不合格品', new_html)
            self.assertNotIn('超限占比', new_html)
            self.assertEqual(before, {p: hashlib.sha256(p.read_bytes()).digest() for p in files})
        with patch('prod_app.filedialog.askdirectory', return_value=str(session.folder)), \
                patch.object(app, 'open_path') as opened:
            app.force_export_button.invoke()
            self.assertFalse(app.busy)
            self.wait_export()
            index = opened.call_args.args[0]
        summary = index.read_text(encoding='utf-8')
        self.assertIn('不合格 1 份', summary)
        for text in ('摩擦力峰值', '摩擦力平均值', '摩擦力分级', '20.0000 N', '不合格品'):
            self.assertIn(text, summary)
        self.assertNotIn('摩擦力超限点', summary)
        motor, = index.parent.glob('*_重要数据参数.html')
        self.assertIn('id="'+REPORT_ANCHOR+'"', motor.read_text(encoding='utf-8'))
        self.assertEqual(before, {p: hashlib.sha256(p.read_bytes()).digest() for p in files})
        self.assertEqual(session.data['measurements']['hall']['state'], 'completed')

    def test_archived_selection_shows_its_own_verdict_after_new_measurement_starts(self):
        app, session = self.app, self.session
        session.start('hall')
        archived = next((session.folder/SUMMARY_DIR/'历史').iterdir())
        app.saved_result_views['hall'] = dict(state='completed', completed=True, archived=True,
                                              folder=archived, recipe=self.recipe, result=self.result)
        app._sync_manual_force_controls()
        with patch('prod_app.webbrowser.open', return_value=True) as opened:
            app.force_acceptance_report_button.invoke()
        report = session.folder/SUMMARY_DIR/'历史判定报告'/(archived.name+'.html')
        opened.assert_called_once_with(report.resolve().as_uri()+'#'+REPORT_ANCHOR)
        self.assertIn('不合格', report.read_text(encoding='utf-8'))
        self.assertEqual(session.data['measurements']['hall']['state'], 'running')
        with patch.object(app, 'recipe', return_value=dict(self.recipe, serial='另一台')):
            app._sync_manual_force_controls()
            self.assertEqual(str(app.force_acceptance_report_button['state']), 'disabled')

    def test_batch_counts_a_b_reject_and_unassessed_separately(self):
        root = self.app.results_root
        folders = [self.session.folder]  # Original fixture exceeds the B peak.
        for name, friction in [('正常', 1), ('缺陷', 1.5), ('缺测', None)]:
            recipe = dict(self.recipe, serial=name, profile='small', motor_size='小电机', motor_id=4)
            session = Workpiece(root, recipe, simulate=True)
            folder = session.start('hall')
            pairs = [dict(target_stroke_mm=-2, status='已配对', friction_force_N=friction, cogging_force_N=0)]
            result = dict(quality_valid=True, force=dict(pairs=pairs))
            save_json(folder/'结果.json', result)
            session.complete(SimpleNamespace(task='hall', state='completed', error='', result=result))
            folders.append(session.folder)
        index = export_batch(root, root/'离线汇总', True, records=folders)
        summary = index.read_text(encoding='utf-8')
        for label in ('已导出 4 份', 'A类（正常品）1 份', 'B类（缺陷品）1 份', '不合格 1 份', '未判定 1 份'):
            self.assertIn(label, summary)
        self.assertIn('F1 / 4', summary)
