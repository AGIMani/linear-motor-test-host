"""Offline report evidence for staged Flash gates and releases predating staged downloads."""
import copy
import json
from html import unescape
from pathlib import Path
import re
import sys
import tempfile
import unittest

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]

from prod_report import SUMMARY_DIR, _flash_verification_html


class StagedFlashReportTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        (self.folder/SUMMARY_DIR).mkdir()
        self.common = dict(serial='大1', node=3, simulated=False)
        self.start = '2026-12-03T14:00:00'
        self.stamp = '2026-12-03 14:30:00'
        self.info = dict(serial='大1', recipe=dict(motor_id=3), simulated=False,
            measurements={task: dict(state='completed', started=self.start,
                          finished='2026-12-03T14:10:00', result={})
                          for task in ('hall', 'phase_hall', 'elec_alignment')})
        self.lut = dict(enable=1, count=12, crc32=1234, wire_bytes=12, verified=True)
        self.comp = dict(groups={str(i): [0.] * 9 for i in range(2, 6)}, verified=True)
        self.kb = dict(k_rad_per_mm=.45, b_rad=.8, from_flash=1, verified=True)

    def staged(self, **groups):
        return dict(self.common, verified=True, timestamp=self.stamp,
            **{name: dict(value, **self.common, source_started=self.start, timestamp=self.stamp)
               for name, value in groups.items()})

    def rows(self, receipt=None):
        if receipt is not None:
            path = self.folder/SUMMARY_DIR/'参数下发Flash校验.json'
            path.write_text(json.dumps(receipt), encoding='utf-8')
        html = _flash_verification_html(self.folder, self.info)
        rows = {}
        for row in re.findall(r'<tr>(.*?)</tr>', html):
            cells = [unescape(c) for c in re.findall(r'<td[^>]*>(.*?)</td>', row)]
            if cells:
                rows[cells[0]] = cells[1:]
        return {group: next(value for key, value in rows.items() if key.startswith(title))
                for group, title in [(7, '零点统一'), (10, '霍尔位置查表'),
                                     (2, '电流补偿九点表'), (9, '电角度标定 KX+B')]}

    def assertChecked(self, rows, expected):
        self.assertEqual({k for k, row in rows.items() if row[0].startswith('✓')}, set(expected))

    def test_pending_groups_name_the_correct_stage(self):
        rows = self.rows()
        self.assertChecked(rows, [])
        self.assertIn('实验 1 后', rows[10][0])
        for group, stage in [(2, 3), (9, 4)]:
            self.assertIn('实验 '+str(stage), rows[group][0])

    def test_after_hall_position_check_includes_medium_cos_and_reads_old_timestamp(self):
        from prod_report import workpiece_flash_rows
        for profile in ('small','large'):
            self.info['recipe']['profile'] = profile
            html = _flash_verification_html(self.folder, self.info)
            self.assertNotIn('和组 13', html)
            self.assertIn('下发并回读组 10，回读一致且安全检查通过后自动全行程复测，复测通过后自动进入实验 2', html)
        self.info['recipe']['profile'] = 'medium'
        self.assertIn('下发并回读组 10 和组 13，两表回读一致且安全检查通过后自动全行程复测，复测通过后自动进入实验 2',
                      _flash_verification_html(self.folder, self.info))
        rows = workpiece_flash_rows(self.folder, self.info)
        for key in ('lut', 'cos'):
            self.assertIn('实验 1 后', rows[key][1])
        lut = dict(self.lut, before_stage2_at=self.stamp)
        summary = self.rows(self.staged(position_lut_group10=lut))[10][1]
        self.assertIn('实验 1 后', summary)
        self.assertIn(self.stamp, summary)
        self.assertNotIn('实验 2 前', summary)

    def test_each_group_has_independent_confirmation_and_timestamp(self):
        for group, key, payload in [(10, 'position_lut_group10', self.lut),
                                    (2, 'current_comp_groups2_5', self.comp),
                                    (9, 'elec_kb_group9', self.kb)]:
            with self.subTest(group=group):
                rows = self.rows(self.staged(**{key: payload}))
                self.assertChecked(rows, [group])
                self.assertEqual(rows[group][-1], self.stamp)
                if group == 9:
                    self.assertIn('实验 4 前', rows[9][0])
        rows = self.rows(self.staged(position_lut_group10=self.lut,
                                    current_comp_groups2_5=self.comp, elec_kb_group9=self.kb))
        self.assertChecked(rows, [10, 2, 9])

    def test_old_combined_receipt_and_calibration_readback(self):
        old = dict(self.common, verified=True, timestamp=self.stamp,
                   position_lut_group10=self.lut, current_comp_groups2_5=self.comp)
        saved_result = self.info['measurements']['elec_alignment']['result']
        saved_result['preflight_flash'] = old
        saved_result['kb_flash_receipt'] = dict(self.kb, **self.common, timestamp=self.stamp)
        for stored in (None, old):
            rows = self.rows(stored)
            self.assertChecked(rows, [10, 2, 9])
            self.assertIn('待实验 4 前复核', rows[9][0])

    def test_stage_four_receipt_preserves_historical_stage_three_evidence(self):
        # An old completed angle record embeds the original combined readback.
        self.info['measurements']['elec_alignment']['result']['preflight_flash'] = dict(
            self.common, verified=True, timestamp=self.stamp,
            position_lut_group10=self.lut, current_comp_groups2_5=self.comp)
        stage_four = self.staged(elec_kb_group9=self.kb)
        rows = self.rows(stage_four)
        self.assertChecked(rows, [10, 2, 9])
        # Replacing the Hall run invalidates just its contribution from that combined proof.
        self.info['measurements']['hall']['started'] = '2026-12-03T14:45:00'
        self.assertChecked(self.rows(stage_four), [2, 9])

    def test_invalid_owner_or_mode_cannot_supply_a_group(self):
        for field, wrong in [('serial', '另一工件'), ('node', 6), ('simulated', True)]:
            with self.subTest(field=field):
                receipt = self.staged(position_lut_group10=self.lut, current_comp_groups2_5=self.comp,
                                      elec_kb_group9=self.kb)
                receipt[field] = wrong
                for key in ('position_lut_group10','current_comp_groups2_5','elec_kb_group9'):
                    receipt[key][field] = wrong
                self.assertChecked(self.rows(receipt), [])

    def test_foreign_combined_receipt_cannot_publish_its_zero(self):
        old = dict(serial='另一工件', node=3, simulated=False, verified=True, timestamp=self.stamp,
                   zero_unification=dict(node=3, verified=True, from_flash=1, zero_rad=.6, timestamp=self.stamp),
                   position_lut_group10=self.lut, current_comp_groups2_5=self.comp)
        self.assertChecked(self.rows(old), [])

    def test_stale_or_foreign_calibration_readback_is_not_current_evidence(self):
        result = self.info['measurements']['elec_alignment']['result']
        for extra in (dict(serial='另一工件'), dict(node=6), dict(simulated=True),
                      dict(timestamp='2026-12-03 13:55:00')):
            with self.subTest(extra=extra):
                receipt = dict(self.kb, **self.common, timestamp=self.stamp)
                receipt.update(extra)
                result['kb_flash_receipt'] = receipt
                self.assertChecked(self.rows(), [])

    def test_remeasurement_rejects_only_the_superseded_source(self):
        keys = dict(hall='position_lut_group10', phase_hall='current_comp_groups2_5',
                    elec_alignment='elec_kb_group9')
        receipt = self.staged(position_lut_group10=self.lut, current_comp_groups2_5=self.comp,
                              elec_kb_group9=self.kb)
        for task, group in [('hall',10), ('phase_hall',2), ('elec_alignment',9)]:
            with self.subTest(task=task):
                stale = copy.deepcopy(receipt)
                stale[keys[task]]['source_started'] = '2026-12-03T13:40:00'
                self.assertChecked(self.rows(stale), {10,2,9} - {group})
        old = dict(self.common, verified=True, timestamp=self.stamp,
                   position_lut_group10=self.lut, current_comp_groups2_5=self.comp)
        self.info['measurements']['hall']['started'] = '2026-12-03T14:45:00'
        self.assertChecked(self.rows(old), [2])

    def test_partial_current_table_does_not_confirm_all_four_groups(self):
        partial = copy.deepcopy(self.comp)
        del partial['groups']['5']
        self.assertChecked(self.rows(self.staged(current_comp_groups2_5=partial)), [])

    def test_sidebar_and_local_html_reject_same_old_round_then_accept_verified_current_round(self):
        from types import SimpleNamespace
        from prod_report import flash_report_section, refresh_local_flash_report, workpiece_flash_rows
        from prod_flash_live import SNAPSHOT
        from prod_sequence_ui import SequencePanel

        recipe = dict(serial='大1', profile='large', motor_id=3, start_mm=0., end_mm=-19.)
        self.info['recipe'] = recipe
        self.info['measurements']['hall']['started'] = '2026-12-03T17:31:53'
        self.info['measurements']['phase_hall'].update(state='running', started='2026-12-03T17:36:01')
        old = dict(self.common, verified=True, timestamp='2026-12-03 17:20:56',
                   position_lut_group10=self.lut, current_comp_groups2_5=self.comp)
        self.rows(old)
        session = SimpleNamespace(folder=self.folder, data=self.info, simulate=False)
        state = {}
        panel = SimpleNamespace(session=session, simulate=False, recipe=lambda: recipe, flash_verify_state=state,
                                flash_verify_labels={}, _set_flash_verify=lambda k, st, desc: state.update({k:(st,desc)}))
        report = self.folder/SUMMARY_DIR/'测试报告.html'
        html = flash_report_section(self.folder, self.info, live_path=report)
        report.write_text('<body>'+html+'<p id="view">图表</p></body>', encoding='utf-8')
        self.assertNotIn('updateWorkpieceFlash', flash_report_section(self.folder, self.info))
        SequencePanel._sync_workpiece_flash(panel)
        self.assertEqual([state[k][0] for k in ('lut', 'comp')], ['pending', 'pending'])
        self.info['measurements']['phase_hall']['state'] = 'completed'
        current = dict(old, timestamp='2026-12-03 17:43:55')
        self.rows(current)
        self.assertTrue(refresh_local_flash_report(report, self.folder, self.info))
        SequencePanel._sync_workpiece_flash(panel)
        self.assertEqual([state[k][0] for k in ('lut', 'comp')], ['done', 'done'])
        refreshed = report.read_text(encoding='utf-8')
        self.assertIn('<p id="view">图表</p>', refreshed)
        self.assertIn('17:43:55', refreshed)
        self.assertNotIn('17:20:56', refreshed)
        sidecar = (report.parent/SNAPSHOT).read_text('ascii')
        payload = json.loads(sidecar.split('window.updateWorkpieceFlash(')[1].removesuffix(');'))
        self.assertEqual(payload['rows'], [list(row) for row in workpiece_flash_rows(self.folder, self.info).values()])

    def test_second_group_failure_keeps_successful_position_table_readback(self):
        from test_stage_flash import StageFlashTests
        from unittest.mock import patch
        from prod_stage_flash import save_observations, verify_stage
        from prod_report import workpiece_flash_rows
        board = StageFlashTests()
        board.setUp()
        session = board.session
        session.folder = self.folder
        session.data.update(recipe=board.recipe, simulated=False)
        for rec in session.data['measurements'].values():
            rec['started'] = '2026-01-01T00:00:00'
        progress = {}
        with patch.object(board.can, 'save_current_compensation', side_effect=ValueError('组3不一致')):
            with self.assertRaisesRegex(ValueError, '组3'):
                verify_stage('elec_alignment', session, board.recipe, can=board.can, simulated_flash=None, progress=progress)
        self.assertIsNotNone(progress['hall'])
        self.assertIsNone(progress['phase_hall'])
        save_observations(session, {source: proof or ('✗ 本项下发或核对未完成', '组3不一致')
                                    for source, proof in progress.items()})
        rows = workpiece_flash_rows(self.folder, session.data)
        self.assertTrue(rows['lut'][1].startswith('✓'))
        self.assertTrue(rows['comp'][1].startswith('✗'))
        self.assertIn('组3', rows['comp'][2])

    def test_manual_readback_checks_actual_table_and_all_36_values_against_this_motor(self):
        from test_stage_flash import StageFlashTests
        from prod_stage_flash import save_manual_readback, save_stage_receipt
        from prod_report import workpiece_flash_rows
        board = StageFlashTests()
        board.setUp()
        session = board.session
        session.folder = self.folder
        session.data.update(recipe=board.recipe, simulated=False)
        for rec in session.data['measurements'].values():
            rec['started'] = '2026-01-01T00:00:00'
        for task in ('phase_hall', 'elec_alignment', 'thrust_scan'):
            save_stage_receipt(session, board.run_gate(task))
        snap = board.can.read_all_flash_verification()
        save_manual_readback(session, snap)
        rows = workpiece_flash_rows(self.folder, session.data)
        self.assertTrue(all(rows[k][1].startswith('✓ 手动') for k in ('lut', 'comp', 'kb')))
        snap['lut_group10']['codes'][1] += 1
        snap['comp_groups2_5']['groups'][3][4] += 1.
        save_manual_readback(session, snap)
        rows = workpiece_flash_rows(self.folder, session.data)
        self.assertTrue(all(rows[k][1].startswith('✗') for k in ('lut', 'comp')))
        self.assertTrue(rows['kb'][1].startswith('✓'))
        with self.assertRaisesRegex(ValueError, '节点'):
            save_manual_readback(session, dict(snap, node=6))
        session.data['measurements']['phase_hall']['state'] = 'running'
        self.assertTrue(workpiece_flash_rows(self.folder, session.data)['comp'][1].startswith('○'))
        session.data['measurements']['phase_hall']['state'] = 'completed'
        save_stage_receipt(session, board.run_gate('elec_alignment'))
        self.assertTrue(all(workpiece_flash_rows(self.folder, session.data)[k][1].startswith('✓') for k in ('lut', 'comp')))


if __name__ == '__main__':
    unittest.main()
