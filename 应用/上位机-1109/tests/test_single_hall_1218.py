"""Offline standalone experiment 1: table download, live gate and final stop."""
import copy
import json
from functools import partial
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
import prod_board_position as board
import prod_cos_lut as cos
from prod_board_ui import BoardPositionPanel
from prod_report import SUMMARY_DIR, save_json, workpiece_flash_rows, flash_report_section
from prod_sequence_ui import SequencePanel
import test_resume_phase_1218 as fixtures


class SingleHallTests(unittest.TestCase):
    def measurement(self, size):
        case = fixtures.ResumePhaseTests()
        self.addCleanup(case.doCleanups)
        h, rec = case.harness(size)
        rec.update(started='2026-01-10T09:20:01', standalone=True)
        rec['result']['hall_quality_valid'] = True
        feedback = rec['result'].pop(board.CHECK)
        feedback.update(source_started=rec['started'], motion_authorized=True, validation_mode='automatic')
        save_json(h.session.folder/'cal'/'结果.json', rec['result'])
        h.session.data.update(simulated=False)
        records = h.session.data['measurements']
        stamp = '2026-01-09T12:00:00'
        for key in ('phase_hall', 'elec_alignment', 'thrust_scan'):
            records[key] = dict(state='completed', started=stamp, result=dict(original=key))
        common = dict(verified=True, simulated=False, serial=h.recipe()['serial'], node=h.recipe()['motor_id'],
                      source_started=stamp, timestamp='2026-01-09T12:20:00')
        saved = dict(current_comp_groups2_5=dict(common, groups={str(i): [i]*9 for i in range(2, 6)}),
                     elec_kb_group9=dict(common, from_flash=1, k_rad_per_mm=.4, b_rad=1.2))
        save_json(h.session.folder/SUMMARY_DIR/'参数下发Flash校验.json', saved)
        h.sequence.reset()
        h.sequence.start_single('hall', completed=['phase_hall','elec_alignment','thrust_scan'])
        token = h.sequence.begin_task()
        h.sequence_remeasure_pending = None
        h.sequence_follow_saved = False
        with patch('prod_sequence_ui.result_ready', return_value=(True, '')):
            SequencePanel._sequence_finished(h, 'hall', 'completed', '', token)
        self.assertTrue(h.sequence.single_hall_pending)
        self.assertEqual(h.sequence.current, 'hall')
        return h, rec, feedback, saved

    def test_all_sizes_save_and_stop_with_new_or_identical_table(self):
        for size in fixtures.SIZES:
            for same in (False, True):
                with self.subTest(size=size, same=same):
                    h, rec, feedback, saved = self.measurement(size)
                    records = h.session.data['measurements']
                    previous = copy.deepcopy({k: v for k, v in records.items() if k != 'hall'})
                    target = rec['result'].get('position_cos_lut')
                    if not same:
                        h.can.read_position_table.return_value = dict(count=0, enable=0)
                        h.can.save_position_table.return_value = dict(rec['result']['position_lut'], verified=True)
                        if target:
                            h.can.ensure_cos_table.return_value.update(reused=False)
                    with patch.object(cos, 'expected', return_value=target), \
                         patch('prod_workflow.TestJob') as worker, patch('prod_report.plot_result'), \
                         patch('prod_board_ui.messagebox.askokcancel') as confirm:
                        SequencePanel._sequence_tick(h)
                        h._sequence_fail.assert_not_called()
                        self.assertEqual(h.can.save_position_table.called, not same)
                        self.assertEqual(h.can.ensure_cos_table.called, size == 'medium')
                        h.can.disable_and_verify.assert_called_once()
                        h.can.read_hall_parameters.assert_called_once()
                        worker.assert_not_called()
                        h._sequence_firmware_permit_valid.return_value = False
                        SequencePanel._sequence_tick(h)
                        worker.assert_not_called()
                        h._sequence_firmware_permit_valid.return_value = True
                        SequencePanel._sequence_tick(h)
                        h._sequence_firmware_permit_valid.assert_called_with('hall')
                        job = worker.return_value
                        job.start.assert_called_once()
                        job.folder = worker.call_args.args[3]
                        job.state, job.stop_errors, job.result = 'completed', [], feedback
                        job.cancel.is_set.return_value = False
                        BoardPositionPanel._finish_board_pass(h, job)
                        self.assertEqual(h.sequence.phase, 'completed')
                        SequencePanel._sequence_tick(h)
                        SequencePanel._sequence_tick(h)
                        worker.assert_called_once()
                        confirm.assert_not_called()
                    h._sequence_fail.assert_not_called()
                    h._sequence_launch.assert_not_called()
                    h.can.save_current_compensation.assert_not_called()
                    h.can.save_elec_kb.assert_not_called()
                    self.assertEqual((h.sequence.current, h.sequence.phase), (None, 'completed'))
                    self.assertFalse(h.sequence.single_hall_pending)
                    self.assertEqual(previous, {k: v for k, v in records.items() if k != 'hall'})
                    self.assertEqual(h.sequence.states, dict.fromkeys(records, 'done'))
                    root = h.session.folder
                    check = json.loads((root/'cal'/'结果.json').read_text('utf-8-sig'))
                    self.assertTrue(check[board.CHECK]['effect_observed'])
                    receipt = json.loads((root/SUMMARY_DIR/'参数下发Flash校验.json').read_text('utf-8-sig'))
                    for key, item in saved.items():
                        self.assertEqual(receipt[key], item)
                        self.assertNotIn(key, h.sequence_elec_flash[1])
                    rows = workpiece_flash_rows(root, h.session.data)
                    for key in ('lut', 'kb', 'comp') + (('cos',) if target else ()):
                        self.assertTrue(rows[key][1].startswith('✓'), rows[key])
                    html = flash_report_section(root, h.session.data)
                    self.assertNotIn('待实验 1 后下发', html)
                    self.assertNotIn('自动进入实验 2', html)

    def test_unsafe_state_or_failed_readback_stops_before_motion(self):
        for failure in ('permission', 'fault', 'datum', 'incomplete', 'group6', 'group10', 'group13', 'zero'):
            with self.subTest(failure=failure):
                h, rec, _, _ = self.measurement('medium')
                if failure == 'permission':
                    h.sequence_power.get.return_value = False
                elif failure == 'fault':
                    h.fault_latched = True
                elif failure == 'datum':
                    h.can.position_info.return_value['datum'] = -1
                elif failure == 'incomplete':
                    rec['result']['series'].update(raw_mm=[.051], position_mm=[])
                elif failure == 'group6':
                    h.can.read_hall_parameters.side_effect = TimeoutError('组 6')
                elif failure == 'group10':
                    h.can.read_position_table.side_effect = TimeoutError('组 10')
                elif failure == 'group13':
                    h.can.ensure_cos_table.side_effect = ValueError('组 13')
                else:
                    h.zero_ready = False
                with patch.object(cos, 'expected', return_value=rec['result']['position_cos_lut']), \
                     patch('prod_workflow.TestJob') as worker:
                    SequencePanel._sequence_tick(h)
                    SequencePanel._sequence_tick(h)
                    worker.assert_not_called()
                h._sequence_fail.assert_called_once()
                if failure == 'incomplete':
                    self.assertIn('采样不完整', h._sequence_fail.call_args.args[0])
                    self.assertNotIn('Flash 回读核验失败', h._sequence_fail.call_args.args[0])
                h._sequence_launch.assert_not_called()
                h.can.save_position_table.assert_not_called()
                self.assertNotEqual(h.sequence.states['hall'], 'done')

    def test_retest_failure_then_continue_only_reruns_validation(self):
        for size in fixtures.SIZES:
            with self.subTest(size=size):
                h, rec, feedback, _ = self.measurement(size)
                with patch.object(cos, 'expected', return_value=rec['result'].get('position_cos_lut')), \
                     patch('prod_workflow.TestJob') as worker, patch('prod_report.plot_result'):
                    SequencePanel._sequence_tick(h)
                    SequencePanel._sequence_tick(h)
                    job = worker.return_value
                    job.folder = worker.call_args.args[3]
                    job.stop_errors = []
                    job.state, job.result = 'completed', dict(feedback, effect_observed=False)
                    job.cancel.is_set.return_value = False
                    BoardPositionPanel._finish_board_pass(h, job)
                    self.assertEqual(h.sequence.phase, 'error')
                    self.assertTrue(h.sequence.single_hall_pending)
                    h.sequence_ota_attempt_id = None
                    h.channel = fixtures.ui.Variable('0')
                    h.sequence_channel = '0'
                    h._authorize_measurement = partial(SequencePanel._authorize_measurement, h)
                    SequencePanel._resume_paused_sequence(h)
                    SequencePanel._sequence_tick(h)
                    SequencePanel._sequence_tick(h)
                    self.assertEqual(worker.call_count, 2)
                    self.assertTrue(h.sequence_elec_flash[1]['position_read_only'])
                    h.can.save_position_table.assert_not_called()
                    h._sequence_launch.assert_not_called()

    def test_cold_continue_ignores_cached_completion_and_retains_single_scope(self):
        case = fixtures.ResumePhaseTests()
        self.addCleanup(case.doCleanups)
        h, session = case.paused('large')
        rec = session.data['measurements']['hall']
        rec['standalone'] = True
        session.save()
        h.commit_dynamic_speed = Mock()
        h.saved_result_views = {'hall': dict(completed=True, recipe=h.recipe())}
        save_json(session.folder/'流程状态.json', dict(current='hall', single_task='hall', phase='error',
            recipe=h.recipe(), simulated=True, single_hall_pending=True, hall_source=fixtures.recovery.hall_source(rec)))
        with patch('prod_continue._completed'), \
             patch('prod_workflow.spatial_hall_result', side_effect=lambda data, *a, **kw: data), \
             patch('prod_sequence_ui.messagebox.showwarning') as warning:
            SequencePanel.continue_experiment(h, 'hall')
        self.assertFalse(warning.called, warning.call_args)
        self.assertTrue(h.sequence.single_hall_pending)
        self.assertEqual((h.sequence.current, h.sequence.single_task), ('hall', 'hall'))
        self.assertFalse(h.sequence_authorized)


if __name__ == '__main__':
    unittest.main()
