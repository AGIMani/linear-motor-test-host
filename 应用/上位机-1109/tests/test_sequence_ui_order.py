"""Offline UI dispatch checks for force-baseline-first production runs."""
from functools import partial
from pathlib import Path
import copy
import json
import sys
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
import prod_sequence_ui
from prod_recipes import TASKS
from prod_sequence import ORDER, SequenceController
from prod_sequence_ui import SequencePanel


class Variable:
    def __init__(self, value=''):
        self.value = value

    def get(self):
        return self.value

    def set(self, value):
        self.value = value


class SequenceUiOrderTests(unittest.TestCase):
    def start_harness(self):
        from prod_config import load_config
        from prod_recipes import make_recipe
        config=load_config()[0]
        recipe=make_recipe(config, 'medium', 2, 'order-check', -19.)
        h = NS(sequence=SequenceController(), busy=False, closing=False,
               simulate=True, fault_latched=False, zero_ready=False,
               recipe=lambda:dict(recipe), channel=Variable('0'), config_data=config,
               alignment_flow=NS(round_folder=None), session=None,
               workpiece_ready=Variable(True), bench_connected=Mock(return_value=True), commit_dynamic_speed=Mock(),
               sequence_status=Variable(), sequence_power=Variable(False),
               sequence_generation=0, sequence_popup=None, sequence_timers={task: Variable() for task in ORDER},
               sequence_checks={task: [None,None,None] for task in ORDER},
               _existing_serial_folder=Mock(return_value=None),
               _clear_vector_display=Mock(), _cancel_saved_results_refresh=Mock(), _sequence_prepare_test_firmware=Mock(),
               _sequence_check=Mock(), _sequence_save_state=Mock(), _sequence_render=Mock(),
               notify=Mock(), show_page=Mock(), _sequence_launch=Mock())
        h._authorize_measurement=partial(SequencePanel._authorize_measurement,h)
        h._sequence_inline_notice=partial(SequencePanel._sequence_inline_notice,h)
        h._sequence_verify_previous_stop=partial(SequencePanel._sequence_verify_previous_stop,h)
        h.start_sequence=partial(SequencePanel.start_sequence,h)
        return h

    def running_harness(self, single=False):
        h = self.start_harness()
        h.simulate = False
        h.sequence.start_single('hall') if single else h.sequence.start()
        h.token = h.sequence.begin_task('hall')
        h.zero_ready = True
        h.sequence_power.set(True)
        h.sequence_follow_saved = False
        h.sequence_authorized = set(ORDER)
        h.session = NS(folder=Path('saved'), data={'measurements':{'hall':
            {'state':'completed','folder':'first','result':{'hall_fitted':True}}}})
        h._sequence_invalidate_firmware_check = Mock()
        h._sequence_fail = Mock()
        return h

    def test_ui_and_controller_share_the_four_experiments(self):
        self.assertEqual(ORDER,('hall','phase_hall','elec_alignment','thrust_scan'))
        self.assertIs(prod_sequence_ui.ORDER,ORDER)
        self.assertEqual(tuple(TASKS),ORDER)

    def test_full_run_starts_with_hall_force_capture_without_an_intermediate_prompt(self):
        h = self.start_harness()
        with patch('prod_sequence_ui.messagebox.askokcancel',side_effect=AssertionError('unexpected prompt')), \
             patch('prod_sequence_ui.messagebox.askyesno',side_effect=AssertionError('unexpected prompt')):
            SequencePanel.start_sequence(h)
        self.assertEqual((h.sequence.current,h.sequence.phase),('hall','waiting'))
        self.assertEqual(h.sequence_authorized,set(ORDER))
        self.assertEqual(h.sequence_remeasure_pending,'hall')
        h.show_page.assert_called_once_with(ORDER[0])
        h._clear_vector_display.assert_called_once_with()
        h._sequence_prepare_test_firmware.assert_called_once()
        self.assertTrue(h.sequence_power.get())
        self.assertFalse(h.zero_ready)

    def test_full_run_uses_reference_speed_despite_other_standalone_speed_and_invalid_draft(self):
        h = self.start_harness()
        selected = copy.deepcopy(h.recipe())
        selected['settings']['dynamic_force_speed_mm_s'] = 3.
        h.recipe = lambda: selected
        h.commit_dynamic_speed.side_effect = ValueError('invalid standalone draft')
        SequencePanel.start_sequence(h)
        h.commit_dynamic_speed.assert_not_called()
        self.assertEqual(h.sequence_recipe['settings']['dynamic_force_speed_mm_s'], 1.)
        self.assertEqual(selected['settings']['dynamic_force_speed_mm_s'], 3.)
        self.assertIn('1 mm/s', h.sequence_status.get())
        self.assertTrue(h.sequence.active)
        h._sequence_prepare_test_firmware.assert_called_once()

    def test_saved_full_scope_and_origin_survive_a_different_standalone_speed(self):
        from prod_continue import same_origin_recipe, same_recipe
        h = self.start_harness()
        baseline = copy.deepcopy(h.recipe())
        selected = copy.deepcopy(baseline)
        baseline['settings']['dynamic_force_speed_mm_s'] = 1.
        selected['settings']['dynamic_force_speed_mm_s'] = 3.
        self.assertFalse(same_recipe(selected, baseline))
        self.assertTrue(same_origin_recipe(selected, baseline))
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            checkpoint = dict(current='hall', phase='cancelled', recipe=baseline,
                              single_task=None, simulated=True)
            (folder/'流程状态.json').write_text(json.dumps(checkpoint), encoding='utf-8')
            saved = SequencePanel._sequence_saved_run(h, NS(folder=folder), selected, 'hall')
            self.assertEqual(saved, checkpoint)

    def test_declining_remeasurement_leaves_existing_result_and_consent_untouched(self):
        h = self.start_harness()
        h.session=NS(simulate=True,has_measurement=lambda task: task=='elec_alignment')
        before=copy.deepcopy(vars(h.sequence))
        with patch('prod_sequence_ui.messagebox.askyesno',return_value=False) as warning:
            SequencePanel.start_sequence(h)
        h._clear_vector_display.assert_not_called()
        warning.assert_called_once()
        message = warning.call_args.args[1]
        self.assertIn('实验 1 后　模拟下发并回读组 10 和组 13', message)
        self.assertLess(message.index('实验 1 后'), message.index('实验 2　'))
        self.assertEqual(vars(h.sequence),before)
        self.assertFalse(h.sequence_power.get())
        self.assertEqual(h.sequence_generation,0)
        h._sequence_prepare_test_firmware.assert_not_called()
        h._sequence_save_state.assert_not_called()

    def test_changed_connection_during_archive_confirmation_blocks_start(self):
        h=self.start_harness()
        h.session=NS(simulate=True,has_measurement=lambda task: task=='elec_alignment')
        with patch('prod_sequence_ui.messagebox.askyesno',
                   side_effect=lambda *args,**kwargs:(h.channel.set('1'),True)[1]):
            SequencePanel.start_sequence(h)
        self.assertFalse(h.sequence.active)
        self.assertFalse(h.sequence_power.get())
        h._sequence_prepare_test_firmware.assert_not_called()

    def test_new_run_still_requires_workpiece_and_cleared_fault(self):
        for missing in ('workpiece','fault'):
            with self.subTest(missing=missing):
                h=self.start_harness()
                if missing=='workpiece':h.workpiece_ready.set(False)
                if missing=='fault':h.fault_latched=True
                SequencePanel.start_sequence(h)
                self.assertFalse(h.sequence.active)
                self.assertFalse(h.sequence_power.get())
                h._sequence_prepare_test_firmware.assert_not_called()
                h._sequence_launch.assert_not_called()
                h.notify.assert_called_once()

    def test_disconnected_bench_attempts_connection_before_motion_and_stops_on_failure(self):
        h=self.start_harness()
        h.bench_connected.return_value=False
        h.destroyed=False
        h.sequence_flash_notice_open=False
        h._auto_zero_preparing=Mock(return_value=False)
        h._sequence_prior_ready=Mock(return_value=(True,''))
        h._sequence_tick=Mock()
        h.after=Mock()
        h.notice=Variable('设备未响应')
        h.connect_bench=Mock()
        h._sequence_fail=Mock()
        SequencePanel.start_sequence(h)
        SequencePanel._sequence_tick(h)
        h.connect_bench.assert_called_once()
        h._sequence_launch.assert_not_called()
        SequencePanel._sequence_tick(h)
        h._sequence_fail.assert_called_once()
        h._sequence_launch.assert_not_called()

    def test_completed_first_worker_keeps_mechanical_setup_and_advances_to_phase_hall(self):
        h=self.running_harness()
        with patch('prod_sequence_ui.result_ready',return_value=(True,'')) as validate:
            SequencePanel._sequence_finished(h,'hall','completed','',h.token,retryable=False)
        validate.assert_called_once()
        self.assertEqual((h.sequence.current,h.sequence.phase),('phase_hall','waiting'))
        self.assertEqual(h.sequence.states['hall'],'done')
        self.assertTrue(h.zero_ready and h.sequence_power.get() and h.workpiece_ready.get())
        h._sequence_invalidate_firmware_check.assert_called_once()
        h.show_page.assert_called_once_with('hall')
        self.assertIn('实验 1 后', h.sequence_status.get())

    def test_first_card_marks_done_only_after_real_board_check_for_all_profiles(self):
        widget = Mock()
        h = NS(sequence=SequenceController(), simulate=False, _profile_key=lambda:'medium',
               sequence_checks={'hall':{3:(widget,'')}}, sequence_elec_flash=None)
        def text():
            SequencePanel._sequence_check(h, 'hall', 3, True)
            return widget.configure.call_args.kwargs['text']
        self.assertTrue(text().startswith('○ 实验 1 后'))
        for profile in ('large', 'small', 'medium'):
            h._profile_key = lambda:profile
            h.sequence_elec_flash = (None, {'stage':'phase_hall'})
            self.assertTrue(text().startswith('○ 实验 1 后'))
            self.assertIn('自动全行程复测', text())
            self.assertEqual('、13' in text(), profile=='medium')
            h.sequence_elec_flash[1]['board_checked'] = True
            self.assertTrue(text().startswith('✓ 实验 1 后'))
        h.sequence.single_task = 'hall'
        self.assertIn('自动全行程复测', text())

    def test_single_first_worker_does_not_launch_another_experiment(self):
        h=self.running_harness(single=True)
        with patch('prod_sequence_ui.result_ready',return_value=(True,'')):
            SequencePanel._sequence_finished(h,'hall','completed','',h.token,retryable=False)
        self.assertEqual(h.sequence.phase,'waiting')
        self.assertEqual(h.sequence.current,'hall')
        self.assertTrue(h.sequence.single_hall_pending)
        self.assertEqual(h.sequence.states['phase_hall'],'pending')
        self.assertEqual(h.sequence.states['elec_alignment'],'pending')
        h._sequence_launch.assert_not_called()

    def test_incomplete_hall_capture_cannot_unlock_phase_hall(self):
        for result in (None, {'quality_valid':True,'points':[1,2]},
                       {'calibration_schema':'force_peak_vector_v1','complete_scans':[1,2]}):
            with self.subTest(result=result):
                h=self.running_harness()
                h.session.data['measurements']['hall']['result']=result
                with patch('prod_sequence_ui.messagebox.showerror'):
                    SequencePanel._sequence_finished(h,'hall','completed','',h.token,retryable=False)
                self.assertEqual((h.sequence.current,h.sequence.phase),('hall','error'))
                h.show_page.assert_not_called()
                h._sequence_launch.assert_not_called()

    def test_elec_alignment_requires_both_hall_lut_and_phase_hall(self):
        h = self.running_harness()
        h.session.data['measurements']['hall'] = {
            'state': 'completed', 'folder': 'first', 'result': {'hall_fitted': True}}
        self.assertFalse(SequencePanel._sequence_prior_ready(h, 'elec_alignment')[0])
        with patch('prod_sequence_ui.result_ready', return_value=(True, '')):
            h.session.data['measurements']['phase_hall'] = {
                'state': 'completed', 'folder': 'second', 'result': {'state': 'completed'}}
            # Still missing 0.1 mm position_lut in hall result:
            self.assertFalse(SequencePanel._sequence_prior_ready(h, 'elec_alignment')[0])
            hall = h.session.data['measurements']['hall']['result']
            hall['position_lut'] = {'enable': 1, 'count': 11}
            self.assertFalse(SequencePanel._sequence_prior_ready(h, 'elec_alignment')[0])
            hall['position_lut'] = {'enable': 1, 'codes': [0] * 11}
            self.assertEqual(SequencePanel._sequence_prior_ready(h, 'elec_alignment'), (True, ''))

    def test_resumed_hall_advances_through_completed_phase_hall_to_pending_elec_alignment(self):
        for state, expected_phase, expected_cur in [
            ('applied', 'waiting', 'thrust_scan'),
            ('pending', 'waiting', 'elec_alignment'),
        ]:
            with self.subTest(state=state):
                h = self.running_harness()
                h.sequence_follow_saved = True
                h.sequence.states['phase_hall'] = 'done'
                h.session.data['measurements']['phase_hall'] = {
                    'state': 'completed', 'folder': 'phase', 'result': {'state': 'completed'}}
                h.session.data['measurements']['elec_alignment'] = {
                    'state': 'completed', 'folder': 'vector', 'result': {'force_compensation': {'state': state}}}
                with patch('prod_sequence_ui.result_ready', return_value=(True, '')):
                    SequencePanel._sequence_finished(h, 'hall', 'completed', '', h.token)
                self.assertEqual(h.sequence.phase, expected_phase)
                self.assertEqual(h.sequence.current, expected_cur)

    def test_previous_attempt_and_stop_fault_cannot_advance(self):
        h=self.running_harness()
        with patch('prod_sequence_ui.result_ready',return_value=(True,'')):
            SequencePanel._sequence_finished(h,'hall','completed','',h.token-1)
        self.assertEqual(h.sequence.phase,'running')
        h.fault_latched=True
        SequencePanel._sequence_finished(h,'hall','completed','',h.token)
        h._sequence_fail.assert_called_once()
        self.assertNotEqual(h.sequence.states['hall'],'done')
        h.show_page.assert_not_called()


class EndSkippedAngleRoundTests(unittest.TestCase):
    def harness(self, folder):
        from prod_alignment_session import AlignmentSession
        skipped = {'command_angle_deg':135.,'valid':False,'reason':'operator_skip'}
        flow = AlignmentSession(command_deg=135.,origin_deg=180.,round_folder=folder,
            current_point_skipped=True,skipped_points=[skipped],scale_zero_absolute_mm=123.)
        record = dict(state='point_skipped',quality_valid=False,latest_round=folder.name,
            result={'skip_count':1,'quality_valid':False,'summary':'one point skipped'})
        session = NS(data={'measurements':{'elec_alignment':record}},save=Mock())
        view = dict(physical_confirm=Variable(True),free_space_confirm=Variable(True),status=Variable())
        return NS(busy=False,closing=False,fault_latched=False,alignment_flow=flow,
            alignment_rows=[{'scale_relative_mm':0.,'current_vector_deg':180.}],
            views={'elec_alignment':view},session=session,draw_elec_alignment=Mock(),
            _sequence_alignment_ended=Mock(),_sync_alignment_controls=Mock(),notify=Mock())

    def test_ending_skipped_last_point_completes_round_without_claiming_quality(self):
        from prod_app import ProductionApp
        with tempfile.TemporaryDirectory() as directory:
            folder=Path(directory)/'angle-round';folder.mkdir()
            h=self.harness(folder)
            record=h.session.data['measurements']['elec_alignment']
            original_result=copy.deepcopy(record['result'])
            events=[]
            h.session.save.side_effect=lambda:events.append('save')
            h._sequence_alignment_ended.side_effect=lambda _folder:events.append('advance')
            ProductionApp.end_alignment_round(h)
            self.assertEqual(record['state'],'completed')
            self.assertFalse(record['quality_valid'])
            self.assertEqual(record['result'],original_result)
            self.assertEqual(record['latest_round'],folder.name)
            self.assertEqual(events,['save','advance'])
            h._sequence_alignment_ended.assert_called_once_with(folder)
            self.assertIsNone(h.alignment_flow.round_folder)
            state=json.loads((folder/'轮次状态.json').read_text(encoding='utf-8'))
            self.assertEqual(state['state'],'ended')
            self.assertEqual(state['skip_count'],1)
            self.assertFalse(state['physical_full_travel_verified'])

    def test_empty_or_faulted_round_does_not_mark_measurement_completed(self):
        from prod_app import ProductionApp
        for issue in ('empty','fault'):
            with self.subTest(issue=issue),tempfile.TemporaryDirectory() as directory:
                folder=Path(directory)/'angle-round';folder.mkdir()
                h=self.harness(folder)
                if issue=='empty':h.alignment_rows=[]
                else:h.fault_latched=True
                ProductionApp.end_alignment_round(h)
                self.assertEqual(h.session.data['measurements']['elec_alignment']['state'],'point_skipped')
                h.session.save.assert_not_called()

    def test_record_save_failure_does_not_advance_or_forget_active_round(self):
        from prod_app import ProductionApp
        with tempfile.TemporaryDirectory() as directory:
            folder=Path(directory)/'angle-round';folder.mkdir()
            h=self.harness(folder)
            h.session.save.side_effect=OSError('record disk unavailable')
            ProductionApp.end_alignment_round(h)
            h._sequence_alignment_ended.assert_not_called()
            self.assertEqual(h.alignment_flow.round_folder,folder)
            self.assertEqual(h.session.data['measurements']['elec_alignment']['state'],'point_skipped')
            h.notify.assert_called_once()
            self.assertIn('保存失败',h.notify.call_args.args[0])

    def test_mismatched_latest_round_does_not_complete_another_record(self):
        from prod_app import ProductionApp
        with tempfile.TemporaryDirectory() as directory:
            folder=Path(directory)/'angle-round';folder.mkdir()
            h=self.harness(folder)
            h.session.data['measurements']['elec_alignment']['latest_round']='another-round'
            ProductionApp.end_alignment_round(h)
            self.assertEqual(h.session.data['measurements']['elec_alignment']['state'],'point_skipped')
            h.session.save.assert_not_called()
            h._sequence_alignment_ended.assert_not_called()
            self.assertEqual(h.alignment_flow.round_folder,folder)


if __name__=='__main__':
    unittest.main()
