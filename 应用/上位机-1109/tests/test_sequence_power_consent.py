"""Exercise workpiece-scoped consent with real Tk controls and simulated workers."""
from contextlib import ExitStack
import copy
import json
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]

from prod_app import ProductionApp
from prod_config import load_config
from prod_sequence import ORDER


class SequencePowerConsentTests(unittest.TestCase):
    def setUp(self):
        self.stack = ExitStack()
        self.addCleanup(self.stack.close)
        directory = self.stack.enter_context(tempfile.TemporaryDirectory())
        for name in ('prod_devices.BenchLink.connect', 'prod_devices.CanLink.connect',
                     'bench_stepper.MotionBench.start', 'prod_app.save_config'):
            self.stack.enter_context(patch(name, side_effect=AssertionError('offline simulation only')))
        self.stack.enter_context(patch('tkinter.messagebox.askyesno', return_value=True))
        self.stack.enter_context(patch('tkinter.messagebox.askokcancel', return_value=True))
        # This suite exercises consent; the separate position-wait suite
        # verifies the real 20-second delay and cancellation ordering.
        self.stack.enter_context(patch('prod_phase_hall.SimPhaseHallJob._wait_before_position_measurement'))
        self.stack.enter_context(patch('prod_vector_scan._wait_simulated_angle'))
        self.errors = self.stack.enter_context(patch('tkinter.messagebox.showerror'))
        self.warnings = self.stack.enter_context(patch('tkinter.messagebox.showwarning'))
        self.config_before = (APP/'生产配置.json').read_bytes()
        self.app = ProductionApp(config=copy.deepcopy(load_config()[0]),
                                 simulate=True, results=Path(directory))
        self.addCleanup(self.close_app)
        app = self.app
        app.withdraw()
        self.cancel_timers()
        app.serial.set('SIM-CONSENT')
        app.travel.set('-19')
        recipe = app.recipe()
        app.positioning.connected = True
        app.positioning.reference_mm = 1535.539
        app.positioning.axis_sign = 1
        app.engine.origin_context = [1535.539, 1]
        app.engine.position = 0.
        app.engine.delay = 0.
        app.zero_ready = True
        app.sim_can_connected = True
        app.sim_motor_id = recipe['motor_id']
        app.workpiece_ready.set(True)
        values = [2056., 2065., 347., 354.]
        app.engine.hall_parameters = {(recipe['profile'], recipe['motor_id']): values}
        app.hall_setup_pending = dict(scope=app._hall_setup_scope(), values=values, simulated=True)

    def cancel_timers(self):
        app = self.app
        widgets = [app]
        for widget in widgets:
            widgets.extend(widget.children.values())
        for timer in app.tk.call('after', 'info'):
            detail = app.tk.call('after', 'info', timer)
            command = app.tk.splitlist(detail[0])[0]
            app.tk.call('after', 'cancel', timer)
            owner = next((w for w in widgets
                          if command in (getattr(w, '_tclCommands', None) or [])), None)
            if owner is not None:
                owner.deletecommand(command)

    def close_app(self):
        app = self.app
        app.destroyed = True
        for worker in (app.job, app.phase_job, app.alignment_job):
            if worker is not None and worker.is_alive():
                worker.request_stop()
                (worker.thread if hasattr(worker, 'thread') else worker).join(5.)
        self.cancel_timers()
        app.destroy()
        self.assertEqual((APP/'生产配置.json').read_bytes(), self.config_before)

    def finish(self):
        app = self.app
        deadline = time.monotonic() + 30.
        while time.monotonic() < deadline:
            if app.sequence.phase in ('waiting', 'retry'):
                app._sequence_tick()
            app._poll_impl()
            self.cancel_timers()
            self.errors.assert_not_called()
            self.warnings.assert_not_called()
            self.assertFalse(app.fault_latched, app.live.get())
            if app.sequence.phase == 'completed' and not app.busy:
                return
            self.assertNotIn(app.sequence.phase, ('error', 'cancelled'), app.sequence_status.get())
            time.sleep(.005)
        self.fail('simulation did not complete: ' + app.sequence_status.get())

    def test_cos_tab_and_readback_only_exist_for_medium_even_on_shared_node(self):
        from prod_recipes import PROFILES
        app = self.app
        for profile, node in [('medium', 2), ('small', 2), ('large', 3), ('medium', 5)]:
            with self.subTest(profile=profile, node=node):
                app.profile.set(PROFILES[profile]['label'])
                app.motor.set(str(node))
                self.cancel_timers()
                medium = profile == 'medium'
                handoff = app.sequence_checks['hall'][3][0].cget('text')
                self.assertIn('实验 1 后', handoff)
                self.assertIn('组 10', handoff)
                self.assertEqual('13' in handoff, medium)
                self.assertNotIn('回读', app.sequence_checks['phase_hall'][2][0].cget('text'))
                tabs = app.position_tabs
                self.assertEqual(str(app.cos_page) in tabs.tabs(), medium)
                self.assertEqual(bool(app.cos_flash_section.winfo_manager()), medium)
                self.assertIn('/6' if medium else '/5', app.flash_verify_summary.get())
                self.assertEqual(len(app.cos_grid.get_children()), 0)
                if medium:
                    tabs.select(app.cos_page)
                    app._show_cos(dict(values=list(range(1800,1831)),crc32=0,warnings=[]),{})
                    self.assertEqual(len(app.cos_grid.get_children()), 31)
                    app._set_flash_verify('cos','done','已核对')
                else:
                    self.assertEqual(tabs.select(),str(app.position_page))
                    self.assertNotIn('cos',app.flash_verify_state)
                    self.assertTrue(any('两路霍尔原始ADC' in tabs.tab(t,'text') for t in tabs.tabs()))

    def test_inspecting_experiment_cards_never_grants_a_run_permit(self):
        app=self.app
        for task in ORDER:
            app._show_sequence_detail(task)
            self.assertFalse(app.sequence_power.get())
            self.assertFalse(app.sequence.active)
            self.assertIsNone(app.job)

    def test_measurement_button_authorizes_selected_single_and_full_runs(self):
        app=self.app
        for task in ORDER:
            with self.subTest(task=task):
                app.sequence_remeasure_buttons[task].invoke()
                self.assertEqual(app.sequence.current,task,app.sequence_status.get())
                self.assertTrue(app.sequence_power.get())
                self.finish()
                record=app.session.data['measurements'][task]
                self.assertEqual(record['state'],'completed')
                self.assertIsNone(app.sequence.current)
                self.assertEqual(app.sequence.single_task, task)
                if task in ('elec_alignment', 'thrust_scan'):
                    from prod_report import SUMMARY_DIR
                    path = app.session.folder/SUMMARY_DIR/'参数下发Flash校验.json'
                    proof = json.loads(path.read_text('utf-8-sig'))
                    self.assertEqual(proof['stage'], task)
                    self.assertTrue(proof['verified'])
                    if task == 'elec_alignment':
                        self.assertTrue(proof['current_comp_groups2_5']['verified'])
                        self.assertTrue(proof['position_lut_group10']['verified'])
                    else:
                        self.assertTrue(proof['elec_kb_group9']['verified'])
                self.assertTrue((app.session.folder/record['folder']/'结果.json').is_file())
        self.assertEqual(len(app.views['thrust_scan']['peak_table'].get_children()), 4)
        app.sequence_start_button.invoke()
        self.assertEqual(app.sequence.current,'hall',app.sequence_status.get())
        self.assertTrue(app.sequence_power.get())

    def test_invalid_thrust_window_stops_only_the_fourth_experiment(self):
        app = self.app
        app.travel.set('19')
        app.workpiece_ready.set(True)
        app.sequence_start_button.invoke()
        self.assertEqual(app.sequence.current, 'hall', app.sequence_status.get())
        deadline = time.monotonic() + 60.
        while time.monotonic() < deadline:
            if app.sequence.phase in ('waiting', 'retry'):
                app._sequence_tick()
            app._poll_impl()
            self.cancel_timers()
            if app.sequence.phase == 'error':
                break
            time.sleep(.005)
        self.assertEqual((app.sequence.current, app.sequence.phase), ('thrust_scan', 'error'),
                         app.sequence_status.get())
        self.assertIn('无重叠', app.sequence_status.get())
        records = app.session.data['measurements']
        self.assertEqual([records[t]['state'] for t in ORDER[:3]], ['completed'] * 3)
        self.assertNotEqual(records.get('thrust_scan', {}).get('state'), 'completed')
        self.assertFalse((app.session.folder/'推力系数测量'/'自动往返原始数据'/'points.csv').exists())
        self.assertEqual(app.travel.get(), '19')
        self.assertIn('-14 至 -1 mm', app.views['thrust_scan']['recipe'].get())

    def run_independent_button(self, task):
        app = self.app
        self.assertIsNone(app.session)
        with (patch.object(app, '_sequence_prepare_stage_flash', wraps=app._sequence_prepare_stage_flash) as stage_write,
              patch.object(app, '_sequence_prior_ready') as prior):
            app.sequence_remeasure_buttons[task].invoke()
            self.assertEqual(app.sequence.single_task, task, app.sequence_status.get())
            self.finish()
            if task == 'hall':
                stage_write.assert_called_once_with('phase_hall')
                self.assertIn(('group10_lut', app.recipe()['motor_id']), app.engine.simulated_flash)
                self.assertIn('未进行实机复测', app.sequence_status.get())
            else:
                stage_write.assert_called_once_with('phase_comp')
            prior.assert_not_called()
        records = app.session.data['measurements']
        self.assertEqual({name for name, entry in records.items() if entry.get('state') == 'completed'}, {task})
        result = app.session.folder / records[task]['folder'] / '结果.json'
        self.assertTrue(result.is_file())
        self.assertTrue(records[task]['standalone'])
        self.assertFalse(app.sequence.active)
        return json.loads(result.read_text(encoding='utf-8-sig'))

    def test_standalone_hall_on_empty_workpiece(self):
        self.run_independent_button('hall')

    def test_standalone_phase_hall_on_empty_workpiece(self):
        result = self.run_independent_button('phase_hall')
        self.assertTrue(result.get('fits') or result.get('nine_point_fit'))
        comp = self.app.engine.simulated_flash['groups2_5_comp', self.app.recipe()['motor_id']]
        self.assertTrue(comp['verified'])
        self.assertEqual(comp['written_groups'], [2, 3, 4, 5])
        self.assertEqual([len(comp['groups'][g]) for g in (2, 3, 4, 5)], [9]*4)

    def test_single_phase_restart_after_readback_failure_does_not_rescan(self):
        from prod_sequence import SequenceController
        app = self.app
        with patch('prod_sequence_ui.verify_stage', side_effect=TimeoutError('回读超时')):
            app.sequence_remeasure_buttons['phase_hall'].invoke()
            deadline = time.monotonic() + 45.
            while app.sequence.phase != 'error' and time.monotonic() < deadline:
                if app.sequence.phase in ('waiting', 'retry'):
                    app._sequence_tick()
                app._poll_impl()
                self.cancel_timers()
                time.sleep(.005)
        self.assertIn('回读超时', app.sequence.error)
        self.assertTrue(app.sequence.single_phase_pending)
        original = app.session.data['measurements']['phase_hall']['started']
        state = json.loads((app.session.folder/'流程状态.json').read_text('utf-8-sig'))
        self.assertTrue(state['single_phase_pending'])
        app.sequence = SequenceController()
        self.errors.reset_mock()
        with patch.object(app, 'start_phase_hall') as scan:
            app.continue_experiment('phase_hall')
            self.assertTrue(app.sequence.single_phase_pending, app.sequence_status.get())
            self.finish()
            scan.assert_not_called()
        self.assertEqual(app.session.data['measurements']['phase_hall']['started'], original)
        self.assertIn('组 2～5', app.sequence_status.get())
        self.assertIsNone(app.sequence.current)

    def assert_missing_input_blocks(self, task):
        app = self.app
        with patch.object(app, '_sequence_prepare_stage_flash') as stage_write:
            app.sequence_remeasure_buttons[task].invoke()
            app._sequence_tick()
            self.assertEqual(app.sequence.phase, 'error', app.sequence_status.get())
            self.assertIn('前序', app.sequence.error)
            stage_write.assert_not_called()
            self.assertFalse(app.busy)

    def test_standalone_electrical_angle_on_empty_workpiece(self):
        self.assert_missing_input_blocks('elec_alignment')

    def test_standalone_thrust_on_empty_workpiece(self):
        self.assert_missing_input_blocks('thrust_scan')

    def test_failed_angle_record_blocks_single_thrust_without_change(self):
        from prod_report import Workpiece

        app = self.app
        session = Workpiece(app.results_root, app.recipe(), simulate=True)
        angle = session.start('elec_alignment')
        record = session.data['measurements']['elec_alignment']
        record.update(state='failed', error='磁栅到位复核失败')
        source = angle / 'B扫参采集设置.json'
        source.write_text('{"speed_mm_s":3}', encoding='utf-8')
        session.save()
        original = copy.deepcopy(record)
        self.assert_missing_input_blocks('thrust_scan')
        self.assertEqual(app.session.data['measurements']['elec_alignment'], original)
        self.assertEqual(json.loads(source.read_text(encoding='utf-8')), {'speed_mm_s': 3})
        self.assertNotIn('thrust_scan', app.session.data['measurements'])

    def test_single_angle_resume_retains_scope_without_shared_flow_file(self):
        from prod_report import Workpiece

        app = self.app
        session = Workpiece(app.results_root, app.recipe(), simulate=True)
        session.set_origin(app.positioning.reference_mm, app.positioning.axis_sign)
        session.start('elec_alignment', standalone=True)
        session.data['measurements']['elec_alignment'].update(state='stopped', error='操作者停止')
        session.save()
        with patch.object(app, '_sequence_prepare_stage_flash') as stage_write:
            app.sequence_continue_buttons['elec_alignment'].invoke()
            self.assertEqual(app.sequence.single_task, 'elec_alignment', app.sequence_status.get())
            app._sequence_tick()
            self.assertEqual(app.sequence.phase, 'error')
            self.assertIn('前序', app.sequence.error)
            stage_write.assert_not_called()
        self.assertEqual(set(app.session.data['measurements']), {'elec_alignment'})

    def test_launch_command_with_no_workpiece_cannot_authorize_power(self):
        app=self.app
        app.workpiece_ready.set(False)
        for command in (app.sequence_start_button, app.sequence_remeasure_buttons['elec_alignment']):
            command.invoke()
            self.assertFalse(app.sequence_power.get())
            self.assertFalse(app.sequence.active)
            self.assertIsNone(app.job)

    def test_lost_permission_fails_before_motion(self):
        app=self.app
        app.sequence_remeasure_buttons['hall'].invoke()
        self.assertTrue(app.sequence_power.get())
        app.sequence_power.set(False)
        with patch.object(app,'_sequence_launch') as launch:
            app._sequence_tick()
            self.cancel_timers()
            launch.assert_not_called()
            self.assertFalse(app.sequence_power.get())
            self.assertIn(app.sequence.phase,('error','cancelled'))

    def test_workpiece_and_external_connection_changes_clear_consent(self):
        app=self.app
        app.sequence_remeasure_buttons['hall'].invoke()
        self.assertTrue(app.sequence_power.get())
        app.serial.set('SIM-CONSENT-NEW-WORKPIECE')
        self.assertFalse(app.sequence_power.get())
        app.workpiece_ready.set(True)
        app.sequence_remeasure_buttons['hall'].invoke()
        self.assertTrue(app.sequence_power.get())
        app._sequence_connection_changed()
        self.assertFalse(app.sequence_power.get())

    def test_internal_ota_handoff_preserves_current_run_permit(self):
        app=self.app
        app.sequence_remeasure_buttons['hall'].invoke()
        self.assertTrue(app.sequence_power.get())
        app.sequence_ota_handoff=True
        app._sequence_connection_changed(ota_handoff=True)
        self.assertTrue(app.sequence_power.get())


if __name__ == '__main__':
    unittest.main()
