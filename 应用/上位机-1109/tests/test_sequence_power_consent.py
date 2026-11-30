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
                self.assertTrue((app.session.folder/record['folder']/'结果.json').is_file())
        app.sequence_start_button.invoke()
        self.assertEqual(app.sequence.current,'hall',app.sequence_status.get())
        self.assertTrue(app.sequence_power.get())

    def test_vector_scan_requires_the_workpiece_force_baseline(self):
        app = self.app
        app.sequence_remeasure_buttons['elec_alignment'].invoke()
        self.assertFalse(app.sequence.active)
        self.assertIsNone(app.job)
        self.assertIn('1 mm/s', app.sequence_status.get())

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
