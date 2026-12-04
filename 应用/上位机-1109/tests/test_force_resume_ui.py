"""Exercise actual Tk buttons and workers with the simulated bench only."""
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


class ForceResumeUITests(unittest.TestCase):
    def test_resume_and_reopen_measurement_with_existing_force_offset(self):
        from prod_app import ProductionApp
        from prod_config import load_config
        from prod_calibration import read_csv
        from prod_dynamic_capture import dynamic_targets
        with tempfile.TemporaryDirectory() as directory:
            app = ProductionApp(config=copy.deepcopy(load_config()[0]),simulate=True,results=Path(directory))
            app.withdraw()
            def cancel_timers():
                # Delete callbacks from the widget that registered them, so
                # child widgets do not try to delete the same command on exit.
                widgets = [app]
                for widget in widgets:
                    widgets.extend(widget.children.values())
                for timer in app.tk.call('after','info'):
                    detail = app.tk.call('after','info',timer)
                    command = app.tk.splitlist(detail[0])[0]
                    app.tk.call('after','cancel',timer)
                    owner = next((w for w in widgets
                                  if command in (getattr(w,'_tclCommands',None) or [])),None)
                    if owner is not None:
                        owner.deletecommand(command)
            try:
                cancel_timers()
                app.serial.set('SIM-FORCE-ZERO-RESUME')
                recipe = app.recipe()
                app.positioning.connected = True
                app.positioning.reference_mm = 1535.539
                app.positioning.axis_sign = 1
                app.engine.position = 0.
                app.engine.delay = 0.
                app.zero_ready = True
                app.sim_can_connected = True
                app.sim_motor_id = recipe['motor_id']
                app.workpiece_ready.set(True)
                app.sequence_power.set(True)
                values = [2056.,2065.,347.,354.]
                app.engine.hall_parameters = {(recipe['profile'],recipe['motor_id']):values}
                app.hall_setup_pending = dict(scope=app._hall_setup_scope(),values=values,simulated=True)
                worker = [None]
                def poll():
                    if app.job is not None:worker[0]=app.job
                    app._poll_impl()
                    cancel_timers()
                    time.sleep(.005)
                def finish():
                    deadline = time.monotonic()+20.
                    while time.monotonic()<deadline:
                        if app.sequence.phase in ('waiting','retry'):app._sequence_tick()
                        poll()
                        if app.sequence.phase in ('completed','error','cancelled') and not app.busy:return
                    self.fail('UI did not finish: '+app.sequence_status.get())
                # Model the offset of a measurement taken with the earlier UI.
                app.engine.force_N = 5.
                app.engine.zero_force()
                self.assertEqual(app.engine.force_zero_offset_N,5.)
                calls = [0]
                original_wait = app.engine._wait
                def stop_on_eighth(job):
                    calls[0] += 1
                    if calls[0] == 8:job.cancel.set()
                    return original_wait(job)
                with patch('prod_sequence_ui.messagebox.showerror') as error, \
                     patch('prod_sequence_ui.messagebox.showwarning') as warning, \
                     patch('prod_sequence_ui.messagebox.askyesno', return_value=True):
                    with patch.object(app.engine,'_wait',side_effect=stop_on_eighth):
                        app.remeasure_experiment('hall')
                        self.assertTrue(app.sequence_power.get())
                        finish()
                    self.assertIsNotNone(worker[0],app.sequence_status.get())
                    self.assertEqual(worker[0].state,'stopped',worker[0].error)
                    folder = worker[0].folder
                    first_elapsed = app.session.data['measurements']['hall']['elapsed_s']
                    raw = folder/'原始数据'
                    self.assertEqual(len(read_csv(raw/'force_points.csv')),7)
                    before = (raw/'force_points.csv').read_bytes()
                    # Worker cancellation produces the existing pause notice.
                    self.assertIn('已采集的原始记录保留',error.call_args.args[1])
                    error.reset_mock()
                    self.assertTrue(app.sequence_power.get())
                    self.assertFalse(app.hall_resume_button.instate(['disabled']))
                    app.hall_resume_button.invoke()
                    finish()
                    self.assertEqual(worker[0].state,'completed',worker[0].error)
                    self.assertEqual(worker[0].folder,folder)
                    self.assertEqual(app.sequence.states['hall'],'done',app.sequence_status.get())
                    self.assertEqual(app.session.data['measurements']['hall']['state'],'completed')
                    error.assert_not_called();warning.assert_not_called()
                result = json.loads((folder/'结果.json').read_text(encoding='utf8'))
                self.assertTrue(result['hall_fitted'])
                self.assertAlmostEqual(result['force']['friction_mean_abs_N'],.8)
                self.assertEqual(result['force_zero']['offset_N'],5.)
                total = len(dynamic_targets(dict(start_mm=0.,end_mm=recipe['end_mm'],cycles=1,step_mm=.3)))
                self.assertEqual(len(read_csv(raw/'force_points.csv')),total)
                self.assertEqual((raw/'previous_capture/segment_1/force_points.csv').read_bytes(),before)
                self.assertTrue((folder/'测量曲线.png').is_file())
                saved_points = (raw/'force_points.csv').read_bytes()
                app.engine.reset_force_zero()
                app.load_workpiece(app.session.folder)
                record = app.session.data['measurements']['hall']
                from prod_timing import clock_text
                self.assertGreater(record['elapsed_s'], first_elapsed)
                self.assertEqual(app.sequence_timers['hall'].get(), clock_text(record['elapsed_s']))
                reopened = record['result']
                self.assertEqual(reopened['force_zero'], result['force_zero'])
                self.assertEqual(reopened['force']['pairs'], result['force']['pairs'])
                self.assertEqual(app.engine.force_zero_offset_N, 0.)
                self.assertEqual((raw/'force_points.csv').read_bytes(), saved_points)
            finally:
                app.destroyed = True
                if app.job is not None and app.job.is_alive():
                    app.job.request_stop();app.job.join(5.)
                cancel_timers()
                app.destroy()


if __name__ == '__main__':
    unittest.main()
