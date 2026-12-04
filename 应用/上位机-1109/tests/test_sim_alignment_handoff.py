"""Simulation handoff regressions; no serial/CAN device is opened."""
import copy
from functools import partial
import json
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
from prod_config import load_config
from prod_hall_setup import HallSetupPanel
from prod_positioning import SimPositioning
from prod_sequence import ORDER
from prod_sequence_ui import SequencePanel
import test_sequence_ui_order as order_tests
Variable = order_tests.Variable


class SimulatedOriginTests(unittest.TestCase):
    def harness(self, reference=1535.539, sign=-1):
        h = order_tests.SequenceUiOrderTests().start_harness()
        h.sequence.start()
        h.sequence_power.set(True)
        h.session = NS(data={})
        h._invalidate_origin = Mock()
        h.simulate = True
        h.zero_ready = False
        h.config_data = {'production': {'coordinate_sign': sign}}
        h.engine = NS(position=-4., origin_context=None)
        h.positioning = SimPositioning(h.config_data, h.engine)
        h.positioning.connected = True
        h.positioning.reference_mm = reference
        h.positioning.axis_sign = sign
        h.positioning.absolute_mm = 1540.
        h._set_zero_status = Mock(side_effect=lambda _message,ready:setattr(h,'zero_ready',ready))
        h._sequence_prepare_simulated_origin = partial(SequencePanel._sequence_prepare_simulated_origin,h)
        h.serial = Variable('order-check');h.motor=Variable('2');h.travel=Variable('1.5')
        h._profile_key = lambda:'medium'
        h.hall_setup_pending = dict(scope=HallSetupPanel._hall_setup_scope(h),values=[2056,2065,347,354],simulated=True)
        return h

    def prepare_tick(self, h):
        h.destroyed=False
        h.sequence_recipe=h.recipe();h.sequence_channel=h.channel.get()
        h.sequence_flash_notice_open=False;h.sequence_firmware_refreshing=False
        h.sequence_flash_query=False;h.sequence_firmware_note=Variable()
        h.motor_connected=Mock(return_value=True)
        h._auto_zero_preparing=Mock(return_value=False)
        h._sequence_prior_ready=Mock(return_value=(True,''))
        h._sequence_firmware_ready=Mock(return_value=(True,'verified'))
        h._sequence_refresh_flash=Mock();h._sequence_flash_ready=Mock(return_value=True)
        h._sequence_wait=Mock();h._sequence_tick=Mock();h.after=Mock()
        h.sequence_due=0.

    def test_existing_virtual_frame_and_flash_scope_are_preserved(self):
        h=self.harness()
        scope=HallSetupPanel._hall_setup_scope(h)
        original=copy.deepcopy(h.session.data)
        with patch.object(h.positioning,'set_zero',wraps=h.positioning.set_zero) as set_zero:
            self.assertTrue(SequencePanel._sequence_prepare_simulated_origin(h))
        set_zero.assert_not_called()
        self.assertEqual((h.positioning.reference_mm,h.positioning.axis_sign,h.engine.position),
                         (1535.539,-1,-4.))
        self.assertEqual(h.engine.origin_context,[1535.539,-1])
        self.assertTrue(h.zero_ready)
        self.assertTrue(h.workpiece_ready.get());self.assertTrue(h.sequence_power.get())
        self.assertEqual(scope,HallSetupPanel._hall_setup_scope(h))
        self.assertEqual(h.hall_setup_pending['scope'],scope)
        self.assertEqual(h.session.data,original)
        h._invalidate_origin.assert_not_called()
        self.assertEqual((h.sequence.current,h.sequence.phase),('hall','waiting'))

    def test_missing_virtual_origin_is_established_without_changing_consent(self):
        h=self.harness(reference=None,sign=-1)
        h.sequence_power.set(False)
        self.assertTrue(SequencePanel._sequence_prepare_simulated_origin(h))
        self.assertEqual(h.positioning.reference_mm,1540.)
        self.assertEqual(h.positioning.axis_sign,-1)
        self.assertEqual(h.engine.position,0.)
        self.assertEqual(h.engine.origin_context,[1540.,-1])
        self.assertTrue(h.zero_ready)
        self.assertFalse(h.sequence_power.get())

    def test_cancelled_power_or_workpiece_permission_is_not_rechecked(self):
        for missing in ('power','workpiece'):
            with self.subTest(missing=missing):
                h=self.harness()
                (h.sequence_power if missing=='power' else h.workpiece_ready).set(False)
                h._sequence_fail = Mock()
                self.prepare_tick(h)
                SequencePanel._sequence_tick(h)
                self.assertFalse((h.sequence_power if missing=='power' else h.workpiece_ready).get())
                h._sequence_launch.assert_not_called()
                h._sequence_fail.assert_called_once()

    def test_origin_helper_cannot_run_on_real_or_disconnected_bench(self):
        for issue in ('real','disconnected'):
            with self.subTest(issue=issue):
                h=self.harness(reference=None)
                if issue=='real':h.simulate=False
                else:h.bench_connected.return_value=False
                with patch.object(h.positioning,'set_zero',wraps=h.positioning.set_zero) as set_zero:
                    self.assertFalse(SequencePanel._sequence_prepare_simulated_origin(h))
                set_zero.assert_not_called()
                self.assertFalse(h.zero_ready)
                self.assertIsNone(h.engine.origin_context)


class SimulatedHallIntegrationTests(unittest.TestCase):
    def test_automatic_hall_baseline_handoff_completes_compensated_vector_job(self):
        self.check_handoff(pause=False)

    def test_continue_button_recovers_stationary_offset_and_writes_new_report(self):
        self.check_handoff(pause=True)

    @patch('prod_phase_hall.SimPhaseHallJob._wait_before_position_measurement')
    @patch('prod_vector_scan._wait_simulated_angle')
    def check_handoff(self,wait_between_angles,_wait_phase_pos,*,pause):
        from prod_app import ProductionApp
        with tempfile.TemporaryDirectory() as directory:
            app=ProductionApp(config=copy.deepcopy(load_config()[0]),simulate=True,results=Path(directory))
            app.withdraw()
            def cancel_timers():
                # Keep widget-owned callback commands until their widgets are destroyed.
                for timer in app.tk.call('after', 'info'):
                    app.tk.call('after', 'cancel', timer)
            worker=None
            try:
                cancel_timers()
                app.serial.set('SIM-HANDOFF-REGRESSION')
                app.travel.set('-19')
                self.assertEqual(float(app.dynamic_speed_var.get()), 1.)
                app.dynamic_speed_var.set('2')
                self.assertTrue(app.apply_dynamic_speed())
                self.assertEqual(app.recipe()['settings']['dynamic_force_speed_mm_s'], 2.)
                recipe=app.recipe()
                app.positioning.connected=True
                app.positioning.reference_mm=1535.539
                app.positioning.axis_sign=1
                app.engine.position=0.;app.engine.delay=0.
                app.zero_ready=False
                app.sim_can_connected=True;app.sim_motor_id=recipe['motor_id']
                app.workpiece_ready.set(True);app.sequence_power.set(True)
                values=[2056.,2065.,347.,354.]
                app.engine.hall_parameters={(recipe['profile'],recipe['motor_id']):values}
                app.hall_setup_pending=dict(scope=app._hall_setup_scope(),values=values,simulated=True)
                app.start_sequence()
                self.assertEqual(app.sequence.current,'hall',app.sequence_status.get())
                self.assertTrue(app.sequence_power.get())
                self.assertTrue(app.workpiece_ready.get())
                from prod_fixed_angle import AnglePaused
                from prod_kb_sweep import _sim_eval_b as real_sim_eval_b
                from contextlib import nullcontext
                workers={}
                paused,continued,visits=False,False,[]
                def interrupt_once(rec,cfg_b,grid,k_ruler,true_b,b_deg,*,stage,trial_order):
                    nonlocal paused
                    if len(visits)==2 and not paused:
                        paused=True
                        raise AnglePaused('测试测点待复测，点击“继续”')
                    visits.append(round(float(b_deg),4))
                    return real_sim_eval_b(rec,cfg_b,grid,k_ruler,true_b,b_deg,stage=stage,trial_order=trial_order)
                hook = patch('prod_kb_sweep._sim_eval_b',interrupt_once) if pause else nullcontext()
                with hook, patch('prod_sequence_ui.messagebox.showerror') as error, \
                     patch('prod_sequence_ui.messagebox.showwarning') as warning:
                    deadline=time.monotonic()+60.
                    while time.monotonic()<deadline and app.sequence.current in ORDER:
                        if app.sequence.phase=='waiting':app._sequence_tick()
                        if app.job is not None:
                            workers[app.job.task]=app.job
                            worker=app.job
                        if app.phase_job is not None:
                            workers['phase_hall']=app.phase_job
                        app._poll_impl()
                        cancel_timers()
                        if pause and paused and not continued and app.sequence.phase=='cancelled':
                            self.assertEqual(workers['elec_alignment'].state,'stopped')
                            self.assertTrue(workers['elec_alignment'].checkpoint_pause)
                            button=app.sequence_continue_buttons['elec_alignment']
                            self.assertEqual(str(button['state']),'normal')
                            continued=True
                            button.invoke()
                        if app.sequence.phase in ('error','cancelled'):break
                        time.sleep(.005)
                    self.assertEqual(tuple(workers), ('hall', 'phase_hall', 'elec_alignment', 'thrust_scan'), app.sequence_status.get())
                    self.assertEqual(workers['thrust_scan'].result['complete_scans'], list(range(1, 9)))
                    self.assertEqual(workers['elec_alignment'].result['force_compensation']['state'], 'applied')
                    self.assertEqual(workers['elec_alignment'].state,'completed',workers['elec_alignment'].error)
                    elec_res = workers['elec_alignment'].result
                    self.assertEqual(elec_res['calibration_schema'],'kb_b_sweep_v1')
                    self.assertTrue(elec_res['measurement_complete'])
                    self.assertLess(elec_res['best_net_force_N'], 0.0)
                    self.assertEqual(elec_res['actual_speed_mm_s'], 3.)
                    self.assertEqual(elec_res['scan_config']['speed_mm_s'], 3.)
                    from prod_timing import clock_text
                    for task in ORDER:
                        record = app.session.data['measurements'][task]
                        self.assertGreater(record['elapsed_s'], 0.)
                        self.assertEqual(app.sequence_timers[task].get(), clock_text(record['elapsed_s']))
                    self.assertTrue(all(app.flash_verify_state[key][0] == 'done' for key in ('lut', 'comp', 'kb')))
                    self.assertGreater(elec_res['best_kt_N_per_A'], 0.)
                    self.assertEqual(list(dict.fromkeys(row['stage'] for row in elec_res['scan'])), ['coarse', 'medium', 'fine'])
                    self.assertEqual(len(elec_res['scan']), elec_res['scan_config']['planned_points'])
                    angle_dir = app.session.folder / '电角度标定'
                    self.assertTrue((angle_dir/'B扫参曲线.png').is_file())
                    self.assertTrue((angle_dir/'B扫参汇总.csv').is_file())
                    receipt = json.loads((angle_dir/'电角度KB写板回读.json').read_text(encoding='utf-8-sig'))
                    self.assertEqual(receipt, elec_res['kb_flash_receipt'])
                    self.assertTrue(receipt['verified'])
                    self.assertEqual(receipt['from_flash'], 1)
                    self.assertEqual((receipt['k_rad_per_mm'], receipt['b_rad']),
                                     (elec_res['best_k_board'], elec_res['best_b_board']))
                    verification = json.loads((app.session.folder/'重要数据汇总/参数下发Flash校验.json').read_text(encoding='utf-8-sig'))
                    group9 = verification['elec_kb_group9']
                    self.assertTrue(group9['verified'])
                    self.assertTrue(group9['reused'])
                    self.assertEqual(group9['from_flash'], 1)
                    self.assertAlmostEqual(group9['k_rad_per_mm'], elec_res['best_k_board'], places=5)
                    self.assertAlmostEqual(group9['b_rad'], elec_res['best_b_board'], places=5)
                    if pause:
                        self.assertTrue(continued)
                        self.assertEqual(len(visits),len(set(visits)))
                        self.assertEqual(app.session.data['measurements']['elec_alignment']['attempts'],2)
                        self.assertTrue((angle_dir/'B扫参断点.json').is_file())
                    html = app.session.report_path().read_text('utf8')
                    self.assertIn('去回程平均净推力 (N)', html)
                    self.assertIn('板端斜率 K_board', html)
                    self.assertIn('等效推力系数', html)
                    self.assertIn('板端 Flash 参数下发与回读校验汇总', html)
                    self.assertIn('电角度标定（Kx+B 往返扫参', html)
                    self.assertGreater(len(app.views['elec_alignment']['vector_table'].get_children()), 1)
                    self.assertIsNotNone(worker,app.sequence_status.get())
                    if worker is not None:worker.join(2.)
                    self.assertEqual(worker.state,'completed',worker.error)
                    self.assertEqual(app.sequence.states['hall'],'done',app.sequence_status.get())
                    self.assertEqual(app.sequence.states['phase_hall'],'done',app.sequence_status.get())
                    self.assertEqual(app.sequence.states['elec_alignment'],'done',app.sequence_status.get())
                    self.assertEqual(app.sequence.phase,'completed')
                    self.assertIsNone(app.sequence.current)
                    self.assertEqual(app.session.data['measurements']['hall']['state'],'completed')
                    error.assert_not_called();warning.assert_not_called()
                result_path=app.session.folder/'位置补偿表数据/结果.json'
                result=json.loads(result_path.read_text(encoding='utf-8'))
                self.assertNotIn('speed_sweep', result)
                self.assertFalse((result_path.parent/'三档往返.json').exists())
                self.assertFalse((result_path.parent/'分速度测量').exists())
                config = json.loads((result_path.parent/'原始数据/config.json').read_text(encoding='utf-8'))['config']
                self.assertEqual((config['speed_mm_s'], config['cycles']), (1., 1))
                self.assertEqual(result['recipe']['settings']['dynamic_force_speed_mm_s'],1.)
                self.assertEqual(float(app.dynamic_speed_var.get()), 2.)
                self.assertTrue(result['hall_fitted'])
                self.assertGreater(result['force']['counts']['paired'],0)
                self.assertTrue((result_path.parent/'测量曲线.png').is_file())
                self.assertTrue(app.zero_ready)
                self.assertTrue(app.workpiece_ready.get() and app.sequence_power.get())
                self.assertIsNone(app.phase_job)
                self.assertNotIn('thrust',app.session.data['measurements'])
            finally:
                if worker is not None and worker.is_alive():
                    worker.request_stop();worker.join(5.)
                cancel_timers()
                app.destroy()


if __name__=='__main__':
    unittest.main()
