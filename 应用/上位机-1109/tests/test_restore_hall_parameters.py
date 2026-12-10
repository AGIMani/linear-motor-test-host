"""Offline coverage for restoring measured Hall parameters by workpiece identity."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, call, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]

import test_sequence_power_consent as ui_fixture
from prod_calibration import WeakHallSignalError
from prod_hall_setup import StrokeAdcCapture, load_stroke_parameters
from prod_report import Workpiece


VALUES = (2056., 2093.5, 347., 318.5)
EXTREMA = (1709, 2403, 1775, 2412)


def archive(root, index, identity, *, simulated=True, **changes):
    folder = root/'台架定位'/f'全行程ADC_20261118_170000_{index:06d}'
    folder.mkdir(parents=True)
    record = dict(completed=True, simulated=simulated, node=identity[2],
                  scope=[*identity, 1450., 'simulation' if simulated else 123456],
                  samples=241, error='', values=VALUES, extrema=EXTREMA)
    record.update(changes)
    (folder/'ADC计算结果.json').write_text(json.dumps(record), encoding='utf-8')
    return folder


class StrokeHistoryTests(unittest.TestCase):
    def test_flat_medium_channel_cannot_be_restored_over_a_later_failed_stroke(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            identity = ('测试', 'medium', 2, -17.)
            archive(root, 1, identity)
            weak_extrema = (1636, 2985, 3224, 3228)
            weak_values = (2310.5, 3226., 674.5, 2.)
            archive(root, 2, identity, extrema=weak_extrema, values=weak_values)
            with self.assertRaisesRegex(WeakHallSignalError, 'Cos 半峰峰值 2 '):
                load_stroke_parameters(root, identity, True)

            folder = root/'台架定位'/'全行程ADC_20261118_170000_000003'
            capture = StrokeAdcCapture(folder, identity, 2, simulated=True)
            capture.arm()
            for i in range(20):
                capture.note(Mock(telemetry_format='TLM3', sin_raw=weak_extrema[i % 2],
                                  cos_raw=3226, seq=i+1, t=capture.started+i*.01,
                                  host_s=i*.01, raw_hex=''))
            result = capture.finish(True)
            self.assertFalse(result['completed'])
            self.assertNotIn('values', result)
            self.assertEqual(result['extrema'], [1636, 2985, 3226, 3226])
            self.assertEqual(len((folder/'raw_hall.csv').read_text(encoding='utf-8-sig').splitlines()), 21)
            with self.assertRaisesRegex(WeakHallSignalError, 'Cos 半峰峰值 0 '):
                load_stroke_parameters(root, identity, True)
            archive(root, 4, identity)
            self.assertEqual(tuple(load_stroke_parameters(root, identity, True)['values']), VALUES)

    def test_real_measurement_rejects_weak_flash_before_positioning(self):
        from prod_workflow import RealMeasurements
        engine = Mock()
        engine.can.read_hall_parameters.return_value = ((2310.5, 3226., 674.5, 2.), 1)
        job = Mock(recipe=dict(profile='medium', motor_id=2, small_firmware=False,
                               settings=dict(passive_current_limit_counts=30)))
        with self.assertRaisesRegex(WeakHallSignalError, 'Cos 半峰峰值 2 '):
            RealMeasurements._hall_capture(engine, job, {})
        engine._move.assert_not_called()
        engine.can.save_hall_parameters.assert_not_called()

    def test_signal_check_identifies_either_medium_channel_and_accepts_resolvable_amplitudes(self):
        from prod_hall_setup import validate_params
        with self.assertRaisesRegex(WeakHallSignalError, 'Sin 半峰峰值 2 '):
            validate_params((2310., 3226., 2., 674.5), '中电机')
        for size, cos in [('中电机', 5.), ('小电机', 2.), ('大电机', 2.)]:
            with self.subTest(size=size):
                values = (2310., 3226., 674.5, cos)
                self.assertEqual(validate_params(values, size), values)

    def test_latest_valid_capture_requires_the_four_identity_fields_and_mode(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            identity = ('3', 'large', 6, -19.)
            archive(root, 1, identity, simulated=False)
            latest = archive(root, 2, identity, simulated=False)
            for index, foreign in enumerate((
                    ('other', 'large', 6, -19.), ('3', 'medium', 6, -19.),
                    ('3', 'large', 3, -19.), ('3', 'large', 6, 19.)), 3):
                archive(root, index, foreign, simulated=False)
            simulated = archive(root, 7, identity)
            archive(root, 8, identity, simulated=False, completed=False)
            archive(root, 9, identity, simulated=False, values=(0., 0., 0., 0.))
            self.assertEqual(Path(load_stroke_parameters(root, identity, False)['folder']), latest)
            self.assertEqual(Path(load_stroke_parameters(root, identity, True)['folder']), simulated)
            self.assertIsNone(load_stroke_parameters(root, ('unseen', *identity[1:]), False))

    def test_saved_board_parameters_require_matching_workpiece_and_flash_source(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            identity = ('511', 'large', 3, -19.)
            workpiece = root/'511'
            capture = workpiece/'六参数数据'
            raw = capture/'原始数据'
            raw.mkdir(parents=True)
            recipe = dict(serial='511', profile='large', motor_size='大电机', motor_id=3,
                          start_mm=0., end_mm=-19., small_firmware=False, settings={})
            hall = dict(state='completed', folder='六参数数据', recipe=recipe)
            index = dict(version=3, layout=2, serial='511', recipe=recipe, simulated=False,
                         measurements=dict(hall=hall), measurement_history=[])
            (workpiece/'工件记录.json').write_text(json.dumps(index), encoding='utf-8')
            (capture/'测试配置.json').write_text(json.dumps(dict(recipe=recipe, task='hall',
                                                         simulated=False)), encoding='utf-8')
            state = dict(state='completed', task='hall', simulated=False, error='')
            (capture/'运行状态.json').write_text(json.dumps(state), encoding='utf-8')
            cfg = dict(start_mm=0., end_mm=-19., can_motor_id=3, motor_size='大电机',
                       small_firmware=False, hall_parameters=list(VALUES), hall_parameters_source='Flash')
            profile = dict(motor_size='大电机', sin_offset=VALUES[0], cos_offset=VALUES[1],
                           sin_amplitude=VALUES[2], cos_amplitude=VALUES[3])
            source = dict(config=cfg, simulated=False, hall_position=dict(profile=profile))
            config_file = raw/'config.json'
            config_file.write_text(json.dumps(source), encoding='utf-8')
            board_record = load_stroke_parameters(root, identity, False)
            self.assertEqual(tuple(board_record['values']), VALUES)
            self.assertEqual(board_record['record_source'], 'flash_readback')
            for key, value in [('hall_parameters_source', '固件默认'), ('can_motor_id', 6),
                               ('end_mm', 19.)]:
                with self.subTest(key=key):
                    config_file.write_text(json.dumps(dict(source, config=dict(cfg, **{key:value}))),
                                           encoding='utf-8')
                    self.assertIsNone(load_stroke_parameters(root, identity, False))


class WorkpieceZeroAfterAdcTests(unittest.TestCase):
    def test_realigns_physical_origin_once_before_capture(self):
        from prod_hall_setup import align_workpiece_zero_after_adc

        engine = Mock()
        engine.bench.reference_mm, engine.bench.axis_sign = 98.2, -1
        job = Mock(resume=False, recipe={'settings': {'current_zero_limit_A': .05}})
        pending = dict(adc_rebase_at_mm=-2.1, zero_rad=.72)
        engine.can.recalculate_position_zero.return_value = dict(zero_rad=.21, datum=1, verified=True)
        check = Mock()
        with patch('bench_travel.stable_scale', side_effect=[Mock(value=-2.1), Mock(value=-.002), Mock(value=-.002)]):
            updated = align_workpiece_zero_after_adc(engine, job, pending, check)
            self.assertIs(align_workpiece_zero_after_adc(engine, job, updated, check), updated)
        engine._move.assert_called_once_with(job, 0., label='霍尔零角同步定位', check_can=check)
        engine.can.recalculate_position_zero.assert_called_once_with(tolerance=.1, limit_A=.05)
        self.assertIs(engine.bench.position_datum, updated)
        self.assertNotIn('adc_rebase_at_mm', updated)
        job.emit.assert_called_once_with('position_datum', updated)

    def test_rebases_without_extra_motion_within_zero_tolerance(self):
        from prod_hall_setup import align_workpiece_zero_after_adc

        for offset in (.041, .046, -.100, .100000000001):
            with self.subTest(offset=offset):
                engine, job = Mock(), Mock(resume=False, recipe={'settings': {'current_zero_limit_A': .05}})
                engine.can.recalculate_position_zero.return_value = dict(zero_rad=.21, verified=True)
                with patch('bench_travel.stable_scale', return_value=Mock(value=offset)):
                    proof = align_workpiece_zero_after_adc(engine, job, dict(adc_rebase_at_mm=-2), Mock())
                engine._move.assert_not_called()
                engine.can.recalculate_position_zero.assert_called_once_with(tolerance=.1, limit_A=.05)
                self.assertNotIn('adc_rebase_at_mm', proof)

    def test_rejects_resume_or_bad_arrival_before_writing(self):
        from prod_hall_setup import align_workpiece_zero_after_adc

        engine = Mock()
        job = Mock(resume=True)
        pending = dict(adc_rebase_at_mm=1.3)
        with self.assertRaisesRegex(ValueError, '断点'):
            align_workpiece_zero_after_adc(engine, job, pending, Mock())
        engine._move.assert_not_called()
        job.resume = False
        with patch('bench_travel.stable_scale', return_value=Mock(value=.101)), self.assertRaisesRegex(ValueError,'零点'):
            align_workpiece_zero_after_adc(engine, job, pending, Mock())
        engine.can.recalculate_position_zero.assert_not_called()
        job.emit.assert_not_called()


class RestoreHallParametersUITests(unittest.TestCase):
    def setUp(self):
        self.fixture = ui_fixture.SequencePowerConsentTests()
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.app = app = self.fixture.app
        self.session = app.session = Workpiece(app.results_root, app.recipe(), simulate=True)
        self.session.data['origin'] = dict(reference_mm=app.positioning.absolute_mm, axis_sign=1)
        self.session.save()
        identity = app._hall_setup_scope()[:4]
        self.folder = archive(app.results_root, 1, identity)
        app.hall_setup_pending = None
        app.engine.hall_parameters.clear()

        def in_order(action, done):
            try:
                value = action()
            except Exception as exc:
                done(None, str(exc))
            else:
                done(value, None)

        self.fixture.stack.enter_context(patch.object(app, '_background', side_effect=in_order))

    def assert_restored(self):
        app = self.app
        self.assertEqual([float(var.get()) for var in app.hall_setup_values], list(VALUES))
        self.assertEqual(app.hall_setup_pending['scope'], app._hall_setup_scope())
        self.assertEqual(Path(app.hall_setup_pending['folder']), self.folder)
        self.assertFalse(app.hall_flash_success.get())

    def test_restore_zero_loads_measured_values_and_one_click_saves_with_readback(self):
        app = self.app
        app.zero_ready = False
        app.positioning.reference_mm = None
        app.restore_zero_button.invoke()
        self.assertTrue(app.zero_ready)
        self.assert_restored()
        self.assertEqual(app.engine.hall_parameters, {})
        self.assertFalse((self.folder/'Flash校验结果.json').exists())

        with patch('tkinter.messagebox.askyesno') as confirm:
            app.hall_setup_save_button.invoke()
            confirm.assert_not_called()
        self.assertEqual(tuple(app.engine.hall_parameters[(app._profile_key(), int(app.motor.get()))]), VALUES)
        receipt = json.loads((self.folder/'Flash校验结果.json').read_text(encoding='utf-8'))
        self.assertTrue(receipt['verified'])
        self.assertTrue(receipt['simulated'])
        self.assertEqual(tuple(receipt['values']), VALUES)
        self.assertTrue(app.hall_flash_success.get())

    def test_changed_connected_node_blocks_pending_write(self):
        app = self.app
        app.restore_zero_button.invoke()
        self.assert_restored()
        app.sim_motor_id = int(app.motor.get()) + 1
        app.hall_setup_save_button.invoke()
        self.assertEqual(app.engine.hall_parameters, {})
        self.assertFalse((self.folder/'Flash校验结果.json').exists())

    def test_fresh_stroke_retains_its_original_save_confirmation(self):
        app = self.app
        app._begin_hall_stroke()
        app._end_hall_stroke(True)
        self.assertIsNotNone(app.hall_setup_pending)
        with patch('tkinter.messagebox.askyesno', return_value=False) as confirm:
            app.hall_setup_save_button.invoke()
            confirm.assert_called_once()
        self.assertEqual(app.engine.hall_parameters, {})

    def test_weak_medium_flash_is_visible_and_cannot_be_saved(self):
        app = self.app
        app.profile.set('中电机')
        app.motor.set('2')
        app.sim_motor_id = 2
        values = (2310.5, 3226., 674.5, 2.)
        scope = app._hall_setup_scope()
        app._show_hall_flash_readback(values)
        self.assertEqual([float(v.get()) for v in app.hall_setup_values], list(values))
        self.assertEqual(app.flash_verify_state['hall'][0], 'failed')
        self.assertIn('Cos 半峰峰值 2 ', app.flash_verify_state['hall'][1])
        app.hall_setup_pending = dict(scope=scope, values=values, simulated=True, restored=True)
        app.hall_setup_save_button.invoke()
        self.assertIn('Cos 半峰峰值 2 ', app.notice.get())
        app.hall_setup_power_off.set(True)
        app._hall_setup_flash(True)
        self.assertEqual(app.engine.hall_parameters, {})
        self.assertIn('Cos 半峰峰值 2 ', app.hall_setup_status.get())

    def test_real_write_path_uses_verified_can_method_only_after_button_click(self):
        app = self.app
        identity = app._hall_setup_scope()[:4]
        folder = archive(app.results_root, 2, identity, simulated=False)
        bench = Mock(running=True, reference_mm=1535.539)
        can = Mock(running=True, client=object(), motor_id=identity[2], channel=app.channel.get().strip())
        can.age.return_value = 0.01
        transport = Mock()
        bench.service.stop_motion = transport.stop
        can.disable_for_ota = transport.disable
        can.save_hall_parameters = transport.write_and_verify
        transport.write_and_verify.return_value = (VALUES, 1)
        with (patch.object(app, 'simulate', False), patch.object(app, 'bench', bench),
              patch.object(app, 'can', can), patch('bench_stepper.wait_stopped', transport.wait)):
            app.connect_motor()
            self.assertEqual(Path(app.hall_setup_pending['folder']), folder)
            self.assertEqual(transport.mock_calls, [])
            can.check.side_effect = ValueError('stale telemetry')
            app.hall_setup_save_button.invoke()
            self.assertEqual(transport.mock_calls, [])
            can.check.side_effect = None
            app.hall_setup_save_button.invoke()
            self.assertEqual(transport.mock_calls, [
                call.stop(), call.stop().result(2), call.wait(bench.service), call.disable(),
                call.write_and_verify(VALUES, cancel=app.hall_setup_cancel)])
            receipt = json.loads((folder/'Flash校验结果.json').read_text(encoding='utf-8'))
            self.assertTrue(receipt['verified'])
            self.assertFalse(receipt['simulated'])
            self.assertEqual(tuple(receipt['values']), VALUES)

    def test_adc_flash_rebases_at_any_stationary_scale_position(self):
        app = self.app
        node = int(app.motor.get())
        bench = Mock(running=True, reference_mm=1535.539, axis_sign=1)
        can = Mock(running=True, client=object(), motor_id=node, channel=app.channel.get().strip())
        original = dict(datum=1, zero_rad=.2, node=node)
        proof = dict(datum=2, zero_rad=.3, node=node)
        can.read_hall_parameters.return_value = ((2000., 2000., 300., 300.), 1)
        can.save_hall_parameters.return_value = (VALUES, 1)
        can.recalculate_position_zero.return_value = proof
        app.config_data['bench']['manual_arrival_mm'] = .02
        with (patch.object(app, 'simulate', False), patch.object(app, 'bench', bench),
              patch.object(app, 'can', can), patch('bench_stepper.wait_stopped'),
              patch('bench_travel.stable_scale') as scale):
            app.hall_setup_pending = dict(scope=app._hall_setup_scope(), simulated=False,
                restored=True, values=VALUES, folder=str(self.folder))

            def run_flash(entry, readings):
                can.reset_mock()
                scale.reset_mock()
                scale.side_effect = readings
                bench.position_datum = original.copy()
                app.sequence_hall_flash_started = False
                entry()

            for entry in (app.hall_setup_save_button.invoke, app._sequence_prepare_hall_flash):
                for before, after in ((0., 0.), (.038, .038), (.0501, .0501),
                                      (-.0501, -.0501), (.1, .1), (-.1, -.1), (.101, .101), (-2., -2.)):
                    with self.subTest(entry=entry.__name__, before=before, after=after):
                        run_flash(entry, [Mock(value=before), Mock(value=after), Mock(value=after)])
                        self.assertEqual(scale.call_args_list, [call(bench.service)]*3)
                        can.save_hall_parameters.assert_called_once_with(VALUES, cancel=app.hall_setup_cancel)
                        can.recalculate_position_zero.assert_called_once_with(tolerance=.1)
                        expected = dict(proof, reference_mm=bench.reference_mm, axis_sign=1, adc_rebase_at_mm=after)
                        for k, v in expected.items():
                            self.assertEqual(bench.position_datum[k], v)
                        self.assertEqual(app.zero_flash_receipt is not None, abs(after) <= .1)
                        self.assertTrue(app.hall_flash_success.get())

                with self.subTest(entry=entry.__name__, failure='before write'):
                    run_flash(entry, [RuntimeError('磁栅反馈过期')])
                    can.save_hall_parameters.assert_not_called()
                    can.recalculate_position_zero.assert_not_called()
                    self.assertEqual(bench.position_datum, original)
                    self.assertIn('磁栅反馈过期', app.hall_setup_status.get())
                    self.assertFalse(app.hall_flash_success.get())

                with self.subTest(entry=entry.__name__, failure='before rebase'):
                    run_flash(entry, [Mock(value=.15), RuntimeError('步进未停稳')])
                    can.save_hall_parameters.assert_called_once_with(VALUES, cancel=app.hall_setup_cancel)
                    can.recalculate_position_zero.assert_not_called()
                    self.assertIsNone(bench.position_datum)
                    self.assertIn('步进未停稳', app.hall_setup_status.get())
                    self.assertFalse(app.hall_flash_success.get())

    def test_firmware_handoff_does_not_restore_historical_candidate(self):
        app = self.app
        app.sim_can_connected = False
        with patch.object(app, '_restore_recorded_hall_setup', wraps=app._restore_recorded_hall_setup) as load:
            app.connect_motor(ota_handoff=True)
            self.assertTrue(app.sim_can_connected)
            load.assert_not_called()
        self.assertIsNone(app.hall_setup_pending)
        self.assertEqual(app.engine.hall_parameters, {})

    def test_same_node_reconnect_recovers_display_and_other_serial_never_inherits_it(self):
        app = self.app
        app.disconnect_motor()
        app.connect_motor()
        self.assert_restored()
        app.reconnect_motor()
        self.assert_restored()
        self.assertEqual(app.engine.hall_parameters, {})
        app.disconnect_motor()
        app.serial.set('other-workpiece-same-node')
        app.connect_motor()
        self.assertTrue(app.motor_connected())
        self.assertEqual([var.get() for var in app.hall_setup_values], ['—']*4)
        self.assertIsNone(app.hall_setup_pending)
        app.hall_setup_save_button.invoke()
        self.assertEqual(app.engine.hall_parameters, {})
        self.assertFalse((self.folder/'Flash校验结果.json').exists())


if __name__ == '__main__':
    unittest.main()

