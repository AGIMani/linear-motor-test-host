"""Exercise both sides of Restore's firmware gate with isolated receipts and no hardware."""
from pathlib import Path
from types import SimpleNamespace as NS
import sys
import time
import unittest
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
import test_firmware_directory_update as ota
import test_sequence_power_consent as ui
from prod_firmware import UNIFIED_VERSIONS
from prod_report import Workpiece


class RestoreFirmwareTests(unittest.TestCase):
    def setUp(self):
        fixture = self.fixture = ui.SequencePowerConsentTests()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        enter = fixture.stack.enter_context
        a = self.app = fixture.app
        a.session = Workpiece(a.results_root, a.recipe(), simulate=False)
        a.session.set_origin(1535.539, 1)
        self.node = int(a.motor.get())
        self.proof = dict(reference_mm=1535.539, axis_sign=1, node=self.node, from_flash=1,
                          zero_rad=0.25, datum=123, verified=True)
        a.session.data['position_datum'] = self.proof.copy()
        self.board = dict(node_id=self.node, version=1, active_slot=0, in_bootloader=False)
        can = self.can = Mock(client=object(), running=True, motor_id=self.node, channel=a.channel.get())
        can.latest_sample.side_effect = lambda: NS(t=time.monotonic(), packet=dict(
            telemetry_format='TLM3', hall_sin_raw=2056, hall_cos_raw=2020))
        can.verify_pre_ota_shutdown.return_value = {}
        can.verify_preflight_shutdown.return_value = {}
        can.read_firmware_version.side_effect = lambda **kwargs: self.board.copy()
        can.position_info.return_value = self.proof.copy()
        can.age.return_value = .01

        def disconnect():
            can.client, can.running = None, False

        def connect(channel, node):
            self.assertEqual((channel, node), (can.channel, can.motor_id))
            can.client, can.running = object(), True

        can.disconnect.side_effect = disconnect
        can.connect.side_effect = connect
        bench = self.bench = Mock(running=True, reference_mm=None, axis_sign=1, position_datum=None)
        bench.snapshot.side_effect = lambda: {'scale': NS(t=time.monotonic(), absolute_mm=1534.039)}
        enter(patch.object(a, 'bench', bench))
        enter(patch.object(a, 'can', can))
        enter(patch.object(a, 'simulate', False))
        enter(patch.object(a, '_refresh_devices'))
        enter(patch.object(a.positioning, 'stop'))
        enter(patch('prod_app.save_config'))
        enter(patch('bench_stepper.wait_stopped'))
        enter(patch('bench_travel.stable_scale'))
        enter(patch('prod_motion_origin.restore_motion_origin'))
        self.move = enter(patch.object(a, 'start_move'))
        self.auto = enter(patch.object(a, '_run_verified_auto_zero'))
        path = a.results_root/'offline_ota.pyw'
        path.touch()
        enter(patch.object(a, '_sequence_ota_path', return_value=path))
        self.flash = enter(patch('prod_sequence_ui.subprocess.Popen', side_effect=self.ota_success))
        a.sequence_power.set(False)
        a.auto_zero_reference_mm = None

    def ota_success(self, command, **kwargs):
        a = self.app
        self.assertFalse(self.can.running)
        self.assertFalse(a.zero_ready)
        self.can.position_info.assert_not_called()
        self.assertIn('--production-auto', command)
        request = a.sequence_ota_request
        self.assertEqual(request['small'], a.recipe()['profile']=='small')
        receipt = ota.DirectoryUpdateTests().receipt(request, version=UNIFIED_VERSIONS[request['small']])
        self.board.update(receipt['app'])
        return NS(returncode=0, poll=lambda: 0)

    def finish(self):
        a = self.app
        deadline = time.monotonic()+8.
        while a.busy or a._auto_zero_preparing():
            self.assertLess(time.monotonic(), deadline, a.move_status.get())
            a._poll_impl()
            a._sequence_tick()
            self.fixture.cancel_timers()
            time.sleep(.005)
        self.auto.assert_not_called()
        self.move.assert_not_called()
        self.can.recalculate_position_zero.assert_not_called()
        self.assertFalse(a.sequence_power.get())
        self.assertFalse(a.sequence.active)

    def test_restore_after_verified_ota_reuses_receipt_and_rechecks_live_app(self):
        a = self.app
        a.restore_zero_button.invoke()
        self.assertFalse(a.zero_ready)
        self.assertTrue(a._auto_zero_preparing())
        self.assertEqual(str(a.sequence_start_button['state']), 'disabled')
        self.can.position_info.assert_not_called()
        self.finish()
        self.assertTrue(a.zero_ready, a.notice.get())
        self.can.verify_pre_ota_shutdown.assert_called_once()
        self.can.verify_preflight_shutdown.assert_called_once()
        self.can.connect.assert_called_once()
        self.can.position_info.assert_called_once()
        self.can.save_position_zero.assert_not_called()
        self.bench.service.set_position_reference.assert_called_once_with(reference_mm=1535.539, axis_sign=1)
        self.assertEqual(self.bench.position_datum, self.proof)
        self.assertEqual(a.zero_flash_receipt, self.proof)
        first = a.sequence_ota_request
        a.restore_zero_button.invoke()
        self.finish()
        self.assertTrue(a.zero_ready, a.notice.get())
        self.assertIs(first, a.sequence_ota_request)
        self.assertEqual(self.can.read_firmware_version.call_count, 2)
        self.flash.assert_called_once()
        self.can.position_info.reset_mock()
        self.board['version'] = 99
        a.restore_zero_button.invoke()
        self.finish()
        self.assertTrue(a.zero_ready, a.notice.get())
        self.assertEqual(self.flash.call_count, 2)
        self.assertIsNot(first, a.sequence_ota_request)
        self.fixture.errors.assert_not_called()

    def test_resume_after_ota_requires_original_board_zero_without_rewriting(self):
        a = self.app
        a.session.data['measurements']['phase_hall'] = dict(state='stopped',
            origin=a.session.data['origin'].copy(), position_datum=self.proof.copy())
        a.sequence.current = 'phase_hall'
        a.sequence.cancel()
        self.can.position_info.return_value['zero_rad'] += 1.
        a.restore_origin()
        self.finish()
        self.assertFalse(a.zero_ready)
        self.assertIn('组 7', a.notice.get())
        self.can.save_position_zero.assert_not_called()
        self.can.position_info.return_value = self.proof.copy()
        a.restore_origin()
        self.finish()
        self.assertTrue(a.zero_ready, a.notice.get())
        self.flash.assert_called_once()
        self.assertEqual(self.can.position_info.call_count, 2)
        self.can.save_position_zero.assert_not_called()

    def test_normal_restore_reinstates_recorded_angle_if_flash_zero_missing(self):
        self.can.position_info.return_value['from_flash'] = 0
        self.can.save_position_zero.return_value = self.proof.copy()
        self.app.restore_origin()
        self.finish()
        self.assertTrue(self.app.zero_ready, self.app.notice.get())
        self.can.save_position_zero.assert_called_once()
        call = self.can.save_position_zero.call_args
        self.assertEqual(call.args, (self.proof['zero_rad'],))
        self.assertFalse(call.kwargs['verify_at_zero'])
        self.assertEqual(self.bench.position_datum, self.proof)

    def test_missing_hall_adc_after_ota_blocks_restore(self):
        self.can.latest_sample.side_effect = lambda: NS(t=time.monotonic(), packet=dict(
            telemetry_format='TLM3', hall_cos_raw=2020))
        self.app.restore_origin()
        self.finish()
        self.flash.assert_called_once()
        self.assertFalse(self.app.zero_ready)
        self.assertIn('ADC', self.app.move_status.get())
        self.can.position_info.assert_not_called()
        self.bench.service.set_position_reference.assert_not_called()

    def test_active_experiment_blocks_restore_without_resetting_hall_setup(self):
        a = self.app
        a.sequence.current, a.sequence.phase = 'hall', 'waiting'
        with patch.object(a, '_restore_recorded_hall_setup') as reload_hall:
            a.restore_origin()
            reload_hall.assert_not_called()
        self.assertTrue(a.sequence.active)
        self.assertFalse(a._auto_zero_preparing())
        self.assertIsNone(a.sequence_ota_request)
        self.assertIn('停止当前实验', a.notice.get())
        self.flash.assert_not_called()

    def test_failed_ota_never_restores_or_writes_zero(self):
        self.flash.side_effect = None
        self.flash.return_value = NS(returncode=1, poll=lambda: 1)
        self.app.restore_origin()
        self.finish()
        self.flash.assert_called_once()
        self.assertFalse(self.app.zero_ready)
        self.bench.service.set_position_reference.assert_not_called()
        self.can.position_info.assert_not_called()
        self.can.save_position_zero.assert_not_called()
        self.assertIn('恢复记录零点', self.app.move_status.get())
        self.fixture.errors.assert_called_once()

    def test_stop_or_switched_record_cannot_finish_a_pending_restore(self):
        a = self.app
        a.restore_origin()
        a._sequence_cancel('停止')
        self.finish()
        self.assertFalse(a.zero_ready)
        a.restore_origin()
        a.session = None
        self.finish()
        self.assertFalse(a.zero_ready)
        self.can.position_info.assert_not_called()
        self.flash.assert_not_called()

    def test_invalid_record_cannot_authorize_ota(self):
        a = self.app
        a.session.data['position_datum']['node'] += 1
        a.restore_origin()
        self.assertIsNone(a.sequence_ota_request)
        self.assertFalse(a._auto_zero_preparing())
        self.flash.assert_not_called()
        self.can.position_info.assert_not_called()
        self.assertIn('节点', a.notice.get())


if __name__ == '__main__':
    unittest.main()
