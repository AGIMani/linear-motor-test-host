"""CAN fault evidence and the production reconnect button, all offline."""
from pathlib import Path
from types import SimpleNamespace
import struct
import sys
import threading
import time
import unittest
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]

from bench_phase_pwm import PwmReceiver
from hcanbus_fd import CanFdParams, HCanBusFd
from prod_devices import BenchLink, CanLink
import test_sequence_power_consent as ui_fixture


class CanRecoveryTests(unittest.TestCase):
    def test_controller_status_and_checked_reinitialization(self):
        dev = object.__new__(HCanBusFd)
        dev.channel, dev.params, dev.dll = 0, CanFdParams(), Mock()
        def report(_channel, address):
            address._obj.TECounter = 248
            address._obj.BusSatus = 0x12
            address._obj.ErrSatus = 3
            return 0
        dev.dll.CAN_GetStatus.side_effect = report
        detail = dev._status_note()
        self.assertIn('TEC=248 REC=0', detail)
        self.assertIn('BusSatus=0x12 ErrSatus=0x03', detail)
        self.assertNotIn('bus-off', detail)
        dev.dll.CAN_GetStatus.side_effect = None
        dev.dll.CAN_GetStatus.return_value = -1
        self.assertIn('错误计数未知', dev._status_note())
        dev.dll.CAN_Reset.return_value = 0
        dev.dll.CANFD_Init.return_value = -1
        with self.assertRaisesRegex(RuntimeError, 'CANFD_Init'):
            dev.recover()
        dev.dll.CAN_SetFilter.assert_not_called()

    def test_batch_receive_filters_node_and_preserves_adc_order(self):
        can = CanLink({'can': {'channel':'0', 'motor_id':2}})
        can.attach_pwm_receiver(PwmReceiver())
        def snapshot(seq):
            data = bytearray(64)
            data[:4] = b'PWC1'
            struct.pack_into('<II', data, 4, 7, seq)
            data[15] = 3
            struct.pack_into('<ffIIIII', data, 32, 59., .001374, 0, seq, 1, 500, 4199)
            return bytes(data)
        stop = threading.Event()
        bus = Mock()
        frames = [(0x362, False, snapshot(41)), (0x362, True, snapshot(70)),
                  (0x365, False, snapshot(80)), (0x362, False, snapshot(42))]
        def take_batch(size):
            self.assertEqual(size, 64)
            if frames:
                batch = frames.copy()
                frames.clear()
                return batch
            stop.set()
            return []
        bus.take_rx_batch.side_effect = take_batch
        can._rx_loop(bus, stop, 2)
        self.assertEqual([s.sample_seq for s in can.pwm_receiver.history()], [41,42])
        self.assertEqual(can.latest_pwm_snapshot().sample_seq, 42)
        bus.recv.assert_not_called()

    def test_standstill_requires_new_stopped_samples_and_all_three_live_inputs(self):
        bench = BenchLink({})
        service = bench.service = Mock(running=True, protection_error='')
        samples = 0
        force_delay = 0.
        def snapshot():
            nonlocal samples
            samples += 1
            now = time.monotonic()
            return dict(stepper=SimpleNamespace(t=now, seq=samples, speed_rps=0., position=9,
                                                state=2, alarm=0),
                        force=SimpleNamespace(t=now-force_delay), scale=SimpleNamespace(t=now)), {}
        service.snapshot.side_effect = snapshot
        bench.verify_standstill()
        self.assertGreaterEqual(samples, 3)
        service.stop_motion.assert_not_called()
        force_delay = 10.
        with self.assertRaisesRegex(RuntimeError, '测力回读过期'):
            bench.verify_standstill()

    def make_button_fixture(self):
        fixture = ui_fixture.SequencePowerConsentTests()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        app = fixture.app
        target = (app.channel.get().strip(), int(app.motor.get()))
        can = Mock(running=True, channel=target[0], motor_id=target[1])
        can.disable_and_verify.return_value = dict(channel=target[0], node_id=target[1], output_disabled_verified=True)
        bench = Mock(running=True)
        # This fixture stops at the waiting state, before any capture. The
        # angle button still needs a matching, completed Hall record in scope.
        from prod_report import CATEGORY, Workpiece
        session = Workpiece(app.results_root, app.recipe(), simulate=False)
        session.data['measurements']['hall'] = dict(state='completed', folder=CATEGORY['hall'], result={})
        session.save()
        return fixture, app, target, can, bench

    def test_all_measurement_buttons_recheck_on_current_links_and_keep_selected_scope(self):
        for action in ('continue', 'single', 'all'):
            with self.subTest(action=action):
                fixture, app, target, can, bench = self.make_button_fixture()
                buttons = {'continue':app.sequence_continue_buttons['elec_alignment'],
                           'single':app.sequence_remeasure_buttons['elec_alignment'], 'all':app.sequence_start_button}
                def background(check, done):
                    done(check(), None)
                with patch.object(app, 'simulate', False), patch.object(app, 'can', can), patch.object(app, 'bench', bench), \
                     patch.object(app, '_background', side_effect=background):
                    if action == 'continue':
                        app.remeasure_experiment('elec_alignment')
                        self.assertEqual(app.sequence.current, 'elec_alignment', app.sequence_status.get())
                        app._sequence_cancel('已暂停')
                    app.unconfirmed_pwm_target = target
                    app.unconfirmed_stepper_stop = True
                    buttons[action].invoke()
                    self.assertEqual(app.sequence.phase, 'waiting', app.sequence_status.get())
                    self.assertEqual(app.sequence.current, 'hall' if action == 'all' else 'elec_alignment')
                    self.assertEqual(app.sequence.single_task, None if action == 'all' else 'elec_alignment')
                    self.assertFalse(app.fault_latched)
                    self.assertTrue(app.sequence_power.get())
                    can.disable_and_verify.assert_called_once_with()
                    bench.verify_standstill.assert_called_once_with()
                    can.connect.assert_not_called()
                    bench.connect.assert_not_called()
                fixture.warnings.assert_not_called()
                fixture.errors.assert_not_called()
                fixture.doCleanups()

    def test_failed_check_and_stop_during_check_never_restart_or_open_a_dialog(self):
        fixture, app, target, can, bench = self.make_button_fixture()
        app.unconfirmed_pwm_target = target
        pending = []
        with patch.object(app, 'simulate', False), patch.object(app, 'can', can), patch.object(app, 'bench', bench), \
             patch.object(app, '_background', side_effect=lambda check, done: pending.append((check, done))):
            app.sequence_remeasure_buttons['elec_alignment'].invoke()
            check, done = pending.pop()
            can.disable_and_verify.side_effect = RuntimeError('未收到新的关断回读')
            with self.assertRaisesRegex(RuntimeError, '关断回读'):
                check()
            done(None, '未收到新的关断回读')
            self.assertEqual(app.unconfirmed_pwm_target, target)
            self.assertIn('未收到新的关断回读', app.sequence_status.get())
            self.assertFalse(app.sequence.active)
            can.disable_and_verify.side_effect = None
            app.sequence_remeasure_buttons['elec_alignment'].invoke()
            check, done = pending.pop()
            check()
            app._sequence_cancel('操作者停止')
            done(None, None)
            self.assertEqual(app.unconfirmed_pwm_target, target)
            self.assertFalse(app.sequence.active)
            app._latch_fault('工件记录保存失败：磁盘空间不足')
            app.sequence_remeasure_buttons['elec_alignment'].invoke()
            self.assertEqual(pending, [])
            self.assertIn('磁盘空间不足', app.sequence_status.get())
            fixture.warnings.assert_not_called()
            fixture.errors.assert_not_called()

    def test_original_connection_and_verified_off_required_to_release_interlock(self):
        fixture = ui_fixture.SequencePowerConsentTests()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        app = fixture.app
        target = (app.channel.get().strip(), int(app.motor.get()))
        app.unconfirmed_pwm_target = target
        app.fault_latched = False  # Reconnecting RS485 clears only its own generic latch.
        self.assertTrue(app.fault_latched)
        can = Mock(running=True, client=None)
        can.motor_id, can.channel = target[1], target[0]
        can.age.return_value = .01
        def run(action, done):
            try:
                value = action()
            except Exception as exc:
                done(None, str(exc))
            else:
                done(value, None)
        with patch.object(app, 'simulate', False), patch.object(app, 'can', can), \
             patch.object(app, '_background', side_effect=run), patch('prod_app.save_config'):
            alternate = '1' if target[0] == '0' else '0'
            app.channel.set(alternate)
            app.connect_motor()
            can.connect.assert_not_called()
            self.assertTrue(app.fault_latched)
            app.channel.set(target[0])
            can.disable_and_verify.side_effect = RuntimeError('关断回读过期')
            app.connect_motor()
            can.connect.assert_called_once_with(*target)
            self.assertTrue(app.fault_latched)
            can.disable_and_verify.side_effect = None
            can.disable_and_verify.return_value = dict(node_id=target[1], channel=alternate,
                                                       output_disabled_verified=True)
            app.connect_motor()
            self.assertEqual(app.unconfirmed_pwm_target, target)
            can.disable_and_verify.return_value['channel'] = target[0]
            app.fault_latched = True  # An independent stop fault still blocks the next run.
            app.connect_motor()
            self.assertIsNone(app.unconfirmed_pwm_target)
            self.assertTrue(app.fault_latched)
            app.fault_latched = False
            self.assertFalse(app.fault_latched)


if __name__ == '__main__':
    unittest.main()
