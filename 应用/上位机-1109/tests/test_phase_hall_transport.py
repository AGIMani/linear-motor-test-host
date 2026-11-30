"""Offline 0x206 readback, renewal and verified OFF on the production Hall scan."""
from contextlib import ExitStack
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
from bench_phase_pwm import PhaseHallPwmRun, PwmReceiver
from hcanbus_fd import CanMessage, CanTransmitError
from prod_phase_hall import PhaseHallJob, phase_hall_defaults
from prod_protocol import MotorCtrlClient
from test_vector_scan_transport import Bus, Clock


class PhaseBus(Bus):
    def send_fd(self, can_id, payload, *, timeout_ms):
        assert timeout_ms == 40 and payload[0] == self.node
        if can_id == 0x206:
            if payload[1] == 2:
                assert len(payload) == 16 and payload[10:14] == b'PWC1'
            else:
                assert len(payload) == 12 and not any(payload[10:])
        else:
            assert can_id == 0x221 and payload == bytes((self.node, 2, 3)).ljust(8, bytes(1))
        self.send_times.append(self.clock.t)
        self.fd_frames.append((can_id, payload))
        if self.tx_fault and self.tx_fault(self, can_id, payload):
            self.clock.sleep(.04)
            raise CanTransmitError(0, can_id, payload, 40, 0, 'TEC=248')
        super().send(CanMessage(can_id, payload))


class PhaseTransportTests(unittest.TestCase):
    def build(self):
        clock = Clock()
        bus = PhaseBus(clock, None, False, 0., None, 3)
        client = MotorCtrlClient(bus, 3)
        receiver = bus.receiver = PwmReceiver()
        config, _ = phase_hall_defaults('large', node=3, travel_mm=-19.)
        stack = self.enterContext(ExitStack())
        folder = stack.enter_context(tempfile.TemporaryDirectory())
        stack.enter_context(patch('bench_phase_pwm.time.monotonic', side_effect=lambda: clock.t))
        stack.enter_context(patch('bench_phase_pwm.time.sleep', side_effect=clock.sleep))
        run = PhaseHallPwmRun(client, receiver, config, folder, clock,
                              positioner=SimpleNamespace(check=Mock(), begin_window=Mock()))
        client.begin_power_session(clock, phase_hall=True)
        run.confirm_off()
        run.stage_send_zero()
        return run, bus

    def test_first_sample_survives_isolated_query_or_renewal_loss(self):
        for command in (1, 2):
            with self.subTest(command=command):
                run, bus = self.build()
                failed = []
                def lose_one(board, arb, data):
                    if not failed and arb == 0x206 and data[1] == command:
                        failed.append(len(board.fd_frames)-1)
                        return True
                    return False
                bus.tx_fault = lose_one
                samples = run.window(.50, collect=True, minimum_samples=5)
                self.assertGreaterEqual(len(samples), 5)
                self.assertEqual(len(failed), 1)
                index = failed[0]
                frames = bus.fd_frames
                self.assertEqual(frames[index+1][1][1], 2)
                for j in range(1, len(frames)):
                    if frames[j-1][0] == 0x206 and frames[j-1][1][1] == 1 and frames[j][1][1] == 2:
                        self.assertGreaterEqual(bus.send_times[j]-bus.send_times[j-1], .019)
                self.assertTrue(run.confirm_off().off_mask == 3)

    def test_both_full_phase_sweeps_complete_after_first_baseline_query_failure(self):
        run, bus = self.build()
        run.config.update(positions_mm=[0.], settle_s=.1, sample_s=.12)
        run.positioner = Mock()
        run.positioner.metadata.return_value = {}
        run.positioner.point_metadata.return_value = dict(position_mm=0., position_std_mm=0.)
        failed = []
        def lose_baseline_query(board, arb, data):
            if not failed and run.stage == 'sample' and data[1] == 2:
                failed.append(len(board.fd_frames))
                return True
            return False
        bus.tx_fault = lose_baseline_query
        with patch('bench_phase_hall_fit.export_fits'), patch('bench_phase_hall_plot.export_plots'):
            run.execute()
        self.assertEqual(run.state, 'completed', run.error)
        self.assertEqual(len(failed), 1)
        self.assertTrue(run.shutdown_confirmed)
        for phase in ('A', 'B'):
            points = [row for row in run.rows if row['phase'] == phase]
            values = [row['target_ccr'] for row in points]
            self.assertEqual((min(values), max(values)), (-4199, 4199))

    def test_persistent_outage_cannot_renew_and_only_off_recovery_is_sent(self):
        run, bus = self.build()
        boundary = len(bus.fd_frames)
        bus.tx_fault = lambda board, arb, data: board.recoveries == 0
        with self.assertRaisesRegex(RuntimeError, '复核失败'):
            run.window(.5)
        self.assertTrue(all(arb == 0x206 and data[1] == 2 for arb,data in bus.fd_frames[boundary:]))
        boundary = len(bus.fd_frames)
        run.shutdown()
        self.assertEqual(bus.recoveries, 1)
        self.assertTrue(run.shutdown_confirmed)
        self.assertTrue(all(data[1] != 1 for _,data in bus.fd_frames[boundary:]))

    def test_board_trip_or_wrong_ccr_prevents_further_power_commands(self):
        for mode in ('trip', 'mismatch', 'adc'):
            with self.subTest(mode=mode):
                run, bus = self.build()
                first = []
                def fault(board, arb, data):
                    if not first and data[1] == 2:
                        first.append(len(board.fd_frames)-1)
                        if mode == 'trip': board.firmware_overtemp_at = 0.
                        if mode == 'mismatch': board.ccr = (2,0,0,0)
                        return True
                    if mode == 'adc' and first and data[1] == 2:
                        board.sequence=run.latest.sample_seq-1
                    return False
                bus.tx_fault = fault
                with self.assertRaisesRegex(RuntimeError, '复核失败'):
                    run.window(.5)
                self.assertTrue(all(data[1] == 2 for _,data in bus.fd_frames[first[0]+1:]))

    def test_overcurrent_even_on_one_off_sample_is_persisted_and_cannot_restart(self):
        for when in ('sample', 'stop'):
            with self.subTest(when=when):
                base, bus = self.build()
                base.config.update(positions_mm=[0.], settle_s=.1, sample_s=.12)
                positioner = Mock()
                positioner.metadata.return_value = {}
                positioner.point_metadata.return_value = dict(position_mm=0., position_std_mm=0.)
                job = PhaseHallJob(base.client, base.receiver, base.config, base.folder, positioner,
                                   lambda *args: None)
                job.cancel = bus.clock
                fault_at = []
                receive = base.receiver.note
                def inject_once(payload):
                    if not fault_at and job.active_run.stage == when:
                        payload = bytearray(payload)
                        payload[40] = 1
                        fault_at.append(len(bus.fd_frames))
                    return receive(payload)
                base.receiver.note = inject_once
                with patch('bench_phase_hall_fit.export_fits'), patch('bench_phase_hall_plot.export_plots'):
                    job.run()
                self.assertEqual(job.state, 'failed', job.error)
                self.assertFalse(job.retryable)
                self.assertIn('ADC过流锁存', job.error)
                self.assertEqual(job.result['failure_snapshot']['fault_flags'], 1)
                self.assertFalse(job.active_run.skipped_points)
                self.assertTrue(job.active_run.shutdown_confirmed)
                self.assertTrue(all(data[1] != 1 for _,data in bus.fd_frames[fault_at[0]:]))

    def test_off_position_wait_recovers_one_lost_query_without_power_or_motion(self):
        run, bus = self.build()
        run.confirm_off()
        run.position_index = 5
        run.config['position_wait_s'] = .9
        loss = []
        def lose_query(board, arb, data):
            if run.stage == 'position_wait' and not loss and data[1] == 2:
                loss.append((len(board.fd_frames)-1, run.latest.sample_seq))
                return True
            return False
        bus.tx_fault = lose_query
        run.wait_before_position_measurement()
        self.assertEqual(bus.recoveries, 1)
        index, last_adc = loss[0]
        self.assertTrue(run.shutdown_confirmed)
        self.assertGreater(run.latest.sample_seq, last_adc)
        self.assertEqual(bus.fd_frames[index+1][1][1], 2)
        self.assertNotEqual(bus.fd_frames[index+1][1][-2:], bus.fd_frames[index][1][-2:])
        self.assertTrue(all(data[1] != 1 for _,data in bus.fd_frames[index:]))
        polls = [entry['t'] for entry in run.commands
                 if entry['stage'] == 'position_wait' and entry['status'] == 'sent']
        self.assertGreaterEqual(len(polls), 4)
        self.assertTrue(all(.099 < b-a < .17 for a,b in zip(polls,polls[1:])))
        run.positioner.check.assert_called()

    def test_off_wait_recovery_rejects_fault_current_cancel_or_missing_feedback(self):
        for mode in ('persistent', 'repeat', 'trip', 'residual', 'missing', 'cancel'):
            with self.subTest(mode=mode):
                run, bus = self.build()
                run.confirm_off()
                run.position_index = 5
                run.config['position_wait_s'] = 1.
                queries = []
                def fail(board, arb, data):
                    if data[1] != 2:
                        return False
                    queries.append(len(board.fd_frames)-1)
                    if len(queries) == 1:
                        if mode == 'cancel': board.clock.cancel_at = board.clock.t+.055
                        if mode == 'trip': board.firmware_overtemp_at = 0.
                        if mode == 'residual': board.residual_A = .2
                        if mode == 'missing': board.lose_off = True
                        return True
                    return mode == 'persistent' or (mode == 'repeat' and len(queries) == 3)
                bus.tx_fault = fail
                with self.assertRaises((RuntimeError, InterruptedError)):
                    run.wait_before_position_measurement()
                self.assertEqual(bus.recoveries, 1)
                self.assertTrue(all(data[1] == 2 for _,data in bus.fd_frames[queries[0]:]))

    def test_lost_off_or_residual_current_keeps_shutdown_unconfirmed(self):
        for mode in ('outage','current'):
            with self.subTest(mode=mode):
                run, bus = self.build()
                if mode == 'outage':
                    bus.tx_fault = lambda *args: True
                else:
                    bus.residual_A = .2
                with self.assertRaises(RuntimeError):
                    run.shutdown()
                self.assertFalse(run.shutdown_confirmed)


if __name__ == '__main__':
    unittest.main()
