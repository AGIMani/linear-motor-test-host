"""In-memory Modbus tests, with a deterministic clock. No hardware is opened."""
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
from bench_rs485 import Endpoint, ProtocolError, ModbusReadTimeout
from bench_stepper import MotionBench
from test_dynamic_wire_timestamps import Clock, ClockSerial


class CutReply(ClockSerial):
    def __init__(self, clock, failures):
        super().__init__(clock, port='FORCE', reset_s=.001, reply_s=.011)
        self.failures = iter(failures)
        self.on_silence = None
        self.late = False

    def write(self, request):
        super().write(request)
        fault = next(self.failures, '')
        if fault == 'header':
            self.response.clear()
        elif fault == 'tail':
            del self.response[3:]
        elif fault == 'bad_header':
            self.response[0] = 4
            del self.response[3:]
        elif fault == 'crc':
            self.response[-1] ^= 1
        elif fault == 'late':
            self.late = True

    def read(self, size):
        if self.late:
            self.clock.advance(.20)
            self.late = False
        if not self.response:
            self.clock.advance(.005)
            if self.on_silence:
                self.on_silence()
            return b''
        return super().read(size)

    def registers(self):
        return [x['register'] for x in self.transactions]


class ForceRetryTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.enterContext(patch('bench_rs485.time.monotonic', side_effect=self.clock.mono))
        self.enterContext(patch('bench_rs485.time.time', side_effect=self.clock.host))
        self.force = Endpoint('force', 'FORCE', 19200, 3)
        self.scale = Endpoint('scale', 'SCALE', 19200, 2)
        self.stepper = Endpoint('stepper', 'MOTOR', 19200, 1, status_register=108)
        self.bench = MotionBench([self.force, self.scale, self.stepper], log=Mock())
        b = self.bench
        b._wait_io_gap = lambda e, delay: self.clock.advance(delay)
        b.running = True
        b.motion_inhibit.clear()
        b.motion_active = True
        b.guard = Mock(), 50., 1.
        b.stop_motion = Mock()
        self.before = NS(t=100., seq=41, value=1., unit_code=1)
        b.samples.update(force=self.before, scale=NS(t=100., value=-2.4),
                         stepper=NS(t=100., state=3, alarm=0))
        b._reading_sequences['force'] = 41
        self.enterContext(b.scale_position_trigger(lambda _: None))

    def trigger(self, port):
        b = self.bench
        fut = b.read_force_now()
        _, _, saved, operation = b.port_jobs['FORCE'].get_nowait()
        self.assertIs(saved, fut)
        return operation(port)

    def test_unit_tail_retry_is_bounded_and_keeps_original_force_time(self):
        port = CutReply(self.clock, ['', 'tail', ''])
        row = self.trigger(port)
        self.assertEqual(port.registers(), [0, 0xf014, 0xf014])
        self.assertEqual((row.seq, row.value, row.unit_code), (42, 2., 1))
        self.assertEqual(self.bench.io_errors[-1]['error'], 'Modbus timeout: 0/4 bytes')
        self.assertEqual(self.bench.io_errors[-1]['received_hex'], '030302')
        self.assertAlmostEqual(row.t, (port.transactions[0]['sent']+port.transactions[0]['received'])/2)
        self.assertLess(self.clock.mono()-port.transactions[0]['received'], .25)
        self.assertIs(self.bench.samples['force'], row)
        self.assertFalse(self.bench.error_totals())
        self.bench.stop_motion.assert_not_called()

    def test_missing_header_retry_still_enforces_force_limit(self):
        port = CutReply(self.clock, ['', 'header', ''])
        port.force = 80.
        self.trigger(port)
        self.assertEqual(port.registers(), [0, 0xf014, 0xf014])
        self.bench.stop_motion.assert_called_once()
        self.assertIn('受力超过', self.bench.stop_motion.call_args.kwargs['reason'])

    def test_persistent_timeout_is_one_failure_and_no_new_reading(self):
        port = CutReply(self.clock, ['', 'tail', 'tail'])
        with self.assertRaisesRegex(ModbusReadTimeout, '0/4'):
            self.trigger(port)
        self.assertEqual(port.registers(), [0, 0xf014, 0xf014])
        self.assertLessEqual(self.clock.mono()-port.transactions[0]['received'], .255001)
        self.assertIs(self.bench.samples['force'], self.before)
        self.assertEqual(self.bench.error_totals()['force'], 1)
        self.bench.stop_motion.assert_called_once()
        self.assertTrue(self.bench.stop_motion.call_args.kwargs['fast'])

    def test_no_retry_on_motion_stop(self):
        port = CutReply(self.clock, ['', 'tail'])
        port.on_silence = self.bench.motion_inhibit.set
        with self.assertRaises(ModbusReadTimeout):
            self.trigger(port)
        self.assertEqual(len(port.requests), 2)
        self.assertIs(self.bench.samples['force'], self.before)

    def test_no_retry_on_alarm_or_stale_feedback(self):
        for what in ('alarm', 'stale'):
            with self.subTest(what=what):
                b = self.bench
                b.samples['stepper'].alarm = 1024 if what == 'alarm' else 0
                b.samples['scale'].t = self.clock.mono() - (2. if what == 'stale' else 0.)
                port = CutReply(self.clock, ['', 'tail'])
                with self.assertRaisesRegex(ProtocolError, '1024|过期'):
                    b._poll_force(port, self.force, 42, force_first=True)
                self.assertEqual(len(port.requests), 2)

    def test_no_retry_of_value_corrupt_reply_or_other_devices(self):
        for failures, expected in ((['tail'], [0]), (['', 'crc'], [0, 0xf014]),
                                   (['', 'bad_header'], [0, 0xf014])):
            with self.subTest(failures=failures):
                port = CutReply(self.clock, failures)
                with self.assertRaises(ProtocolError):
                    self.bench._poll_force(port, self.force, 42, force_first=True)
                self.assertEqual(port.registers(), expected)
        for endpoint, reg, count in ((self.scale, 0x1000, 2), (self.stepper, 108, 2),
                                     (self.force, 0xf01f, 1)):
            port = CutReply(self.clock, ['tail'])
            with self.assertRaises(ProtocolError):
                self.bench._read(port, endpoint, reg, count)
            self.assertEqual(len(port.requests), 1)

    def test_changed_unit_and_late_or_invalid_retry_never_publish(self):
        for fault in ('late', 'crc', 'changed_unit'):
            with self.subTest(fault=fault):
                self.bench.samples['stepper'].t = self.bench.samples['scale'].t = self.before.t = self.clock.mono()
                port = CutReply(self.clock, ['', 'tail', fault])
                if fault == 'changed_unit':
                    port.unit = 0
                with self.assertRaises(ProtocolError):
                    self.bench._acquire_reading(port, self.force)
                self.assertEqual(len(port.requests), 3)
                self.assertIs(self.bench.samples['force'], self.before)

    def test_shared_port_or_outside_capture_does_not_retry(self):
        for shared in (True, False):
            with self.subTest(shared=shared):
                b = self.bench
                b.groups['FORCE'] = [self.force, self.scale] if shared else [self.force]
                if not shared:
                    b._position_trigger = None
                port = CutReply(self.clock, ['tail'])
                with self.assertRaises(ModbusReadTimeout):
                    b._read(port, self.force, 0xf014, 1)
                self.assertEqual(port.registers(), [0xf014])


if __name__ == '__main__':
    unittest.main()
