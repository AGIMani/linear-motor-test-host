"""Sensor response setup through real owner queues and in-memory Modbus frames."""
import copy
from pathlib import Path
import struct
import sys
import threading
import time
import unittest
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
from bench_force_response import assess_force_response, capture_force_response
from bench_rs485 import Endpoint, ProtocolError, crc16
from bench_stepper import MotionBench
from test_dynamic_force_bus import MemorySerial, wait_until


class ResponseSerial(MemorySerial):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.filter = 1
        self.rate = 640
        self.response_requests = []

    def write(self, request):
        super().write(request)
        register = int.from_bytes(request[2:4], 'big')
        if register in (0xF01F, 0xF03C):
            self.response_requests.append(bytes(request))
            assert self.port == 'FORCE', 'response parameters must use force endpoint'
            assert request[1] == 3, 'automatic write protocol has not been confirmed'
            value = self.filter if register == 0xF01F else self.rate
            body = bytes((request[0], 3, 2))+struct.pack('>H', value)
            self.response = bytearray(body+struct.pack('<H', crc16(body)))


class ForceResponseTests(unittest.TestCase):
    def setUp(self):
        endpoints = [Endpoint('scale', 'SCALE', 19200, 2, .01),
                     Endpoint('force', 'FORCE', 19200, 3, .01),
                     Endpoint('stepper', 'MOTOR', 19200, 1, .01, status_register=108)]
        self.bench = MotionBench(endpoints, serial_factory=ResponseSerial)
        self.bench.start()
        self.addCleanup(self.bench.close)
        wait_until(lambda: len(self.bench.snapshot()[0]) == 3)
        self.force = self.bench.ports['FORCE']
        self.records = []
        self.log = Mock()

    def record(self, value):
        self.records.append(copy.deepcopy(value))

    def test_read_only_assessment_uses_force_owner_and_preserves_filter(self):
        self.force.filter = 25
        check = Mock()
        report = assess_force_response(self.bench, check)
        self.assertEqual(report['mode'], 'filtered')
        self.assertEqual((report['filter_before'], report['filter_active'], report['rate_raw']), (25,25,640))
        self.assertEqual(self.force.filter, 25)
        self.assertEqual([int.from_bytes(r[2:4], 'big') for r in self.force.response_requests], [0xF01F,0xF03C])
        self.assertTrue(all(r[1] == 3 and r[0] == 3 for r in self.force.response_requests))
        self.assertNotEqual(self.force.owner, threading.get_ident())
        check.assert_called()
        for transaction in report['transactions']:
            self.assertTrue(transaction['request_hex'])
            self.assertTrue(transaction['response_hex'])
            self.assertGreaterEqual(transaction['receive_mono_s'], transaction['request_mono_s'])

    def test_already_unfiltered_context_never_writes(self):
        with capture_force_response(self.bench, Mock(), self.log, self.record) as report:
            self.assertEqual(report['filter_active'], 1)
            self.assertEqual(report['status'], 'active')
            self.assertTrue(report['read_only'])
            self.assertFalse(report['automatically_configured'])
        self.assertEqual(report['status'], 'completed')
        self.assertEqual(self.records[-1]['postcheck_status'], 'verified')
        self.assertEqual([int.from_bytes(r[2:4], 'big') for r in self.force.response_requests],
                         [0xF01F,0xF03C,0xF01F,0xF03C])
        self.assertTrue(all(r[1] == 3 for r in self.force.response_requests))

    def test_filtered_capture_accepts_and_records_the_existing_setting(self):
        for depth in (25, 50):
            with self.subTest(depth=depth):
                self.force.filter = depth
                self.force.response_requests.clear()
                with capture_force_response(self.bench, Mock(), self.log, self.record) as report:
                    self.assertEqual((report['mode'], report['filter_active']), ('filtered', depth))
                    self.assertEqual(report['status'], 'active')
                saved = self.records[-1]
                self.assertEqual((saved['status'], saved['postcheck_status']), ('completed', 'verified'))
                self.assertEqual((saved['filter_before'], saved['filter_after'], self.force.filter), (depth, depth, depth))
                self.assertEqual((saved['rate_raw'], saved['rate_after_raw']), (640, 640))
                self.assertEqual([(r[1], int.from_bytes(r[2:4], 'big')) for r in self.force.response_requests],
                                 [(3, 0xF01F), (3, 0xF03C)] * 2)

    def test_unknown_parameter_values_are_rejected(self):
        for filter_value, rate in ((0,640),(51,640),(1,123)):
            with self.subTest(filter=filter_value, rate=rate):
                self.force.filter, self.force.rate = filter_value, rate
                with self.assertRaises(ProtocolError):
                    assess_force_response(self.bench, Mock())

    def test_context_body_failure_is_recorded(self):
        with self.assertRaisesRegex(RuntimeError, 'capture failure'):
            with capture_force_response(self.bench, Mock(), self.log, self.record):
                raise RuntimeError('capture failure')
        self.assertEqual(self.records[-1]['status'], 'failed')
        self.assertIn('capture failure', self.records[-1]['error'])

    def test_changed_filter_or_rate_at_exit_prevents_success(self):
        for initial, field, value in ((1, 'filter', 25), (25, 'filter', 1), (25, 'rate', 320)):
            with self.subTest(initial=initial, field=field):
                self.force.filter, self.force.rate = initial, 640
                with self.assertRaisesRegex(RuntimeError, '测量前后'):
                    with capture_force_response(self.bench, Mock(), self.log, self.record):
                        setattr(self.force, field, value)
                self.assertEqual(self.records[-1]['status'], 'failed')
                self.assertEqual(self.records[-1]['postcheck_status'], 'failed')
        self.assertTrue(all(r[1] == 3 for r in self.force.response_requests))

    def test_cancelled_body_preserves_original_exception_and_reads_exit_without_check(self):
        cancelled = threading.Event()
        def check():
            if cancelled.is_set():
                raise RuntimeError('check was cancelled')
        with self.assertRaisesRegex(RuntimeError, '^original capture cancelled$'):
            with capture_force_response(self.bench, check, self.log, self.record):
                cancelled.set()
                raise RuntimeError('original capture cancelled')
        self.assertEqual(self.records[-1]['postcheck_status'], 'verified')

    def test_unconfirmed_stop_after_failure_keeps_original_error_and_does_not_query(self):
        try:
            with self.assertRaisesRegex(RuntimeError, '^original capture failure$'):
                with capture_force_response(self.bench, Mock(), self.log, self.record):
                    self.bench.stop_unconfirmed = True
                    raise RuntimeError('original capture failure')
        finally:
            self.bench.stop_unconfirmed = False
        self.assertEqual(self.records[-1]['postcheck_status'], 'failed')
        self.assertEqual(len(self.force.response_requests), 2)

    def test_exit_waits_for_stepper_poll_to_recover_before_readback(self):
        real_snapshot = self.bench.snapshot
        pending = [False]
        failures = []
        def snapshot():
            samples, errors = real_snapshot()
            if pending[0] and len(failures) < 3 and threading.current_thread() is threading.main_thread():
                failures.append(len(self.force.response_requests))
                errors['stepper'] = '单次 RS485 读取超时'
            return samples, errors
        with patch.object(self.bench, 'snapshot', side_effect=snapshot):
            with capture_force_response(self.bench, Mock(), self.log, self.record, timeout=.7):
                pending[0] = True
        self.assertEqual(failures, [2, 2, 2])
        self.assertEqual(self.records[-1]['postcheck_status'], 'verified')
        self.assertEqual([r['register'] for r in self.records[-1]['transactions']
                          if r['phase']=='after'], [0xF01F, 0xF03C])

    def test_unavailable_stepper_feedback_cannot_validate_postcheck(self):
        real_snapshot = self.bench.snapshot
        pending = [False]
        def snapshot():
            samples, errors = real_snapshot()
            if pending[0]:
                errors['stepper'] = '持续 RS485 通信错误'
            return samples, errors
        with patch.object(self.bench, 'snapshot', side_effect=snapshot):
            with self.assertRaisesRegex(RuntimeError, '持续 RS485 通信错误'):
                with capture_force_response(self.bench, Mock(), self.log, self.record, timeout=.15):
                    pending[0] = True
        self.assertEqual(self.records[-1]['postcheck_status'], 'failed')
        self.assertEqual(len(self.force.response_requests), 2)

    def test_disconnected_exit_prevents_success(self):
        with self.assertRaisesRegex(RuntimeError, '台架连接正常'):
            with capture_force_response(self.bench, Mock(), self.log, self.record):
                self.bench.close()
        self.assertEqual(self.records[-1]['status'], 'failed')

    def test_failed_modbus_frame_retains_request_and_received_bytes(self):
        original = self.force.write
        def corrupt(request):
            original(request)
            if int.from_bytes(request[2:4], 'big') == 0xF01F:
                self.force.response[-1] ^= 0x40
        with patch.object(self.force, 'write', side_effect=corrupt):
            with self.assertRaisesRegex(ProtocolError, 'CRC'):
                with capture_force_response(self.bench, Mock(), self.log, self.record):
                    self.fail('bad filter read cannot begin capture')
        transaction = self.records[-1]['transactions'][0]
        self.assertTrue(transaction['request_hex'])
        self.assertTrue(transaction['response_hex'])
        self.assertEqual(transaction['status'], 'error')

    def test_motion_or_unconfirmed_stop_prevents_any_parameter_requests(self):
        for field, value in (('motion_active',True),('stop_unconfirmed',True),('_position_trigger',lambda _:None)):
            with self.subTest(field=field):
                original = getattr(self.bench, field)
                setattr(self.bench, field, value)
                try:
                    with self.assertRaisesRegex(RuntimeError, '停稳'):
                        assess_force_response(self.bench, Mock())
                finally:
                    setattr(self.bench, field, original)
        self.assertFalse(self.force.response_requests)

    def test_cancelled_entry_does_not_enqueue_sensor_operation(self):
        with self.assertRaisesRegex(RuntimeError, 'cancelled'):
            assess_force_response(self.bench, Mock(side_effect=RuntimeError('cancelled')))
        self.assertFalse(self.force.response_requests)

    def test_queued_timeout_cannot_later_send_a_parameter_request(self):
        entered, release = threading.Event(), threading.Event()
        original = self.bench._poll
        def hold_force(port, endpoint, seq):
            if endpoint.role == 'force':
                entered.set()
                release.wait(1.)
            return original(port, endpoint, seq)
        with patch.object(self.bench, '_poll', side_effect=hold_force):
            self.assertTrue(entered.wait(1.))
            try:
                with self.assertRaises(TimeoutError):
                    assess_force_response(self.bench, Mock(), timeout=.03)
            finally:
                release.set()
        time.sleep(.05)
        self.assertFalse(self.force.response_requests)

    def test_running_timeout_is_drained_before_return_and_skips_next_query(self):
        original = self.bench._read
        entered, release, completed = threading.Event(), threading.Event(), threading.Event()
        def hold_read(port, endpoint, register, count):
            if endpoint.role == 'force' and register == 0xF01F:
                entered.set()
                release.wait(1.)
                try:
                    return original(port, endpoint, register, count)
                finally:
                    completed.set()
            return original(port, endpoint, register, count)
        timer = threading.Timer(.08, release.set)
        timer.start()
        try:
            with patch.object(self.bench, '_read', side_effect=hold_read):
                with self.assertRaises(TimeoutError):
                    assess_force_response(self.bench, Mock(), timeout=.03)
                self.assertTrue(entered.is_set())
                self.assertTrue(completed.is_set())
                self.assertEqual([int.from_bytes(r[2:4], 'big') for r in self.force.response_requests], [0xF01F])
        finally:
            release.set(); timer.join(1.)


if __name__ == '__main__':
    unittest.main()
