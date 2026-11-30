"""Host transaction-time evidence with fake clocks and in-memory Modbus only."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
from pathlib import Path
import sys
import threading
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
import bench_rs485
from bench_rs485 import BenchService, Endpoint, ProtocolError
from bench_stepper import MotionBench
from test_dynamic_force_bus import MemorySerial


class Clock:
    def __init__(self):
        self.local = threading.local()
        self.local.now = 100.

    def mono(self):
        return self.local.now

    def host(self):
        return 1000.+self.mono()

    def advance(self, seconds):
        self.local.now += seconds


class ClockSerial(MemorySerial):
    def __init__(self, clock, *, reset_s=.004, reply_s=.013, **kwargs):
        super().__init__(**kwargs)
        self.clock, self.reset_s, self.reply_s = clock, reset_s, reply_s
        self.transactions = []
        self.bad_crc = False

    def reset_input_buffer(self):
        self.clock.advance(self.reset_s)
        super().reset_input_buffer()

    def write(self, request):
        super().write(request)
        self.transactions.append(dict(register=int.from_bytes(request[2:4], 'big'),
                                      sent=self.clock.mono(), received=None))
        self.first_read = True
        if self.bad_crc:
            self.response[-1] ^= 0x80

    def read(self, size):
        if self.first_read:
            self.clock.advance(self.reply_s)
            self.first_read = False
        data = super().read(size)
        if not self.response:
            self.transactions[-1]['received'] = self.clock.mono()
        return data


class SlowLock:
    def __init__(self, clock):
        self.clock = clock

    def __enter__(self):
        self.clock.advance(.030)

    def __exit__(self, *_):
        return False


class WireTimestampTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.force = Endpoint('force', 'FORCE', 19200, 3)
        self.scale = Endpoint('scale', 'SCALE', 19200, 2)
        self.service = BenchService([self.force, self.scale])
        self.service._wait_io_gap = lambda endpoint, delay: self.clock.advance(delay)
        self.enterContext(patch('bench_rs485.time.monotonic', side_effect=self.clock.mono))
        self.enterContext(patch('bench_rs485.time.time', side_effect=self.clock.host))

    def serial(self, endpoint, **kwargs):
        return ClockSerial(self.clock, port=endpoint.port, **kwargs)

    def assert_wire(self, reading, transaction):
        self.assertEqual(reading.timestamp_method, 'host_write_to_frame_midpoint')
        self.assertAlmostEqual(reading.request_mono_s, transaction['sent'])
        self.assertAlmostEqual(reading.receive_mono_s, transaction['received'])
        self.assertAlmostEqual(reading.t, (transaction['sent']+transaction['received'])/2)
        self.assertAlmostEqual(reading.request_host_s, 1000.+transaction['sent'])
        self.assertAlmostEqual(reading.receive_host_s, 1000.+transaction['received'])

    def test_force_excludes_bus_wait_reset_decode_lock_and_later_unit_query(self):
        decode = bench_rs485.decode_sbt9040
        def delayed_decode(*args):
            self.clock.advance(.025)
            return decode(*args)
        self.service.lock = SlowLock(self.clock)
        for wait_s in (.005, .020):
            with self.subTest(wait_s=wait_s):
                port = self.serial(self.force)
                start = self.clock.mono()
                self.service.last_io[id(port)] = start+wait_s-.005
                with patch('bench_rs485.decode_sbt9040', side_effect=delayed_decode):
                    reading = self.service._poll_force(port, self.force, 1, force_first=True)
                self.assertEqual([item['register'] for item in port.transactions], [0, 0xf014])
                transaction = port.transactions[0]
                self.assertAlmostEqual(transaction['sent'], start+wait_s+port.reset_s)
                self.assert_wire(reading, transaction)
                self.assertGreater(self.clock.mono()-reading.receive_mono_s, .06)
                self.assertEqual(reading.value, 2.)
                self.assertEqual(reading.unit_code, 1)
                saved = asdict(reading)
                self.assertEqual(saved['timestamp_method'], reading.timestamp_method)
                self.assertEqual(saved['request_mono_s'], transaction['sent'])

    def test_unit_first_stationary_force_keeps_legacy_clock(self):
        port = self.serial(self.force)
        reading = self.service._poll_force(port, self.force, 1, force_first=False)
        self.assertEqual([item['register'] for item in port.transactions], [0xf014, 0])
        transaction = port.transactions[-1]
        self.assertEqual(reading.timestamp_method, 'host_read_call_midpoint')
        self.assertIsNone(reading.request_mono_s)
        self.assertLess(reading.request_host_s, 1000.+transaction['sent'])
        self.assertLess(reading.t, (transaction['sent']+transaction['received'])/2)
        self.assertEqual(reading.value, 2.)

    def test_scale_uses_wire_clock_only_during_position_trigger_capture(self):
        port = self.serial(self.scale)
        self.service.last_io[id(port)] = self.clock.mono()+.015
        legacy = self.service._poll(port, self.scale, 1)
        self.assertEqual(legacy.timestamp_method, 'host_read_call_midpoint')
        self.assertLess(legacy.request_host_s, 1000.+port.transactions[-1]['sent'])
        self.service._position_trigger = lambda _: None
        self.service.last_io[id(port)] = self.clock.mono()+.015
        reading = self.service._poll(port, self.scale, 2)
        self.assert_wire(reading, port.transactions[-1])
        self.assertAlmostEqual(reading.value, 1000.002)

    def test_two_owner_threads_cannot_replace_each_others_clock(self):
        barrier = threading.Barrier(2)
        original = self.service._exchange
        def overlap(*args, **kwargs):
            reply = original(*args, **kwargs)
            barrier.wait(2.)  # Both transactions finish before either caller resumes.
            return reply
        def read(endpoint, initial):
            self.clock.local.now = initial
            port = self.serial(endpoint)
            self.service.last_io[id(port)] = initial+.015
            request, frame, timing = self.service._read_with_timing(
                port, endpoint, 0 if endpoint.role == 'force' else 0x1000, 2)
            return request, frame, timing, port.transactions[-1]
        with patch.object(self.service, '_exchange', side_effect=overlap), ThreadPoolExecutor(2) as pool:
            a = pool.submit(read, self.force, 100.)
            b = pool.submit(read, self.scale, 500.)
            results = [a.result(3.), b.result(3.)]
        for request, frame, timing, transaction in results:
            self.assertEqual(timing['timestamp_method'], 'host_write_to_frame_midpoint')
            self.assertAlmostEqual(timing['request_mono_s'], transaction['sent'])
            self.assertAlmostEqual(timing['receive_mono_s'], transaction['received'])
        self.assertGreater(results[1][2]['request_mono_s']-results[0][2]['request_mono_s'], 300.)

    def test_crc_failure_and_read_override_cannot_reuse_a_previous_frame_clock(self):
        port = self.serial(self.force)
        request, frame, previous = self.service._read_with_timing(port, self.force, 0, 2)
        port.bad_crc = True
        with self.assertRaises(ProtocolError):
            self.service._read_with_timing(port, self.force, 0, 2)
        self.assertIsNone(self.service._transaction_clock.last)
        start = self.clock.mono()
        def fake_read(*args):
            self.clock.advance(.017)
            return request, frame
        with patch.object(self.service, '_read', side_effect=fake_read):
            _, _, fallback = self.service._read_with_timing(port, self.force, 0, 2)
        self.assertEqual(fallback['timestamp_method'], 'host_read_call_midpoint_fallback')
        self.assertAlmostEqual(fallback['request_mono_s'], start)
        self.assertAlmostEqual(fallback['receive_mono_s'], start+.017)
        self.assertGreater(start, previous['receive_mono_s'])

    def test_same_thread_different_port_override_cannot_reuse_timing(self):
        first = self.serial(self.force)
        request, frame, _ = self.service._read_with_timing(first, self.force, 0, 2)
        second = self.serial(self.force)
        with patch.object(self.service, '_read', return_value=(request, frame)):
            _, _, result = self.service._read_with_timing(second, self.force, 0, 2)
        self.assertEqual(result['timestamp_method'], 'host_read_call_midpoint_fallback')

    def test_stopped_exchange_sends_nothing_and_keeps_no_success_clock(self):
        port = self.serial(self.force)
        self.service._read_with_timing(port, self.force, 0, 2)
        prior_count = len(port.requests)
        self.service.stop.set()
        with self.assertRaises(ProtocolError):
            self.service._read_with_timing(port, self.force, 0, 2)
        self.assertEqual(len(port.requests), prior_count)
        self.assertIsNone(self.service._transaction_clock.last)

    def test_metadata_and_diagnostics_expose_host_clock_basis(self):
        port = self.serial(self.force)
        self.service._poll_force(port, self.force, 1, force_first=True)
        trace = list(self.service.recent_io)[0]
        self.assertEqual(trace['timestamp_method'], 'host_write_to_frame_midpoint')
        self.assertAlmostEqual(trace['request_mono_s'], port.transactions[0]['sent'])
        motor = Endpoint('stepper', 'MOTOR', 19200, 1, status_register=108)
        bench = MotionBench([self.force, self.scale, motor])
        info = bench.metadata()['position_trigger_transport']
        self.assertEqual(info['sensor_timestamp_method'], 'host_write_to_frame_midpoint')
        self.assertIn('not a device sampling clock', info['timestamp_note'])


if __name__ == '__main__':
    unittest.main()
