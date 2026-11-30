"""Real COM-owner loops with in-memory Modbus devices; no hardware is opened."""
from concurrent.futures import Future
from dataclasses import replace
from pathlib import Path
import struct
import sys
import threading
import time
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP/'tools'))
from bench_rs485 import Endpoint, ProtocolError, crc16
from bench_scale_filter import ACCEPTED, PENDING, REJECTED, UNCHECKED
from bench_stepper import MotionBench


class MemorySerial:
    def __init__(self, **kwargs):
        self.port = kwargs['port']
        self.response = bytearray()
        self.requests = []
        self.unit = 1
        self.force = 2.
        self.count = 0
        self.owner = None
        self.closed = False

    def reset_input_buffer(self):
        self.response.clear()

    def write(self, request):
        ident = threading.get_ident()
        if self.owner is None:
            self.owner = ident
        assert self.owner == ident, 'one COM must have exactly one owner'
        register = int.from_bytes(request[2:4], 'big')
        self.requests.append((time.monotonic(), register, ident))
        if request[1] != 3:
            body = request[:6]
        else:
            count = int.from_bytes(request[4:6], 'big')
            if register == 0x1000:
                self.count += 1
                payload = struct.pack('>I', 1000000+self.count)
            elif register == 0xf014:
                payload = struct.pack('>H', self.unit)
            elif register == 0:
                payload = struct.pack('<f', self.force)
            elif register == 108:
                payload = struct.pack('>HH', 0, 2)
            else:
                payload = b'\0'*(2*count)
            body = bytes((request[0], 3, len(payload)))+payload
        self.response.extend(body+struct.pack('<H', crc16(body)))

    def flush(self):
        pass

    def read(self, size):
        result = bytes(self.response[:size])
        del self.response[:size]
        return result

    def close(self):
        self.closed = True


def wait_until(predicate, timeout=1.):
    deadline = time.monotonic()+timeout
    while not predicate():
        if time.monotonic() >= deadline:
            raise AssertionError('owner loop did not complete in time')
        time.sleep(.002)


class DynamicForceBusTests(unittest.TestCase):
    def setUp(self):
        endpoints = [Endpoint('scale', 'SCALE', 19200, 2, .01),
                     Endpoint('force', 'FORCE', 19200, 3, .01),
                     Endpoint('stepper', 'MOTOR', 19200, 1, .01, status_register=108)]
        self.bench = MotionBench(endpoints, serial_factory=MemorySerial)
        self.bench.start()
        wait_until(lambda: len(self.bench.snapshot()[0]) == 3)

    def tearDown(self):
        self.bench.close()

    def test_explicit_read_is_new_owner_transaction_and_rechecks_units(self):
        previous = self.bench.snapshot()[0]['force']
        port = self.bench.ports['FORCE']
        port.unit, port.force = 0, 3.
        started = time.time()
        result = self.bench.read_force_now().result(1.)
        self.assertGreater(result.seq, previous.seq)
        self.assertGreaterEqual(result.request_host_s, started)
        self.assertEqual(result.unit, 'kg')
        self.assertAlmostEqual(result.value, 3.*9.80665)
        self.assertEqual([r[1] for r in port.requests[-2:]], [0xf014, 0])
        self.assertNotEqual(port.owner, threading.get_ident())
        self.assertEqual(self.bench.snapshot()[0]['force'], result)

    def test_trigger_and_periodic_reads_share_sequence_without_gaps(self):
        for _ in range(4):
            self.bench.read_force_now().result(1.)
            time.sleep(.015)
        rows = self.bench.readings_since('force', None)
        self.assertEqual([r.seq for r in rows], list(range(1, len(rows)+1)))
        self.assertEqual(self.bench.error_totals(), {})

    def test_triggered_query_returns_same_zeroed_reading_as_display_and_history(self):
        self.bench.zero_force()
        self.bench.ports['FORCE'].force = 5.
        result = self.bench.read_force_now().result(1.)
        self.assertEqual(result.value, 3.)
        self.assertEqual(result.force_unzeroed_N, 5.)
        self.assertEqual(result.force_zero_offset_N, 2.)
        self.assertEqual(self.bench.snapshot()[0]['force'], result)
        self.assertIn(result, self.bench.raw_readings_since('force', None))

    def test_callback_runs_outside_sample_lock_can_enqueue_force(self):
        called = threading.Event()
        pending = []
        samples = []

        def callback(sample):
            self.bench.snapshot()  # Would deadlock if callback held self.lock.
            samples.append(sample)
            if not pending:
                pending.append(self.bench.read_force_now())
                called.set()

        with self.bench.scale_position_trigger(callback):
            self.assertTrue(called.wait(1.))
            reading = pending[0].result(1.)
            self.assertGreater(reading.t, samples[0].t)
        count = len(samples)
        time.sleep(.035)
        self.assertEqual(len(samples), count)

    def test_moving_unchecked_is_delivered_pending_and_rejected_are_excluded(self):
        sample = self.bench.snapshot()[0]['scale']
        accepted = []
        # This call exercises the same publication dispatch with each filter
        # classification; the real callback/owner path is covered above.
        with self.bench.scale_position_trigger(accepted.append):
            for state, valid, pending in ((UNCHECKED, True, False),
                                          (ACCEPTED, True, False),
                                          (PENDING, True, True),
                                          (REJECTED, False, False)):
                self.bench._notify_position_trigger(replace(sample, filter_state=state,
                                                            accepted=valid, pending=pending))
        states = [s.filter_state for s in accepted]
        self.assertIn(UNCHECKED, states)
        self.assertIn(ACCEPTED, states)
        self.assertNotIn(PENDING, states)
        self.assertNotIn(REJECTED, states)

    def test_read_queue_is_bounded_and_does_not_return_cached_force(self):
        entered, release = threading.Event(), threading.Event()
        original = self.bench._poll

        def slow_poll(port, endpoint, sequence):
            if endpoint.role == 'force':
                entered.set()
                release.wait(1.)
            return original(port, endpoint, sequence)

        with patch.object(self.bench, '_poll', slow_poll):
            first = self.bench.read_force_now()
            self.assertTrue(entered.wait(1.))
            second = self.bench.read_force_now()
            with self.assertRaisesRegex(RuntimeError, '尚未完成'):
                second.result(.1)
            release.set()
            first.result(1.)

    def test_trigger_read_failure_counts_once_and_stops_motion(self):
        original = self.bench._poll
        stops = []
        completed = Future()
        completed.set_result(None)

        def fail_force(port, endpoint, sequence):
            if endpoint.role == 'force':
                raise ProtocolError('force CRC')
            return original(port, endpoint, sequence)

        def stopped(*args, **kwargs):
            stops.append(kwargs)
            self.bench.motion_active = False
            return completed

        with self.bench.scale_position_trigger(lambda sample: None):
            self.bench.read_force_now().result(1.)
            before = self.bench.snapshot()[0]['force'].seq
            with patch.object(self.bench, '_poll', fail_force), \
                    patch.object(self.bench, 'stop_motion', stopped), \
                    patch.object(self.bench, '_hall_step_guard_check', lambda: {}):
                self.bench.motion_active = True
                with self.assertRaisesRegex(ProtocolError, 'force CRC'):
                    self.bench.read_force_now().result(1.)
                self.assertEqual(self.bench.error_totals()['force'], 1)
                self.assertEqual(self.bench.snapshot()[0]['force'].seq, before)
                self.assertEqual(len(stops), 1)
                self.assertTrue(stops[0]['fast'])
            result = self.bench.read_force_now().result(1.)
            self.assertEqual(result.seq, before+1)

    def test_trigger_scope_preserves_background_force_and_throttles_duplicates(self):
        with self.bench.scale_position_trigger(lambda sample: None):
            self.bench.read_force_now().result(1.)
            seq = self.bench.snapshot()[0]['force'].seq
            time.sleep(.04)
            self.assertEqual(self.bench.snapshot()[0]['force'].seq, seq)
            wait_until(lambda: self.bench.snapshot()[0]['force'].seq > seq)

    def test_disconnected_read_returns_failed_future(self):
        self.bench.close()
        with self.assertRaisesRegex(RuntimeError, '连接'):
            self.bench.read_force_now().result(.1)

    def test_stop_job_precedes_triggered_read_on_shared_com(self):
        self.bench.close()
        endpoints = [Endpoint('scale', 'SHARED', 19200, 2, .01),
                     Endpoint('force', 'SHARED', 19200, 3, .01),
                     Endpoint('stepper', 'SHARED', 19200, 1, .01, status_register=108)]
        self.bench = MotionBench(endpoints, serial_factory=MemorySerial)
        self.bench.start()
        wait_until(lambda: len(self.bench.snapshot()[0]) == 3)
        entered, release = threading.Event(), threading.Event()

        def hold_owner(port):
            entered.set()
            release.wait(1.)

        blocker = self.bench.submit(hold_owner)
        self.assertTrue(entered.wait(1.))
        force = self.bench.read_force_now()
        stop = self.bench.stop_motion(fast=True)
        port = self.bench.ports['SHARED']
        boundary = len(port.requests)
        release.set()
        blocker.result(1.)
        stop.result(1.)
        force.result(1.)
        registers = [r[1] for r in port.requests[boundary:]]
        self.assertEqual(registers[:3], [323, 0xf014, 0])

    def test_triggered_force_refresh_still_runs_force_limit_guard(self):
        calls = []
        done = Future()
        done.set_result(None)

        def stop(*args, **kwargs):
            calls.append(kwargs)
            self.bench.motion_active = False
            return done

        with self.bench.scale_position_trigger(lambda sample: None):
            self.bench.read_force_now().result(1.)
            # Arm the real guard on known fresh data; a deliberately tiny
            # threshold verifies that the freshly read force retains protection.
            from bench_stepper import Mechanics
            self.bench.guard = (Mechanics(6., 4000, -1, -2000., 2000., 60.), .1, 1.)
            with patch.object(self.bench, 'stop_motion', stop):
                self.bench.motion_active = True
                self.bench.read_force_now().result(1.)
            self.assertTrue(calls)
            self.assertIn('受力', self.bench.protection_error)
            self.assertEqual(self.bench.error_totals(), {})


if __name__ == '__main__':
    unittest.main()
