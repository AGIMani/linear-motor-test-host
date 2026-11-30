"""Offline timing regression with actual COM-owner threads and delayed Modbus replies."""
from concurrent.futures import Future
import json
import math
import os
from pathlib import Path
import statistics
import struct
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
import test_dynamic_force_bus as memory
from bench_rs485 import Endpoint, ProtocolError, crc16
from bench_stepper import MotionBench
from prod_dynamic_capture import CrossingGrid, DynamicCombinedCapture, dynamic_targets
from prod_workflow import force_result
from test_dynamic_capture import config, MECHANICS
from prod_dynamic_speed import force_transport_limits


class CommunicationReferenceTests(unittest.TestCase):
    def test_wire_ceiling_uses_configured_baud_framing_and_two_verified_queries(self):
        limits = force_transport_limits(dict(baud=19200, parity='N', stopbits=1))
        self.assertAlmostEqual(limits['minimum_cycle_s'], 32*10/19200+.01)
        self.assertAlmostEqual(limits['theoretical_speed_mm_s'], 11.25)
        self.assertLess(force_transport_limits(dict(baud=9600))['theoretical_speed_mm_s'], 11.25)
        self.assertLess(force_transport_limits(dict(baud=19200, parity='E'))['theoretical_speed_mm_s'], 11.25)
        self.assertLess(force_transport_limits(dict(baud=19200, stopbits=2))['theoretical_speed_mm_s'], 11.25)
        self.assertIsNone(force_transport_limits(None))


class TriggerTransactionTests(unittest.TestCase):
    def setUp(self):
        self.fixture = memory.DynamicForceBusTests()
        self.fixture.setUp()
        self.addCleanup(self.fixture.tearDown)
        self.bench = self.fixture.bench

    def test_value_is_read_first_but_not_published_until_fresh_unit_verification(self):
        bench = self.bench
        entered, release = threading.Event(), threading.Event()
        original = bench._read
        unit_started = []
        def hold_unit(port, endpoint, register, count):
            if endpoint.role == 'force' and register == 0xf014:
                unit_started.append(time.time())
                entered.set()
                release.wait(1.)
            return original(port, endpoint, register, count)
        with bench.scale_position_trigger(lambda _:None):
            bench.read_force_now().result(1.)
            previous = bench.snapshot()[0]['force']
            port = bench.ports['FORCE']
            port.force, port.unit = 3., 0
            with patch.object(bench, '_read', side_effect=hold_unit):
                future = bench.read_force_now()
                try:
                    self.assertTrue(entered.wait(1.))
                    self.assertFalse(future.done())
                    self.assertEqual(bench.snapshot()[0]['force'], previous)
                    self.assertEqual(port.requests[-1][1], 0)
                finally:
                    release.set()
                result = future.result(1.)
            self.assertEqual([r[1] for r in port.requests[-2:]], [0, 0xf014])
            self.assertAlmostEqual(result.value, 3.*9.80665)
            self.assertEqual(result.unit_code, 0)
            self.assertLessEqual(result.receive_host_s, unit_started[0])
            self.assertGreater(result.request_host_s, previous.request_host_s)
        # Leaving the experiment restores the ordinary query order.
        bench.read_force_now().result(1.)
        self.assertEqual([r[1] for r in port.requests[-2:]], [0xf014, 0])

    def test_unit_failure_after_force_does_not_publish_value_and_stops_motion(self):
        bench = self.bench
        original = bench._read
        stops = []
        def fail_unit(port, endpoint, register, count):
            if endpoint.role == 'force' and register == 0xf014:
                raise ProtocolError('unit CRC')
            return original(port, endpoint, register, count)
        def stop(*args, **kwargs):
            stops.append(kwargs); bench.motion_active = False
            future = Future(); future.set_result(None); return future
        with bench.scale_position_trigger(lambda _:None):
            bench.read_force_now().result(1.)
            previous = bench.snapshot()[0]['force']
            with patch.object(bench, '_read', side_effect=fail_unit), \
                 patch.object(bench, 'stop_motion', side_effect=stop), \
                 patch.object(bench, '_hall_step_guard_check', return_value={}):
                bench.motion_active = True
                with self.assertRaisesRegex(ProtocolError, 'unit CRC'):
                    bench.read_force_now().result(1.)
            self.assertEqual(bench.snapshot()[0]['force'], previous)
            self.assertEqual(bench.error_totals()['force'], 1)
            self.assertEqual(len(stops), 1)
            self.assertTrue(stops[0]['fast'])


class ScopedWaitTests(unittest.TestCase):
    def test_interframe_gap_is_preserved_and_precise_wait_is_sensor_scope_only(self):
        endpoints = [Endpoint('scale', 'SCALE', 19200, 2, .01),
                     Endpoint('force', 'FORCE', 19200, 3, .01),
                     Endpoint('stepper', 'MOTOR', 19200, 1, .01, status_register=108)]
        bench = MotionBench(endpoints, serial_factory=memory.MemorySerial)
        clock = [100.]
        def sleep(seconds): clock[0] += seconds
        with patch.object(bench.stop, 'wait', return_value=False) as ordinary, \
             patch('bench_stepper.time.monotonic', side_effect=lambda:clock[0]), \
             patch('bench_stepper.time.sleep', side_effect=sleep) as precise:
            bench._wait_io_gap(endpoints[1], .005)
            ordinary.assert_called_once_with(.005)
            precise.assert_not_called()
            with bench.scale_position_trigger(lambda _:None):
                bench._wait_io_gap(endpoints[0], .005)
                self.assertAlmostEqual(clock[0]-100., .005)
                self.assertTrue(all(call.args[0] <= .002 for call in precise.call_args_list))
                bench._wait_io_gap(endpoints[2], .005)
                self.assertEqual(ordinary.call_count, 2)

    def test_stop_interrupts_precise_wait_before_any_next_transaction(self):
        endpoints = [Endpoint('scale', 'SCALE', 19200, 2), Endpoint('force', 'FORCE', 19200, 3),
                     Endpoint('stepper', 'MOTOR', 19200, 1, status_register=108)]
        bench = MotionBench(endpoints, serial_factory=memory.MemorySerial)
        sleeps = []
        def stop(seconds): sleeps.append(seconds); bench.stop.set()
        with patch('bench_stepper.time.sleep', side_effect=stop):
            bench._wait_dynamic_delay(.05)
        self.assertEqual(len(sleeps), 1)
        self.assertLessEqual(sleeps[0], .002)


class MovingModel:
    def __init__(self):
        self.motion = None
        self.position = 0.
    def begin(self, target, speed):
        self.motion = (time.monotonic(), self.position, target, speed)
    def sample(self, timestamp=None):
        if self.motion is None:
            return self.position, 1, False
        t0, start, target, speed = self.motion
        sign = 1 if target > start else -1
        travel = min(abs(target-start), max(0., (time.monotonic() if timestamp is None else timestamp)-t0)*speed)
        return start+sign*travel, sign, travel < abs(target-start)


class TimedSerial(memory.MemorySerial):
    """13 ms replies approximate the measured USB/19200-baud sensor latency."""
    def __init__(self, model, **kwargs):
        super().__init__(**kwargs)
        self.model = model
        self.pending = None
    def write(self, request):
        self.pending = bytes(request)
        self.started = time.monotonic()
        self.ready = self.started+.013
        owner = threading.get_ident()
        if self.owner is None: self.owner = owner
        assert self.owner == owner
        self.requests.append((self.started, int.from_bytes(request[2:4], 'big'), owner))
    def read(self, size):
        if self.pending is not None:
            time.sleep(max(0., self.ready-time.monotonic()))
            request, self.pending = self.pending, None
            register, count = int.from_bytes(request[2:4], 'big'), int.from_bytes(request[4:6], 'big')
            position, sign, moving = self.model.sample((self.started+self.ready)/2)
            if register == 0x1000:
                payload = struct.pack('>I', round((1000.+position)*1000))
            elif register == 0xf014:
                payload = struct.pack('>H', 1)
            elif register == 0:
                payload = struct.pack('<f', 2*position+sign*.8)
            elif register == 108:
                payload = struct.pack('>HH', 0, 3 if moving else 2)
            else:
                payload = bytes(2*count)
            body = bytes((request[0], 3, len(payload)))+payload
            self.response.extend(body+struct.pack('<H', crc16(body)))
        return super().read(size)


def transport_roundtrip(bench_type=MotionBench, speed_mm_s=4.98):
    """Run the real queue, serial and trigger/validity code with simulated motion."""
    model = MovingModel()
    endpoints = [Endpoint('scale', 'SCALE', 19200, 2, .01), Endpoint('force', 'FORCE', 19200, 3, .01),
                 Endpoint('stepper', 'MOTOR', 19200, 1, .01, status_register=108)]
    bench = bench_type(endpoints, serial_factory=lambda **kw:TimedSerial(model, **kw))
    bench.start()
    try:
        memory.wait_until(lambda:len(bench.snapshot()[0]) == 3, 2.)
        bench.set_position_reference(1000., 1)
        bench.motion_inhibit.clear()
        cfg = config(-19.)
        cfg.update(speed_mm_s=speed_mm_s, actual_speed_mm_s=speed_mm_s, arrival_mm=.05, pair_gap_s=.2)
        with tempfile.TemporaryDirectory() as directory:
            capture = DynamicCombinedCapture(bench, MECHANICS, cfg, Path(directory)/'capture',
                                              lambda:[], lambda:None, lambda:None)
            with bench.scale_position_trigger(capture._scale_trigger):
                for direction, target in (('outbound', -19.), ('return', 0.)):
                    plan = [(i, *row) for i, row in enumerate(dynamic_targets(cfg), 1) if row[1] == direction]
                    initial = bench.snapshot()[0]['scale']
                    with capture._trigger_lock:
                        capture._grid = CrossingGrid(plan, -1 if target < initial.value else 1, initial, .2)
                    model.begin(target, speed_mm_s)
                    memory.wait_until(lambda:not model.sample()[2], 19./speed_mm_s+2.)
                    time.sleep(.15)
                    with capture._trigger_lock: capture._grid = None
                    model.position = target
                    model.motion = None
                    time.sleep(.15)
                if capture._inflight is not None: capture._inflight.result(1.)
            if capture._trigger_error is not None: raise capture._trigger_error
            scales = capture._scales()
            rows = [capture._force_row(event, event['future'].result(1.) if event['future'] is not None else None, scales)
                    for event in capture._events]
            result = force_result(rows)
            from collections import Counter
            timing = [r['trigger_to_force_ms'] for r in rows if r['force_samples'] == 1]
            return dict(simulated_devices_only=True, speed_mm_s=speed_mm_s, actual_speed_mm_s=speed_mm_s,
                        grid_points=len(rows), valid_points=sum(r['valid_pair'] for r in rows),
                        paired=sum(p['status']=='已配对' for p in result['pairs']),
                        errors=dict(Counter(r['error_reason'] for r in rows)),
                        median_trigger_to_force_ms=statistics.median(timing),
                        max_trigger_to_force_ms=max(timing),
                        read_once=all(r['force_samples'] in (0, 1) for r in rows),
                        protocol_errors=bench.error_totals(), rows=rows)
    finally:
        bench.close()


class FiveMillimetreTransportTests(unittest.TestCase):
    def test_5_mm_s_full_roundtrip_with_serial_latency_keeps_dense_valid_force(self):
        result = transport_roundtrip()
        self.assertEqual(result['grid_points'], 126)
        self.assertGreaterEqual(result['valid_points'], 118, result)
        self.assertGreaterEqual(result['paired'], 54, result)
        self.assertLess(result['median_trigger_to_force_ms'], 28.)
        self.assertTrue(result['read_once'])
        self.assertEqual(result['protocol_errors'], {})
        if os.environ.get('DYNAMIC_TIMING_OUTPUT'):
            target = Path(os.environ['DYNAMIC_TIMING_OUTPUT'])
            target.mkdir(parents=True, exist_ok=True)
            (target/'5mm每秒带通信延迟往返.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf8')


if __name__ == '__main__':
    unittest.main()
