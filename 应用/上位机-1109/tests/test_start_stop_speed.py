"""Authorised low-speed EEPROM changes, using in-memory driver responses."""
from dataclasses import replace
from pathlib import Path
import struct
import sys
import threading
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
from test_dynamic_force_bus import MemorySerial, wait_until
from bench_rs485 import Endpoint, ProtocolError, crc16
from bench_stepper import MotionBench, MotionNotStopped
from prod_devices import BenchLink, DeviceError
from prod_config import DEFAULTS


class ParameterSerial(MemorySerial):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.parameters = {296: 1, 301: 100, 302: 100}
        self.writes = []
        self.ignore_write = False
        self.state, self.alarm = 2, 0

    def write(self, request):
        register = int.from_bytes(request[2:4], 'big')
        if register not in (296, 301, 108):
            return super().write(request)
        ident = threading.get_ident()
        if self.owner is None:
            self.owner = ident
        assert self.owner == ident
        self.requests.append((time.monotonic(), register, ident))
        count = int.from_bytes(request[4:6], 'big')
        if request[1] == 3:
            words = ((self.alarm, self.state) if register == 108
                     else tuple(self.parameters[register+i] for i in range(count)))
            payload = struct.pack('>'+'H'*count, *words)
            body = bytes((request[0], 3, len(payload)))+payload
        else:
            self.writes.append(bytes(request))
            assert request[1] == 16 and register == 301 and count == 2
            words = struct.unpack('>HH', request[7:11])
            if not self.ignore_write:
                self.parameters.update(zip((301, 302), words))
            body = request[:6]
        self.response.extend(body+struct.pack('<H', crc16(body)))


class StartStopDriverTests(unittest.TestCase):
    def setUp(self):
        endpoints = [Endpoint('scale', 'SCALE', 19200, 2, .01),
                     Endpoint('force', 'FORCE', 19200, 3, .01),
                     Endpoint('stepper', 'MOTOR', 19200, 1, .01, status_register=108)]
        self.bench = MotionBench(endpoints, serial_factory=ParameterSerial)
        self.bench.start()
        wait_until(lambda: len(self.bench.snapshot()[0]) == 3)
        self.driver = self.bench.ports['MOTOR']

    def tearDown(self):
        self.bench.close()

    def test_lowers_only_higher_values_once_and_preserves_original(self):
        self.driver.parameters.update({301: 100, 302: 10})
        result = self.bench.ensure_start_stop_speed(17)
        self.assertEqual(result['before'], {301: 100, 302: 10})
        self.assertEqual(result['original'], result['before'])
        self.assertEqual(result['after'], {301: 17, 302: 10})
        self.assertTrue(result['changed'])
        self.assertTrue(result['persistent'])
        self.assertEqual(len(self.driver.writes), 1)
        self.assertEqual(self.driver.writes[0][1:7], bytes((16, 1, 45, 0, 2, 4)))
        result = self.bench.ensure_start_stop_speed(17)
        self.assertFalse(result['changed'])
        self.assertEqual(result['after'], {301: 17, 302: 10})
        self.assertEqual(len(self.driver.writes), 1)
        self.assertEqual([int.from_bytes(bytes.fromhex(r['request'])[2:4], 'big')
                          for r in self.bench.command_log], [301])
        self.assertFalse(self.bench.motion_active)

    def test_invalid_arguments_mode_and_existing_parameters_never_write(self):
        for maximum in (0, 2001, 17., True):
            with self.subTest(maximum=maximum), self.assertRaises(ValueError):
                self.bench.ensure_start_stop_speed(maximum)
        for parameters in ({296: 0, 301: 100, 302: 100},
                           {296: 1, 301: 0, 302: 100},
                           {296: 1, 301: 100, 302: 2001}):
            self.driver.parameters.update(parameters)
            with self.subTest(parameters=parameters), self.assertRaises(ProtocolError):
                self.bench.ensure_start_stop_speed(17)
        self.assertEqual(self.driver.writes, [])

    def test_active_or_unconfirmed_motion_never_writes_parameters(self):
        for name in ('motion_active', 'stop_unconfirmed'):
            setattr(self.bench, name, True)
            with self.subTest(name=name), self.assertRaises(RuntimeError):
                self.bench.ensure_start_stop_speed(17)
            setattr(self.bench, name, False)
        self.assertEqual(self.driver.writes, [])

    def test_fresh_driver_motion_and_alarm_are_checked_before_write(self):
        for state, alarm in ((3, 0), (2, 1)):
            self.driver.state, self.driver.alarm = state, alarm
            with self.subTest(state=state, alarm=alarm), self.assertRaises(MotionNotStopped):
                self.bench.ensure_start_stop_speed(17)
            self.driver.state, self.driver.alarm = 2, 0
            wait_until(lambda: self.bench.snapshot()[0]['stepper'].state == 2
                       and not self.bench.snapshot()[0]['stepper'].alarm)
        self.assertEqual(self.driver.writes, [])

    def test_stale_feedback_refuses_parameter_adjustment(self):
        snapshot = self.bench.snapshot

        def stale():
            samples, errors = snapshot()
            samples['stepper'] = replace(samples['stepper'], t=time.monotonic()-2.)
            return samples, errors

        with patch.object(self.bench, 'snapshot', stale), self.assertRaisesRegex(ProtocolError, '新鲜'):
            self.bench.ensure_start_stop_speed(17)
        self.assertEqual(self.driver.writes, [])

    def test_readback_mismatch_propagates_and_is_not_retried(self):
        self.driver.ignore_write = True
        with self.assertRaisesRegex(ProtocolError, '回读不一致'):
            self.bench.ensure_start_stop_speed(17)
        self.assertEqual(len(self.driver.writes), 1)
        self.assertEqual(self.driver.parameters[301], 100)
        self.assertFalse(self.bench.motion_active)


class PrepareLowSpeedTests(unittest.TestCase):
    def make_link(self, before=None):
        params = {242: 4000, 296: 1, 301: 100, 302: 100}
        params.update(before or {})
        service = NS(running=True, protection_error='', parameters=Mock(return_value=params),
                     set_temporary_speed=Mock(), arm=Mock(), arm_jog=Mock(),
                     ensure_start_stop_speed=Mock(return_value=dict(original={301:100,302:100},
                         before={301:100,302:100}, after={301:17,302:17}, changed=True, persistent=True)))
        link = BenchLink(DEFAULTS, log=Mock())
        link.service = service
        return link, service

    def test_default_path_keeps_rejecting_speed_below_start_stop(self):
        link, service = self.make_link()
        with patch('bench_stepper.wait_stopped', return_value=NS(alarm=0)):
            with self.assertRaisesRegex(DeviceError, '起停速度'):
                link.prepare_motion(1.)
        service.ensure_start_stop_speed.assert_not_called()
        service.set_temporary_speed.assert_not_called()
        service.arm.assert_not_called()

    def test_authorised_slow_mode_updates_parameters_and_records_original(self):
        link, service = self.make_link()
        with patch('bench_stepper.wait_stopped', return_value=NS(alarm=0)):
            mechanics, actual = link.prepare_motion(1., allow_lower_start_stop=True)
        self.assertAlmostEqual(actual, 1.02)
        service.ensure_start_stop_speed.assert_called_once_with(17)
        self.assertEqual(link.params[301], 17)
        self.assertEqual(link.params[302], 17)
        self.assertEqual(link.last_start_stop_adjustment['before'], {301:100,302:100})
        self.assertTrue(link.last_start_stop_adjustment['persistent'])
        service.set_temporary_speed.assert_called_once_with(17, 100, 100)
        service.arm.assert_called_once()

    def test_unchanged_start_stop_records_without_eeprom_write(self):
        link, service = self.make_link({301: 15, 302: 10})
        with patch('bench_stepper.wait_stopped', return_value=NS(alarm=0)):
            link.prepare_motion(1., allow_lower_start_stop=True)
        service.ensure_start_stop_speed.assert_not_called()
        self.assertEqual(link.last_start_stop_adjustment,
            dict(original={301:15,302:10},before={301:15,302:10},
                 after={301:15,302:10},changed=False,persistent=True))

    def test_adjustment_failure_never_sets_run_speed_or_arms(self):
        link, service = self.make_link()
        service.ensure_start_stop_speed.side_effect = ProtocolError('回读不一致')
        with patch('bench_stepper.wait_stopped', return_value=NS(alarm=0)):
            with self.assertRaisesRegex(ProtocolError, '回读不一致'):
                link.prepare_motion(1., allow_lower_start_stop=True)
        service.set_temporary_speed.assert_not_called()
        service.arm.assert_not_called()


if __name__ == '__main__':
    unittest.main()
