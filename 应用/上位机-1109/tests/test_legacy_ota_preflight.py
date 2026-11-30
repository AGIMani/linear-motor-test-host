"""Old APP -> unified APP checks using decoded frames; no device is opened."""
from pathlib import Path
import struct
import sys
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from bench_dut_safety import DutDisableError, power_off_frames
from bench_phase_pwm import decode_snapshot
from bench_telemetry import decode_telemetry
from hcanbus_fd import CanTransmitError
from prod_devices import BoardProtectionError, CanLink, DeviceError
from prod_firmware import FirmwareCatalog, UNIFIED_VERSIONS, firmware_kind
from prod_protocol import MotorCtrlClient
from prod_sequence_ui import SequencePanel


def telemetry(fmt, iq=0., ref=0., ia=0, ib=0, scale=.001374):
    raw = bytearray({'legacy24':24, 'legacy32':32}.get(fmt, 64))
    struct.pack_into('<5fhh', raw, 0, .1, 1., iq, ref, 0., 0, 3000)
    if fmt == 'legacy32':
        struct.pack_into('<HHhh', raw, 24, 2048, 2048, ia, ib)
    elif len(raw) == 64:
        struct.pack_into('<iifffHHfff', raw, 24, ia, ib, 0., 0., 0., 2048, 2048,
                         .1, 0., scale if fmt == 'TLM4' else 0.)
        raw[60:64] = fmt.encode('ascii')
    return decode_telemetry(raw)


def pwm(now, sequence, raw_current=0, fault=0, active=0):
    data = bytearray(64)
    data[:4] = b'PWC1'
    struct.pack_into('<II', data, 4, 0, sequence)
    data[12:16] = bytes((active, 0, 0, 3))
    struct.pack_into('<4H', data, 24, raw_current, raw_current, 2048, 2048)
    struct.pack_into('<ffIII', data, 32, 30., .001374, fault, 0, 1)
    struct.pack_into('<II', data, 52, 500, 4199)
    return decode_snapshot(data, t=now)


class WireLink:
    """Real OFF serializer and telemetry decoder, fake transport and clock."""
    def __init__(self, packet, *, pwc=False, raw_current=0, fault=0, frozen=False):
        self.now = 10.
        self.packet = packet
        self.frames = []
        self.sequence = 0
        self.can = CanLink({'can':{'channel':'0', 'motor_id':2}})
        self.can.bus = NS(send=self.send)
        self.can.client = MotorCtrlClient(self.can.bus, 2)
        self.can.thread = NS(is_alive=lambda:True)
        self.can.history = lambda:[NS(t=self.now-.004, packet=self.packet),
                                    NS(t=self.now-.002, packet=self.packet)]
        self.pwc = pwc
        self.raw_current, self.fault, self.frozen = raw_current, fault, frozen
        if pwc:self.can.latest_pwm = pwm(self.now-.01, 0)

    def send(self, message):
        self.frames.append((message.arbitration_id, message.data))
        if self.pwc and message.arbitration_id == 0x206 and message.data[1] == 2:
            self.sequence += 1
            self.can.latest_pwm = pwm(self.now, 1 if self.frozen else self.sequence,
                                      self.raw_current, self.fault)

    def sleep(self, seconds):
        self.now += seconds

    def check(self, **kwargs):
        return self.run(lambda: self.can.disable_for_ota(timeout=.4, **kwargs))

    def run(self, action):
        clock = NS(monotonic=lambda:self.now, time=lambda:1794376800.+self.now, sleep=self.sleep)
        transport = NS(CanMessage=lambda arb, data:NS(arbitration_id=arb, data=data),
                       CanTransmitError=CanTransmitError)
        with patch('prod_devices.time', clock), patch.dict(sys.modules, {'hcanbus_fd':transport}):
            return action()


class LegacyFeedbackTests(unittest.TestCase):
    def test_real_off_commands_are_spaced_even_after_an_intermediate_tx_failure(self):
        for failed in (False, True):
            with self.subTest(failed=failed):
                link = WireLink(telemetry('TLM3'))
                times = []
                def send(message):
                    times.append(link.now)
                    link.send(message)
                    if failed and message.arbitration_id == 0x207:
                        raise CanTransmitError(0, 0x207, message.data, 1000, 0, 'TEC=249')
                link.can.bus.send = send
                if failed:
                    with self.assertRaisesRegex(DutDisableError, 'send_iq_direct'):
                        link.run(link.can.disable_dut)
                else:
                    link.run(link.can.disable_dut)
                self.assertEqual(link.frames, list(power_off_frames(2)))
                self.assertEqual(times[0], 10.)
                for a, b in zip(times, times[1:]):
                    self.assertAlmostEqual(b - a, .025)

    def test_24_byte_upgrade_has_limited_evidence_and_sends_only_complete_off(self):
        link = WireLink(telemetry('legacy24', iq=20., ref=.25))
        result = link.check(allow_legacy_pre_ota=True)
        self.assertTrue(result['ota_precheck_passed'])
        self.assertTrue(result['legacy_pre_ota'])
        self.assertFalse(result['phase_currents_verified'])
        self.assertFalse(result['output_disabled_verified'])
        self.assertFalse(result['power_supply_disconnected'])
        self.assertFalse(result['pwm_required'])
        self.assertEqual(set(result['tlm'][0]['currents_A']), {'iq_ref', 'iq_meas'})
        self.assertEqual(link.frames, list(power_off_frames(2)))
        self.assertIn('未验证两相电流', result['scope'])

    def test_32_byte_and_tlm2_validate_real_phase_currents(self):
        for fmt in ('legacy32', 'TLM2'):
            with self.subTest(fmt=fmt):
                link = WireLink(telemetry(fmt, ia=-36, ib=36))
                result = link.check(allow_legacy_pre_ota=True)
                self.assertTrue(result['legacy_pre_ota'])
                self.assertTrue(result['phase_currents_verified'])
                self.assertAlmostEqual(result['tlm'][0]['currents_A']['ia_counts'], -.049464)
                self.assertEqual(link.frames, list(power_off_frames(2)))

    def test_legacy_cannot_enter_default_or_post_ota_checks(self):
        for fmt in ('legacy24', 'legacy32', 'TLM2'):
            for options in ({}, {'require_pwm':True}):
                with self.subTest(fmt=fmt, options=options):
                    with self.assertRaises(DeviceError):WireLink(telemetry(fmt), pwc=True).check(**options)
        link = WireLink(telemetry('legacy24'))
        with self.assertRaises(ValueError):link.check(require_pwm=True, allow_legacy_pre_ota=True)
        self.assertFalse(link.frames)

    def test_modern_telemetry_and_tlm4_scale_remain_supported(self):
        for fmt in ('TLM3', 'TLM4'):
            with self.subTest(fmt=fmt):
                result = WireLink(telemetry(fmt, ia=30, ib=-30)).check()
                self.assertFalse(result['legacy_pre_ota'])
                self.assertTrue(result['output_disabled_verified'])
        with self.assertRaisesRegex(DeviceError, 'ia_counts'):
            WireLink(telemetry('TLM4', ia=30, scale=.002)).check()

    def test_nonzero_reference_or_measured_current_never_passes(self):
        for fmt in ('legacy24', 'legacy32', 'TLM2', 'TLM3', 'TLM4'):
            for values in ({'ref':1.}, {'iq':37.}, {'iq':-37.}):
                with self.subTest(fmt=fmt, values=values):
                    with self.assertRaises(DeviceError):
                        WireLink(telemetry(fmt, **values)).check(allow_legacy_pre_ota=True)

    def test_nonzero_phase_current_never_falls_back_to_iq(self):
        for fmt in ('legacy32', 'TLM2', 'TLM3', 'TLM4'):
            for values in ({'ia':37}, {'ib':-37}):
                with self.subTest(fmt=fmt, values=values):
                    with self.assertRaises(DeviceError):
                        WireLink(telemetry(fmt, **values)).check(allow_legacy_pre_ota=True)

    def test_missing_or_invalid_current_fields_fail(self):
        for fmt in ('legacy24', 'legacy32', 'TLM2', 'TLM3', 'TLM4'):
            for key in (('iq_ref','iq_meas') if fmt == 'legacy24' else ('iq_ref','iq_meas','ia_counts','ib_counts')):
                for value in (None, float('nan'), float('inf'), True):
                    with self.subTest(fmt=fmt, key=key, value=value):
                        packet = telemetry(fmt); packet[key] = value
                        with self.assertRaises(DeviceError):WireLink(packet).check(allow_legacy_pre_ota=True)

    def test_unknown_format_and_legacy_length_mismatch_fail(self):
        for field, value in (('telemetry_format','unknown64'), ('payload_len',32)):
            packet = telemetry('legacy24'); packet[field] = value
            with self.subTest(field=field):
                with self.assertRaises(DeviceError):WireLink(packet).check(allow_legacy_pre_ota=True)

    def test_stale_pre_off_missing_duplicate_and_mixed_frames_fail(self):
        for mode in ('pre_off','stale','missing','one','duplicate','mixed'):
            with self.subTest(mode=mode):
                link = WireLink(telemetry('legacy24'))
                def history():
                    t = 9. if mode == 'pre_off' else link.now-.6 if mode == 'stale' else link.now-.004
                    first = NS(t=t, packet=link.packet)
                    second = NS(t=t if mode == 'duplicate' else t+.002,
                                packet=telemetry('legacy32') if mode == 'mixed' else link.packet)
                    return [] if mode == 'missing' else [first] if mode == 'one' else [first,second]
                link.can.history = history
                with self.assertRaises(DeviceError):link.check(allow_legacy_pre_ota=True)
                self.assertLess(link.now-10., 5 * .025 + .43)
                self.assertEqual(link.frames, list(power_off_frames(2)))

    def test_observed_pwm_cannot_be_ignored_by_legacy_upgrade(self):
        for options in ({'raw_current':37}, {'fault':1}, {'frozen':True}):
            with self.subTest(options=options):
                with self.assertRaises(DeviceError):
                    WireLink(telemetry('legacy24'), pwc=True, **options).check(allow_legacy_pre_ota=True)
        result = WireLink(telemetry('legacy24'), pwc=True).check(allow_legacy_pre_ota=True)
        self.assertTrue(result['phase_currents_verified'])
        self.assertTrue(result['pwm_required'])

    def test_post_ota_demands_advancing_pwm_and_phase_currents(self):
        result = WireLink(telemetry('TLM3'), pwc=True).check(require_pwm=True)
        self.assertTrue(result['output_disabled_verified'])
        for options in ({'pwc':False}, {'pwc':True,'raw_current':37}, {'pwc':True,'frozen':True}):
            with self.subTest(options=options):
                with self.assertRaises(DeviceError):WireLink(telemetry('TLM3'), **options).check(require_pwm=True)

    def test_connection_change_cancel_and_receiver_error_abort(self):
        for mode in ('node','bus','cancel','receive_error'):
            with self.subTest(mode=mode):
                link = WireLink(telemetry('legacy24'))
                def sleep(seconds):
                    link.now += seconds
                    if mode == 'node':link.can.motor_id = 3
                    elif mode == 'bus':link.can.bus = object()
                    elif mode == 'cancel':link.can.stop_event.set()
                    else:link.can.error = 'CAN 接收中断'
                link.sleep = sleep
                with self.assertRaises((DeviceError, DutDisableError)):
                    link.check(allow_legacy_pre_ota=True)
                if mode != 'receive_error':
                    self.assertEqual(link.frames, list(power_off_frames(2)[:1]))

    def test_off_send_error_is_not_replaced_by_zero_feedback(self):
        link = WireLink(telemetry('legacy24'))
        link.can.client.send_motor_pwr = Mock(side_effect=RuntimeError('send failed'))
        with self.assertRaisesRegex(RuntimeError, '关闭命令发送失败'):link.check(allow_legacy_pre_ota=True)
        self.assertEqual(link.can.client.send_motor_pwr.call_count, 2)


class PreflightRecoveryTests(unittest.TestCase):
    def harness(self, fault='off', *, persistent=False, reset=None, fmt='TLM3', pwc=True):
        link = WireLink(telemetry(fmt), pwc=pwc)
        can = link.can
        target = id(can.client), can.motor_id, can.channel
        app = dict(node_id=2, version=0x01008006, active_slot=0, in_bootloader=False)
        link.preflight = lambda: link.run(lambda: can.verify_preflight_shutdown(target, app))
        link.pre_ota = lambda: link.run(lambda: can.verify_pre_ota_shutdown(target))
        can.latest_sample = lambda: NS(t=link.now-.002, packet=link.packet)
        can.bus.recover_canfd = Mock(side_effect=reset)

        def send(message):
            arb, payload = message.arbitration_id, message.data
            if arb == 0x20A:
                link.frames.append((arb, payload))
                link.now += .002
                reply = bytes((2, 2)) + struct.pack('<I', app['version']) + bytes((0, 0))
                can._note_firmware_version(reply, link.now, can.bus, can.stop_event, 2)
                return
            query = arb == 0x206 and payload[1] == 2
            if (persistent or not can.bus.recover_canfd.called) and (
                    (fault in ('off', 'mixed') and arb in (0x204, 0x207)) or (fault == 'query' and query)):
                link.frames.append((arb, payload))
                if fault == 'mixed' and arb == 0x207:
                    raise ValueError('错误命令参数')
                raise CanTransmitError(0, arb, payload, 1000, 0, 'TEC=248')
            link.send(message)
        can.bus.send = send
        return link

    def test_shutdown_or_query_tx_failure_recovers_once_on_same_target(self):
        for fault in ('off','query'):
            with self.subTest(fault=fault):
                link = self.harness(fault)
                proof = link.preflight()
                self.assertTrue(proof['output_disabled_verified'])
                self.assertIn('TEC=248', proof['can_recovery']['first_error'])
                self.assertEqual(proof['can_recovery']['app_readback']['node_id'], 2)
                link.can.bus.recover_canfd.assert_called_once_with()
                checked = next(i for i, frame in enumerate(link.frames) if frame[0] == 0x20A)
                off = list(power_off_frames(2))
                self.assertEqual(link.frames[:len(off)], off)
                self.assertEqual(link.frames[checked+1:checked+1+len(off)], off)
                self.assertTrue(all(t['t'] > proof['shutdown_sent_at'] for t in proof['tlm']))
                self.assertGreater(proof['pwm']['t'], proof['shutdown_sent_at'])
                self.assertTrue(all(frame in off or (frame[0], frame[1][1]) in ((0x20A,1),(0x206,2))
                                    for frame in link.frames))

    def test_persistent_transport_fault_or_unverified_node_cannot_pass(self):
        for mode in ('persistent','wrong_app','replaced_client','stale_tlm','stale_after_reset','nonzero','frozen_pwm','adapter_error'):
            with self.subTest(mode=mode):
                link = self.harness(persistent=mode=='persistent')
                if mode == 'wrong_app':
                    link.can.read_firmware_version = Mock(return_value=dict(
                        node_id=2, version=123, active_slot=0, in_bootloader=False))
                if mode == 'replaced_client':
                    link.can.bus.recover_canfd.side_effect = lambda: setattr(link.can, 'client', object())
                if mode == 'stale_after_reset': link.can.latest_sample = lambda: NS(t=9., packet=link.packet)
                if mode == 'stale_tlm':
                    link.can.history = lambda: [NS(t=9., packet=link.packet), NS(t=9.01, packet=link.packet)]
                if mode == 'nonzero': link.raw_current = 100
                if mode == 'frozen_pwm': link.frozen = True
                if mode == 'adapter_error': link.can.bus.recover_canfd.side_effect = OSError('USB vanished')
                with self.assertRaisesRegex(DeviceError, 'TEC=248.*恢复后仍未确认关断'):
                    link.preflight()
                link.can.bus.recover_canfd.assert_called_once_with()

    def test_live_overcurrent_latch_after_tx_recovery_blocks_zero_current_start(self):
        link = self.harness()
        link.fault = 1
        with self.assertRaisesRegex(BoardProtectionError, 'ADC过流锁存') as raised:
            link.preflight()
        message = str(raised.exception)
        self.assertIn('Ia=0.000 A、Ib=0.000 A', message)
        self.assertIn('CAN 通道已恢复', message)
        self.assertIn('TEC=248', message)
        link.can.bus.recover_canfd.assert_called_once_with()
        self.assertFalse(any(frame[0] in (0x206, 0x221) and frame[1][1] == 1 for frame in link.frames))

    def test_other_exceptions_do_not_reset_adapter(self):
        link = self.harness('mixed')
        with self.assertRaisesRegex(RuntimeError, '错误命令参数'):
            link.preflight()
        link.can.bus.recover_canfd.assert_not_called()

    def test_pre_ota_recovers_off_and_pwc_query_failures_on_the_original_target(self):
        for fault, fmt, has_pwm in (('off', 'legacy32', False), ('query', 'TLM3', True)):
            with self.subTest(fault=fault):
                link = self.harness(fault, fmt=fmt, pwc=has_pwm)
                proof = link.pre_ota()
                self.assertTrue(proof['ota_precheck_passed'])
                self.assertEqual(proof['legacy_pre_ota'], fmt == 'legacy32')
                self.assertEqual(proof['pwm_required'], has_pwm)
                link.can.bus.recover_canfd.assert_called_once_with()
                self.assertTrue(all(sample['t'] > proof['shutdown_sent_at'] for sample in proof['tlm']))
                if has_pwm:
                    self.assertGreater(proof['pwm']['t'], proof['shutdown_sent_at'])
                self.assertFalse(any(arb in (0x206, 0x221) and data[1] == 1 for arb, data in link.frames))
                self.assertGreaterEqual(link.frames.count(power_off_frames(2)[1]), 2)

    def test_pre_ota_consumes_unsolicited_fresh_pwm_samples_before_querying(self):
        link = self.harness('query')
        def receive(seconds):
            link.now += seconds
            link.sequence += 1
            link.can.latest_pwm = pwm(link.now, link.sequence)
        link.sleep = receive
        proof = link.pre_ota()
        self.assertTrue(proof['output_disabled_verified'])
        self.assertGreater(proof['pwm']['t'], proof['shutdown_sent_at'])
        self.assertEqual(link.frames, list(power_off_frames(2)))
        link.can.bus.recover_canfd.assert_not_called()

    def test_pre_ota_cannot_proceed_on_persistent_error_or_missing_post_reset_evidence(self):
        for mode in ('persistent', 'stale', 'changed_node', 'changed_client', 'missing_pwm', 'overcurrent'):
            with self.subTest(mode=mode):
                link = self.harness('query', persistent=mode == 'persistent')
                if mode == 'stale':
                    link.can.latest_sample = lambda: NS(t=9., packet=link.packet)
                elif mode == 'changed_node':
                    link.can.bus.recover_canfd.side_effect = lambda: setattr(link.can, 'motor_id', 3)
                elif mode == 'changed_client':
                    link.can.bus.recover_canfd.side_effect = lambda: setattr(link.can, 'client', object())
                elif mode == 'missing_pwm':
                    def lose_pwm():
                        link.can.latest_pwm = None
                        link.pwc = False
                    link.can.bus.recover_canfd.side_effect = lose_pwm
                elif mode == 'overcurrent':
                    link.fault = 1
                with self.assertRaises(DeviceError):
                    link.pre_ota()
                link.can.bus.recover_canfd.assert_called_once_with()
                self.assertFalse(any(arb in (0x206, 0x221) and data[1] == 1 for arb, data in link.frames))


class HandoffTests(unittest.TestCase):
    def harness(self):
        class Harness(SequencePanel):pass
        h = Harness()
        h.simulate = h.busy = h.closing = False
        h._firmware_operation_active = lambda:True
        h._sequence_hold_hall_capture = Mock()
        h._sequence_connection_changed = Mock()
        h._sequence_fail = Mock()
        h.sequence_ota_request = {'request_id':'offline', 'node':2, 'channel':'0'}
        h.sequence_ota_quiet_id = None
        h.sequence_pre_ota_evidence = None
        h.sequence_status = NS(set=Mock())
        h.log = Mock()
        h.order = []
        h.positioning = NS(stop=lambda:h.order.append('stop'))
        proof = WireLink(telemetry('legacy24')).check(allow_legacy_pre_ota=True)
        h.can = NS(motor_id=2, channel='0', client=object(),
                   verify_pre_ota_shutdown=Mock(side_effect=lambda connection:(h.order.append('verify'),proof)[1]),
                   disconnect=Mock(side_effect=lambda:h.order.append('disconnect')))
        h.motor_connected = lambda:True
        def background(action, done):
            try:result = action()
            except Exception as exc:done(None, str(exc))
            else:done(result, '')
        h._background = background
        return h

    def test_upgrade_handoff_uses_compatibility_before_releasing_can(self):
        h = self.harness()
        h._sequence_prepare_ota_safe(h.sequence_ota_request)
        self.assertEqual(h.order, ['stop','verify','disconnect'])
        h.can.verify_pre_ota_shutdown.assert_called_once_with((id(h.can.client), 2, '0'))
        self.assertEqual(h.sequence_ota_quiet_id, 'offline')
        self.assertFalse(h.sequence_pre_ota_evidence['phase_currents_verified'])
        self.assertIn('Iq', h.sequence_status.set.call_args.args[0])

    def test_failed_or_stale_handoff_never_grants_ota_permit(self):
        for mode in ('verify','disconnect','cancel','node'):
            with self.subTest(mode=mode):
                h = self.harness()
                if mode == 'verify':h.can.verify_pre_ota_shutdown.side_effect = DeviceError('Iq 未归零')
                elif mode == 'disconnect':h.can.disconnect.side_effect = DeviceError('CAN 未释放')
                elif mode == 'cancel':h.can.disconnect.side_effect = lambda:setattr(h,'sequence_ota_request',None)
                else:h.can.motor_id = 3
                request = h.sequence_ota_request
                h._sequence_prepare_ota_safe(request)
                self.assertIsNone(h.sequence_ota_quiet_id)
                self.assertIsNone(h.sequence_pre_ota_evidence)
                if mode in ('verify','node'):h.can.disconnect.assert_not_called()

    def verified_app(self, fmt='TLM3'):
        h = self.harness()
        h.motor = NS(get=lambda:'2');h.channel = NS(get=lambda:'0');h.serial = NS(get=lambda:'OFFLINE')
        h._profile_key = lambda:'small'
        h.recipe = lambda:dict(serial='OFFLINE',motor_id=2,profile='small')
        h.sequence_generation = h.sequence_firmware_cycle = 1
        h.sequence_ota_request.update(kind='unified',small=True,serial='OFFLINE')
        from prod_firmware import current_firmware_images
        h.sequence_ota_request['images']=current_firmware_images('unified',small=True)
        h.can.client = object()
        h.can.latest_sample = lambda:NS(t=time.monotonic(),packet={'telemetry_format':fmt})
        h.sequence_receipt = {'app':dict(node_id=2,active_slot=0,version=UNIFIED_VERSIONS[True],in_bootloader=False)}
        h.sequence_version = ((id(h.can.client),2,'0'),dict(h.sequence_receipt['app']))
        h.sequence_version_scope = h._sequence_firmware_scope('hall')
        h.sequence_version_checked_at = time.monotonic()
        h.sequence_post_ota_safe = None
        h.sequence_firmware_proofs = {}
        h._sequence_restore_hall_capture = Mock()
        h._sequence_reject_version = Mock()
        h._auto_zero_preparing = lambda:False
        h.can.verify_preflight_shutdown = Mock(return_value={'output_disabled_verified':True})
        return h

    def test_post_ota_rechecks_strictly_before_releasing_measurements(self):
        h = self.verified_app()
        with patch('prod_firmware.assess_ota_receipt',return_value=NS(can_start=True,receipt=h.sequence_receipt)):
            self.assertFalse(h._sequence_firmware_ready('hall')[0])
            h.can.verify_preflight_shutdown.assert_called_once_with(*h.sequence_version)
            self.assertTrue(h._sequence_firmware_ready('hall')[0])
            self.assertTrue(h._sequence_firmware_permit_valid('hall'))

    def test_late_shutdown_callback_cannot_grant_next_cycle_or_connection(self):
        for change in ('cycle', 'client', 'node', 'channel'):
            with self.subTest(change=change):
                h = self.verified_app()
                done = []
                h._background = lambda action, callback: done.append(callback)
                with patch('prod_firmware.assess_ota_receipt',return_value=NS(can_start=True,receipt=h.sequence_receipt)):
                    self.assertFalse(h._sequence_firmware_ready('hall')[0])
                if change == 'cycle': h.sequence_firmware_cycle += 1
                if change == 'client': h.can.client = object()
                if change == 'node': h.can.motor_id = 3
                if change == 'channel': h.can.channel = '1'
                done[0]({'output_disabled_verified':True}, None)
                self.assertIsNone(h.sequence_post_ota_safe)

    def test_old_telemetry_or_wrong_s_version_cannot_release_measurements(self):
        for mode in ('legacy24','legacy32','TLM2','wrong_version'):
            with self.subTest(mode=mode):
                h = self.verified_app('TLM3' if mode == 'wrong_version' else mode)
                if mode == 'wrong_version':h.sequence_version[1]['version'] = UNIFIED_VERSIONS[False]
                with patch('prod_firmware.assess_ota_receipt',return_value=NS(can_start=True,receipt=h.sequence_receipt)):
                    self.assertFalse(h._sequence_firmware_ready('hall')[0])
                self.assertIsNone(h.sequence_firmware_permit)
                h.can.verify_preflight_shutdown.assert_not_called()

    def test_all_motor_sizes_and_tests_still_select_only_unified_images(self):
        catalog = FirmwareCatalog()
        for profile in ('small','medium','large'):
            for task in ('hall','thrust','phase_hall','elec_alignment','force','current','angle'):
                self.assertEqual(firmware_kind(task), 'unified')
                for slot in ('A','B'):
                    image = catalog.image(task, small=profile=='small', slot=slot)
                    self.assertTrue(image.locally_valid, image.error)
                    self.assertEqual(Path(image.path).parent.name, '统一测试固件')
                    self.assertEqual(image.filename, 'LinearMotor'+slot+('_S' if profile=='small' else '')+'.bin')


if __name__ == '__main__':
    unittest.main()
