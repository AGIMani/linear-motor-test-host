"""Offline integration checks. No CAN/serial connection or programming is opened.

Run with the portable Python: test_unified_firmware.py --work-dir <external folder>
The work directory contains the real C serializer fixtures from build_unified_test.py.
"""
import argparse
import ast
import copy
import json
import os
from pathlib import Path
import struct
import sys
import threading
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

args = argparse.ArgumentParser()
args.add_argument('--work-dir', type=Path, required=True)
options, remaining = args.parse_known_args()
WORK = options.work_dir.resolve()
WORK.mkdir(parents=True, exist_ok=True)
os.environ['MPLCONFIGDIR'] = str(WORK/'matplotlib')
APP = Path(__file__).resolve().parents[1]
os.environ['TCL_LIBRARY'] = str(APP.parents[1]/'runtime/tcl/tcl8.6')
os.environ['TK_LIBRARY'] = str(APP.parents[1]/'runtime/tcl/tk8.6')
sys.path[:0] = [str(APP), str(APP/'tools')]

from bench_hall_flash import (PARAM_ID, ReplyBroker, param_request, parse_params,
                              save_and_verify)
from bench_phase_pwm import decode_snapshot
from bench_telemetry import decode_telemetry
from prod_config import load_config
from prod_devices import CanLink, DeviceError
from prod_firmware import FirmwareCatalog, UNIFIED_VERSIONS, firmware_kind
from prod_protocol import MotorCtrlClient
from prod_sequence_ui import SequencePanel


class ProtocolTests(unittest.TestCase):
    def test_source_syntax(self):
        files = list(APP.glob('*.py')) + list((APP/'tools').glob('*.py'))
        files += list(APP.glob('*.pyw'))
        files += [APP.parents[1]/'x64/ota_production_bridge.py']
        for file in files:
            ast.parse(file.read_text(encoding='utf-8-sig'), filename=str(file))

    def test_real_firmware_hall_save_and_readback(self):
        broker, requests = ReplyBroker(), []
        values = (2061.5, 2060., 480.5, 478.)
        stored = False
        def send(arb, payload):
            nonlocal stored
            self.assertEqual(arb, 0x20E)
            self.assertEqual(payload[:4], bytes((5, 1, int(len(payload)==48), 6)))
            if payload[2] == 1:
                self.assertEqual(len(payload), 48)
                self.assertEqual(struct.unpack_from('<4f', payload, 8), values)
                stored = True
                filename = 'hall_save_reply.bin'
            else:
                self.assertEqual(len(payload), 8)
                filename = 'hall_read_reply.bin' if stored else 'hall_default_reply.bin'
            requests.append(payload)
            reply = (WORK/filename).read_bytes()
            wrong_group = bytearray(reply); wrong_group[3] = 7
            broker.note(arb, wrong_group)
            broker.note(arb, reply)
        self.assertEqual(save_and_verify(broker, send, 5, values), (values, 1))
        self.assertEqual([p[2] for p in requests], [0, 1, 0])
        self.assertEqual(PARAM_ID, 0x20E)
        self.assertEqual(len(param_request(5, values)), 48)
        with self.assertRaises(ValueError):
            parse_params(bytes((5,2,0))+bytes(21), 5, 0)

    def test_real_tlm3_and_pwm_layout(self):
        packet = decode_telemetry((WORK/'tlm3.bin').read_bytes())
        sample = decode_snapshot((WORK/'pwc1.bin').read_bytes())
        self.assertEqual(packet['telemetry_format'], 'TLM3')
        self.assertEqual((packet['ia_counts'], packet['ib_counts']), (-123, 456))
        self.assertEqual((sample.ia_raw, sample.ib_raw), (123, 456))
        self.assertEqual(sample.ccr, (200,100,300,400))
        self.assertEqual(sample.watchdog_ms, 500)
        self.assertEqual(decode_snapshot((WORK/'pwc1_iq.bin').read_bytes()).watchdog_ms, 5000)
        latched=decode_snapshot((WORK/'pwc1_iq_latched.bin').read_bytes())
        self.assertEqual((latched.watchdog_ms,latched.current_loop,latched.fault_flags),(0,1,0))

    def test_scale_alignment_production_amplitude_and_full_range_protocol(self):
        import math
        from bench_elec_scale import ScaleAngleRun, current_components, make_config, vector_ccr
        from bench_phase_pwm import command_payload
        from prod_scale_alignment import alignment_defaults
        for profile in ('large', 'medium', 'small'):
            config = alignment_defaults(profile, 3)
            self.assertEqual(config['pwm'], 3800)
            for prepare in (True, False):  # Initialization/jogs and formal capture.
                for angle in range(-720, 721, 45):
                    runner = ScaleAngleRun(None, None, None, config, angle, WORK,
                                           threading.Event(), prepare=prepare)
                    runner.manual_override = vector_ccr(angle, config['pwm'])
                    ccr = runner.output_ccr()
                    self.assertTrue(all(0 <= v <= 4199 for v in ccr))
                    alpha, beta = ccr[0]-ccr[1], ccr[3]-ccr[2]
                    error = (math.degrees(math.atan2(beta, alpha))-angle+180) % 360-180
                    self.assertAlmostEqual(error, 0., places=6)
                    self.assertLess(abs(math.hypot(alpha, beta)-config['pwm']), 1.)
                    self.assertEqual(struct.unpack_from('<4H', command_payload(3, 1, ccr), 2), ccr)
        self.assertEqual(vector_ccr(0, 4199), (4199, 0, 0, 0))
        self.assertEqual(vector_ccr(90, 4199), (0, 0, 0, 4199))
        self.assertEqual(vector_ccr(180, 4199), (0, 4199, 0, 0))
        self.assertEqual(vector_ccr(-90, 4199), (0, 0, 4199, 0))
        self.assertEqual(vector_ccr(90, 2700), (0, 0, 749, 3449))
        for invalid in (0, -1, 4200, 4199.5):
            with self.assertRaises(ValueError):
                make_config(3, pwm=invalid)
        # Full amplitude does not bypass the measured phase-current stop.
        config = make_config(3)
        sample = NS(ccr=vector_ccr(0, config['pwm']), ia_raw=1000, ib_raw=0,
                    a_per_count=.001, ia_A=1., ib_A=0.)
        self.assertEqual(current_components(sample, config), (1., 0.))
        sample.ia_raw = 2001
        with self.assertRaises(ValueError):
            current_components(sample, config)

    def test_legacy_iq_wire_format_and_power_ownership(self):
        bus = NS(send=Mock())
        module = NS(CanMessage=lambda arb, data:NS(arbitration_id=arb, data=data))
        with patch.dict(sys.modules, {'hcanbus_fd':module}):
            client = MotorCtrlClient(bus, 5)
            with self.assertRaises(RuntimeError):client.send_iq_direct(True, 100.)
            cancel = threading.Event();client.begin_power_session(cancel)
            client.send_iq_direct(True, 500.)
            message = bus.send.call_args.args[0]
            self.assertEqual(message.arbitration_id, 0x207)
            self.assertEqual(message.data,bytes((5,1))+struct.pack('<f',500.)+bytes(2))
            self.assertEqual(struct.unpack_from('<f', message.data, 2)[0], 500.)
            client.send_pwm_direct(True, 100, 0, 0, 100)
            self.assertEqual(len(bus.send.call_args.args[0].data), 12)
            cancel.set()
            with self.assertRaises(RuntimeError):client.send_iq_direct(True, 500.)
            with self.assertRaises(RuntimeError):client.send_pwm_direct(True, 100,0,0,100)
            client.send_iq_direct(False)
            self.assertEqual(bus.send.call_args.args[0].data, bytes((5,0))+bytes(6))

    def test_receiver_routes_grouped_parameter_response(self):
        can = CanLink(load_config()[0]);stop = threading.Event();seen=[]
        can.hall_param_broker = NS(note=lambda arb,data:(seen.append((arb,data)),stop.set()))
        reply = (WORK/'hall_read_reply.bin').read_bytes()
        message = NS(is_extended_id=False, arbitration_id=0x20E, data=reply)
        bus = NS(recv=lambda **kw:message)
        with patch.dict(sys.modules, {'hcanbus_fd':NS(normalize_std_id11=lambda x:x)}):
            can._rx_loop(bus, stop, 5)
        self.assertEqual(seen, [(0x20E,reply)])

    def test_passive_requires_fresh_raw_current_and_keeps_session_when_requested(self):
        def link(raw, frozen=False):
            can = CanLink(load_config()[0]);can.motor_id=5;can.bus=object()
            can.thread=NS(is_alive=lambda:True)
            counter=0
            data=bytearray((WORK/'pwc1.bin').read_bytes())
            data[12:16]=bytes((0,0,0,3));data[16:24]=bytes(8)
            struct.pack_into('<HH',data,24,raw,raw)
            def send(arb,payload):
                nonlocal counter
                if arb == 0x206 and len(payload)==16 and payload[1]==2:
                    counter+=1
                    struct.pack_into('<I',data,8,1 if frozen else counter)
                    can.latest_pwm=decode_snapshot(data)
            can.client=NS(end_power_session=Mock(),_send=send)
            can.disable_dut=Mock()
            def history():
                now=time.monotonic()
                packet=dict(telemetry_format='TLM3',iq_ref=0.,iq_meas=0.,ia_counts=0,ib_counts=0)
                return [NS(t=now-.002,packet=packet),NS(t=now-.001,packet=packet)]
            can.history=history
            return can
        can=link(1)
        result=can.disable_for_ota(timeout=.4,require_pwm=True,release_session=False)
        self.assertTrue(result['output_disabled_verified'])
        can.client.end_power_session.assert_not_called()
        for raw,frozen in ((100,False),(1,True)):
            can=link(raw,frozen)
            with self.assertRaises(DeviceError):
                can.disable_for_ota(timeout=.25,require_pwm=True)
            can.client.end_power_session.assert_called_once()

    def test_thrust_check_never_resends_iq_or_queries_pwc(self):
        from prod_thrust import ThrustRun
        from bench_travel import ManualMove
        from bench_static_capture import Stopped
        run=object.__new__(ThrustRun)
        run.can_check=Mock();run.target_mm=None;run.coordinate_frame=(0.,1)
        run.power_active=True;run.iq_A=1.;run.config={'a_per_count':.001374}
        run.send=Mock()
        readings={'scale':NS(reference_mm=0.,coordinate_sign=1,value=0.),'force':NS(value=0.)}
        with patch.object(ManualMove,'check',return_value=readings):
            for now in (100.,100.1,105.,106.,120.):
                with patch('prod_thrust.time.monotonic',return_value=now):run.check()
        run.send.assert_not_called()
        with patch.object(ManualMove,'check',side_effect=Stopped('cancelled')):
            with self.assertRaises(Stopped):run.check()
        run.send.assert_not_called()

    def test_original_can_freshness_and_connection_checks(self):
        can=CanLink(load_config()[0]);can.bus=object();can.client=object()
        can.thread=NS(is_alive=lambda:True)
        can.latest=NS(t=100.)
        with patch('prod_devices.time.monotonic', return_value=100.999):can.check()
        with patch('prod_devices.time.monotonic', return_value=101.):
            with self.assertRaisesRegex(DeviceError, '超过 1 s'):can.check()
        can.bus=None
        with self.assertRaisesRegex(DeviceError, 'CAN 未连接'):
            can.check()


class ThrustDiagnosticTests(unittest.TestCase):
    def test_real_control_record_and_shared_receiver(self):
        from prod_thrust_diagnostics import parse_control_parameters
        reply=(WORK/'control_read_reply.bin').read_bytes()
        parsed=parse_control_parameters(reply,5)
        self.assertEqual(parsed['current_limit_A'],3.)
        self.assertEqual(parsed['power_off_confirm_ms'],1000)
        self.assertEqual(parsed['recover_confirm_ms'],1000)
        for offset,value in ((0,4),(2,1),(3,6),(4,1),(5,4),(7,1)):
            bad=bytearray(reply);bad[offset]=value
            with self.assertRaises(ValueError):parse_control_parameters(bad,5)
        can=CanLink(load_config()[0]);can.motor_id=5;can.bus=object();can.check=Mock()
        sent=[]
        def send(arb,payload):
            sent.append((arb,payload))
            can.control_param_broker.note(arb,reply)
        can.client=NS(_send=send)
        self.assertEqual(can.read_control_parameters()['current_limit_A'],3.)
        self.assertEqual(sent,[(0x20D,bytes((5,1,0,0,0,0,0,0)))])
        self.assertIsNone(can.control_param_broker)
        stop=threading.Event();seen=[]
        can.control_param_broker=NS(note=lambda arb,data:(seen.append((arb,data)),stop.set()))
        message=NS(is_extended_id=False,arbitration_id=0x20D,data=reply)
        with patch.dict(sys.modules, {'hcanbus_fd':NS(normalize_std_id11=lambda x:x)}):
            can._rx_loop(NS(recv=lambda **kw:message),stop,5)
        self.assertEqual(seen,[(0x20D,reply)])

    def fake_board(self, folder, *, history=0, last_fault=0, limit=3.):
        from prod_thrust_diagnostics import ThrustDiagnostics
        clock=NS(now=100.)
        can=NS(motor_id=5,channel='0',check=Mock(),receiver=None,
               latest_sample=lambda:None)
        board=NS(active=False,fault=0,history=history,last_fault=last_fault,adc=5,
                 respond=True,freeze_adc=False)
        data=bytearray((WORK/'pwc1.bin').read_bytes())
        def emit(sequence):
            if not board.freeze_adc:board.adc+=1
            data[12:16]=bytes((0,0,int(board.active),0 if board.active else 3))
            data[16:24]=struct.pack('<4H',200,100,300,400) if board.active else bytes(8)
            data[24:28]=bytes(4)
            struct.pack_into('<II',data,4,sequence,board.adc)
            struct.pack_into('<I',data,40,board.fault)
            data[60:64]=struct.pack('<BBH',board.last_fault,0x80,board.history)
            can.receiver.note(data)
        sent=[]
        def send(arb,payload):
            self.assertEqual((arb,len(payload),payload[1]),(0x206,16,2))
            sent.append(payload)
            if board.respond:emit(struct.unpack_from('<H',payload,14)[0])
        can.client=NS(_send=send)
        can.attach_pwm_receiver=lambda receiver:setattr(can,'receiver',receiver)
        can.detach_pwm_receiver=lambda receiver:setattr(can,'receiver',None)
        can.read_control_parameters=lambda **kw:dict(current_limit_A=limit,source='Flash')
        diag=ThrustDiagnostics(can,folder,threading.Event())
        return diag,board,clock,sent,emit

    def test_limit_preflight_never_enables_or_changes_board(self):
        from prod_thrust_diagnostics import ThrustDiagnosticError
        with tempfile.TemporaryDirectory(dir=WORK) as directory:
            diag,board,clock,sent,emit=self.fake_board(Path(directory),limit=1.5)
            try:
                with self.assertRaisesRegex(ThrustDiagnosticError,'超过板端电流上限 1.5 A'):
                    diag.start([0.,1.,2.,3.])
                self.assertEqual(sent,[])
                self.assertFalse(board.active)
            finally:diag.close()

    def test_fault_after_off_survives_in_log_and_prevents_retry(self):
        from prod_thrust_diagnostics import ThrustDiagnosticError
        with tempfile.TemporaryDirectory(dir=WORK) as directory:
            folder=Path(directory)
            diag,board,clock,sent,emit=self.fake_board(folder)
            with patch('prod_thrust_diagnostics.time.monotonic',side_effect=lambda:clock.now):
                try:
                    diag.start([0.,1.,2.]);clock.now+=.02;diag.arm(2.)
                    # Real firmware fixture: CAN trip followed by OFF before the
                    # host could query. Active faults are already zero.
                    clock.now+=.12
                    diag.receiver.note((WORK/'pwc1_can_after_off.bin').read_bytes())
                    with self.assertRaisesRegex(ThrustDiagnosticError,'0x20.*CAN bus-off') as error:
                        diag.after_off()
                    self.assertFalse(error.exception.retryable)
                finally:diag.close()
            summary=json.loads((folder/'诊断汇总.json').read_text(encoding='utf-8'))
            self.assertEqual(summary['last_snapshot']['fault_flags'],0)
            self.assertEqual(summary['last_snapshot']['last_fault_flags'],32)
            self.assertIn('2 A',summary['error'])
            events=[json.loads(l) for l in (folder/'诊断记录.jsonl').read_text(encoding='utf-8').splitlines()]
            self.assertTrue(any(e['kind']=='fault_evidence' for e in events))
            self.assertTrue(any(e['kind']=='control_parameters' for e in events))

    def test_acknowledged_history_does_not_reject_a_new_level(self):
        from prod_thrust_diagnostics import ThrustDiagnosticError
        with tempfile.TemporaryDirectory(dir=WORK) as directory:
            diag,board,clock,sent,emit=self.fake_board(Path(directory),history=7,last_fault=32)
            with patch('prod_thrust_diagnostics.time.monotonic',side_effect=lambda:clock.now):
                try:
                    diag.start([1.,2.]);clock.now+=.02;diag.arm(1.)
                    board.active=True;clock.now+=.4;diag.check(True)
                    self.assertIsNone(diag.failure)
                    board.fault=8;board.last_fault=8;board.history=8;board.active=False
                    clock.now+=.12
                    with self.assertRaisesRegex(ThrustDiagnosticError,'驱动故障/关闭'):diag.check(True)
                finally:diag.close()

    def test_pwc_timeout_allows_gap_recovers_and_stops_at_5s(self):
        from prod_thrust_diagnostics import ThrustDiagnosticError
        with tempfile.TemporaryDirectory(dir=WORK) as directory:
            diag,board,clock,sent,emit=self.fake_board(Path(directory))
            with patch('prod_thrust_diagnostics.time.monotonic',side_effect=lambda:clock.now):
                try:
                    diag.start([2.]);clock.now+=.02;diag.arm(2.)
                    board.active=True;clock.now+=.12;diag.check(True)
                    last=diag.last.t;board.respond=False
                    for gap in (.6, 1.1, 4.999):
                        clock.now=last+gap;diag.check(True)
                        self.assertIsNone(diag.failure)
                    # A real new reply resets the observation deadline.
                    board.respond=True;clock.now=last+5.;emit(diag.sequence);diag.check(True)
                    self.assertIsNone(diag.failure)
                    last=diag.last.t;board.respond=False
                    clock.now=last+4.999;diag.check(True)
                    clock.now=last+5.
                    with self.assertRaisesRegex(ThrustDiagnosticError, 'PWC1 状态超过 5 s'):
                        diag.check(True)
                finally:diag.close()

    def test_fresh_replies_with_frozen_adc_stop_at_5s(self):
        from prod_thrust_diagnostics import ThrustDiagnosticError
        with tempfile.TemporaryDirectory(dir=WORK) as directory:
            diag,board,clock,sent,emit=self.fake_board(Path(directory))
            with patch('prod_thrust_diagnostics.time.monotonic',side_effect=lambda:clock.now):
                try:
                    diag.start([2.]);clock.now+=.02;diag.arm(2.)
                    board.active=True;clock.now+=.12;diag.check(True)
                    last=diag.adc_advanced_at;board.freeze_adc=True
                    clock.now=last+.6;diag.check(True)
                    clock.now=last+4.999;diag.check(True)
                    clock.now=last+5.;emit(diag.sequence)
                    with self.assertRaisesRegex(ThrustDiagnosticError, 'ADC 样本序号超过 5 s'):
                        diag.check(True)
                finally:diag.close()

    def test_can_failure_still_interrupts_thrust_without_output_commands(self):
        from prod_thrust import ThrustRun
        from bench_travel import ManualMove
        run=object.__new__(ThrustRun)
        run.can_check=Mock(side_effect=DeviceError('CAN 未连接'))
        run.target_mm=None;run.coordinate_frame=(0.,1)
        run.power_active=True;run.iq_A=2.;run.send=Mock()
        run.config={'a_per_count':.001374}
        readings={'scale':NS(reference_mm=0.,coordinate_sign=1,value=0.),'force':NS(value=0.)}
        with patch.object(ManualMove,'check',return_value=readings):
            with self.assertRaisesRegex(DeviceError,'CAN 未连接'):run.check()
        run.send.assert_not_called()

    def test_failed_off_send_stops_before_waiting_for_telemetry(self):
        from prod_thrust import ThrustRun
        from prod_thrust_diagnostics import ThrustDiagnosticError
        run=object.__new__(ThrustRun);run.client=object();run.send=Mock()
        run.config={};run.hall_history=Mock()
        with patch('bench_dut_safety.disable_dut',side_effect=RuntimeError('CAN 发送失败')):
            with self.assertRaisesRegex(ThrustDiagnosticError,'关闭命令失败.*CAN 发送失败') as error:
                run.shutdown_and_verify()
        run.hall_history.assert_not_called()
        self.assertFalse(error.exception.retryable)

    def test_unconfirmed_off_keeps_delayed_fault_associated_with_level(self):
        from prod_thrust_diagnostics import ThrustDiagnosticError
        with tempfile.TemporaryDirectory(dir=WORK) as directory:
            folder=Path(directory)
            diag,board,clock,sent,emit=self.fake_board(folder)
            with patch('prod_thrust_diagnostics.time.monotonic',side_effect=lambda:clock.now):
                try:
                    diag.start([2.]);clock.now+=.02;diag.arm(2.)
                    clock.now+=3.;diag.after_off(verified=False)
                    self.assertTrue(diag.armed)
                    # A late report after a second OFF has cleared the active
                    # latch still belongs to the unconfirmed 2 A level.
                    board.history=1;board.last_fault=4
                    clock.now+=2.;emit(0)
                    with self.assertRaisesRegex(ThrustDiagnosticError,'2 A.*0x04.*续期超时'):
                        diag.after_off(verified=True)
                    self.assertFalse(diag.armed)
                finally:diag.close()
            summary=json.loads((folder/'诊断汇总.json').read_text(encoding='utf-8'))
            self.assertIn('0x04',summary['error'])
            self.assertEqual(summary['last_snapshot']['fault_flags'],0)

    def test_protection_error_pauses_without_automatic_reenergization(self):
        from prod_sequence import SequenceController
        from prod_workflow import RealMeasurements
        run=NS(state='failed',error='板端故障 0x20（CAN bus-off）',retryable=False)
        job=NS(retryable=True)
        with self.assertRaises(RuntimeError):RealMeasurements(None,None,None)._complete(job,run)
        self.assertFalse(job.retryable)
        flow=SequenceController()
        flow.start_single('elec_alignment')
        token=flow.begin_task()
        self.assertEqual(flow.finish('elec_alignment','failed',run.error,token=token,retryable=job.retryable),'error')
        self.assertEqual(flow.retries['elec_alignment'],0)
        with self.assertRaises(RuntimeError):
            flow.begin_task()
        self.assertEqual(flow.retry_current(restart=True),'start_next')
        self.assertEqual(flow.phase,'waiting')

    def test_invalid_level_message_names_the_actual_failed_check(self):
        from prod_thrust import ThrustRun
        run=object.__new__(ThrustRun);run.config={'arrival_mm':.03}
        row=dict(can_samples=101,iq_reference_matches=False,iq_reference_A=0.,iq_measured_A=0.,
                 baseline_force_N=8.9,position_mm=.017)
        reason=run.invalid_level_reason(row,dict(force_N=8.9,position_mm=.014),2.)
        self.assertIn('设定 2 A，板端给定 0.0 A，实测 0.0 A',reason)
        self.assertNotIn('F0 配对位置不匹配',reason)


class ShutdownRecoveryTests(unittest.TestCase):
    """Replay dropped OFF frames and a late watchdog trip without hardware."""
    def fake_link(self, *, recover_after=5.05, raw=0, frozen=False, stale_tlm=False):
        from bench_dut_safety import power_off_frames
        clock=NS(now=100.)
        can=CanLink(load_config()[0]);can.motor_id=5
        can.thread=NS(is_alive=lambda:True)
        board=NS(fault=4,history=1,last_fault=4,accepted_off=[],sent=[])
        data=bytearray((WORK/'pwc1.bin').read_bytes())
        data[12:16]=bytes((0,0,0,3));data[16:24]=bytes(8)
        struct.pack_into('<HH',data,24,raw,raw)
        data[60:64]=struct.pack('<BBH',4,0x80,1)
        def send(message):
            arb,payload=message.arbitration_id,message.data
            board.sent.append((clock.now,arb,bytes(payload)))
            query=arb==0x206 and len(payload)==16 and payload[1]==2
            # No ON or heartbeat is permitted anywhere in this recovery path.
            if not query:self.assertIn((arb,bytes(payload)),power_off_frames(5))
            if clock.now < 100.+recover_after:return
            if query:
                struct.pack_into('<II',data,4,struct.unpack_from('<H',payload,14)[0],
                                 1 if frozen else int(clock.now*10000))
                struct.pack_into('<I',data,40,board.fault)
                can.latest_pwm=decode_snapshot(data)
                if can.pwm_receiver is not None:can.pwm_receiver.note(data)
            else:
                board.accepted_off.append(clock.now)
                board.fault=0  # Explicit OFF acknowledges only the active latch.
        can.bus=NS(send=send)
        can.client=MotorCtrlClient(can.bus,5)
        def telemetry(t):
            packet=dict(telemetry_format='TLM3',iq_ref=0.,iq_meas=0.,ia_counts=0,ib_counts=0)
            sample=NS(t=t,host_s=t,raw_hex='',packet=packet)
            can.samples.append(sample);can.latest=sample
        telemetry(99.99);telemetry(99.995)
        def sleep(delay):
            clock.now+=delay
            if clock.now >= 100.+recover_after and not stale_tlm:
                telemetry(clock.now-.001)
        return can,board,clock,sleep

    def test_recovery_retries_off_and_requires_feedback_after_last_attempt(self):
        can,board,clock,sleep=self.fake_link()
        module=NS(CanMessage=lambda arb,data:NS(arbitration_id=arb,data=data))
        with patch.dict(sys.modules,{'hcanbus_fd':module}), \
                patch('prod_devices.time.monotonic',side_effect=lambda:clock.now), \
                patch('prod_devices.time.sleep',side_effect=sleep):
            result=can.disable_for_ota(timeout=6.,require_pwm=True,release_session=False,
                                       retry_off_interval_s=.25)
        self.assertTrue(result['output_disabled_verified'])
        self.assertGreater(result['shutdown_attempts'],1)
        self.assertTrue(board.accepted_off)
        self.assertGreaterEqual(result['shutdown_sent_at'],105.05)
        self.assertGreater(result['pwm']['t'],result['shutdown_sent_at'])
        self.assertTrue(all(row['t']>result['shutdown_sent_at'] for row in result['tlm']))
        self.assertLess(clock.now,106.)
        self.assertEqual(can.latest_pwm.fault_flags,0)
        self.assertEqual(can.latest_pwm.last_fault_flags,4)

    def test_off_retries_do_not_extend_deadline_or_accept_bad_feedback(self):
        module=NS(CanMessage=lambda arb,data:NS(arbitration_id=arb,data=data))
        cases=({'recover_after':float('inf')}, {'recover_after':0.,'raw':100},
               {'recover_after':0.,'frozen':True}, {'recover_after':0.,'stale_tlm':True})
        for case in cases:
            with self.subTest(case=case):
                can,board,clock,sleep=self.fake_link(**case)
                with patch.dict(sys.modules,{'hcanbus_fd':module}), \
                        patch('prod_devices.time.monotonic',side_effect=lambda:clock.now), \
                        patch('prod_devices.time.sleep',side_effect=sleep):
                    with self.assertRaises(DeviceError):
                        can.disable_for_ota(timeout=6.,require_pwm=True,retry_off_interval_s=.25)
                first_group_end = 100. + .025 * 5
                self.assertGreaterEqual(clock.now, first_group_end + 6.)
                self.assertLess(clock.now, first_group_end + 6.03)
                self.assertFalse(can._ota_safe_lock.locked())

    def test_thrust_restores_single_off_and_tlm_zero_check_without_pwc(self):
        from prod_thrust import ThrustRun
        can,board,clock,sleep=self.fake_link(recover_after=0.)
        module=NS(CanMessage=lambda arb,data:NS(arbitration_id=arb,data=data))
        run=object.__new__(ThrustRun);run.client=can.client
        run.config={'a_per_count':.001374};run.hall_history=can.history
        run.send=lambda name,*args:getattr(can.client,name)(*args)
        with patch.dict(sys.modules,{'hcanbus_fd':module}), \
                patch('prod_thrust.time.monotonic',side_effect=lambda:clock.now), \
                patch('prod_thrust.time.sleep',side_effect=sleep):
            run.shutdown_and_verify()
        self.assertIn('新鲜零电流遥测',run.drive_off_state)
        self.assertFalse(run.power_active)
        self.assertEqual(len(board.sent),6)  # One complete OFF sequence; no query/retry.
        self.assertLess(clock.now-100.,.1)
        self.assertIsNone(can.latest_pwm)

    def test_thrust_original_off_check_rejects_stale_or_nonzero_iq(self):
        from prod_thrust import ThrustRun
        from prod_thrust_diagnostics import ThrustDiagnosticError
        module=NS(CanMessage=lambda arb,data:NS(arbitration_id=arb,data=data))
        for bad in ('stale','iq_meas','iq_ref'):
            with self.subTest(bad=bad):
                can,board,clock,sleep=self.fake_link(recover_after=0.,stale_tlm=bad=='stale')
                def history():
                    samples=can.history()
                    if bad!='stale':
                        for sample in samples:sample.packet[bad]=1000.
                    return samples
                run=object.__new__(ThrustRun);run.client=can.client
                run.config={'a_per_count':.001374};run.hall_history=history
                run.send=lambda name,*args:getattr(can.client,name)(*args)
                with patch.dict(sys.modules,{'hcanbus_fd':module}), \
                        patch('prod_thrust.time.monotonic',side_effect=lambda:clock.now), \
                        patch('prod_thrust.time.sleep',side_effect=sleep):
                    with self.assertRaisesRegex(ThrustDiagnosticError,'零电流未确认') as error:
                        run.shutdown_and_verify()
                self.assertFalse(error.exception.retryable)
                self.assertEqual(len(board.sent),6)
                self.assertGreaterEqual(clock.now-100.,3.)
                self.assertLess(clock.now-100.,3.04)


class LatchedThrustFlowTests(unittest.TestCase):
    def test_each_level_sends_one_legacy_iq_and_cancel_still_sends_off(self):
        from prod_thrust import ThrustRun
        clock=NS(now=100.)
        readings=dict(scale=NS(seq=1,value=0.,reference_mm=0.,coordinate_sign=1),
                      force=NS(seq=1,value=0.),
                      stepper=NS(seq=1,state=2,speed_rps=0.,alarm=0))
        module=NS(CanMessage=lambda arb,data:NS(arbitration_id=arb,data=data))
        for cancel_at_two in (False,True):
            with self.subTest(cancel=cancel_at_two), tempfile.TemporaryDirectory(dir=WORK) as directory:
                service=NS(position_reference_mm=0.,position_axis_sign=1,error_totals=lambda:{},
                           metadata=lambda:{},snapshot=lambda:(readings,{}),command_log=[],
                           stop_motion=lambda:NS(result=lambda timeout:None),
                           _guard_check=lambda:readings,motion_inhibit=threading.Event())
                mechanics=NS(mm_per_rev=6.,pulses_per_rev=4000,direction=-1,
                             minimum_mm=-25.,maximum_mm=25.,validate=Mock(),
                             check_position=Mock(),speed=Mock())
                bus=NS(send=Mock());client=MotorCtrlClient(bus,5)
                cfg=dict(load_config()[0]['thrust_test'])
                def halls():
                    return [NS(t=clock.now-offset,packet={'iq_ref':0.,'iq_meas':0.})
                            for offset in (.002,.001)]
                run=ThrustRun(service,mechanics,cfg,Path(directory)/'position',
                              client=client,hall_history=halls,can_check=Mock())
                client.begin_power_session(run.cancel)
                run.arrive=Mock()
                def sample(phase,baseline=None):
                    # A long sample does not emit a renewal or PWC1 query.
                    clock.now+=6.
                    if phase=='powered' and run.iq_A==2. and cancel_at_two:run.cancel.set()
                    run.check()
                    row=dict(iq_measured_A=run.iq_A,force_N=10.+run.iq_A*10.,
                             iq_reference_matches=True,can_samples=100,position_mm=0.,
                             sample_start_host_s=clock.now-1.,sample_end_host_s=clock.now,
                             folder=str(run.folder))
                    if baseline is not None:row['baseline_force_N']=baseline['force_N']
                    run.rows.append(row)
                    return row
                run.sample_level_force=sample
                with patch.dict(sys.modules,{'hcanbus_fd':module}), \
                        patch('prod_thrust.time.monotonic',side_effect=lambda:clock.now), \
                        patch('prod_thrust.time.sleep',side_effect=lambda dt:setattr(clock,'now',clock.now+dt)), \
                        patch('prod_thrust.stable_scale',return_value=readings['scale']), \
                        patch('prod_thrust.wait_stopped'):
                    run.run_position('位置1',0.,[0.,1.,2.,3.])
                self.assertEqual(run.state,'stopped' if cancel_at_two else 'completed',run.error)
                messages=[call.args[0] for call in bus.send.call_args_list]
                iq=[m for m in messages if m.arbitration_id==0x207 and m.data[1]==1]
                self.assertEqual(len(iq),2 if cancel_at_two else 3)
                for level,message in enumerate(iq,1):
                    self.assertEqual(len(message.data),8)
                    self.assertAlmostEqual(struct.unpack_from('<f',message.data,2)[0]*.001374,level,places=6)
                self.assertFalse(any(m.arbitration_id==0x206 and m.data[1]==2 for m in messages))
                self.assertTrue(any(m.arbitration_id==0x207 and m.data[1]==0 for m in messages[-6:]))
                self.assertFalse(run.power_active)
                self.assertEqual(len(run.level_rows),2 if cancel_at_two else 4)


class PhasePositionSkipTests(unittest.TestCase):
    def test_hold_boundary_and_invalid_readings_are_distinct(self):
        from bench_phase_hall_positions import PhasePositioner, PhasePositionDeviation
        from prod_phase_hall import phase_hall_defaults
        for profile in ('large', 'medium', 'small'):
            config, _ = phase_hall_defaults(profile, node=3)
            self.assertEqual(config['position_stability_mm'], .1)
            self.assertEqual(config['arrival_mm'], .03)
            self.assertTrue(config['skip_position_deviation'])
            guard = object.__new__(PhasePositioner)
            guard.config = config; guard.coordinate_frame = (100., 1)
            guard.anchor = NS(value=-3.)
            guard.recovering_skipped_point = False
            for delta in (-.1, -.099, 0., .099, .1):
                guard._check_hold('scale', NS(value=-3.+delta, reference_mm=100., coordinate_sign=1, accepted=True))
            for delta in (-.101, .101):
                with self.assertRaises(PhasePositionDeviation):
                    guard._check_hold('scale', NS(value=-3.+delta, reference_mm=100., coordinate_sign=1, accepted=True))
            for overrides in (dict(accepted=False), dict(value=float('nan')), dict(reference_mm=101.), dict(coordinate_sign=-1)):
                with self.assertRaises(RuntimeError) as caught:
                    guard._check_hold('scale', NS(**dict(dict(value=-3., reference_mm=100., coordinate_sign=1, accepted=True), **overrides)))
                self.assertNotIsInstance(caught.exception, PhasePositionDeviation)

    def run_scan(self, folder, *, fault=False, persistent=False, off_failure=False, full_ccr=False):
        """Real PWM scan/hold/checkpoint paths with a deterministic fake board."""
        from bench_phase_pwm import PwmHallRun, PwmSample
        from bench_phase_hall_positions import PhasePositioner
        from bench_stepper import Mechanics
        from prod_phase_hall import phase_hall_defaults
        from prod_phase_checkpoint import PhaseHallCheckpoint
        clock = NS(now=100., cancelled=False)
        board = NS(active=False, ccr=(0,0,0,0), sequence=0, adc=0, sent=[])
        config, meta = phase_hall_defaults('large', node=3)
        if not full_ccr:
            # Retain the legacy 3 A turnaround fixture for archived captures.
            config['current_limit_A'] = meta['current_limit_A'] = 4.
            config['ccr_scan']['step_ccr'] = meta['ccr_scan']['step_ccr'] = 500
            config['ccr_scan'].pop('endpoint_mode')
            meta['ccr_scan'].pop('endpoint_mode')
            config['ccr_scan']['max_abs_current_A'] = meta['ccr_scan']['max_abs_current_A'] = 3.
        config['positions_mm'] = meta['positions_mm'] = [0., -3.]
        mechanics = Mechanics(6., 4000, -1, -25., 25., 60.)
        def pause(seconds): clock.now += seconds
        cancel = NS(is_set=lambda:clock.cancelled, wait=pause, set=lambda:setattr(clock,'cancelled',True))
        def pwm(enabled, *ccr):
            board.active, board.ccr = bool(enabled), tuple(ccr) if enabled else (0,0,0,0)
            board.sent.append((clock.now, enabled, board.ccr))
        def send(arb, payload): board.sequence = struct.unpack_from('<H', payload, 14)[0]
        def power(enabled):
            if not enabled: board.active=False; board.ccr=(0,0,0,0)
        def rejected():
            if run.position_index != 1:return False
            if persistent:return True
            return run.stage == 'sample' and ((run.phase == 1 and run.target in (1000,4000))
                                             or (run.phase == 2 and run.target == -4199))
        def sample():
            clock.now += .001; board.adc += 1
            a, b = board.ccr[0]-board.ccr[1], board.ccr[3]-board.ccr[2]
            return PwmSample(clock.now, clock.now+1000., board.sequence, board.adc,
                int(board.active), 0, 0, 0 if board.active else 3, board.ccr,
                int(round(abs(a)*.8)), int(round(abs(b)*.6)),
                2048+int(a*.02), 2050+int(b*.02), 30., .001,
                1 if fault and rejected() else 0, board.adc, 500, 4199, '')
        receiver = NS(history=lambda:[sample()], clear=lambda:None, error='')
        def scale():
            return NS(t=clock.now, host_s=clock.now+1000., seq=board.adc,
                      value=(run.position_target or 0.)+(.2 if rejected() else 0.),
                      reference_mm=100., coordinate_sign=1, accepted=True)
        motor = NS(position=0, alarm=0, state=2, speed_rps=0.)
        service = NS(position_reference_mm=100., position_axis_sign=1, motion_inhibit=threading.Event(),
                     error_totals=lambda:{}, _guard_check=lambda:dict(scale=scale(),stepper=motor,force=NS(value=0.)))
        class Positioner(PhasePositioner):
            def prepare(self, folder):pass
            def move(self, index, target, off):
                self.index, self.target = index, target
                self.anchor = NS(value=target); self.anchor_motor=motor
                self.stepper_bad_since=self.stepper_bad_position_since=None
                self.window_start=None
            def drain_raw(self):
                s=scale()
                if self.anchor is not None:self._check_hold('scale',s)
                if self.window_start is not None and s.t>=self.window_start:self.window_scales.append(s)
            def metadata(self):return {}
            def finish(self):pass
        positioner = Positioner(service, mechanics, config, cancel)
        run = PwmHallRun(NS(send_pwm_direct=pwm, _send=send, send_motor_pwr=power), receiver,
                         config, folder/'attempt', cancel, positioner=positioner)
        checkpoint = PhaseHallCheckpoint(folder, config, meta, dict(reference_mm=100.,axis_sign=1))
        run.on_position_complete = lambda index, rows:checkpoint.commit(index, rows,
            [r for r in run.skipped_points if r['position_index']==index])
        confirm_off = run.confirm_off
        def confirm():
            if off_failure and run.skipped_points:raise RuntimeError('模拟关断未确认')
            return confirm_off()
        run.confirm_off = confirm
        with patch('bench_phase_pwm.time.monotonic', side_effect=lambda:clock.now), \
             patch('bench_phase_pwm.time.sleep', side_effect=pause), \
             patch('bench_phase_hall_fit.export_fits'), patch('bench_phase_hall_plot.export_plots'):
            run.execute()
        return run, checkpoint, board, config, meta

    def test_skip_continues_grid_both_phases_positions_and_resume(self):
        import csv
        from bench_phase_hall_fit import fit_rows
        from prod_phase_checkpoint import PhaseHallCheckpoint
        from prod_phase_hall import _summary
        with tempfile.TemporaryDirectory(dir=WORK) as tmp:
            run, checkpoint, board, config, meta = self.run_scan(Path(tmp))
            self.assertEqual(run.state, 'completed', run.error)
            self.assertTrue(run.shutdown_confirmed)
            self.assertGreaterEqual(len(run.skipped_points), 3)
            for skipped in run.skipped_points:
                self.assertTrue(skipped['off_confirmed'])
                self.assertGreater(abs(skipped['position_delta_mm']), .1)
                self.assertNotIn(skipped['step'], {r['step'] for r in run.rows})
            a = [r for r in run.rows if r['position_index']==1 and r['phase']=='A']
            self.assertTrue(any(r['target_ccr']==1500 and r['scan_segment']=='positive_out' for r in a))
            self.assertFalse(any(r['target_ccr']==4199 and r['scan_segment']=='positive_out' for r in a))
            self.assertTrue(any(r['phase']=='B' and r['position_index']==2 for r in run.rows))
            skipped_endpoint = next(r for r in run.skipped_points if r['target_ccr']==4000)
            self.assertEqual(skipped_endpoint['scan_endpoint_reason'], 'current_limit')
            self.assertEqual(next(r for r in run.skipped_points if r['target_ccr']==-4199)['scan_endpoint_reason'], 'pwm_limit')
            self.assertEqual(checkpoint.next_position, 3)
            resumed = PhaseHallCheckpoint(Path(tmp), config, meta, dict(reference_mm=100.,axis_sign=1), resume=True)
            self.assertEqual(resumed.rows, run.rows)
            self.assertEqual(resumed.skipped_points, run.skipped_points)
            with (run.folder/'points.csv').open(encoding='utf-8-sig',newline='') as stream:
                self.assertEqual(len(list(csv.DictReader(stream))), len(run.rows))
            self.assertEqual(json.loads((run.folder/'skipped_points.json').read_text(encoding='utf8')), run.skipped_points)
            fits = fit_rows(run.rows)
            self.assertTrue(any(r['valid'] for r in fits))
            summary = _summary(run.rows, fits, run.state, meta=meta, skipped_points=run.skipped_points)
            self.assertEqual(summary['skipped_count'], len(run.skipped_points))
            self.assertIn('跳过', summary['summary'])
            # An unconfirmed OFF or deleted grid point cannot be promoted as complete.
            damaged=copy.deepcopy(run.skipped_points); damaged[0]['off_confirmed']=False
            selected=[r for r in run.rows if r['position_index']==1]
            with self.assertRaises(ValueError):checkpoint.validate_position(1, selected, damaged)
            with self.assertRaises(ValueError):checkpoint.validate_position(1, selected, run.skipped_points[1:])
            self.assertTrue(any(not enabled for _,enabled,_ in board.sent))

    def test_full_ccr_scan_reaches_timer_endpoints_and_retains_position_skips(self):
        from prod_phase_checkpoint import PhaseHallCheckpoint
        with tempfile.TemporaryDirectory(dir=WORK) as tmp:
            run, checkpoint, board, config, meta = self.run_scan(Path(tmp), full_ccr=True)
            self.assertEqual(run.state, 'completed', run.error)
            self.assertTrue(run.shutdown_confirmed)
            self.assertNotIn('max_abs_current_A', config['ccr_scan'])
            self.assertEqual(checkpoint.next_position, 3)
            points = sorted(run.rows+run.skipped_points, key=lambda r:r['step'])
            for position in (1,2):
                for phase in ('A','B'):
                    for sign,prefix in ((1,'positive'),(-1,'negative')):
                        out=[r for r in points if r['position_index']==position and
                             r['phase']==phase and r['scan_segment']==prefix+'_out']
                        self.assertEqual([r['target_ccr'] for r in out],
                                         [sign*d for d in [700,1400,2100,2800,3500,4199]])
                        self.assertEqual(out[-1]['scan_endpoint_reason'],'pwm_limit')
            # Above the former 3 A boundary, CCR=4199 is still sampled normally.
            endpoint=next(r for r in run.rows if r['position_index']==1 and
                          r['phase']=='A' and r['target_ccr']==4199)
            self.assertGreater(endpoint['measured_A'],3.)
            resumed=PhaseHallCheckpoint(Path(tmp),config,meta,dict(reference_mm=100.,axis_sign=1),resume=True)
            self.assertEqual(resumed.rows,run.rows)
            self.assertEqual(resumed.skipped_points,run.skipped_points)
            self.assertTrue(any(not enabled for _,enabled,_ in board.sent))

    def test_persistent_offset_skips_remaining_levels_without_reanchoring(self):
        with tempfile.TemporaryDirectory(dir=WORK) as tmp:
            run, checkpoint, board, _, _ = self.run_scan(Path(tmp), persistent=True)
            self.assertEqual(run.state, 'completed', run.error)
            self.assertFalse(any(r['position_index']==1 for r in run.rows))
            self.assertTrue(any(r['position_index']==2 for r in run.rows))
            self.assertTrue(all(r['position_anchor_mm']==0. for r in run.skipped_points))
            self.assertTrue(all(r['ccr_confirmed'] is False for r in run.skipped_points))
            self.assertEqual({r['phase'] for r in run.skipped_points}, {'A','B'})
            self.assertEqual(checkpoint.next_position, 3)

    def test_board_fault_and_unconfirmed_off_still_stop(self):
        for bad in ('fault', 'off_failure'):
            with self.subTest(bad=bad), tempfile.TemporaryDirectory(dir=WORK) as tmp:
                run, checkpoint, _, _, _ = self.run_scan(Path(tmp), **{bad:True})
                self.assertEqual(run.state, 'failed')
                self.assertIn('ADC过流锁存' if bad=='fault' else '关断未确认', run.error)
                self.assertFalse(any(r['position_index']==2 for r in run.rows))
                self.assertEqual(checkpoint.next_position, 1)
                if bad=='fault':self.assertFalse(run.skipped_points)
                else:self.assertFalse(run.skipped_points[0]['off_confirmed'])

    def test_resume_accepts_only_approved_tolerance_upgrade(self):
        from prod_phase_hall import phase_hall_defaults
        from prod_phase_checkpoint import compatible_config, capture_config
        cfg, _ = phase_hall_defaults('large', node=3)
        cfg = capture_config(cfg)
        old = dict(cfg, position_stability_mm=.05); old.pop('skip_position_deviation')
        self.assertTrue(compatible_config(old,cfg))
        self.assertFalse(compatible_config(dict(old,current_limit_A=3.5),cfg))
        self.assertFalse(compatible_config(dict(old,position_stability_mm=.2),cfg))
        self.assertFalse(compatible_config(cfg,old))


class AlignmentRegressionTests(unittest.TestCase):
    # Actual PWC1 reply from the failed full-PWM initial probe: DRV1/A = 2.24649 A,
    # current/position loops disabled, no board fault, CCR = (4199, 0, 0, 0).
    FAILED_PROBE = bytes.fromhex(
        '505743310600000040640b000100000067100000000000006306000060066b096f06'
        '0c42ca17b43a00000000eb23010001000000f40100006710000000800000')

    def test_recorded_probe_uses_profile_limit_in_live_and_sampling_checks(self):
        from bench_elec_scale import ScaleAngleRun, current_components, make_config
        from prod_scale_alignment import alignment_defaults
        sample = decode_snapshot(self.FAILED_PROBE)
        self.assertAlmostEqual(sample.ia_A, 2.24649, places=5)
        self.assertEqual(sample.fault_flags, 0)
        for profile, limit in (('large', 5.), ('medium', 4.5), ('small', 4.)):
            config = alignment_defaults(profile, 3)
            self.assertEqual(config['current_limit_A'], limit)
            self.assertEqual(config['pwm'], 3800)
            for prepare in (True, False):
                runner = ScaleAngleRun(None, None, None, config, 0., WORK,
                                       threading.Event(), prepare=prepare)
                runner.read_scale = Mock()
                runner.power_active = True
                runner.adc_changed_at = sample.t
                runner.check(sample)
                self.assertAlmostEqual(current_components(sample, runner.config)[0], sample.ia_A)
        # Reproduce the previous failure with its saved 2 A setting, with useful
        # current/threshold/CCR evidence in the error instead of a generic label.
        runner = ScaleAngleRun(None, None, None, make_config(3), 0., WORK, threading.Event())
        runner.read_scale = Mock()
        runner.adc_changed_at = sample.t
        with self.assertRaisesRegex(RuntimeError, r'A 相 2\.246 A，B 相 0\.000 A；停止阈值 2 A，CCR='):
            runner.check(sample)

    def test_profile_limits_still_stop_each_phase_and_reject_invalid_configuration(self):
        from dataclasses import replace
        from bench_elec_scale import ScaleAngleRun, current_components, make_config, vector_ccr
        from prod_scale_alignment import alignment_defaults
        source = decode_snapshot(self.FAILED_PROBE)
        for profile, limit in (('large', 5.), ('medium', 4.5), ('small', 4.)):
            runner = ScaleAngleRun(None, None, None, alignment_defaults(profile, 3), 0.,
                                   WORK, threading.Event())
            runner.read_scale = Mock()
            for angle, phase in ((0, 'ia_raw'), (90, 'ib_raw'), (180, 'ia_raw'), (-90, 'ib_raw')):
                for over_limit in (False, True):
                    count = int(limit/source.a_per_count) + int(over_limit)
                    sample = replace(source, ccr=vector_ccr(angle, 4199), ia_raw=0, ib_raw=0)
                    sample = replace(sample, **{phase: count})
                    runner.adc_changed_at = sample.t
                    if over_limit:
                        with self.assertRaisesRegex(RuntimeError, '停止阈值'):
                            runner.check(sample)
                        with self.assertRaisesRegex(ValueError, '相电流超过停止上限'):
                            current_components(sample, runner.config)
                    else:
                        runner.check(sample)
                        current_components(sample, runner.config)
        for value in (0, -1, 5.001, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                make_config(3, current_limit_A=value)

    def test_alignment_limit_override_does_not_change_other_pwm_experiments(self):
        from bench_elec_scale import ScaleAngleRun
        from bench_phase_pwm import PwmHallRun, validate_config
        from prod_scale_alignment import alignment_defaults
        for profile, limit in (('large', 5.), ('medium', 4.5)):
            run = ScaleAngleRun(None, None, None, alignment_defaults(profile, 3),
                                0., WORK, threading.Event())
            self.assertEqual(run.config['current_limit_A'], limit)
            with self.assertRaisesRegex(ValueError, '0.05..4 A'):
                validate_config(dict(run.config))
            with self.assertRaisesRegex(ValueError, '0.05..4 A'):
                PwmHallRun(None, None, dict(run.config), WORK)

    def make_app(self, folder):
        from prod_app import ProductionApp
        app = ProductionApp(config=load_config()[0], simulate=True, results=folder)
        app.withdraw()
        # Do not run the startup callback that restores the user's last workpiece.
        app.serial.set('OFFLINE-ALIGNMENT')
        app.positioning.connected = True
        app.sim_can_connected = True
        app.sim_motor_id = app.recipe()['motor_id']
        app.workpiece_ready.set(True)
        app._authorize_measurement()
        # These firmware-gate tests stop before motion. The active workpiece
        # already has the completed passive-force capture required by this node.
        app.session = NS(folder=folder, data={'measurements': {
            'hall': {'state': 'completed'}, 'phase_hall': {'state': 'completed'}}})
        app.sequence.start_single('elec_alignment', completed={'hall', 'phase_hall'})
        app.sequence_recipe = app.recipe()
        app.sequence_channel = app.channel.get().strip()
        app._sequence_prior_ready = Mock(return_value=(True, ''))
        app._sequence_firmware_ready = Mock(return_value=(True, '已核验'))
        app.refresh_records = Mock()
        return app

    @staticmethod
    def close_app(app):
        for timer in app.tk.call('after', 'info'):
            app.after_cancel(timer)
        app.destroy()

    def test_failed_vector_scan_is_saved_and_never_reenergized_by_timer(self):
        with tempfile.TemporaryDirectory(dir=WORK) as tmp:
            folder = Path(tmp)
            app = self.make_app(folder)
            try:
                error = '实测相电流达到本轮停止上限'
                app.session = NS(folder=folder, data={'measurements':{}}, complete=Mock())
                job = NS(task='elec_alignment', sequence_token=app.sequence.begin_task(),
                         state='failed', retryable=False, error=error, result=None, stop_errors=[])
                app.job=job
                with patch('prod_sequence_ui.messagebox.showerror') as dialog, \
                     patch.object(app,'_sequence_launch') as launch:
                    app._finish(job)
                    self.assertEqual(app.sequence.phase,'error')
                    self.assertIn(error,app.sequence_status.get())
                    for _ in range(5):
                        app._sequence_tick()
                    app._finish(job)
                    launch.assert_not_called()
                    app._sequence_firmware_ready.assert_not_called()
                    app.session.complete.assert_called_once_with(job)
                    dialog.assert_called_once()
                saved=json.loads((folder/'流程状态.json').read_text(encoding='utf-8'))
                self.assertEqual(saved['phase'],'error')
                self.assertIn(error,saved['error'])
                self.assertIsNone(app.job)
                self.assertFalse(app.busy)
                app._resume_paused_sequence()
                self.assertEqual(app.sequence.phase,'waiting')
                self.assertIsNone(app.job)
            finally:
                self.close_app(app)

    def test_pending_checks_show_their_reason_even_during_background_work(self):
        with tempfile.TemporaryDirectory(dir=WORK) as tmp:
            app = self.make_app(Path(tmp))
            try:
                for busy, reason in ((False, '正在查询板端 APP 与活动分区…'),
                                     (False, '等待统一测试版的新鲜 64B TLM3 遥测'),
                                     (True, 'APP 已核对，正在再次关闭驱动并检查两相电流…')):
                    def ready(task):
                        app.busy = busy
                        app.sequence_firmware_refreshing = True
                        return False, reason
                    app._sequence_firmware_ready = ready
                    with patch('tkinter.messagebox.showerror', side_effect=AssertionError('unexpected error dialog')):
                        app._sequence_tick()
                    self.assertIn(reason, app.sequence_status.get())
                    self.assertNotIn('正在准备并检查固件', app.sequence_status.get())
                    app.busy = False
            finally:
                self.close_app(app)

    def test_starting_automatic_vector_capture_consumes_firmware_check(self):
        with tempfile.TemporaryDirectory(dir=WORK) as tmp:
            app=self.make_app(Path(tmp))
            try:
                app.sequence.begin_task()
                with patch.object(app,'_sequence_invalidate_firmware_check') as invalidate:
                    app.simulate=False
                    emit=app._measurement_emitter('elec_alignment')
                    invalidate.assert_called_once()
                    app.simulate=True
                emit('point',dict(task='elec_alignment',row={'command_deg':45.}))
                self.assertFalse(app._sequence_manual_firmware_session('elec_alignment'))
                with patch.object(app,'_sequence_alignment_prompt') as prompt:
                    app._sequence_tick()
                    prompt.assert_not_called()
                self.assertEqual(app.sequence.phase,'running')
            finally:
                self.close_app(app)


class FirmwareFlowTests(unittest.TestCase):
    def test_one_catalog_for_all_experiments_and_variants(self):
        catalog=FirmwareCatalog()
        for task in ('hall','thrust','phase_hall','elec_alignment','force','current','alignment'):
            self.assertEqual(firmware_kind(task),'unified')
            for small in (False,True):
                for slot in ('A','B'):
                    image=catalog.image(task,small,slot)
                    self.assertTrue(image.locally_valid,image)
                    self.assertEqual(image.manifest_status,'current')
                    self.assertEqual(Path(image.path).parent.name,'统一测试固件')
                    self.assertEqual('_S' in image.filename,small)
        self.assertTrue(catalog.image('original').locally_valid)

    def harness(self):
        class Harness(SequencePanel):pass
        h=Harness();h.simulate=False;h.closing=False;h.busy=False
        h.motor=NS(get=lambda:'5');h.channel=NS(get=lambda:'0');h.serial=NS(get=lambda:'UNIT')
        h._profile_key=lambda:'medium';h.recipe=lambda:dict(serial='UNIT',motor_id=5,profile='medium')
        h.sequence_generation=1;h.sequence_firmware_cycle=1
        h.sequence_ota_request=dict(request_id='test',kind='unified',small=False,node=5,channel='0',serial='UNIT')
        from prod_firmware import current_firmware_images
        h.sequence_ota_request['images']=current_firmware_images('unified',small=False)
        receipt=dict(app=dict(node_id=5,active_slot=0,version=UNIFIED_VERSIONS[False],in_bootloader=False))
        h.sequence_receipt=receipt;h.sequence_ota_handoff=False;h.sequence_pre_ota_evidence={}
        h.sequence_post_ota_evidence={};h.sequence_firmware_proofs={}
        h.can=NS(client=object(),motor_id=5,channel='0',latest_sample=lambda:NS(t=time.monotonic(),packet=dict(telemetry_format='TLM3')))
        h.motor_connected=lambda:True;h._sequence_restore_hall_capture=Mock()
        h._sequence_reject_version=Mock();h._auto_zero_preparing=lambda:False
        h._sequence_revoke_ota=Mock();h._sequence_reset_alignment_preparation=Mock()
        return h,receipt

    def test_all_four_tasks_reuse_request_without_ota(self):
        h,receipt=self.harness();connection=(id(h.can.client),5,'0')
        with patch('prod_firmware.assess_ota_receipt',return_value=NS(can_start=True,receipt=receipt)), \
             patch('prod_firmware.create_ota_request') as create:
            from prod_sequence import ORDER
            self.assertEqual(ORDER, ('hall','phase_hall','elec_alignment','thrust_scan'))
            for task in ORDER:
                h.sequence_version=(connection,dict(receipt['app']))
                h.sequence_version_scope=h._sequence_firmware_scope(task)
                h.sequence_version_checked_at=time.monotonic()
                h.sequence_post_ota_safe=(connection,'test')
                ok,reason=h._sequence_firmware_ready(task)
                self.assertTrue(ok,reason)
                self.assertTrue(h._sequence_firmware_permit_valid(task))
            create.assert_not_called()
            self.assertEqual(set(h.sequence_firmware_proofs),{'unified'})
            h._sequence_prepare_test_firmware()
            self.assertEqual(h.sequence_ota_request['request_id'],'test')
            h._sequence_revoke_ota.assert_not_called()
            self.assertIsNone(h.sequence_post_ota_safe)

    def test_wrong_board_version_or_motor_size_cannot_start(self):
        h,receipt=self.harness();connection=(id(h.can.client),5,'0')
        h.sequence_version=(connection,dict(receipt['app'],version=UNIFIED_VERSIONS[True]))
        h.sequence_version_scope=h._sequence_firmware_scope('hall')
        h.sequence_version_checked_at=time.monotonic();h.sequence_post_ota_safe=(connection,'test')
        with patch('prod_firmware.assess_ota_receipt',return_value=NS(can_start=True,receipt=receipt)):
            self.assertFalse(h._sequence_firmware_ready('hall')[0])
        h._sequence_reject_version.assert_called_once()

    def test_vector_scan_firmware_check_expires_on_age_connection_or_restart(self):
        h, receipt = self.harness()
        h.sequence = NS(current='elec_alignment', phase='waiting')
        h.sequence_firmware_permit = None
        h.sequence_version_error = ''
        h.sequence_version = ((id(h.can.client),5,'0'),dict(receipt['app']))
        h.sequence_version_scope = h._sequence_firmware_scope('elec_alignment')
        h.sequence_version_checked_at = 100.
        h.sequence_post_ota_safe = ((id(h.can.client),5,'0'),'test')
        h._sequence_read_version = Mock(); h._background = Mock()
        with patch('prod_firmware.assess_ota_receipt',return_value=NS(can_start=True,receipt=receipt)), \
             patch('prod_sequence_ui.time.monotonic',return_value=100.) as clock:
            self.assertTrue(h._sequence_firmware_ready('elec_alignment')[0])
            self.assertTrue(h._sequence_firmware_permit_valid('elec_alignment'))
            clock.return_value = 1000.
            self.assertFalse(h._sequence_firmware_permit_valid('elec_alignment'))
            self.assertFalse(h._sequence_firmware_ready('elec_alignment')[0])
            h._sequence_read_version.assert_called_once()
            # Supply a fresh readback on this same connection before independently
            # checking invalidation due to a changed CAN connection.
            h.sequence_version_checked_at=1000.
            self.assertTrue(h._sequence_firmware_ready('elec_alignment')[0])
            self.assertTrue(h._sequence_firmware_permit_valid('elec_alignment'))
            h.can.client=object()
            self.assertFalse(h._sequence_firmware_permit_valid('elec_alignment'))
            self.assertFalse(h._sequence_firmware_ready('elec_alignment')[0])
            self.assertEqual(h._sequence_read_version.call_count,2)
            h._sequence_invalidate_firmware_check()
            self.assertFalse(h._sequence_firmware_permit_valid('elec_alignment'))
            self.assertFalse(h._sequence_firmware_ready('elec_alignment')[0])
            self.assertEqual(h._sequence_read_version.call_count,3)

    def test_ota_request_accepts_unified_images(self):
        from prod_firmware import create_ota_request, assess_ota_receipt
        request=create_ota_request('phase_hall',small=False,node=5,channel='0',serial='OFFLINE',
                                   request_path=WORK/'ota_test/request.json')
        self.assertEqual(request['kind'],'unified')
        self.assertEqual(set(request['images']),{'A','B'})
        self.assertFalse(assess_ota_receipt(request).can_start)

    def test_ui_builds_with_unified_options(self):
        from prod_app import ProductionApp
        app=ProductionApp(config=load_config()[0],simulate=True,results=WORK/'ui_results')
        app.withdraw()
        try:
            app.update_idletasks()
            for page in app.pages:
                app.show_page(page);app.update_idletasks()
            self.assertEqual(app.sequence_sim_firmware,'unified')
            self.assertEqual(tuple(app.sequence_sim_choice_widget['values']) if hasattr(app,'sequence_sim_choice_widget')
                             else app.sequence_sim_choice.get(),'统一测试固件')
            self.assertIn('统一测试固件',app.sequence_firmware_note.get())
        finally:
            for timer in app.tk.call('after','info'):
                app.after_cancel(timer)
            app.destroy()


if __name__=='__main__':
    sys.stdout.reconfigure(encoding='utf-8')
    unittest.main(argv=[sys.argv[0]]+remaining,verbosity=2)
