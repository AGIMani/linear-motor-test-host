"""统一测试版 CAN 指令子集：直接 Iq 沿用原 8B 锁存给定。
支持测量所需 OFF、直接 Iq 和 PWM；功率开启须绑定当前测试的取消事件。
"""
from __future__ import annotations
import math
import struct
import threading


class MotorCtrlClient:
    def __init__(self, bus, motor_id):
        if not 1 <= int(motor_id) <= 127:
            raise ValueError('生产测试只允许具体 Motor ID 1..127')
        self.bus, self.motor_id = bus, int(motor_id)
        self._lock = threading.RLock()
        self._power_cancel = None
        self._vector_scan = False
        self._tag_vector_readback = False
        self._phase_hall = False

    def begin_power_session(self, cancel, *, vector_scan=False, phase_hall=False):
        with self._lock:
            if cancel.is_set():
                raise RuntimeError('测试已取消，禁止上电')
            self._power_cancel = cancel
            self._phase_hall = phase_hall
            self._vector_scan = vector_scan
            self._tag_vector_readback = vector_scan

    def use_legacy_vector_readback(self):
        with self._lock:
            self._tag_vector_readback = False

    def end_power_session(self):
        with self._lock:
            self._power_cancel = None
            self._phase_hall = False
            self._vector_scan = False
            self._tag_vector_readback = False

    def _send(self, can_id, payload, *, powered=False):
        from hcanbus_fd import CanMessage
        with self._lock:
            if powered and (self._power_cancel is None or self._power_cancel.is_set()):
                raise RuntimeError('测试未授权上电或已停止')
            if self._vector_scan and can_id in (0x206, 0x221):
                # Match bench_control_protocol.control_request on the reference
                # bench. The bundled firmware accepts both 01 WC1 and PWC1 for
                # snapshot queries and replies with a PWC1 header in either case.
                if can_id == 0x206 and (len(payload) == 12 or
                        (self._tag_vector_readback and len(payload) == 16 and payload[10:14] == b'PWC1')):
                    payload = payload[:10] + b'\x01' + payload[11:]
                elif can_id == 0x221:
                    payload = payload[:3] + b'\x01' + payload[4:]
            if can_id == 0x228 or ((self._vector_scan or self._phase_hall) and can_id in (0x206, 0x221)):
                # HLP renewal shares the motion guard loop. Bound its wait, too.
                # The board watchdog is 500 ms. A default 1000 ms driver wait
                # would block force/position supervision after one failed send.
                send_fd = getattr(self.bus, 'send_fd', None)
                if send_fd is not None:
                    send_fd(can_id, payload, timeout_ms=40)
                    return payload
            self.bus.send(CanMessage(can_id, payload))
            return payload

    def send_motor_pwr(self, enable, target=3):
        self._send(0x221, bytes([self.motor_id, 1 if enable else 2, target & 3]).ljust(8, b'\0'), powered=enable)

    def send_iq_direct(self, enable, iq_ref=0.):
        if not math.isfinite(iq_ref) or abs(iq_ref) > 3000:
            raise ValueError('Iq 指令超出 ±3000 counts')
        payload = bytes([self.motor_id, 1 if enable else 0])
        if enable:
            payload += struct.pack('<f', iq_ref)
        # Legacy 0x207: retain Iq until explicit OFF. Do not opt into IQW1.
        payload = payload.ljust(8, b'\0')
        self._send(0x207, payload, powered=enable)

    def send_guarded_iq(self, iq_ref):
        if not math.isfinite(iq_ref) or abs(iq_ref) > 3000:
            raise ValueError('Iq 指令超出 ±3000 counts')
        payload = (bytes((self.motor_id, 1)) + struct.pack('<f', float(iq_ref))
                   + bytes((1, 0, 0, 0, 0, 0)) + b'IQW1')
        self._send(0x207, payload, powered=True)

    def send_sine_ref(self, enable, low_mm=0., high_mm=0., period_s=0.):
        if enable:
            raise ValueError('生产测量不使用正弦位置模式')
        self._send(0x204, bytes([self.motor_id, 0]).ljust(16, b'\0'))

    def send_grav_comp(self, enable):
        if enable:
            raise ValueError('生产测量不使用重力补偿')
        self._send(0x208, bytes([self.motor_id, 0]).ljust(8, b'\0'))

    def send_pwm_direct(self, enable, *values):
        if len(values) != 4:
            raise ValueError('直接 PWM 需要四路 CCR（PA0、PA1、PA25、PA22）')
        try:
            ccr = tuple(int(value) for value in values)
        except (TypeError, ValueError) as exc:
            raise ValueError('PWM CCR 必须是整数') from exc
        if any(value < 0 or value > 4199 for value in ccr):
            raise ValueError('PWM CCR 须在 0..4199')
        payload = bytearray([self.motor_id, 1 if enable else 0])
        if enable:
            for value in ccr:
                payload.extend(struct.pack('<H', value))
        # Enabling direct PWM is a power-output action.  It is authorized only
        # while the active measurement owns the cancellation token.
        return self._send(0x206, bytes(payload).ljust(12, b'\0'), powered=bool(enable))
