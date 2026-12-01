"""Workpiece zero and position table transfers on the existing CAN receive thread."""
from contextlib import contextmanager
import math
import struct
import time

from prod_position_lut import TAG, valid_table


class PositionCalibrationLink:
    @contextmanager
    def _position_exchange(self):
        from bench_hall_flash import ReplyBroker
        self.check()
        client, node, bus, stop = self.client, self.motor_id, self.bus, self.stop_event
        broker = ReplyBroker()
        with self.lock:
            if self.hall_param_broker is not None:
                raise RuntimeError('另一项霍尔参数操作正在进行')
            self.hall_param_broker = broker

        def check():
            self.check()
            if (self.client is not client or self.bus is not bus or self.motor_id != node
                    or self.stop_event is not stop or stop.is_set()):
                raise RuntimeError('位置参数操作期间 CAN 连接或节点改变')

        def exchange(op, group, body=b'', match=None):
            check()
            msg = bytes((node, 1, op, group, 0, 0, 0, 0)) + body
            header = bytes((node, 2, op, group))
            try:
                reply = broker.exchange(client._send, 0x20E, msg,
                    lambda r: len(r) == 48 and r[:4] == header and (r[4] or match is None or match(r)), 2.)
            except TimeoutError as exc:
                raise TimeoutError(f'位置标定 0x20E 组 {group} 操作 {op} 应答超时，请核对配套固件与连接') from exc
            check()
            if reply[4]:
                raise RuntimeError(f'位置标定组 {group} 操作 {op} 返回错误 {reply[4]}')
            return reply

        try:
            yield exchange
        finally:
            with self.lock:
                if self.hall_param_broker is broker: self.hall_param_broker = None

    @staticmethod
    def _position_info(exchange):
        reply = exchange(0, 10)
        if reply[7] != 1: raise ValueError('查表协议版本不匹配')
        crc, datum, first, count = struct.unpack_from('<IIhH', reply, 8)
        zero, = struct.unpack_from('<f', reply, 24)
        if not math.isfinite(zero): raise ValueError('板端保存的霍尔零角无效')
        return dict(crc32=crc, datum=datum, first_index=first, count=count, zero_rad=zero)

    def position_info(self):
        with self._position_exchange() as exchange:
            return self._position_info(exchange)

    def _position_shutdown(self, limit_A=.05):
        # Call only after a successful group-10 capability query on the same session.
        sample = self.latest_sample()
        if sample and sample.packet.get('telemetry_format') == 'legacy24':
            # The production image reports Iq only. Its parameter handler also
            # checks that both requested and applied bridge masks are off.
            self.disable_for_ota(limit_A=limit_A, allow_legacy_pre_ota=True)
            return 'legacy24'
        self.disable_and_verify(limit_A=limit_A)
        return 'TLM3'

    def recalculate_position_zero(self, tolerance=.03, limit_A=.05):
        with self._position_exchange() as exchange:
            before = self._position_info(exchange)
            layout = self._position_shutdown(limit_A)
            expected = TAG | ((before['datum'] + 1) & 0xffff)
            try:
                ack = exchange(3, 7)
                if ack[6] != 1: raise ValueError('板端未确认零角已写入 Flash')
            except TimeoutError:
                ack = None   # Reconcile by reading the generation, never re-zero twice.
            info = self._position_info(exchange)
            if info['datum'] != expected or info['count'] or (
                    ack and struct.unpack_from('<f', ack, 8)[0] != info['zero_rad']):
                raise ValueError('板端零点保存回读不一致，请保持停稳并重新确认')
            since = time.monotonic()
            while time.monotonic()-since < 2.:
                sample = self.latest_sample()
                if sample and sample.t > since:
                    packet = sample.packet
                    raw = packet.get('hall_raw_position_mm')
                    echoed = (packet.get('telemetry_format') == layout and (layout == 'legacy24' or
                              (raw is not None and abs(raw) <= tolerance and
                               packet.get('hall_zero_angle_rad') == info['zero_rad'])))
                    if echoed and abs(packet['pos_act']) <= tolerance:
                        return dict(datum=info['datum'], zero_rad=info['zero_rad'], node=self.motor_id)
                time.sleep(.01)
            raise ValueError('未收到重算后零角一致且位置接近 0 mm 的新遥测')

    def save_position_table(self, table):
        if not valid_table(table): raise ValueError('位置表范围、零位、单调性或 CRC 无效')
        with self._position_exchange() as exchange:
            initial = self._position_info(exchange)
            if (initial['datum'], initial['zero_rad']) != (table['datum'], table['zero_rad']):
                raise ValueError('测量时的板端零点已改变，请在当前零点重新测表')
            crc, datum, first = table['crc32'], table['datum'], table['first_index']
            values = table['offset_um']
            def verified(r):
                return ((r['datum'], r['crc32'], r['first_index'], r['count']) == (datum, crc, first, len(values))
                        and r['zero_rad'] == table['zero_rad'])
            if verified(initial): return initial
            def header(op, index, count, extra=b''):
                b = (struct.pack('<IIhH', crc, datum, index, count) + extra).ljust(40, b'\0')
                return exchange(op, 10, b, lambda r: struct.unpack_from('<II', r, 8) == (crc, datum)
                                and (op != 5 or struct.unpack_from('<H', r, 20)[0] == index+count))
            self._position_shutdown()
            header(4, first, len(values))
            for i in range(0, len(values), 14):
                chunk = values[i:i+14]
                header(5, i, len(chunk), struct.pack(f'<{len(chunk)}h', *chunk))
            try: header(6, 0, 0)
            except TimeoutError: pass
            actual = self._position_info(exchange)
            if not verified(actual): raise ValueError('位置表提交后的板端 CRC 或节点数不符')
            return actual
