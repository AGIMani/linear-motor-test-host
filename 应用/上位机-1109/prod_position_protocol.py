"""0x20E parameter download, zero-point unification, direct 0.1 mm/code LUT, and middle-slope 9-pt current comp."""
from contextlib import contextmanager
import math
import statistics
import struct
import time
import zlib

from prod_position_lut import (
    DIRECT_SCHEMA,
    TAG,
    datum_for_zero,
    decode_code_wire,
    encode_code_wire,
    ensure_lut_table,
    lut_table_crc,
    valid_table,
)

PHASE_CURRENT_A_PER_COUNT = 0.001374
CURRENT_MAX_A = struct.unpack('<f', struct.pack('<f', 4095 * PHASE_CURRENT_A_PER_COUNT))[0]
ADC_DELTA_MAX = 4095.0
ELEC_LUT_MAX_POINTS = 250


def elec_lut_crc(table):
    deltas = table['delta_01mrad']
    wire = struct.pack('<IhH', int(table['datum']), int(table['first_index']), len(deltas))
    return zlib.crc32(wire + struct.pack(f'<{len(deltas)}h', *deltas)) & 0xFFFFFFFF


def valid_elec_lut(table):
    try:
        deltas = table['delta_01mrad']
        return (
            (int(table['datum']) >> 16) == (TAG >> 16)
            and 2 <= len(deltas) <= ELEC_LUT_MAX_POINTS
            and all(-32768 <= int(v) <= 32767 for v in deltas)
            and int(table['crc32']) == elec_lut_crc(table)
        )
    except (KeyError, TypeError, ValueError, struct.error, OverflowError):
        return False


def _f32_tuple(values):
    packed = struct.pack(f'<{len(values)}f', *(float(v) for v in values))
    return struct.unpack(f'<{len(values)}f', packed)


def board_b_from_degrees(angle_deg):
    """Encode a candidate B directly in the board's signed, float32 radian representation."""
    angle_deg = float(angle_deg)
    if not math.isfinite(angle_deg):
        raise ValueError('电角度候选 B 必须为有限数')
    signed_rad = math.remainder(math.radians(angle_deg), math.tau)
    return _f32_tuple([signed_rad])[0]


def board_b_at_ruler_zero(angle_deg, k_board, board_at_ruler_zero_mm):
    '''Convert a ruler-referenced phase to the Group 9 float32 offset.'''
    phase = math.radians(angle_deg) - k_board * board_at_ruler_zero_mm
    if not math.isfinite(phase):
        raise ValueError('磁栅零点和 K/B 换算参数必须是有限数')
    return _f32_tuple([math.remainder(phase, math.tau)])[0]


def _fit_origin_slope(currents, deltas):
    denom = sum(float(i) * float(i) for i in currents)
    if denom <= 1e-12:
        return 0.0
    return sum(float(i) * float(d) for i, d in zip(currents, deltas)) / denom


def extract_current_comp_groups(phase_result):
    """Extract 0x20E Groups 2..5 (A->SIN, B->COS) as 9 collinear points through (0, 0) at middle main-coupling slope."""
    if not isinstance(phase_result, dict):
        raise ValueError('缺少电流对霍尔影响实验结果')
    fits = phase_result.get('fits') or []
    nine = (phase_result.get('nine_point_fit') or {}).get('tables') or {}
    groups = {}
    details = {}

    for phase, channel, group in (('A', 'hall_sin', 2), ('B', 'hall_cos', 4)):
        candidates = []
        for allowed_legs in (('increase', 'decrease'), ('combined',)):
            for fit in fits:
                if not isinstance(fit, dict):
                    continue
                if (fit.get('phase') != phase or fit.get('channel') != channel
                        or fit.get('valid') is not True or fit.get('leg') not in allowed_legs):
                    continue
                nums = [fit.get(k) for k in ('k_counts_per_A', 'current_min_A', 'current_max_A')]
                if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in nums):
                    continue
                slope, low, high = float(nums[0]), max(float(nums[1]), -CURRENT_MAX_A), min(float(nums[2]), CURRENT_MAX_A)
                if low < high and abs(slope) > 1e-6:
                    candidates.append((slope, low, high, fit))
            if candidates:
                break

        if candidates:
            slopes = [c[0] for c in candidates]
            lows = [c[1] for c in candidates]
            highs = [c[2] for c in candidates]
            slope = statistics.fmean(slopes)
            neg_reaches = [-lo for lo in lows if lo < 0.0]
            pos_reaches = [hi for hi in highs if hi > 0.0]
            if neg_reaches and pos_reaches:
                span = min(max(neg_reaches), max(pos_reaches), CURRENT_MAX_A)
                currents = [span * (i - 4) / 4.0 for i in range(9)]
            else:
                low_b, high_b = min(lows), max(highs)
                currents = [low_b + (high_b - low_b) * i / 8.0 for i in range(9)]
            currents_f32 = _f32_tuple(currents)
            deltas_f32 = _f32_tuple([
                0.0 if c == 0.0 else max(-ADC_DELTA_MAX, min(ADC_DELTA_MAX, slope * c))
                for c in currents_f32
            ])
            if any(currents_f32[i] <= currents_f32[i - 1] for i in range(1, 9)):
                raise ValueError(f'{phase} 相电流补偿节点未严格递增')
            groups[group] = currents_f32
            groups[group + 1] = deltas_f32
            details[phase] = dict(
                channel=channel,
                mode='middle_main_coupling_line',
                slope_counts_per_A=slope,
                slope_min_counts_per_A=min(slopes),
                slope_max_counts_per_A=max(slopes),
                sweep_count=len(candidates),
                currents_A=list(currents_f32),
                deltas_counts=list(deltas_f32),
            )
            continue

        points = nine.get(phase) or []
        if len(points) == 9:
            raw_c = [float(p['current_A']) for p in points]
            raw_d = [float(p['delta_counts']) for p in points]
            slope = _fit_origin_slope(raw_c, raw_d)
            neg_reaches = [-c for c in raw_c if c < 0.0]
            pos_reaches = [c for c in raw_c if c > 0.0]
            if neg_reaches and pos_reaches:
                span = min(max(neg_reaches), max(pos_reaches), CURRENT_MAX_A)
                currents = [span * (i - 4) / 4.0 for i in range(9)]
            else:
                currents = raw_c
            currents_f32 = _f32_tuple(currents)
            deltas_f32 = _f32_tuple([
                0.0 if c == 0.0 else max(-ADC_DELTA_MAX, min(ADC_DELTA_MAX, slope * c))
                for c in currents_f32
            ])
            if any(abs(v) > CURRENT_MAX_A for v in currents_f32) or any(
                    currents_f32[i] <= currents_f32[i - 1] for i in range(1, 9)):
                raise ValueError(f'{phase} 相九点电流节点超出量程或未严格递增')
            if any(abs(v) > ADC_DELTA_MAX for v in deltas_f32):
                raise ValueError(f'{phase} 相九点霍尔差值超出 ADC 范围')
            groups[group] = currents_f32
            groups[group + 1] = deltas_f32
            details[phase] = dict(
                channel=channel,
                mode='nine_point_origin_line',
                slope_counts_per_A=slope,
                currents_A=list(currents_f32),
                deltas_counts=list(deltas_f32),
            )
            continue

        raise ValueError(f'电流对霍尔影响缺少 {phase}→{channel[5:].upper()} 的有效拟合结果')

    return groups, details


class PositionCalibrationLink:
    _lut_token_seq = 0x20

    @contextmanager
    def _position_exchange(self):
        """0x20E request/response session supporting 8B/12B/16B/48B/64B frames."""
        from bench_hall_flash import ReplyBroker
        self.check()
        client, node, bus, stop = self.client, self.motor_id, self.bus, self.stop_event
        broker = ReplyBroker()
        with self.lock:
            if self.hall_param_broker is not None:
                raise RuntimeError('另一项 0x20E 参数操作正在进行')
            self.hall_param_broker = broker

        def check():
            self.check()
            if self.client is not client or self.bus is not bus or self.motor_id != node or stop.is_set():
                raise RuntimeError('0x20E 参数操作期间 CAN 连接或节点改变')

        def exchange(op, group, body=b'', match=None, *, token=0, b5=0, b6=0,
                     expected_len=None, status_index=None, timeout=2.0, b7=0, accepted=(0,)):
            check()
            if group == 13:
                if not 0 <= node <= 127:
                    raise ValueError('组 13 节点 ID 超出 0～127')
                exp_len = {0x10: 8, 0x11: 8, 0x12: 8, 0x13: 16, 0x14: 64}[op]
                msg = struct.pack('<5BHB', node, 1, op, 13, token, b5, b7) + bytes(body)
                if len(msg) != {0x11:64, 0x12:12}.get(op, 8):
                    raise ValueError('组 13 请求长度无效')
                header, stat_idx = bytes((node, 2, op, 13, token)), 7
            elif group == 10 and op >= 0x10:
                msg = bytes((node, 1, op, group, token & 0xFF, b5 & 0xFF, b6 & 0xFF, 0)) + bytes(body)
                exp_len = expected_len or {0x10: 8, 0x11: 8, 0x12: 8, 0x13: 12, 0x14: 64}[op]
                stat_idx = 7 if status_index is None else status_index
                header = bytes((node, 2, op, group, token & 0xFF))
            else:
                msg = bytes((node, 1, op, group, 0, b5 & 0xFF, b6 & 0xFF, 0)) + bytes(body)
                exp_len = expected_len or 48
                stat_idx = 4 if status_index is None else status_index
                header = bytes((node, 2, op, group))

            def predicate(r):
                if len(r) != exp_len or not r.startswith(header):
                    return False
                return bool(r[stat_idx] or match is None or match(r))

            try:
                reply = broker.exchange(client._send, 0x20E, msg, predicate, timeout)
            except TimeoutError as exc:
                raise TimeoutError(f'0x20E 组 {group} 操作 0x{op:02X} 应答超时，请核对配套测试固件与 CAN 连接') from exc
            check()
            if reply[stat_idx] not in accepted:
                if group == 13:
                    reason = {1:'请求或码值无效', 2:'Flash 保存失败', 3:'节点 ID 无效',
                              4:'分段未收齐', 5:'CRC32 错误', 7:'无有效表'}.get(reply[7], '未知状态')
                    raise RuntimeError(f'组 13 操作 0x{op:02X} 失败（{reply[7]}）{reason}')
                raise RuntimeError(f'0x20E 组 {group} 操作 0x{op:02X} 返回状态码 {reply[stat_idx]}')
            return bytes(reply)

        try:
            yield exchange
        finally:
            with self.lock:
                if self.hall_param_broker is broker:
                    self.hall_param_broker = None

    def _next_lut_token(self):
        type(self)._lut_token_seq = ((type(self)._lut_token_seq + 1) & 0x7F) or 1
        return type(self)._lut_token_seq

    @staticmethod
    def _read_zero_info(exchange):
        reply = exchange(0, 7)
        if reply[5] != 1 or reply[7] != 2:
            raise ValueError('组 7 零点参数应答格式不匹配')
        zero, = struct.unpack_from('<f', reply, 8)
        if not math.isfinite(zero):
            raise ValueError('板端返回的霍尔零角不是有限数')
        return dict(zero_rad=zero, from_flash=reply[6], datum=datum_for_zero(zero))

    @staticmethod
    def _read_lut_info(exchange, token=1):
        reply = exchange(0x13, 10, token=token)
        enable, count = reply[5], reply[6]
        crc32, = struct.unpack_from('<I', reply, 8)
        return dict(enable=enable, count=count, crc32=crc32)

    def _position_info(self, exchange):
        zero_info = self._read_zero_info(exchange)
        lut_info = self._read_lut_info(exchange, token=self._next_lut_token())
        return dict(
            crc32=lut_info['crc32'],
            enable=lut_info['enable'],
            count=lut_info['count'],
            first_index=0,
            datum=zero_info['datum'],
            zero_rad=zero_info['zero_rad'],
            from_flash=zero_info['from_flash'],
        )

    def position_info(self):
        with self._position_exchange() as exchange:
            return self._position_info(exchange)

    def _position_shutdown(self, limit_A=.05):
        sample = self.latest_sample()
        if sample and sample.packet.get('telemetry_format') == 'legacy24':
            self.disable_for_ota(limit_A=limit_A, allow_legacy_pre_ota=True)
            return 'legacy24'
        self.disable_and_verify(limit_A=limit_A)
        return 'TLM3'

    def _verify_tlm_zero(self, expected_zero_rad, layout, tolerance=.03, timeout=2.0, *, at_zero=True):
        since = time.monotonic()
        expected_zero = _f32_tuple([expected_zero_rad])[0]
        while time.monotonic() - since < timeout:
            sample = self.latest_sample()
            if sample and sample.t > since:
                packet = sample.packet
                raw = packet.get('hall_raw_position_mm')
                zero_echo = packet.get('hall_zero_angle_rad')
                echoed = (packet.get('telemetry_format') == layout and (
                    layout == 'legacy24' or (
                        raw is not None and math.isfinite(raw) and (not at_zero or abs(raw) <= tolerance + 1e-9)
                        and zero_echo is not None and abs(zero_echo - expected_zero) <= 1e-6
                    )
                ))
                position = packet.get('pos_act')
                if echoed and position is not None and math.isfinite(position) and (not at_zero or abs(position) <= tolerance + 1e-9):
                    return True
            time.sleep(.01)
        return False

    def recalculate_position_zero(self, tolerance=.03, limit_A=.05):
        """Sample stationary live Hall angle, save to Flash Group 7 (op=3), and unify with 0.0 mm."""
        layout = self._position_shutdown(limit_A)
        with self._position_exchange() as exchange:
            try:
                ack = exchange(3, 7)
                if ack[6] != 1:
                    raise ValueError('板端未确认零角已写入 Flash')
            except TimeoutError:
                ack = None
            zero_info = self._read_zero_info(exchange)
            if zero_info['from_flash'] != 1:
                raise ValueError('未回读到来自 Flash 的霍尔零角')
            if ack is not None:
                ack_zero, = struct.unpack_from('<f', ack, 8)
                if abs(ack_zero - zero_info['zero_rad']) > 1e-6:
                    raise ValueError('板端零点保存应答与独立回读不一致，请保持停稳后重试')
        if not self._verify_tlm_zero(zero_info['zero_rad'], layout, tolerance=tolerance):
            raise ValueError('未收到重算后零角一致且位置接近 0 mm 的新遥测')
        return dict(
            datum=zero_info['datum'],
            zero_rad=zero_info['zero_rad'],
            from_flash=int(zero_info['from_flash']),
            node=self.motor_id,
            verified=True,
        )

    def save_position_zero(self, zero_rad, tolerance=.05, limit_A=.05, *, verify_at_zero=True):
        """Write a specific Hall zero angle (Group 7 op=1) to Flash and rebase live tracking."""
        target_zero = _f32_tuple([zero_rad])[0]
        if not math.isfinite(target_zero):
            raise ValueError('指定的霍尔零角无效')
        layout = self._position_shutdown(limit_A)
        body = struct.pack('<f', target_zero).ljust(40, b'\0')
        with self._position_exchange() as exchange:
            ack = exchange(1, 7, body)
            if ack[6] != 1:
                raise ValueError('板端未确认指定霍尔零角已写入 Flash')
            zero_info = self._read_zero_info(exchange)
            if zero_info['from_flash'] != 1 or abs(zero_info['zero_rad'] - target_zero) > 1e-5:
                raise ValueError('板端回读的霍尔零角与写入值不一致')
        if not self._verify_tlm_zero(zero_info['zero_rad'], layout, tolerance=tolerance, at_zero=verify_at_zero):
            if verify_at_zero:
                raise ValueError('指定霍尔零角写入后，新遥测的零角或零点位置与预期不一致')
            raise ValueError('指定霍尔零角写入后，未收到匹配的板端位置遥测')
        return dict(
            datum=zero_info['datum'],
            zero_rad=zero_info['zero_rad'],
            from_flash=int(zero_info['from_flash']),
            node=self.motor_id,
            verified=True,
        )

    def _read_position_table_in_session(self, exchange):
        token = self._next_lut_token()
        info = self._read_lut_info(exchange, token=token)
        enable, count, crc32 = info['enable'], info['count'], info['crc32']
        if enable == 0 and count == 0:
            return dict(schema=DIRECT_SCHEMA, enable=0, count=0, crc32=crc32,
                        codes=[], offset_mm=[], offset_um=[], wire=b'')
        wire = bytearray()
        idx = 0
        while idx < count:
            req_n = min(56, count - idx)
            reply = exchange(0x14, 10, token=token, b5=idx, b6=req_n)
            if reply[5] != idx or reply[6] != req_n:
                raise ValueError('组 10 分段回读的起始索引或点数不匹配')
            wire.extend(reply[8:8 + req_n])
            idx += req_n
        wire_bytes = bytes(wire)
        calc_crc = lut_table_crc(enable, count, wire_bytes)
        if calc_crc != crc32:
            raise ValueError(f'板端组 10 回读 CRC 不一致：应答 0x{crc32:08X}，重算 0x{calc_crc:08X}')
        codes = decode_code_wire(enable, count, wire_bytes)
        return dict(
            schema=DIRECT_SCHEMA,
            enable=enable,
            count=count,
            crc32=crc32,
            codes=codes,
            offset_mm=[round(c * 0.1, 1) for c in codes],
            offset_um=[c * 100 for c in codes],
            wire=wire_bytes,
        )

    def read_position_table(self):
        with self._position_exchange() as exchange:
            zero_info = self._read_zero_info(exchange)
            lut = self._read_position_table_in_session(exchange)
            lut.update(zero_rad=zero_info['zero_rad'], datum=zero_info['datum'], from_flash=zero_info['from_flash'])
            return lut

    def save_position_table(self, table, *, verify_zero=True):
        """Download direct int8 (0.1 mm/code) Group 10 (0x0A) LUT to Flash and verify full readback."""
        lut_table = ensure_lut_table(table)
        if not valid_table(lut_table):
            raise ValueError('位置表范围、零位或 CRC 无效')
        enable = int(lut_table['enable'])
        codes = [int(c) for c in lut_table['codes']]
        count = len(codes)
        wire = encode_code_wire(codes)
        crc32 = lut_table['crc32']
        expected_zero = _f32_tuple([lut_table['zero_rad']])[0]

        self._position_shutdown()
        with self._position_exchange() as exchange:
            zero_info = self._read_zero_info(exchange)
            if verify_zero and abs(zero_info['zero_rad'] - expected_zero) > 1e-5:
                raise ValueError('板端霍尔零点已改变，与“自动设置零点”时的统一零点不一致，请重新点击自动设置零点')
            token = self._next_lut_token()
            r_start = exchange(0x10, 10, token=token, b5=enable, b6=count)
            if r_start[5] != 0 or r_start[6] != enable:
                raise ValueError('组 10 开始会话回显异常')

            idx = 0
            while idx < count:
                seg_n = min(56, count - idx)
                payload = wire[idx:idx + seg_n].ljust(56, b'\0')
                r_seg = exchange(0x11, 10, payload, token=token, b5=idx, b6=seg_n)
                if r_seg[5] != idx + seg_n or r_seg[6] != idx:
                    raise ValueError(f'组 10 分段写入回显异常：index={idx}, r5={r_seg[5]}, r6={r_seg[6]}')
                idx += seg_n

            try:
                r_save = exchange(0x12, 10, struct.pack('<I', crc32), token=token, b5=0, b6=0)
                if r_save[5] != count or r_save[6] != 0:
                    raise ValueError('组 10 保存应答已收点数不匹配')
            except TimeoutError:
                pass  # Reconcile via full Flash readback below.

            readback = self._read_position_table_in_session(exchange)
            if (readback['enable'] != enable or readback['count'] != count
                    or readback['crc32'] != crc32 or readback['wire'] != wire):
                raise ValueError('位置补偿表写入后 Flash 分段回读校验不一致')
            return dict(
                schema=DIRECT_SCHEMA,
                enable=enable,
                count=count,
                crc32=crc32,
                wire_bytes=len(wire),
                codes_preview=codes[:10],
                datum=zero_info['datum'],
                zero_rad=zero_info['zero_rad'],
                verified=True,
            )

    @staticmethod
    def _read_float_group(exchange, group, expected_count):
        reply = exchange(0, group)
        if reply[5] != expected_count or reply[7] != (1 if group == 6 else 2):
            raise ValueError(f'组 {group} 读取应答格式不匹配')
        values = struct.unpack_from(f'<{expected_count}f', reply, 8)
        return values, reply[6]

    @staticmethod
    def _save_float_group(exchange, group, values):
        rounded = _f32_tuple(values)
        body = struct.pack(f'<{len(rounded)}f', *rounded).ljust(40, b'\0')
        try:
            ack = exchange(1, group, body)
            if ack[5] != len(rounded) or ack[6] != 1:
                raise ValueError(f'组 {group} 保存应答未确认写入 Flash')
        except TimeoutError:
            pass
        actual, source = PositionCalibrationLink._read_float_group(exchange, group, len(rounded))
        if source != 1 or actual != rounded:
            raise ValueError(f'组 {group} 保存后独立回读与写入值不一致')
        return actual

    def save_current_compensation(self, phase_result, *, limit_A=.05, reuse_matching=False):
        """Download Groups 2..5 (A->SIN, B->COS) 9-point collinear-through-0 tables to Flash and verify readback."""
        groups, details = extract_current_comp_groups(phase_result)
        self._position_shutdown(limit_A)
        verified = {}
        written = []
        with self._position_exchange() as exchange:
            for g in (2, 3, 4, 5):
                if reuse_matching:
                    actual, source = self._read_float_group(exchange, g, 9)
                    if source == 1 and actual == _f32_tuple(groups[g]):
                        verified[g] = list(actual)
                        continue
                verified[g] = list(self._save_float_group(exchange, g, groups[g]))
                written.append(g)
        return dict(groups=verified, details=details, verified=True, reused=not written, written_groups=written)

    def read_current_compensation(self):
        with self._position_exchange() as exchange:
            return {g: list(self._read_float_group(exchange, g, 9)[0]) for g in (2, 3, 4, 5)}

    def apply_elec_angle_kb_ram(self, k_rad_per_mm, b_rad, *, limit_A=.05):
        """Switch candidate (K, B) in RAM via Group 9 op=3 without erasing Flash."""
        target = _f32_tuple([k_rad_per_mm, b_rad])
        if not all(math.isfinite(v) for v in target):
            raise ValueError('候选 K/B 包含非有限数')
        self._position_shutdown(limit_A)
        body = struct.pack('<2f', *target).ljust(40, b'\0')
        with self._position_exchange() as exchange:
            reply = exchange(3, 9, body)
            echoed = struct.unpack_from('<2f', reply, 8)
            if any(abs(a - b) > 1e-6 for a, b in zip(echoed, target)):
                raise ValueError('组 9 RAM 临时 K/B 回显不一致')
            return dict(k_rad_per_mm=echoed[0], b_rad=echoed[1])

    def save_elec_angle_kb(self, k_rad_per_mm, b_rad, *, limit_A=.05):
        """Persist calibrated (K, B) to Flash via Group 9 op=1 and verify readback."""
        target = _f32_tuple([k_rad_per_mm, b_rad])
        if not all(math.isfinite(v) for v in target):
            raise ValueError('标定 K/B 包含非有限数')
        self._position_shutdown(limit_A)
        with self._position_exchange() as exchange:
            actual = self._save_float_group(exchange, 9, target)
        return dict(k_rad_per_mm=actual[0], b_rad=actual[1], from_flash=1, verified=True)

    def read_elec_angle_kb(self):
        with self._position_exchange() as exchange:
            values, source = self._read_float_group(exchange, 9, 2)
            return dict(k_rad_per_mm=values[0], b_rad=values[1], from_flash=source)

    def read_elec_kb(self):
        with self._position_exchange() as exchange:
            reply = exchange(0, 9)
            if reply[5] != 2 or reply[7] != 2:
                raise ValueError('板端电角度 K/B 协议格式不匹配')
            k, b = struct.unpack_from('<2f', reply, 8)
            if not (math.isfinite(k) and math.isfinite(b)):
                raise ValueError('板端电角度 K/B 回读非有限数')
            return dict(k_rad_per_mm=k, b_rad=b, from_flash=bool(reply[6]))

    def apply_elec_kb_ram(self, k, b):
        """Apply candidate (K, B) to RAM via Group 9 op=3 without releasing active power session."""
        kf, bf = float(k), float(b)
        if not (math.isfinite(kf) and math.isfinite(bf)):
            raise ValueError('电角度 K/B 必须是有限数')
        body = struct.pack('<2f', kf, bf).ljust(40, b'\0')
        expected = struct.pack('<2f', kf, bf)
        with self._position_exchange() as exchange:
            reply = exchange(3, 9, body)
            if reply[5] != 2 or reply[7] != 2 or reply[8:16] != expected:
                raise ValueError('运行态电角度 K/B 下发回读不一致')
            rk, rb = struct.unpack_from('<2f', reply, 8)
            return rk, rb

    def save_elec_kb(self, k, b, *, limit_A=.05):
        """Save (K, B) to Flash Group 9 and verify independent readback."""
        kf, bf = float(k), float(b)
        if not (math.isfinite(kf) and math.isfinite(bf)):
            raise ValueError('电角度 K/B 必须是有限数')
        body = struct.pack('<2f', kf, bf).ljust(40, b'\0')
        expected = struct.pack('<2f', kf, bf)
        if getattr(self.client, '_power_cancel', None) is not None:
            self.disable_for_ota(limit_A=limit_A, require_pwm=True, release_session=False)
        else:
            self._position_shutdown(limit_A)
        with self._position_exchange() as exchange:
            reply = exchange(1, 9, body)
            if reply[5] != 2 or reply[6] != 1 or reply[7] != 2 or reply[8:16] != expected:
                raise ValueError('电角度 K/B 写入 Flash 后回读不一致')
            verify = exchange(0, 9)
            if verify[5] != 2 or verify[6] != 1 or verify[8:16] != expected:
                raise ValueError('电角度 K/B 二次读取校验不一致')
            rk, rb = struct.unpack_from('<2f', verify, 8)
            return dict(k_rad_per_mm=rk, b_rad=rb, from_flash=1, verified=True)

    @staticmethod
    def _elec_lut_info(exchange):
        reply = exchange(0, 11)
        # 0x0B v2 is a scalar position offset, not the legacy angle table.
        # Its count byte (1) must never be interpreted as an enable flag.
        if reply[7] == 2:
            offset, = struct.unpack_from('<f', reply, 8)
            if reply[5] != 1 or reply[6] not in (0, 1) or not math.isfinite(offset) or any(reply[12:]):
                raise ValueError('组 11 零点偏置应答格式异常')
            return dict(kind='position_offset', position_offset_mm=offset, offset_from_flash=bool(reply[6]))
        if reply[7] != 1:
            raise ValueError('电角度查表协议版本不匹配')
        crc, datum, first, count = struct.unpack_from('<IIhH', reply, 8)
        k, b = struct.unpack_from('<2f', reply, 24)
        return dict(
            crc32=crc, datum=datum, first_index=first, count=count,
            enabled=bool(reply[5]), from_flash=bool(reply[6]),
            k_rad_per_mm=k, b_rad=b,
        )

    def read_elec_lut(self):
        with self._position_exchange() as exchange:
            return self._elec_lut_info(exchange)

    def set_elec_lut_enable_ram(self, enable):
        req = 1 if enable else 0
        body = bytes((req,)).ljust(40, b'\0')
        with self._position_exchange() as exchange:
            if self._elec_lut_info(exchange).get('kind') == 'position_offset':
                raise ValueError('当前组 11 为零点偏置，不支持切换旧版电角度残差表')
            reply = exchange(3, 11, body)
            if reply[7] != 1 or bool(reply[5]) != bool(req):
                raise ValueError('电角度查表 RAM 开关切换回读不一致')
            crc, datum, first, count = struct.unpack_from('<IIhH', reply, 8)
            return dict(crc32=crc, datum=datum, first_index=first, count=count,
                        enabled=bool(reply[5]), from_flash=bool(reply[6]))

    def save_elec_lut(self, table, *, ram_only=False, limit_A=.05):
        if not valid_elec_lut(table):
            raise ValueError('电角度查表点数、范围或 CRC 无效')
        if getattr(self.client, '_power_cancel', None) is not None:
            self.disable_for_ota(limit_A=limit_A, require_pwm=True, release_session=False)
        else:
            self._position_shutdown(limit_A)
        with self._position_exchange() as exchange:
            pos_info = self._position_info(exchange)
            datum = int(table['datum'])
            if pos_info['datum'] != datum:
                raise ValueError('测量时的板端零点已改变，请重新标定电角度查表')
            crc = int(table['crc32'])
            first = int(table['first_index'])
            values = [int(v) for v in table['delta_01mrad']]
            def verified(r):
                return (
                    r['datum'] == datum and r['crc32'] == crc
                    and r['first_index'] == first and r['count'] == len(values)
                    and r['enabled'] and (ram_only or r['from_flash'])
                )
            initial = self._elec_lut_info(exchange)
            if initial.get('kind') == 'position_offset':
                raise ValueError('当前组 11 为零点偏置，不支持写入旧版电角度残差表')
            if verified(initial):
                return initial
            def header(op, index, count, extra=b''):
                b = (struct.pack('<IIhH', crc, datum, index, count) + extra).ljust(40, b'\0')
                return exchange(op, 11, b, lambda r: struct.unpack_from('<II', r, 8) == (crc, datum)
                                and (op != 5 or struct.unpack_from('<H', r, 20)[0] == index + count))
            header(4, first, len(values))
            for i in range(0, len(values), 14):
                chunk = values[i:i + 14]
                header(5, i, len(chunk), struct.pack(f'<{len(chunk)}h', *chunk))
            commit_op = 7 if ram_only else 6
            try:
                header(commit_op, 0, 0)
            except TimeoutError:
                pass
            actual = self._elec_lut_info(exchange)
            if not verified(actual):
                raise ValueError('电角度查表提交后的板端 CRC、节点数或使能状态不符')
            return actual

    def check_cos_support(self):
        from prod_cos_lut import query
        with self._position_exchange() as exchange:
            info = query(exchange, self._next_lut_token())
            if info['motor'] != 1:
                raise ValueError('组 13 查询返回的电机型号与中电机不符')
            return info

    def read_cos_table(self):
        from prod_cos_lut import read_table
        with self._position_exchange() as exchange:
            return read_table(exchange, self._next_lut_token())

    def ensure_cos_table(self, table, *, read_only=False):
        from prod_cos_lut import ensure_table
        if not read_only:
            self._position_shutdown()
        with self._position_exchange() as exchange:
            return ensure_table(exchange, self._next_lut_token(), table, read_only=read_only)

    def read_all_flash_verification(self, *, include_cos=False):
        """Query Groups 6, 7, 10, 2..5, 9 from live device Flash for explicit verification display."""
        with self._position_exchange() as exchange:
            hall_vals, hall_src = self._read_float_group(exchange, 6, 4)
            zero_info = self._read_zero_info(exchange)
            lut = self._read_position_table_in_session(exchange)
            comp = {}
            comp_src = 1
            for g in (2, 3, 4, 5):
                vals, src = self._read_float_group(exchange, g, 9)
                comp[g] = list(vals)
                comp_src = comp_src and int(src == 1)
            kb_vals, kb_src = self._read_float_group(exchange, 9, 2)
            cos = None
            if include_cos:
                from prod_cos_lut import read_table
                cos = read_table(exchange, self._next_lut_token())
            slope_a = _fit_origin_slope(comp[2], comp[3])
            slope_b = _fit_origin_slope(comp[4], comp[5])
            return dict(
                node=self.motor_id, cos_group13=cos,
                timestamp=time.strftime('%Y-%m-%d %H:%M:%S'),
                hall_group6=dict(values=list(hall_vals), from_flash=int(hall_src)),
                zero_group7=dict(zero_rad=zero_info['zero_rad'], from_flash=int(zero_info['from_flash']), datum=zero_info['datum']),
                lut_group10=dict(enable=lut['enable'], count=lut['count'], crc32=lut['crc32'],
                                 wire_bytes=len(lut['wire']), codes=lut['codes'], codes_preview=lut['codes'][:10]),
                comp_groups2_5=dict(groups=comp, from_flash=int(comp_src),
                                    slope_a_counts_per_A=slope_a, slope_b_counts_per_A=slope_b),
                kb_group9=dict(k_rad_per_mm=kb_vals[0], b_rad=kb_vals[1], from_flash=int(kb_src)),
            )
