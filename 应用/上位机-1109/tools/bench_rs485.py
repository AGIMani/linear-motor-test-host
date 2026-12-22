"""RS485 protocols verified against BS2T V1.8.1 and SBT9040 manuals.

Only function 03 is implemented. No zeroing, EEPROM writes or motion commands.
One owner and one polling thread per physical COM port.
"""
from __future__ import annotations

from collections import deque
from dataclasses import asdict, dataclass
import math
import struct
import threading
import time


class ProtocolError(RuntimeError):
    pass


class ModbusReadTimeout(ProtocolError):
    """An incomplete serial reply, distinct from CRC and device errors."""
    def __init__(self, message, received):
        super().__init__(message)
        self.received = bytes(received)


class HistoryOverflow(RuntimeError):
    """The consumer fell behind the 20000-sample history; this is real data loss."""


def crc16(data):
    crc = 0xffff
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xa001 if crc & 1 else crc >> 1
    return crc


def read_request(address, register, count):
    if not 1 <= address <= 247 or not 0 <= register <= 65535 or not 1 <= count <= 125:
        raise ValueError("Invalid Modbus read parameters")
    body = struct.pack(">BBHH", address, 3, register, count)
    return body + struct.pack("<H", crc16(body))


def read_payload(frame, address, count):
    if len(frame) < 5:
        raise ProtocolError("Modbus response truncated")
    if crc16(frame[:-2]) != int.from_bytes(frame[-2:], "little"):
        raise ProtocolError("Modbus CRC mismatch")
    if frame[0] != address:
        raise ProtocolError("Modbus slave address mismatch")
    if frame[1] == 0x83 and len(frame) == 5:
        raise ProtocolError(f"Modbus exception {frame[2]:02x}")
    if frame[1] != 3 or frame[2] != count * 2 or len(frame) != count * 2 + 5:
        raise ProtocolError("Modbus function/byte count/length mismatch")
    return frame[3:-2]


def decode_bs2t(frame, address=1, scale=.001, offset=0.):
    raw = int.from_bytes(read_payload(frame, address, 2), "big")
    if raw & 0x80000000:
        raise ProtocolError("BS2T alarm bit set: position invalid")
    # The manual uses a 31-bit position and explicitly wraps negatives at 0x60000000.
    count = raw - 0x80000000 if raw >= 0x60000000 else raw
    mm = count * scale + offset
    if not math.isfinite(mm):
        raise ProtocolError("BS2T position is not finite")
    return count, mm


FORCE_UNITS = {0: "kg", 1: "N", 2: "g", 3: "kN", 4: "t"}


def decode_sbt9040(frame, address=1):
    # Float is little endian, unlike the big endian integer register format.
    value = struct.unpack("<f", read_payload(frame, address, 2))[0]
    if not math.isfinite(value):
        raise ProtocolError("SBT9040 force reading is not finite")
    return value


def force_newtons(value, unit_code, gravity=9.80665):
    if unit_code not in FORCE_UNITS:
        raise ProtocolError(f"Unknown SBT9040 unit code {unit_code}")
    if not math.isfinite(gravity) or gravity <= 0:
        raise ValueError("Gravity conversion must be positive")
    factor = (gravity, 1., gravity / 1000., 1000., gravity * 1000.)[unit_code]
    return value * factor


@dataclass(frozen=True)
class Endpoint:
    role: str
    port: str
    baud: int
    address: int = 1
    period_s: float = .05
    parity: str = "N"
    stopbits: int = 1
    scale: float = .001
    offset: float = 0.
    gravity: float = 9.80665
    status_register: int | None = None

    def validate(self):
        if self.role not in ("scale", "force", "stepper") or not self.port.strip():
            raise ValueError("Specify device role and COM port")
        if not 1 <= self.address <= (31 if self.role == "scale" else 247):
            raise ValueError("Slave address out of supported range")
        if not 1200 <= self.baud <= 256000 or self.parity not in ("N", "E", "O") or self.stopbits not in (1, 2):
            raise ValueError("Invalid serial parameters")
        if not .005 <= self.period_s <= 10:
            raise ValueError("Polling period must be 5..10000 ms")
        if not math.isfinite(self.scale) or not self.scale or not math.isfinite(self.offset):
            raise ValueError("Invalid scale conversion")
        if not math.isfinite(self.gravity) or self.gravity <= 0:
            raise ValueError("Invalid gravity conversion")
        if self.role == "stepper" and (self.status_register is None or not 0 <= self.status_register <= 65534):
            raise ValueError("Confirm stepper status register address before polling")


@dataclass(frozen=True)
class Reading:
    role: str
    seq: int
    t: float
    host_s: float
    request_host_s: float
    receive_host_s: float
    raw: float
    value: float
    unit: str
    raw_hex: str
    request_hex: str
    unit_code: int | None = None
    unit_hex: str = ""
    alarm: int | None = None
    state: int | None = None
    absolute_mm: float | None = None
    reference_mm: float | None = None
    coordinate_sign: int = 1
    accepted: bool = True
    rejection_reason: str = ""
    pending: bool = False
    filter_state: str = ""
    force_unzeroed_N: float | None = None
    force_zero_offset_N: float = 0.0
    timestamp_method: str = "host_read_call_midpoint"
    request_mono_s: float | None = None
    receive_mono_s: float | None = None


def force_before_zero(sample):
    """Keep overload protection in the sensor's original Newton frame."""
    value = getattr(sample, "force_unzeroed_N", None)
    return sample.value if value is None else value


def validate_endpoints(endpoints):
    roles = set()
    ports = {}
    for endpoint in endpoints:
        endpoint.validate()
        if endpoint.role in roles:
            raise ValueError("Each device role may be configured only once")
        roles.add(endpoint.role)
        key = endpoint.port.strip().upper()
        ports.setdefault(key, []).append(endpoint)
    for port, group in ports.items():
        formats = {(e.baud, e.parity, e.stopbits) for e in group}
        if len(formats) != 1:
            raise ValueError(f"{port}: devices on one bus must use the same baud/parity/stop bits")
        if len({e.address for e in group}) != len(group):
            raise ValueError(f"{port}: duplicate slave addresses; change addresses before joining the bus")
    return ports


class BenchService:
    def __init__(self, endpoints, log=lambda _: None, serial_factory=None):
        self.endpoints = tuple(endpoints)
        self.groups = validate_endpoints(self.endpoints)
        self.log = log
        self.serial_factory = serial_factory
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.ports = {}
        self.threads = []
        self.samples = {}
        self.errors = {}
        self.error_counts = {}
        self.histories = {}
        self.running = False
        self.last_io = {}
        # 只读通信诊断：失败交易的请求/已收字节、寄存器与分类。
        # 读取失败不消耗序号，序号缺口只可能来自真实历史覆盖。
        self.io_errors = deque(maxlen=200)
        self.first_io_error = None
        # Last successful transactions: a failing frame is easier to classify
        # when the preceding reply timing/register is known.
        self.recent_io = deque(maxlen=12)
        # A transaction belongs to its COM-owner thread. Another port's reply
        # must never supply a force/scale timestamp while these threads overlap.
        self._transaction_clock = threading.local()

    def start(self):
        if self.running:
            return
        if self.serial_factory is None:
            import serial
            self.serial_factory = serial.Serial
        self.stop.clear()
        with self.lock:
            self.samples.clear()
            self.errors.clear()
            self.error_counts.clear()
            self.histories.clear()
            self.io_errors.clear()
            self.recent_io.clear()
            self.first_io_error = None
        self.last_io.clear()
        try:
            for port, group in self.groups.items():
                e = group[0]
                self.ports[port] = self.serial_factory(port=port, baudrate=e.baud,
                    bytesize=8, parity=e.parity, stopbits=e.stopbits, timeout=.02, write_timeout=.2)
        except Exception:
            for serial_port in self.ports.values():
                serial_port.close()
            self.ports.clear()
            raise
        self.running = True
        self.threads = [threading.Thread(target=self._loop, args=(port, group), daemon=True)
                        for port, group in self.groups.items()]
        for thread in self.threads:
            thread.start()

    def _read_exact(self, serial_port, size, deadline, sink=None):
        data = bytearray()
        while len(data) < size and time.monotonic() < deadline and not self.stop.is_set():
            data.extend(serial_port.read(size - len(data)))
        if sink is not None:
            # Keep whatever arrived, even on timeout: it is the only evidence
            # that distinguishes a noisy line from a silent USB adapter.
            sink.extend(data)
        if len(data) != size:
            raise ModbusReadTimeout(f"Modbus timeout: {len(data)}/{size} bytes",
                                    sink if sink is not None else data)
        return bytes(data)

    @staticmethod
    def _error_kind(text):
        lowered = text.lower()
        if "crc" in lowered:
            return "CRC"
        if "timeout" in lowered or "超时" in text:
            return "超时"
        if "字节数" in text or "byte count" in lowered:
            return "长度"
        if "站号" in text:
            return "站号"
        if "异常码" in text:
            return "设备异常码"
        if "回显" in text:
            return "写入回显"
        if "已停止" in text:
            return "已停止"
        return "其他"

    def _record_io_error(self, e, request, read_count, received, exc):
        """Store one failed transaction; never alters or retries the command."""
        register = int.from_bytes(request[2:4], "big") if len(request) >= 4 else None
        record = dict(host_s=time.time(), mono_s=time.monotonic(), role=e.role, port=e.port,
                      address=e.address, baud=e.baud, function=request[1] if len(request) > 1 else None,
                      register=register, count=read_count, request_hex=request.hex(),
                      received_hex=received.hex(), received_len=len(received),
                      error=str(exc) or type(exc).__name__, kind=self._error_kind(str(exc)),
                      motion_active=bool(getattr(self, "motion_active", False)))
        with self.lock:
            now = time.monotonic()
            recent = [dict(item, age_ms=round((now-item["mono_s"])*1000, 1))
                      for item in self.recent_io if item["role"] == e.role][-4:]
            record["recent_success"] = recent
            record["since_ok_ms"] = recent[-1]["age_ms"] if recent else None
            self.io_errors.append(record)
            if self.first_io_error is None:
                self.first_io_error = record

    def _wait_io_gap(self, endpoint, delay):
        self.stop.wait(delay)

    def _timed_sensor_reads(self):
        return getattr(self, '_position_trigger', None) is not None or getattr(self, '_vector_sampling', False)

    def _exchange(self, port, e, request, read_count=None, *, until=None, read_until=None, before_retry=None):
        """One serialized request/response; failures keep the exact bytes seen."""
        self._transaction_clock.last = None
        received = bytearray()
        delay = self.last_io.get(id(port), 0) + max(.005, 3.5*11/e.baud) - time.monotonic()
        if delay > 0:
            self._wait_io_gap(e, delay)
        if self.stop.is_set():
            raise ProtocolError("RS485 已停止")
        try:
            port.reset_input_buffer()
            if before_retry is not None and not before_retry():
                raise ProtocolError("已停止或剩余时限不足，取消测力单位重读")
            request_mono_s, request_host_s = time.monotonic(), time.time()
            if until is not None and request_mono_s >= until:
                raise ProtocolError("测力单位读取时限已到")
            port.write(request)
            port.flush()
            deadline = time.monotonic() + .25 if until is None else until
            if read_until is not None:
                # A serial read can finish just past the first attempt's cutoff.
                # A complete CRC-checked frame within the overall budget is valid.
                deadline = min(deadline, read_until)
            head = self._read_exact(port, 3, deadline, received)
            if head[1] & 0x80:
                frame = head + self._read_exact(port, 2, deadline, received)
            elif request[1] == 3:
                if head[2] != 2*read_count:
                    raise ProtocolError("回复字节数不匹配")
                frame = head + self._read_exact(port, head[2]+2, deadline, received)
            else:
                frame = head + self._read_exact(port, 5, deadline, received)
            # Stamp receipt before CRC/decoding and diagnostics-lock overhead.
            # These remain host estimates, not device sampling timestamps.
            receive_mono_s, receive_host_s = time.monotonic(), time.time()
            if until is not None and receive_mono_s > until:
                raise ProtocolError("测力单位回包超过读取时限")
            if len(frame) < 5 or crc16(frame[:-2]) != int.from_bytes(frame[-2:], "little"):
                raise ProtocolError("回复 CRC 错误")
            if frame[0] != e.address:
                raise ProtocolError("回复站号错误")
            if frame[1] == request[1] | 0x80:
                raise ProtocolError(f"设备异常码 {frame[2]:02X}")
            if read_count is not None:
                read_payload(frame, e.address, read_count)
            elif frame[:6] != request[:6]:
                raise ProtocolError("写入回显地址/数量/数值不匹配")
        except Exception as exc:
            self._record_io_error(e, request, read_count, bytes(received), exc)
            raise
        else:
            timing = dict(request_mono_s=request_mono_s, request_host_s=request_host_s,
                          receive_mono_s=receive_mono_s, receive_host_s=receive_host_s,
                          timestamp_method="host_write_to_frame_midpoint")
            self._transaction_clock.last = (id(port), request, frame, timing)
            with self.lock:
                self.recent_io.append(dict(
                    mono_s=time.monotonic(), role=e.role,
                    register=int.from_bytes(request[2:4], "big"), count=read_count,
                    request_hex=request.hex(), frame_hex=frame.hex(), **timing))
            return request, frame
        finally:
            self.last_io[id(port)] = time.monotonic()

    def _read(self, serial_port, e, register, count):
        return self._exchange(serial_port, e, read_request(e.address, register, count), count)

    def _read_with_timing(self, port, endpoint, register, count):
        """Keep the _read hook and return only this request's transaction clock.

        Test/legacy subclasses may implement _read without _exchange. Their
        explicitly labelled fallback uses this call, never a previous reply.
        """
        self._transaction_clock.last = None
        t0, host0 = time.monotonic(), time.time()
        request, frame = self._read(port, endpoint, register, count)
        t1, host1 = time.monotonic(), time.time()
        item = getattr(self._transaction_clock, "last", None)
        if item is not None and item[:3] == (id(port), request, frame):
            timing = dict(item[3])
            if (all(math.isfinite(timing[k]) for k in
                    ("request_mono_s", "receive_mono_s", "request_host_s", "receive_host_s"))
                    and t0 <= timing["request_mono_s"] <= timing["receive_mono_s"] <= t1):
                return request, frame, timing
        return request, frame, dict(request_mono_s=t0, receive_mono_s=t1,
            request_host_s=host0, receive_host_s=host1,
            timestamp_method="host_read_call_midpoint_fallback")

    def _poll_force(self, port, e, seq, *, force_first=False):
        """One fresh value and one fresh unit query, verified before publication.

        Position triggers read the value first to reduce spatial lag. Unit
        verification still completes before the reading/Future can be used.
        Its duration is excluded from the force transaction's timestamps.
        """
        if not force_first:
            _, unit_frame = self._read(port, e, 0xf014, 1)
        timing = None
        if force_first:
            request, frame, timing = self._read_with_timing(port, e, 0x0000, 2)
            t0, t1 = timing['request_mono_s'], timing['receive_mono_s']
            host0, host1 = timing['request_host_s'], timing['receive_host_s']
        else:
            # Preserve the existing timing basis for stationary/manual tasks.
            t0, host0 = time.monotonic(), time.time()
            request, frame = self._read(port, e, 0x0000, 2)
            t1, host1 = time.monotonic(), time.time()
        raw = decode_sbt9040(frame, e.address)
        if force_first:
            _, unit_frame = self._read(port, e, 0xf014, 1)
        unit_code = int.from_bytes(read_payload(unit_frame, e.address, 1), "big")
        value = force_newtons(raw, unit_code, e.gravity)
        return Reading(e.role, seq, (t0+t1)/2, (host0+host1)/2, host0, host1,
                       raw, value, FORCE_UNITS[unit_code], frame.hex(), request.hex(),
                       unit_code, unit_frame.hex(),
                       **({key:timing[key] for key in ('timestamp_method', 'request_mono_s', 'receive_mono_s')}
                          if timing is not None else {}))

    def _poll(self, port, e, seq):
        if e.role == "force":
            return self._poll_force(port, e, seq)
        t0 = time.monotonic()
        host0 = time.time()
        unit_code = None
        unit_hex = ""
        alarm = state = None
        if e.role == "scale":
            if self._timed_sensor_reads():
                request, frame, timing = self._read_with_timing(port, e, 0x1000, 2)
                raw, value = decode_bs2t(frame, e.address, e.scale, e.offset)
                return Reading(e.role, seq, (timing['request_mono_s']+timing['receive_mono_s'])/2,
                    (timing['request_host_s']+timing['receive_host_s'])/2,
                    timing['request_host_s'], timing['receive_host_s'], raw, value, 'mm',
                    frame.hex(), request.hex(), timestamp_method=timing['timestamp_method'],
                    request_mono_s=timing['request_mono_s'], receive_mono_s=timing['receive_mono_s'])
            request, frame = self._read(port, e, 0x1000, 2)
            raw, value = decode_bs2t(frame, e.address, e.scale, e.offset)
            unit = "mm"
        else:
            request, frame = self._read(port, e, e.status_register, 2)
            alarm, state = struct.unpack(">HH", read_payload(frame, e.address, 2))
            raw = value = float(state)
            unit = "state"
        t1 = time.monotonic()
        return Reading(e.role, seq, (t0+t1)/2, (host0+time.time())/2, host0, time.time(),
                       raw, value, unit, frame.hex(), request.hex(), unit_code, unit_hex, alarm, state)

    def _loop(self, name, group):
        due = {e.role: 0. for e in group}
        seq = {e.role: 0 for e in group}
        while not self.stop.is_set():
            e = min(group, key=lambda x: due[x.role])
            now = time.monotonic()
            if due[e.role] > now:
                self.stop.wait(min(.02, due[e.role] - now))
                continue
            try:
                # A failed read must not consume a sequence number: otherwise a
                # CRC error looks like a history gap to every consumer.
                sample = self._poll(self.ports[name], e, seq[e.role] + 1)
                with self.lock:
                    self.samples[e.role] = sample
                    self.histories.setdefault(e.role,deque(maxlen=20000)).append(sample)
                    seq[e.role] += 1
                    self.errors.pop(e.role, None)
            except Exception as exc:
                with self.lock:
                    first = e.role not in self.errors
                    self.errors[e.role] = str(exc)
                    self.error_counts[e.role] = self.error_counts.get(e.role,0)+1
                if first:
                    self.log(f"{e.role}: {exc}")
            # No burst to catch up after timeout, and no starvation on a shared bus.
            due[e.role] = time.monotonic() + e.period_s

    def snapshot(self):
        with self.lock:
            return dict(self.samples), dict(self.errors)

    def readings_since(self,role,seq):
        with self.lock:
            history = self.histories.get(role,())
            if seq is not None and history and seq < history[0].seq-1:
                raise HistoryOverflow(
                    f"{role}: 历史缓冲已覆盖（请求序号 {seq}，最早保留 {history[0].seq}，"
                    f"容量 {getattr(history,'maxlen',None)}）")
            fresh=[]
            for sample in reversed(history):
                if seq is not None and sample.seq<=seq:break
                fresh.append(sample)
            return list(reversed(fresh))

    def error_totals(self):
        with self.lock:
            return dict(self.error_counts)

    def metadata(self):
        return {"devices": [asdict(e) for e in self.endpoints],
                "transport": "Modbus RTU, one polling owner per COM",
                "writes_enabled": False}

    def close(self):
        self.stop.set()
        for thread in self.threads:
            thread.join(timeout=1.5)
        alive = any(t.is_alive() for t in self.threads)
        for port in self.ports.values():
            port.close()
        self.ports.clear()
        self.running = False
        if alive:
            raise RuntimeError("RS485 worker did not stop; reconnect is blocked")
