"""Three-device bench: serialized Modbus reads and explicit Y2SD2 motion.

Register numbers for Y2SD2 are decimal direct addresses. Motor 32-bit values
are low WORD first, big endian within each WORD. Sensors retain their own
decoders from bench_rs485. No motion command is automatically retried.
"""
from __future__ import annotations

from concurrent.futures import Future
from collections import deque
from dataclasses import dataclass, replace
import itertools
import math
import queue
import struct
import threading
import time
import copy

from contextlib import contextmanager
from dataclasses import replace
from bench_scale_filter import (ScaleJumpFilter, DEFAULT_SCALE_JUMP_MM,
                               ACCEPTED, PENDING, REJECTED, UNCHECKED)

from bench_rs485 import (BenchService, ModbusReadTimeout, ProtocolError, Reading, crc16,
                         read_payload, read_request, force_before_zero)
from bench_device_diagnostics import BY_KEY, decode_parameter, inventory, timing_summary


# BS2T samples from this rig occasionally settle one 2 mm count block away
# from the stepper position after a move.  Keep the raw count, but correct
# only an exact, stopped-position block so a single bad frame cannot stop a
# run indefinitely.  Larger or non-quantised differences remain hard errors.
SCALE_BLOCK_MM = 2.0
SCALE_BLOCK_TOLERANCE_MM = 0.12


class MotionNotStopped(RuntimeError):
    """Pre-write rejection: no relative-distance or start command was sent."""


class ScaleReadingPending(ProtocolError):
    """Pre-write rejection: wait for measured scale recovery, no command sent."""


def append_crc(body):
    return body + struct.pack("<H", crc16(body))


def write_register(address, register, value):
    if not 1 <= address <= 247 or not 0 <= register <= 65535 or not 0 <= value <= 65535:
        raise ValueError("Invalid single-register write")
    return append_crc(struct.pack(">BBHH", address, 6, register, value))


def write_words(address, register, words):
    words = tuple(words)
    if not 1 <= address <= 247 or not words or len(words) > 123 or not 0 <= register <= 65536-len(words):
        raise ValueError("Invalid multiple-register write")
    if any(not 0 <= w <= 65535 for w in words):
        raise ValueError("Register value out of range")
    return append_crc(struct.pack(">BBHHB", address, 0x10, register, len(words), 2*len(words))
                      + struct.pack(">" + "H"*len(words), *words))


def motor_words(value):
    if not -2000000000 <= value <= 2000000000 or int(value) != value:
        raise ValueError("步进位移脉冲超出范围")
    raw = int(value) & 0xffffffff
    return raw & 0xffff, raw >> 16


def motor_i32(payload):
    if len(payload) != 4:
        raise ProtocolError("Motor position requires two registers")
    lo, hi = struct.unpack(">HH", payload)
    raw = lo | hi << 16
    return raw - 0x100000000 if raw & 0x80000000 else raw


def wait_stopped(service, after=None, timeout=2, allow_disabled=False):
    """Confirm measured standstill; OFF is not permission to move or clear a fault.

    A fault-disabled drive (state 1) can be stationary. Require a separate fresh
    BS2T stationary window before accepting that state during shutdown only.
    """
    after = time.monotonic() if after is None else after
    deadline = time.monotonic()+timeout
    previous = None
    scales = []
    while time.monotonic() < deadline:
        samples, errors = service.snapshot()
        m = samples.get("stepper")
        now = time.monotonic()
        allowed = m and (m.state == 2 or (allow_disabled and m.state == 1))
        if ("stepper" not in errors and allowed and m.t > after
                and now-m.t <= 1 and math.isfinite(m.speed_rps) and abs(m.speed_rps) <= .01):
            stationary = previous and m.seq > previous.seq and abs(m.position-previous.position) <= 1
            scale_ok = True
            if m.state == 1:
                s = samples.get("scale")
                scale_ok = False
                if ("scale" not in errors and s and s.t > after and now-s.t <= 1 and math.isfinite(s.value)):
                    if (scales and ((s.reference_mm, s.coordinate_sign) != (scales[0].reference_mm, scales[0].coordinate_sign)
                                   or abs(s.value-scales[0].value) > .02)):
                        scales = []
                    if not scales or s.seq != scales[-1].seq:
                        scales.append(s)
                    scale_ok = (len(scales) >= 3 and scales[-1].t-scales[0].t >= .12
                                and max(x.value for x in scales)-min(x.value for x in scales) <= .02)
                else:
                    scales = []
            if stationary and scale_ok:
                service.stop_unconfirmed = False
                return m
            if previous is None or m.seq > previous.seq:
                previous = m
        else:
            previous = None
            scales = []
        time.sleep(.01)
    raise RuntimeError("未获得连续的新鲜停止反馈（脱机时还需磁栅稳定）；请检查实机，通信失效时使用硬件急停")


@dataclass(frozen=True)
class StepperReading:
    role: str
    seq: int
    t: float
    host_s: float
    request_host_s: float
    receive_host_s: float
    alarm: int
    state: int
    position: int
    target: int
    speed_rps: float
    raw_hex: str
    request_hex: str


@dataclass(frozen=True)
class Mechanics:
    mm_per_rev: float
    pulses_per_rev: int
    direction: int
    minimum_mm: float
    maximum_mm: float
    maximum_speed_mm_s: float
    position_limits_enabled: bool = True

    def validate(self):
        vals = (self.mm_per_rev, self.minimum_mm, self.maximum_mm, self.maximum_speed_mm_s)
        if not all(math.isfinite(x) for x in vals) or self.mm_per_rev <= 0 or self.maximum_speed_mm_s <= 0:
            raise ValueError("请填写每转移动 mm 和最高速度，均须大于 0")
        if self.minimum_mm >= self.maximum_mm or self.direction not in (-1, 1):
            raise ValueError("行程下限须小于上限；步进方向须为 +1 或 -1")
        if self.position_limits_enabled and self.maximum_mm-self.minimum_mm > 50:
            raise ValueError("安全运动范围跨度不能超过 50 mm")
        if self.maximum_speed_mm_s > 60:
            raise ValueError("最高速度不能超过 60 mm/s")
        if not 200 <= self.pulses_per_rev <= 102400:
            raise ValueError("驱动器每圈脉冲数无效，请先读回参数 242")

    def check_position(self, position, tolerance=0.):
        if not math.isfinite(position):
            raise ValueError("位置必须是有限数")
        if self.position_limits_enabled and not self.minimum_mm-tolerance <= position <= self.maximum_mm+tolerance:
            raise ValueError(f"位置 {position:g} mm 超出设置行程 [{self.minimum_mm:g}, {self.maximum_mm:g}] mm")

    def pulses(self, delta_mm):
        self.validate()
        if not math.isfinite(delta_mm):
            raise ValueError("位移无效")
        n = round(delta_mm / self.mm_per_rev * self.pulses_per_rev * self.direction)
        motor_words(n)
        return n

    def bounded_pulses(self, current, target):
        """Nearest reachable step inside the limits, including either direction."""
        self.check_position(target)
        self.validate()
        exact=(target-current)/self.mm_per_rev*self.pulses_per_rev*self.direction
        if not math.isfinite(exact):raise ValueError("位移无效")
        unit=self.mm_per_rev/self.pulses_per_rev*self.direction
        candidates=[n for n in {math.floor(exact),math.ceil(exact)}
                    if (not self.position_limits_enabled or
                        self.minimum_mm-1e-9<=current+n*unit<=self.maximum_mm+1e-9)]
        if not candidates:raise ValueError("限位范围内没有可达脉冲位置")
        n=min(candidates,key=lambda n:(abs(current+n*unit-target),abs(n)))
        motor_words(n)
        return n

    def speed(self, mm_s):
        self.validate()
        if not math.isfinite(mm_s) or not 0 < mm_s <= self.maximum_speed_mm_s:
            raise ValueError("移动速度须大于 0 且不超过机构最高速度")
        raw = round(mm_s / self.mm_per_rev * 100)
        if not 1 <= raw <= 5000:
            raise ValueError("换算后速度超出驱动器 0.01..50 rps 范围")
        actual = raw / 100 * self.mm_per_rev
        if actual > self.maximum_speed_mm_s + 1e-12:
            raise ValueError("速度量化后超过机构最高速度，请降低速度")
        return raw, actual


class MotionBench(BenchService):
    """One owner per COM; only the motor-port owner executes motion jobs."""
    def __init__(self, endpoints, log=lambda _: None, serial_factory=None):
        super().__init__(endpoints, log, serial_factory)
        self.jobs = queue.PriorityQueue()
        self.job_seq = itertools.count()
        self.motion_inhibit = threading.Event()
        self.motion_inhibit.set()
        self.motion_active = False
        self.stop_unconfirmed = False
        self.protection_error = ""
        self.guard = None
        self._jog_mode = False
        self.command_log = []
        self.stop_lock = threading.Lock()
        self.stop_future = None
        self._pause_owner = None
        self.position_reference_mm = None
        self.position_reference_motor_pulse = None
        self.position_axis_sign = 1
        self.force_zero_offset_N = 0.0
        self.force_zeroed_at = None
        self._scale_jump_filter = None
        # 过滤锚点只允许来自“已确认停稳”的读数；位置变化时刻用于门控。
        self._last_motor_position = None
        self._motor_position_changed_at = 0.
        self._scale_filter_settle_s = .25
        # 磁栅自身的明显变化也算“未停稳”：步进状态/位置反馈可能比磁栅晚
        # 几十毫秒，若只看步进，0.295 mm 的先行读数会被锚到旧 pulse 上。
        self._last_scale_value = None
        self._last_scale_frame = None
        self._scale_motion_at = 0.
        self._scale_motion_mm = .004
        self._motion_mm_per_pulse = None
        # A replacement bench may have a different sensor direction. Never
        # hide that mismatch by synthesizing scale values from motor pulses.
        self.scale_mount = "stepper"  # Legacy tools retain rigid-axis cross-checks unless configured otherwise.
        self.scale_block_recovery_enabled = False
        self._scale_recovery_count = 0
        self._scale_recovery_last = None
        self._scale_recovery_logged = 0.0
        self.stop_events = deque(maxlen=50)
        self.last_stop_reason = ""
        if {e.role for e in self.endpoints} != {"scale", "force", "stepper"}:
            raise ValueError("请配置电机、磁栅、测力三台设备")
        self.motor = next(e for e in self.endpoints if e.role == "stepper")
        self.port_jobs = {name: (self.jobs if any(e.role=="stepper" for e in group) else queue.PriorityQueue())
                          for name,group in self.groups.items()}
        self.diagnostic_results = {}
        # Both periodic and explicitly triggered reads share the port owner's
        # sequence and deadline. No caller outside that owner accesses serial.
        self._reading_sequences = {}
        self._poll_due = {}
        self._force_read_future = None
        self._position_trigger = None
        self._position_trigger_lock = threading.RLock()
        self._vector_sampling = False

    @contextmanager
    def vector_sensor_sampling(self):
        previous = self._vector_sampling
        self._vector_sampling = True
        try:
            yield
        finally:
            self._vector_sampling = previous

    @contextmanager
    def scale_position_trigger(self, callback):
        """Deliver each accepted ruler reply immediately, outside self.lock.

        The callback runs in the ruler COM owner: it must only decide whether
        a grid was crossed and enqueue work, never wait or write files.
        Moving UNCHECKED readings are usable; pending/rejected ones are not.
        """
        if not callable(callback):
            raise TypeError('磁栅位置触发回调必须可调用')
        with self._position_trigger_lock:
            previous = self._position_trigger
            if previous is not None:
                raise RuntimeError('已有磁栅位置触发采集正在运行')
            self._position_trigger = callback
        try:
            yield
        finally:
            # Wait only for the short callback itself, never its force future.
            # After exit no callback from this scope can begin or remain active.
            with self._position_trigger_lock:
                self._position_trigger = previous

    def _notify_position_trigger(self, sample):
        if (sample.role != 'scale' or not getattr(sample, 'accepted', True)
                or getattr(sample, 'pending', False)
                or getattr(sample, 'filter_state', '') not in ('', ACCEPTED, UNCHECKED)):
            return
        with self._position_trigger_lock:
            callback = self._position_trigger
            if callback is not None:
                callback(sample)

    def _poll_delay(self, endpoint):
        # A triggered force read refreshes protection too. Avoid another
        # redundant two-transaction poll between 50 ms position triggers.
        if endpoint.role == 'force' and self._position_trigger is not None:
            return max(.1, endpoint.period_s)
        return endpoint.period_s

    def _wait_dynamic_delay(self, seconds):
        # Event.wait timeouts on this Windows bench round 2/5/10 ms to about
        # 15 ms. Python's high-resolution sleep keeps the intended deadline;
        # short chunks still observe a stop within at most one 2 ms sleep.
        deadline = time.monotonic()+max(0., seconds)
        while not self.stop.is_set():
            remaining = deadline-time.monotonic()
            if remaining <= 0:
                break
            time.sleep(min(.002, remaining))

    def _wait_io_gap(self, endpoint, delay):
        if self._timed_sensor_reads() and endpoint.role in ('scale', 'force'):
            self._wait_dynamic_delay(delay)
        else:
            super()._wait_io_gap(endpoint, delay)

    def _acquire_reading(self, port, endpoint):
        """Only called by the serial owner, for periodic and triggered reads."""
        sequence = self._reading_sequences.get(endpoint.role, 0) + 1
        sample = self._poll(port, endpoint, sequence)
        with self.lock:
            sample = self._publish_reading(sample)
            self._reading_sequences[endpoint.role] = sequence
        self._notify_position_trigger(sample)
        return sample

    def _reading_failed(self, endpoint, exc):
        with self.lock:
            first = endpoint.role not in self.errors
            self.errors[endpoint.role] = str(exc)
            self.error_counts[endpoint.role] = self.error_counts.get(endpoint.role, 0) + 1
        if first:
            self.log(f'{endpoint.role}: {exc}')
        if self.motion_active:
            self.stop_motion(fast=True, reason=f'通信异常：{endpoint.role} {exc}')

    def _check_motion_protection(self):
        if self.motion_active:
            try:
                self._hall_step_guard_check()
            except Exception as exc:
                self.protection_error = str(exc)
                self.log('台架保护：'+self.protection_error)
                self.stop_motion(fast=True, reason='台架保护：'+self.protection_error)

    def read_force_now(self):
        """Queue a new unit-verified force transaction; return Future[Reading].

        No cached value, settling wait or average is used. A transaction already
        on the physical bus must finish first; stop jobs retain priority zero.
        A second unfinished trigger fails instead of accumulating stale reads.
        """
        future = Future()
        # Failures below already use the normal read-error/protection path.
        future.handles_read_failure = True
        endpoint = next(e for e in self.endpoints if e.role == 'force')
        with self.lock:
            if not self.running or self.stop.is_set():
                future.set_exception(RuntimeError('请先连接 RS485'))
                return future
            if self._force_read_future is not None and not self._force_read_future.done():
                future.set_exception(RuntimeError('前一触发力读取尚未完成，当前速度超过实时采样能力'))
                return future
            self._force_read_future = future

        def operation(port):
            try:
                # The triggered path reads force first, then checks a fresh
                # unit reply before publishing. No cached conversion is used.
                sample = self._acquire_reading(port, endpoint)
            except Exception as exc:
                self._reading_failed(endpoint, exc)
                raise
            finally:
                self._poll_due[endpoint.role] = time.monotonic() + self._poll_delay(endpoint)
            self._check_motion_protection()
            return sample

        self.port_jobs[endpoint.port.strip().upper()].put((5, next(self.job_seq), future, operation))
        return future

    @contextmanager
    def scale_jump_filter(self, mechanics, jump_mm=DEFAULT_SCALE_JUMP_MM, confirm_s=None):
        """Scoped to stepped Hall acquisition; restore normal publication after it."""
        if getattr(self, 'scale_mount', 'stepper') == 'mover':
            # The mover can travel while the stepper remains stopped (electrical
            # alignment). Pulse-based rejection would discard real ruler motion.
            yield None
            return
        selected = (ScaleJumpFilter(mechanics, jump_mm) if confirm_s is None
                    else ScaleJumpFilter(mechanics, jump_mm, confirm_s))
        with self.lock:
            previous = self._scale_jump_filter
            scale, motor = self.samples.get("scale"), self.samples.get("stepper")
            if scale is not None and motor is not None:
                now = time.monotonic()
                selected.evaluate(scale, motor,
                                  standstill=self._filter_standstill(now, motor), now=now)
            self._scale_jump_filter = selected
        try:
            yield selected
        finally:
            with self.lock:
                self._scale_jump_filter = previous

    def _filter_standstill(self, now, motor):
        """A stopped drive whose reported position and the scale are both quiet."""
        if motor is None or not math.isfinite(motor.speed_rps):
            return False
        return (motor.state == 2 and abs(motor.speed_rps) <= .01
                and now - motor.t <= 1.
                and now - self._motor_position_changed_at >= self._scale_filter_settle_s
                and now - self._scale_motion_at >= self._scale_filter_settle_s)

    def raw_readings_since(self, role, seq):
        """Original readings, including explicitly rejected magnetic samples."""
        return super().readings_since(role, seq)

    def raw_readings_window(self, role, start, end=None):
        """Small time window without scanning a full 20,000-row history lock.

        Raw log draining still uses sequence cursors. Invalid/rejected readings
        stay present here so time/sequence gaps cannot become valid samples.
        """
        if not math.isfinite(start) or (end is not None and (not math.isfinite(end) or end < start)):
            raise ValueError('历史读取时间窗口无效')
        with self.lock:
            selected = []
            for sample in reversed(self.histories.get(role, ())):
                if sample.t < start:
                    break
                if end is None or sample.t <= end:
                    selected.append(sample)
            return list(reversed(selected))

    def readings_since(self, role, seq):
        samples = super().readings_since(role, seq)
        if role != "scale":
            return samples
        # Only confirmed standstill readings enter sampling windows. Pending and
        # unchecked values stay in raw history for diagnosis.
        return [s for s in samples
                if getattr(s, "accepted", True)
                and getattr(s, "filter_state", "") in ("", ACCEPTED)]

    def _publish_reading(self, sample):
        """Caller holds self.lock. Preserve every raw reply in history."""
        sample = self._zeroed_force(sample)
        if sample.role == "stepper":
            # One encoder count of jitter is not motion (same tolerance as
            # wait_stopped); a real move resets the standstill confirmation.
            if (self._last_motor_position is None
                    or abs(sample.position - self._last_motor_position) > 1):
                self._last_motor_position = sample.position
                self._motor_position_changed_at = time.monotonic()
        if sample.role == "scale":
            sample = self._relative_scale(sample)
            now = time.monotonic()
            frame = (sample.reference_mm, sample.coordinate_sign)
            if (self._last_scale_value is None or frame != self._last_scale_frame
                    or abs(sample.value - self._last_scale_value) > self._scale_motion_mm):
                # The scale moving is itself evidence that the axis is not settled,
                # even if the stepper still reports the previous STOP state.
                self._scale_motion_at = now
            self._last_scale_value, self._last_scale_frame = sample.value, frame
            selected = self._scale_jump_filter
            if selected is not None:
                motor = self.samples.get("stepper")
                state, reason = selected.evaluate(
                    sample, motor, standstill=self._filter_standstill(now, motor), now=now)
                sample = replace(sample, accepted=state in (ACCEPTED, UNCHECKED),
                                 pending=state == PENDING, filter_state=state,
                                 rejection_reason=reason if state in (PENDING, REJECTED) else "")
                # A pending reply is a real measurement, so keep the latest value
                # fresh for the range guard; it is never exposed as valid data.
                if state != REJECTED:
                    self.samples[sample.role] = sample
            else:
                self.samples[sample.role] = sample
        else:
            self.samples[sample.role] = sample
        self.histories.setdefault(sample.role, deque(maxlen=20000)).append(sample)
        self.errors.pop(sample.role, None)
        return sample

    def read_device_parameter(self, role, key, timeout=2):
        """Explicit idle-only FC03 query executed by the existing COM owner."""
        p = BY_KEY[(role, key)]  # No arbitrary register/command interface.
        endpoint = next(e for e in self.endpoints if e.role == role)
        def operation(port):
            samples, errors = self.snapshot()
            motor = samples.get("stepper")
            if (self.motion_active or not self.motion_inhibit.is_set() or self.stop_unconfirmed
                    or "stepper" in errors or not motor or time.monotonic()-motor.t>1
                    or motor.state!=2 or abs(motor.speed_rps)>.01):
                raise RuntimeError("设备参数读取仅允许在步进停稳且没有运动任务时进行")
            start = time.time()
            request, frame = self._read(port, endpoint, p.register, p.count)
            result = dict(role=role,key=key,label=p.label,register=p.register,count=p.count,
                          port=endpoint.port,address=endpoint.address,baud=endpoint.baud,
                          request_hex=request.hex(),response_hex=frame.hex(),request_host_s=start,
                          receive_host_s=time.time(),status="ok")
            result.update(decode_parameter(p, read_payload(frame, endpoint.address, p.count)))
            return result
        future = Future()
        future.read_only_diagnostic = True
        if not self.running or self.stop.is_set():
            raise RuntimeError("请先连接 RS485")
        self.port_jobs[endpoint.port.strip().upper()].put((20,next(self.job_seq),future,operation))
        try:
            result = future.result(timeout)
        except Exception as exc:
            future.cancel()  # Read-only timeout must never send a motor command.
            result = dict(role=role,key=key,label=p.label,register=p.register,count=p.count,
                          status="error",error=str(exc) or type(exc).__name__,receive_host_s=time.time(),
                          port=endpoint.port,address=endpoint.address,baud=endpoint.baud,note=p.note)
        with self.lock:
            self.diagnostic_results[(role,key)] = result
        return result

    def device_diagnostics(self):
        with self.lock:
            result = dict(inventory=inventory(), parameters=copy.deepcopy(list(self.diagnostic_results.values())),
                          timing=timing_summary({r:list(h)[-200:] for r,h in self.histories.items()},
                                                self.errors,time.monotonic()))
        result["snapshot_host_s"] = time.time()
        result["timing_note"] = "主机读取间隔；非设备内部刷新率；参数按各项读取时刻留档，未读取项未知"
        return result

    def _exchange(self, port, e, request, read_count=None):
        # Only a force-unit read on its own line during a position-triggered
        # capture is repeatable. Never repeat a value sample, write or motion.
        trigger = self._position_trigger
        if (trigger is None or e.role != 'force' or read_count != 1
                or request != read_request(e.address, 0xf014, 1)
                or len(self.groups[e.port.strip().upper()]) != 1
                or self.motion_inhibit.is_set() or self.guard is None):
            return super()._exchange(port, e, request, read_count)

        started = time.monotonic()
        deadline = started + .250
        try:
            return super()._exchange(port, e, request, read_count, until=deadline, read_until=started + .120)
        except ModbusReadTimeout as exc:
            # Do not reinterpret a malformed reply or a device exception as silence.
            prefix = exc.received[:3]
            if not bytes((e.address, 3, 2)).startswith(prefix):
                raise

            def retry_permitted():
                return (self._position_trigger is trigger and not self.stop.is_set()
                        and not self.motion_inhibit.is_set() and not self.stop_unconfirmed
                        and not self.protection_error and self.guard is not None
                        and time.monotonic() + .025 < deadline)

            if not retry_permitted():
                raise
            # Recheck live alarms, feedback age, force and travel before retrying.
            previous = self._guard_check()['force']
            if not retry_permitted():
                raise
            self.log(f'测力单位读取超时（{e.port}），在原 250 ms 时限内重读一次')
            answer = super()._exchange(port, e, request, read_count, until=deadline,
                                       before_retry=retry_permitted)
            if (self.stop.is_set() or self.motion_inhibit.is_set()
                    or self._position_trigger is not trigger or self.stop_unconfirmed or self.protection_error):
                raise ProtocolError('测力重读期间停止或采集状态改变')
            unit = int.from_bytes(read_payload(answer[1], e.address, 1), 'big')
            if unit != previous.unit_code:
                raise ProtocolError('测力重读的单位与上次有效单位不一致')
            self._guard_check()
            self.log(f'测力单位重读成功（{e.port}），保留本次力值的原采样时刻')
            return answer

    def _write(self, port, request):
        record = dict(host_s=time.time(), port=self.motor.port, request=request.hex(), status="attempted")
        self.command_log.append(record)
        try:
            _, frame = self._exchange(port, self.motor, request)
        except Exception as exc:
            record.update(status="unconfirmed", error=str(exc))
            raise
        record.update(status="acknowledged", response=frame.hex(), receive_host_s=time.time())
        self.log("RS485 写入 " + request.hex(" ") + " → " + frame.hex(" "))
        return frame

    def _poll(self, port, e, seq):
        if e.role == 'force' and self._timed_sensor_reads():
            return self._poll_force(port, e, seq, force_first=True)
        if e.role != "stepper":
            return super()._poll(port, e, seq)
        host0, t0 = time.time(), time.monotonic()
        pairs = [self._read(port, e, reg, count) for reg, count in ((108, 2), (126, 2), (117, 3))]
        alarm, state = struct.unpack(">HH", read_payload(pairs[0][1], e.address, 2))
        position = motor_i32(read_payload(pairs[1][1], e.address, 2))
        data = read_payload(pairs[2][1], e.address, 3)
        target, speed = motor_i32(data[:4]), struct.unpack(">h", data[4:])[0]/100
        return StepperReading("stepper", seq, (t0+time.monotonic())/2, (host0+time.time())/2,
            host0, time.time(), alarm, state, position, target, speed,
            " | ".join(f.hex() for _, f in pairs), " | ".join(r.hex() for r, _ in pairs))

    def submit(self, fn, priority=10):
        f = Future()
        if not self.running or self.stop.is_set():
            f.set_exception(RuntimeError("请先连接 RS485"))
        else:
            self.jobs.put((priority, next(self.job_seq), f, fn))
        return f

    def call(self, fn, timeout=4):
        future = self.submit(fn)
        try:
            return future.result(timeout)
        except TimeoutError:
            future.cancel()  # Cancel jobs not yet started, never retransmit an uncertain start.
            self.motion_inhibit.set()
            self.stop_motion(fast=True, reason="通信操作超时")
            raise RuntimeError("通信操作超时；已请求停止，请检查设备状态。启动命令不会自动重发")

    def parameters(self):
        def operation(port):
            result = {}
            for reg, count in ((242, 2), (296, 1), (301, 4), (306, 3)):
                payload = read_payload(self._read(port, self.motor, reg, count)[1], self.motor.address, count)
                if reg == 242:
                    result[242] = motor_i32(payload)
                else:
                    for i, word in enumerate(struct.unpack(">" + "H"*count, payload)):
                        result[reg+i] = word
            return result
        return self.call(operation)

    def set_temporary_speed(self, speed_raw, accel, decel):
        if not 1 <= speed_raw <= 5000 or not 5 <= accel <= 10000 or not 5 <= decel <= 10000:
            raise ValueError("速度或加减速度超出手册范围")
        def operation(port):
            self._write(port, write_words(self.motor.address, 303, (accel, decel)))
            self._write(port, write_words(self.motor.address, 306, (speed_raw,)))
            data = read_payload(self._read(port, self.motor, 303, 4)[1], self.motor.address, 4)
            values = struct.unpack(">HHHH", data)
            if values[0:2] != (accel, decel) or values[3] != speed_raw:
                raise ProtocolError("速度/加减速度回读不一致")
        self.call(operation)

    def ensure_start_stop_speed(self, maximum_raw):
        """Lower 301/302 only as needed for an explicitly authorised slow run.

        Y2SD2-S40C V1.43: these 0.01 rps registers persist in EEPROM.
        Existing lower values are preserved; no write occurs when already low
        enough. This does not change mode, distance, run speed, or start motion.
        """
        if isinstance(maximum_raw, bool) or not isinstance(maximum_raw, int) or not 1 <= maximum_raw <= 2000:
            raise ValueError('起停速度上限必须为 1..2000 的整数（0.01 rps）')

        def require_stopped(sample=None):
            if self.motion_active or self.stop_unconfirmed:
                raise RuntimeError('仅允许在步进停止且停止状态已确认时调整起停速度')
            samples, errors = self.snapshot()
            motor = sample if sample is not None else samples.get('stepper')
            if ('stepper' in errors or motor is None
                    or not 0 <= time.monotonic()-motor.t <= 1.):
                raise ProtocolError('调整起停速度需要新鲜且有效的步进停机反馈')
            if (motor.alarm or motor.state != 2 or not math.isfinite(motor.speed_rps)
                    or abs(motor.speed_rps) > .01 or abs(motor.position-motor.target) > 1):
                raise MotionNotStopped('调整起停速度前步进必须已停稳、无报警且已完成位移')

        def operation(port):
            require_stopped()
            mode = int.from_bytes(read_payload(self._read(port, self.motor, 296, 1)[1],
                                               self.motor.address, 1), 'big')
            if mode != 1:
                raise ProtocolError(f'驱动器模式 296={mode}，只有内部脉冲模式 1 允许调整起停速度')
            values = struct.unpack('>HH', read_payload(self._read(port, self.motor, 301, 2)[1],
                                                       self.motor.address, 2))
            if any(not 1 <= value <= 2000 for value in values):
                raise ProtocolError(f'起停速度 301/302={values} 超出原厂范围 1..2000，禁止覆盖异常参数')
            before = dict(zip((301, 302), values))
            wanted = tuple(min(value, maximum_raw) for value in values)
            changed = wanted != values
            # The COM owner is also the only writer. Refresh actual status after
            # the parameter reads, just before an EEPROM write; never act on a
            # cached STOP while a previous finite movement is still completing.
            current = self._acquire_reading(port, self.motor)
            require_stopped(current)
            if changed:
                self._write(port, write_words(self.motor.address, 301, wanted))
                readback = struct.unpack('>HH', read_payload(self._read(port, self.motor, 301, 2)[1],
                                                             self.motor.address, 2))
                if readback != wanted:
                    raise ProtocolError(f'起停速度保存后回读不一致：期望 {wanted}，实测 {readback}；禁止开始运动')
            else:
                readback = values
            return dict(original=dict(before), before=before,
                        after=dict(zip((301, 302), readback)), changed=changed,
                        persistent=True, maximum_raw=maximum_raw)

        return self.call(operation)

    def arm(self, mechanics, force_limit=None, stale_s=1):
        self._jog_mode = False
        mechanics.validate()
        if self.position_reference_mm is None:
            raise RuntimeError("尚未建立磁栅相对零点，请在台架停止时设置当前位置为相对零点")
        if self.stop_unconfirmed:
            raise RuntimeError("上次停止未确认；请检查实机停止状态并重新连接")
        if force_limit is not None and (not math.isfinite(force_limit) or force_limit <= 0):
            raise ValueError("受力停止上限须大于 0")
        self.guard = (mechanics, force_limit, stale_s)
        self._guard_check()  # A stopped/offline/faulted drive is never armed implicitly.
        self.protection_error = ""
        self.motion_inhibit.clear()

    def arm_jog(self, mechanics):
        """Relative driver jogging has no workpiece/scale coordinate prerequisite."""
        mechanics.validate()
        self._jog_guard_check()
        if self.stop_unconfirmed:
            raise RuntimeError('步进停止尚未确认')
        self._jog_mode = True
        self.protection_error = ''
        self.motion_inhibit.clear()

    def disarm_jog(self):
        self._jog_mode = False
        self.guard = None

    def _jog_guard_check(self):
        samples, errors = self.snapshot()
        motor = samples.get('stepper')
        if errors.get('stepper') or motor is None or not 0 <= time.monotonic()-motor.t <= 1.:
            raise ProtocolError('步进反馈缺失、过期或通信失败')
        if motor.alarm:
            raise ProtocolError(f'步进驱动器报警 {motor.alarm} / 状态 {motor.state}')
        if motor.state == 1:
            raise ProtocolError('步进驱动器未使能，请检查驱动器状态')
        if not math.isfinite(motor.speed_rps):
            raise ProtocolError('步进速度反馈无效')
        return samples

    def jog_pulses(self, pulses, cancel):
        """Send one relative jog; completion is checked against driver pulses."""
        motor_words(pulses)
        if not pulses:
            raise ValueError('点动步长不足一个脉冲')
        def operation(port):
            if not self._jog_mode or self.motion_inhibit.is_set() or cancel.is_set():
                raise RuntimeError('点动已停止')
            motor = self._jog_guard_check()['stepper']
            if motor.state != 2 or abs(motor.speed_rps) > .01:
                raise MotionNotStopped('步进尚未停稳，未发送点动')
            expected = motor.position+pulses
            self._write(port, write_words(self.motor.address, 313, motor_words(pulses)))
            if self.motion_inhibit.is_set() or cancel.is_set():
                raise RuntimeError('点动启动前已停止')
            self.motion_active = True
            self._write(port, write_register(self.motor.address, 323, 2))
            return expected
        return self.call(operation)

    def _relative_scale(self, sample):
        absolute = sample.absolute_mm if sample.absolute_mm is not None else sample.value
        reference = self.position_reference_mm
        value = (absolute-reference)*self.position_axis_sign if reference is not None else absolute
        correction = 0.0
        motor = self.samples.get("stepper")
        unit = self._motion_mm_per_pulse
        origin = self.position_reference_motor_pulse
        if (getattr(self, 'scale_mount', 'stepper') == 'stepper'
                and getattr(self, 'scale_block_recovery_enabled', False)
                and reference is not None and unit is not None and origin is not None and motor is not None
                and not motor.alarm and abs(motor.position-motor.target) <= 1
                and time.monotonic()-motor.t <= 1
                and motor.state == 2 and math.isfinite(motor.speed_rps) and abs(motor.speed_rps) <= .01
                and math.isfinite(motor.position) and math.isfinite(value)):
            projected = (motor.position-origin) * unit
            residual = value - projected
            block = round(residual / SCALE_BLOCK_MM) * SCALE_BLOCK_MM
            if (abs(block) == SCALE_BLOCK_MM
                    and abs(residual-block) <= SCALE_BLOCK_TOLERANCE_MM):
                correction = block
                value -= correction
                absolute -= correction * self.position_axis_sign
                self._scale_recovery_count += 1
                self._scale_recovery_last = dict(raw_mm=sample.value, projected_mm=projected,
                                                 residual_mm=residual, correction_mm=correction,
                                                 host_s=sample.host_s)
                if correction != self._scale_recovery_logged:
                    self.log(f"磁栅读数自动恢复：原始 {sample.value:+.6f} mm，"
                             f"步进对应 {projected:+.6f} mm，修正 {correction:+.3f} mm；"
                             "原始计数仍保留")
                self._scale_recovery_logged = correction
            else:
                self._scale_recovery_logged = 0.0
        return replace(sample, value=value, absolute_mm=absolute,
                       reference_mm=reference,coordinate_sign=self.position_axis_sign)

    def recover_scale_block(self, mechanics, *, origin_pulse=None):
        """Recover a stopped Hall run from a latched BS2T 2 mm block error.

        The BS2T can publish a value one 2 mm block away while the stepper has
        already stopped.  The normal resampling path keeps the last accepted
        anchor, so the bad value can otherwise remain rejected forever.  This
        recovery is deliberately scoped by the caller to passive Hall capture:
        it requires fresh stopped feedback and corrects only a quantised block.
        Raw counts remain untouched, and every other mismatch stays fatal.
        """
        if (getattr(self, 'scale_mount', 'stepper') == 'mover'
                or not getattr(self, 'scale_block_recovery_enabled', False)
                or not hasattr(self, "samples") or not hasattr(self, "lock")):
            return None
        unit = mechanics.mm_per_rev / mechanics.pulses_per_rev * mechanics.direction
        self._motion_mm_per_pulse = unit
        now = time.monotonic()
        with self.lock:
            scale = self.samples.get("scale")
            motor = self.samples.get("stepper")
            origin = self.position_reference_motor_pulse if origin_pulse is None else origin_pulse
            if (scale is None or motor is None or origin is None
                    or not math.isfinite(origin) or not math.isfinite(scale.value)
                    or not math.isfinite(motor.position)
                    or (scale.reference_mm, scale.coordinate_sign) !=
                    (self.position_reference_mm, self.position_axis_sign)
                    or now-scale.t > 1 or now-motor.t > 1
                    or motor.alarm or motor.state != 2
                    or not math.isfinite(motor.speed_rps) or abs(motor.speed_rps) > .01
                    or abs(motor.position-motor.target) > 1):
                return None
            projected = (motor.position-origin)*unit
            residual = scale.value-projected
            block = round(residual/SCALE_BLOCK_MM)*SCALE_BLOCK_MM
            if (abs(block) != SCALE_BLOCK_MM
                    or abs(residual-block) > SCALE_BLOCK_TOLERANCE_MM):
                return None
            absolute = scale.absolute_mm
            if absolute is not None:
                absolute -= block*self.position_axis_sign
            corrected = replace(
                scale, value=scale.value-block, absolute_mm=absolute,
                accepted=True, pending=False, filter_state=ACCEPTED, rejection_reason="")
            self.samples["scale"] = corrected
            self._last_scale_value = corrected.value
            self._last_scale_frame = (corrected.reference_mm, corrected.coordinate_sign)
            if self._scale_jump_filter is not None:
                self._scale_jump_filter.anchor = (corrected, motor.position)
                self._scale_jump_filter._pending_since = None
            self._scale_recovery_count += 1
            self._scale_recovery_last = dict(
                raw_mm=scale.value, projected_mm=projected, residual_mm=residual,
                correction_mm=-block, host_s=scale.host_s, source="stopped_hall_block_recovery")
            self._scale_recovery_logged = -block
            event = copy.deepcopy(self._scale_recovery_last)
        self.log(
            f"六参数磁栅2 mm块跳变已恢复：原始 {event['raw_mm']:+.6f} mm，"
            f"步进对应 {projected:+.6f} mm，修正 {-block:+.3f} mm；"
            "步进已停稳且被测电机断电检查通过，继续测量")
        return event

    def start(self):
        if not self.running:
            with self.lock:
                self.force_zero_offset_N = 0.0
                self.force_zeroed_at = None
        return super().start()

    def _zeroed_force(self, sample):
        if sample.role != "force":
            return sample
        original = force_before_zero(sample)
        return replace(sample, value=original-self.force_zero_offset_N,
                       force_unzeroed_N=original, force_zero_offset_N=self.force_zero_offset_N)

    def force_zero_metadata(self):
        with self.lock:
            return dict(offset_N=self.force_zero_offset_N, zeroed_at=self.force_zeroed_at,
                        method="software; force_N = sensor_N - offset_N; raw replies preserved")

    def zero_force(self):
        """Capture the current signed Newton value without writing the sensor."""
        with self.lock:
            if not self.running or self.stop_unconfirmed:
                raise RuntimeError("请先连接台架并确认步进停止，再进行力置零")
            if self.motion_active or not self.motion_inhibit.is_set():
                raise RuntimeError("运动或采集中不能力置零，请先停止当前任务")
            now = time.monotonic()
            for role in ("force", "stepper"):
                sample = self.samples.get(role)
                if role in self.errors or sample is None or not 0 <= now-sample.t <= 1:
                    raise RuntimeError("力置零需要新鲜、有效的力传感器和步进反馈")
            motor, force = self.samples["stepper"], self.samples["force"]
            if (motor.alarm or motor.state != 2 or not math.isfinite(motor.speed_rps)
                    or abs(motor.speed_rps) > .01):
                raise RuntimeError("力置零前步进电机必须已停止且无故障")
            original = force_before_zero(force)
            if not all(math.isfinite(v) for v in (original, force.value, force.raw)):
                raise RuntimeError("力传感器读数无效，未执行力置零")
            self.force_zero_offset_N = original
            self.force_zeroed_at = time.time()
            self.samples["force"] = self._zeroed_force(force)
            # Future sampling windows must not mix values from two force zeros.
            history = self.histories.setdefault("force", deque(maxlen=20000))
            history.clear()
            history.append(self.samples["force"])
        return self.force_zero_metadata()

    def set_position_reference(self, reference_mm=None, axis_sign=None):
        """Software-only zero, atomic with scale publication; never write devices."""
        with self.lock:
            if not self.running or self.stop_unconfirmed:
                raise RuntimeError("请先连接设备并确认步进停止")
            if self.motion_active or not self.motion_inhibit.is_set():
                raise RuntimeError("运动或采集中不能重新设零，请先停止台架")
            now = time.monotonic()
            for role in ("scale", "stepper"):
                if role in self.errors or role not in self.samples or now-self.samples[role].t>1:
                    raise RuntimeError("设零需要新鲜、有效的磁栅和步进反馈")
            motor, scale = self.samples["stepper"], self.samples["scale"]
            if motor.alarm or motor.state!=2 or abs(motor.speed_rps)>.01:
                raise RuntimeError("设零前步进电机必须已停止且无故障")
            zero_here=reference_mm is None
            reference_mm=(scale.absolute_mm if scale.absolute_mm is not None else scale.value) if zero_here else reference_mm
            axis_sign=self.position_axis_sign if axis_sign is None else axis_sign
            if not math.isfinite(reference_mm) or axis_sign not in (-1,1):raise ValueError("无效参考点/坐标方向")
            if getattr(self, 'scale_mount', 'stepper') == 'mover':
                self.position_reference_motor_pulse=None
            elif zero_here:
                self.position_reference_motor_pulse=motor.position
            elif (reference_mm,axis_sign)!=(self.position_reference_mm,self.position_axis_sign):
                self.position_reference_motor_pulse=None
            self.position_reference_mm = reference_mm
            self.position_axis_sign = axis_sign
            self.samples["scale"] = self._relative_scale(scale)
            # A new coordinate frame must not be interpolated with old history.
            self.histories["scale"].clear()
            self.histories["scale"].append(self.samples["scale"])
            self.guard = None
            return self.position_reference_mm

    def pending_scale_rejection(self):
        """Latest rejected reply in the active Hall-step scope, never a position."""
        with self.lock:
            history = self.histories.get("scale", ())
            latest = history[-1] if history else None
            accepted = self.samples.get("scale")
            if (self._scale_jump_filter is not None and latest is not None
                    and getattr(latest, "filter_state", "") == REJECTED
                    and accepted is not None and latest.seq > accepted.seq):
                return latest
        return None

    def pending_scale_confirmation(self):
        """Latest reply awaiting stepper catch-up; not a rejection and not usable yet."""
        with self.lock:
            history = self.histories.get("scale", ())
            latest = history[-1] if history else None
            if (self._scale_jump_filter is not None and latest is not None
                    and getattr(latest, "filter_state", "") == PENDING):
                return latest
        return None

    def _hall_step_guard_check(self):
        # Read-only acquisition/background checks may wait at a confirmed stop.
        # All motion/arming writes still use the strict default guard.
        return self._guard_check(allow_rejected_scale=True)

    def _guard_check(self, *, allow_rejected_scale=False):
        if getattr(self, '_jog_mode', False):
            return self._jog_guard_check()
        # Keep accepted data, rejected reply and stopped history from one snapshot.
        with self.lock:
            samples, errors = dict(self.samples), dict(self.errors)
            selected_filter = self._scale_jump_filter
            scale_history = self.histories.get("scale", ())
            latest_scale = scale_history[-1] if scale_history else None
            accepted_scale = samples.get("scale")
            rejected = (latest_scale if selected_filter is not None and latest_scale is not None
                        and getattr(latest_scale, "filter_state", "") == REJECTED
                        and accepted_scale is not None
                        and latest_scale.seq > accepted_scale.seq else None)
            recent_motors = list(itertools.islice(reversed(self.histories.get("stepper", ())), 2))[::-1]
            anchor = selected_filter.anchor if selected_filter is not None else None
        if errors:
            raise ProtocolError("三设备读取失败：" + str(errors))
        if self.guard is None:
            raise RuntimeError("未核对机构换算与行程")
        mechanics, limit, stale_s = self.guard
        now = time.monotonic()
        for role in ("force", "stepper"):
            if role not in samples or now-samples[role].t > stale_s:
                raise ProtocolError(f"{role} 数据缺失或过期")
        if samples["stepper"].state == 1 and not samples["stepper"].alarm:
            raise ProtocolError('步进驱动器未使能，请检查驱动器状态')
        if samples["stepper"].alarm:
            raise ProtocolError(f"步进驱动器故障/警告 {samples['stepper'].alarm} (0x{samples['stepper'].alarm:04X})，状态 {samples['stepper'].state}；已禁止运动，请检查后手动处理")
        if limit is not None and abs(force_before_zero(samples["force"])) > limit:
            raise ProtocolError("实测受力超过设定上限")
        scale = samples.get("scale")
        if scale is None or now-scale.t > stale_s:
            rejected = rejected if allow_rejected_scale else None
            motor = samples["stepper"]
            stopped = (len(recent_motors) == 2 and recent_motors[0].seq < recent_motors[1].seq
                       and abs(recent_motors[1].position-recent_motors[0].position) <= 1
                       and all(now-m.t <= stale_s and not m.alarm and m.state == 2
                               and math.isfinite(m.speed_rps) and abs(m.speed_rps) <= .01
                               and abs(m.position-m.target) <= 1 for m in recent_motors))
            if not (scale is not None and rejected is not None and anchor is not None
                    and now-rejected.t <= stale_s and math.isfinite(rejected.value) and stopped
                    and (rejected.reference_mm, rejected.coordinate_sign) == (scale.reference_mm, scale.coordinate_sign)):
                raise ProtocolError("scale 数据缺失或过期")
            # Check only a motion bound; never publish/use this estimate as scale truth.
            projected_mm = anchor[0].value + (motor.position-anchor[1]) * selected_filter.mm_per_pulse
            mechanics.check_position(projected_mm)
        # Measurement tolerance is only one encoder count. Command targets
        # remain strictly inside the configured range.
        resolution=abs(next(e.scale for e in self.endpoints if e.role=="scale"))
        mechanics.check_position(samples["scale"].value, tolerance=resolution+1e-9)
        if not allow_rejected_scale and rejected is not None:
            raise ScaleReadingPending("磁栅异常读数尚未恢复，本步位移指令尚未发送")
        return samples

    @staticmethod
    def _require_confirmed_scale(scale):
        """No motion may be planned from an unconfirmed/pending magnetic value."""
        if getattr(scale, "filter_state", "") not in ("", ACCEPTED):
            raise ScaleReadingPending("磁栅读数尚未经停稳确认，本步位移指令尚未发送")

    def validate_motion_reference(self, scale, motor, mechanics, *, origin_pulse=None):
        """Validate the ruler frame; only a stepper-mounted scale shares a pulse origin."""
        if getattr(self, 'scale_mount', 'stepper') == 'mover':
            if (scale.reference_mm,scale.coordinate_sign)!=(self.position_reference_mm,self.position_axis_sign):
                raise RuntimeError('磁栅坐标与工件零点不一致，禁止运动')
            now = time.monotonic()
            if not (0 <= now-scale.t <= 1. and 0 <= now-motor.t <= 1.):
                raise RuntimeError('磁栅或步进反馈过期，禁止运动')
            self._require_confirmed_scale(scale)
            if not math.isfinite(scale.value):
                raise RuntimeError('磁栅位置不是有限数，禁止运动')
            if not getattr(scale, 'accepted', True):
                raise RuntimeError('磁栅读数无效，禁止运动')
            mechanics.check_position(scale.value)
            if motor.alarm or motor.state != 2 or not math.isfinite(motor.speed_rps) or abs(motor.speed_rps) > .01:
                raise MotionNotStopped('校验前步进尚未停稳或存在报警，本步指令尚未发送')
            # No global pulse-to-ruler equality: these measure different bodies.
            # Each move still verifies its start, range, pulse completion and
            # actual ruler arrival without changing either sensor's coordinate.
            return
        origin=self.position_reference_motor_pulse if origin_pulse is None else origin_pulse
        if origin is None:return  # Legacy tools may have no saved pulse reference.
        if (scale.reference_mm,scale.coordinate_sign)!=(self.position_reference_mm,self.position_axis_sign):
            raise RuntimeError('磁栅坐标与工件零点不一致，禁止运动')
        if (motor.alarm or motor.state!=2 or not math.isfinite(motor.speed_rps)
                or abs(motor.speed_rps)>.01):
            raise MotionNotStopped('交叉校验前步进尚未停稳，本步指令尚未发送')
        projected=(motor.position-origin)*mechanics.mm_per_rev/mechanics.pulses_per_rev*mechanics.direction
        residual=scale.value-projected
        if not math.isfinite(residual) or abs(residual)>DEFAULT_SCALE_JUMP_MM:
            raise RuntimeError(f'磁栅与工件零点的步进交叉参考不符：磁栅 {scale.value:.6f} mm，'
                               f'步进对应 {projected:.6f} mm，差值 {residual:+.6f} mm；'
                               '禁止按异常起点回零或继续测量。请检查磁栅跳变、机械连接或驱动器计数是否复位；不要重新设零混用旧数据')

    def move_to(self, target_mm, mechanics):
        mechanics.check_position(target_mm)
        def operation(port):
            if self.motion_inhibit.is_set():
                raise RuntimeError("运动已停止，请重新开始")
            samples = self._guard_check()
            self._require_confirmed_scale(samples["scale"])
            if samples["stepper"].state != 2:
                raise RuntimeError("步进尚未停止，不能开始新的位移")
            self.validate_motion_reference(samples['scale'],samples['stepper'],mechanics)
            pulses = mechanics.bounded_pulses(samples["scale"].value,target_mm)
            if pulses == 0:
                return 0
            self._write(port, write_words(self.motor.address, 313, motor_words(pulses)))
            if self.motion_inhibit.is_set():
                raise RuntimeError("启动前已停止")
            self.motion_active = True
            self._write(port, write_register(self.motor.address, 323, 2))
            return pulses
        return self.call(operation)

    def move_pulses(self, pulses, mechanics, expected_start_mm, tolerance_mm, on_start=None):
        """One exact finite pulse move; scale validates, never alters the command.

        Used by stopped force acquisition. No motion command is retried and
        both the expected and measured projected positions must stay in range.
        """
        mechanics.validate()
        motor_words(pulses)
        if pulses == 0 or not math.isfinite(tolerance_mm) or tolerance_mm <= 0:
            raise ValueError("单步脉冲须非零，到位容差须为有限正数")
        delta = pulses * mechanics.mm_per_rev / mechanics.pulses_per_rev * mechanics.direction
        mechanics.check_position(expected_start_mm)
        # Remove floating-point arithmetic residue only (1e-12 mm); never
        # clip a real out-of-range move or change its pulse count.
        mechanics.check_position(round(expected_start_mm + delta, 12))
        def operation(port):
            if self.motion_inhibit.is_set():
                raise RuntimeError("运动已停止，请重新开始")
            samples = self._guard_check()
            motor, scale = samples["stepper"], samples["scale"]
            self._require_confirmed_scale(scale)
            if motor.state != 2 or abs(motor.speed_rps) > .01:
                raise MotionNotStopped("步进尚未停止，尚未发送本步位移指令")
            if abs(scale.value-expected_start_mm) > tolerance_mm:
                raise RuntimeError("单步前磁栅与已确认位置不符，禁止按异常读数继续运动")
            self.validate_motion_reference(scale,motor,mechanics)
            mechanics.check_position(round(scale.value + delta, 12))
            self._write(port, write_words(self.motor.address, 313, motor_words(pulses)))
            if self.motion_inhibit.is_set():
                raise RuntimeError("启动前已停止")
            if on_start is not None:
                on_start()
            self.motion_active = True
            self._write(port, write_register(self.motor.address, 323, 2))
            return pulses
        return self.call(operation)

    def stop_motion(self, fast=False, reason="", *, pause_owner=None):
        label = (reason or ("软件急停" if fast else "结束采集 / 操作者停止")).strip()
        if fast:
            self.last_stop_reason = label
        def operation(port):
            event = dict(host_s=time.time(), mono_s=time.monotonic(), fast=bool(fast),
                         reason=label, status="attempted")
            self.stop_events.append(event)
            try:
                request = write_register(self.motor.address, 323, 7 if fast else 6)
                event["command"] = request.hex()
                frame = self._write(port, request)
                event.update(status="acknowledged", response=frame.hex(), receive_host_s=time.time())
                return frame
            except Exception as exc:
                event.update(status="unconfirmed", error=str(exc))
                self.stop_unconfirmed = True
                raise
            finally:
                # Do not endlessly resend a failed stop and starve status polling.
                self.motion_active = False
        with self.stop_lock:
            # Multiple sensor threads may discover the same fault concurrently.
            # Every other stop request revokes a running job's right to resume,
            # including requests coalesced into the same pending serial write.
            self._pause_owner = pause_owner if not fast and not self.motion_inhibit.is_set() else None
            self.motion_inhibit.set()
            if self.stop_future is None or self.stop_future.done():
                self.stop_future = self.submit(operation, priority=0)
            return self.stop_future

    def resume_after_pause(self, owner, cancel, reference):
        wait_stopped(self)
        samples = self._guard_check()
        motor, scale = samples['stepper'], samples['scale']
        if motor.state != 2 or not math.isfinite(motor.speed_rps) or abs(motor.speed_rps) > .01:
            raise RuntimeError('冷却恢复前步进未确认停稳')
        if (scale.reference_mm, scale.coordinate_sign) != reference:
            raise RuntimeError('冷却期间工件磁栅零点改变，已保持停机')
        with self.stop_lock:
            if cancel.is_set():
                raise InterruptedError('操作者停止')
            if (owner is None or owner is not self._pause_owner or not self.motion_inhibit.is_set()
                    or self.stop_unconfirmed or self.protection_error or self.stop.is_set() or not self.running):
                raise RuntimeError('冷却期间另有停止请求或台架保护，已保持停机')
            self._pause_owner = None
            self.motion_inhibit.clear()

    def clear_alarm(self):
        with self.stop_lock:
            self._pause_owner = None
            self.motion_inhibit.set()
        m = wait_stopped(self, allow_disabled=True)
        if m.alarm:
            self.call(lambda port: self._write(port, write_register(self.motor.address, 323, 13)))
            m = wait_stopped(self, allow_disabled=True)
        if m.alarm:
            raise ProtocolError(f"报警未清除：{m.alarm} (0x{m.alarm:04X})，请检查原因")
        if self.protection_error and (self.guard is not None or getattr(self, '_jog_mode', False)):
            self._guard_check()
        self.protection_error = ""
        return m

    def _loop(self, name, group):
        owns_motor = any(e.role == "stepper" for e in group)
        jobs = self.port_jobs[name]
        due = self._poll_due
        for endpoint in group:
            due[endpoint.role] = 0.
            self._reading_sequences[endpoint.role] = 0
        while not self.stop.is_set():
            waited_for_job = False
            try:
                # A dedicated force port can wake as soon as a ruler trigger
                # enqueues a request, instead of waiting for a timed poll tick.
                if (self._position_trigger is not None and len(group) == 1
                        and group[0].role == 'force'):
                    timeout = max(0., min(.005, due['force']-time.monotonic()))
                    waited_for_job = timeout > 0
                    _, _, future, fn = jobs.get(timeout=timeout)
                else:
                    _, _, future, fn = jobs.get_nowait()
            except queue.Empty:
                future = None
            if future is not None:
                if future.set_running_or_notify_cancel():
                    try:
                        future.set_result(fn(self.ports[name]))
                    except Exception as exc:
                        future.set_exception(exc)
                        if (self.motion_active and not isinstance(exc, (MotionNotStopped, ScaleReadingPending))
                                and not getattr(future,"read_only_diagnostic",False)
                                and not getattr(future,"handles_read_failure",False)):
                            self.stop_motion(fast=True, reason=f"任务异常：{exc}")
                continue
            e = min(group, key=lambda x: due[x.role])
            if due[e.role] > time.monotonic():
                delay = min(.005, due[e.role]-time.monotonic())
                if waited_for_job:
                    continue
                if ((self._vector_sampling and e.role in ('scale', 'force'))
                        or (self._position_trigger is not None and e.role == 'scale')):
                    self._wait_dynamic_delay(delay)
                else:
                    self.stop.wait(max(0., delay))
                continue
            poll_started = time.monotonic()
            try:
                # Failed reads keep the old sequence number; a gap therefore
                # means real history loss, not a CRC/timeout retry.
                self._acquire_reading(self.ports[name], e)
            except Exception as exc:
                self._reading_failed(e, exc)
                due[e.role] = time.monotonic() + self._poll_delay(e)
            else:
                # A valid reply carrying a drive alarm is still a successful
                # read. Keep polling/publishing it; never poison transport
                # errors with a guard failure and then mask the real alarm.
                if owns_motor:
                    self._check_motion_protection()
                # A periodic sensor transaction can itself take longer than its period.
                # Each actual start sets one deadline. The wire-level frame guard still applies.
                start_based = self._vector_sampling and e.role in ('force', 'scale')
                due[e.role] = (poll_started if start_based else time.monotonic()) + self._poll_delay(e)
        while not jobs.empty():
            _, _, future, _ = jobs.get_nowait()
            if not future.done():
                future.set_exception(RuntimeError("RS485 已断开"))

    def transport_diagnostics(self, error_since=None, stop_since=None):
        """Read-only evidence for one run: failed frames, stop triggers, filter state."""
        with self.lock:
            errors = [r for r in self.io_errors if error_since is None or r["mono_s"] >= error_since]
            stops = [r for r in self.stop_events if stop_since is None or r["mono_s"] >= stop_since]
            first = self.first_io_error
            counts = dict(self.error_counts)
            selected = self._scale_jump_filter
            scale_filter = selected.snapshot() if selected is not None else None
        return dict(io_errors=errors, stop_events=stops, first_io_error=first,
                    error_counts=counts, scale_filter=scale_filter)

    @staticmethod
    def describe_io_error(record):
        if not record:
            return ""
        register = record.get("register")
        action = "读" if record.get("function") == 3 else "写"
        received = record.get("received_hex") or "无"
        return (f"{record.get('role')} {action}寄存器 {register} {record.get('kind')}：{record.get('error')}；"
                f"请求 {record.get('request_hex','')}，已收 {record.get('received_len',0)} 字节 {received}")

    def metadata(self):
        result = super().metadata()
        if self._vector_sampling:
            result['vector_sensor_sampling'] = dict(period_basis='actual_poll_start', precise_sensor_wait=True,
                sensor_timestamp_method='host_write_to_frame_midpoint', force_unit_verified_every_read=True,
                minimum_interframe_gap_s=.005)
        result['position_trigger_transport'] = dict(
            scope='continuous position-triggered acquisition only',
            force_read_order='fresh force value, then fresh unit verification before publication',
            force_unit_verified_every_read=True, force_value_cached=False,
            minimum_interframe_gap_s=.005, precise_sensor_wait=True,
            dedicated_force_queue_wakes_on_request=True,
            dedicated_force_unit_timeout_retries=1, force_unit_total_deadline_ms=250,
            force_value_retries=0, motion_write_retries=0,
            sensor_timestamp_method='host_write_to_frame_midpoint',
            timestamp_scope='force-first and position-triggered scale reads only; ordinary timestamps unchanged',
            timestamp_note='excludes pre-write bus wait, decoding and later unit query; not a device sampling clock',
            pairing_history='bounded time window; sequence gaps and raw logs retained')
        result["force_zero"] = self.force_zero_metadata()
        result.update(protection_error=self.protection_error, writes_enabled=True, motion_source="Y2SD2 RS485 relative motion", retries=0,
                      position_coordinates="relative_mm = (absolute_mm - reference_mm) * coordinate_sign",
                      scale_mount=self.scale_mount,
                      position_reference_mm=self.position_reference_mm,
                      coordinate_sign=self.position_axis_sign,
                      motor_command_port=self.motor.port,
                      port_roles={name:[e.role for e in group] for name,group in self.groups.items()})
        result["device_diagnostics"] = self.device_diagnostics()
        result["scale_recovery"] = dict(enabled=self.scale_block_recovery_enabled, block_mm=SCALE_BLOCK_MM,
                                         tolerance_mm=SCALE_BLOCK_TOLERANCE_MM,
                                         corrected_samples=self._scale_recovery_count,
                                         last=copy.deepcopy(self._scale_recovery_last),
                                         note="仅在步进停稳且残差接近 ±2 mm 时修正显示/计算值；BS2T 原始计数保留")
        result["transport"] = dict(io_error_count=len(self.io_errors),
                                   first_io_error=copy.deepcopy(self.first_io_error),
                                   last_stop=copy.deepcopy(self.stop_events[-1]) if self.stop_events else None)
        return result
