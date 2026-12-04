"""0x206 CCR scans with optional measured-current feedback. A=DRV1, B=DRV2."""
from collections import deque
from dataclasses import asdict, dataclass
import csv
import json
import math
import re
from pathlib import Path
import statistics as st
import struct
import threading
import time

from bench_phase_hall import parse_temperature_limit
from bench_phase_hall_positions import PhasePositionDeviation
from bench_telemetry import decode_telemetry
COMMAND_ID = 0x206
TELEMETRY_BASE = 0x360


def pwm_fault_names(flags):
    return [name for bit, name in ((1, "ADC过流锁存"), (2, "MCU过温或已确认的驱动TSD"),
            (4, "命令续期超时"), (8, "驱动故障/关闭"), (16, "非法给定"),
            (32, "CAN bus-off"), (64, "ADC采样过期")) if flags & bit]


def command_payload(node, command, ccr=(0, 0, 0, 0), sequence=0):
    if node not in range(1, 9) or command not in (0, 1, 2):
        raise ValueError("须选择节点1..8和有效PWM命令")
    if len(ccr) != 4 or any(int(v) != v or not 0 <= v <= 4199 for v in ccr):
        raise ValueError("各通道CCR须为0..4199整数")
    # Same first 10 bytes as the original 0x206 page: PA0,PA1,PA25,PA22.
    return struct.pack("<BB4H4sH", node, command, *(int(v) for v in ccr), b"PWC1", sequence & 65535)


def phase_ccr(phase, target, period=4199):
    """Signed CCR difference; inactive phase and zero baseline are all-zero."""
    if int(target) != target or abs(target) > period or phase not in (1, 2):
        raise ValueError("CCR差值须为周期范围内的整数")
    if not target:
        return (0, 0, 0, 0)
    in1 = (period + int(target)) // 2
    in2 = in1 - int(target)
    return (in1, in2, 0, 0) if phase == 1 else (0, 0, in2, in1)


@dataclass(frozen=True)
class PwmSample:
    t: float
    host_s: float
    command_seq: int
    sample_seq: int
    active: int
    position_loop: int
    current_loop: int
    off_mask: int
    ccr: tuple
    ia_raw: int  # DRV1 = A (matches firmware FOC/TLM)
    ib_raw: int  # DRV2 = B (matches firmware FOC/TLM)
    hall_sin: int
    hall_cos: int
    temperature_C: float
    a_per_count: float
    fault_flags: int
    device_ms: int
    watchdog_ms: int
    period: int
    raw_hex: str
    diagnostics_present: bool = False
    nfault_mask: int = 0
    spi_valid_mask: int = 0
    fault_summary_a: int = 0
    fault_summary_b: int = 0
    spi_variant: int = 7
    fault_history_present: bool = False
    last_fault_flags: int = 0
    fault_sequence: int = 0

    @property
    def ia_A(self):
        return self.ia_raw*self.a_per_count*(1 if self.ccr[0] > self.ccr[1] else -1 if self.ccr[0] < self.ccr[1] else 1)

    @property
    def ib_A(self):
        return self.ib_raw*self.a_per_count*(1 if self.ccr[3] > self.ccr[2] else -1 if self.ccr[3] < self.ccr[2] else 1)


def decode_snapshot(data, t=None):
    if len(data) != 64 or data[:4] != b"PWC1" or struct.unpack_from("<I", data, 48)[0] != 1:
        raise ValueError("需要主工程新版0x206 CCR读回固件（PWC1）")
    seq, sample = struct.unpack_from("<II", data, 4)
    active, pos, current, mask = data[12:16]
    ccr = struct.unpack_from("<4H", data, 16)
    ra, rb, sin, cos = struct.unpack_from("<4H", data, 24)
    temp, scale = struct.unpack_from("<ff", data, 32)
    fault, tick = struct.unpack_from("<II", data, 40)
    watchdog, period = struct.unpack_from("<II", data, 52)
    if (active not in (0, 1) or pos not in (0, 1) or current not in (0, 1) or mask > 3
            or period != 4199 or max(ccr) > period or max(ra, rb, sin, cos) > 4095
            or not math.isfinite(temp) or not math.isfinite(scale) or not 0 < scale < .01):
        raise ValueError("PWM读回数值无效")
    return PwmSample(time.monotonic() if t is None else t, time.time(), seq, sample,
                     active, pos, current, mask, ccr, ra, rb, sin, cos, temp, scale,
                     fault, tick, watchdog, period, data.hex(),
                     bool(data[60] & 0x80), data[60] & 3, data[61] & 3, data[62], data[63],
                     (data[60] >> 2) & 7,
                     not bool(data[60] & 0x80) and data[61] == 0x80,
                     data[60] & 0x7F if data[61] == 0x80 and not data[60] & 0x80 else 0,
                     struct.unpack_from('<H', data, 62)[0] if data[61] == 0x80 and not data[60] & 0x80 else 0)


class PwmReceiver:
    def __init__(self):
        self.lock = threading.Lock()
        self.samples = deque(maxlen=12000)
        self.error = ""

    def clear(self):
        with self.lock:
            self.samples.clear()
            self.error = ""

    def note(self, data):
        try:
            s = decode_snapshot(bytes(data))
        except ValueError as exc:
            with self.lock:
                self.error = str(exc)
            return
        with self.lock:
            self.samples.append(s)
            self.error = ""

    def history(self):
        with self.lock:
            return list(self.samples)

    def since(self, timestamp):
        # Typical polls receive zero or one frame even late in a long scan.
        with self.lock:
            batch = []
            for sample in reversed(self.samples):
                if sample.t <= timestamp:
                    break
                batch.append(sample)
        batch.reverse()
        return batch

    def latest(self):
        with self.lock:
            return self.samples[-1] if self.samples else None


def parse_ccr_pairs(text):
    """Exact IN1/IN2 pairs; no voltage, resistance or current conversion."""
    result = []
    for token in re.split(r"[\s,;，；]+", text.strip()):
        if not token:
            continue
        if not re.fullmatch(r"\d+/\d+", token):
            raise ValueError("CCR列表格式为 IN1/IN2，用逗号分隔，例如900/940, 900/900, 940/900")
        pair = tuple(int(v) for v in token.split("/"))
        if max(pair) > 4199:
            raise ValueError("每个CCR须为0..4199")
        result.append(pair)
    if not 3 <= len(result) <= 1000 or len(set(result)) != len(result):
        raise ValueError("CCR列表须为3..1000组不重复的IN1/IN2")
    return result


def current_to_ccr(current_A, resistance_ohm, bus_voltage=24., period=4199):
    """Reference-page feedforward: U=I*R; no output or current feedback."""
    if (not all(math.isfinite(x) for x in (current_A, resistance_ohm, bus_voltage))
            or resistance_ohm <= 0 or bus_voltage <= 0):
        raise ValueError("电流须为有限数值，电阻和母线电压须大于0")
    voltage = current_A * resistance_ohm
    if abs(voltage) > bus_voltage:
        raise ValueError("电流×相电阻超过母线电压，请降低计算电流；未填入CCR")
    counts = voltage / bus_voltage * period
    return (int(round((period + counts)/2)), int(round((period - counts)/2)))


def pair_from_diff(difference, period=4199):
    """IN1/IN2 pair for a signed CCR difference; IN1>IN2 gives a positive difference."""
    if int(difference) != difference or abs(difference) > period:
        raise ValueError("CCR差值须为周期范围内的整数")
    in1 = (period + int(difference)) // 2
    return (in1, in1 - int(difference))


PRECHECK_DEFAULTS = dict(precheck_enabled=False, precheck_ccr_diff=1855, precheck_min_A=.15,
                         precheck_hall_counts=5., abort_on_dead_current=True)

# Boot-time SPI probe result reported by the firmware in PWC1 byte 60 bits 4..2.
SPI_VARIANT_NAMES = {0: "SPI模式0", 1: "SPI模式1(旧固件默认)", 2: "SPI模式2", 3: "SPI模式3"}


def spi_variant_text(value):
    return SPI_VARIANT_NAMES.get(int(value), "未锁定(4种SPI模式都无应答)")


def current_profile(text, resistance_ohm, bus_voltage=24.):
    values = [float(t) for t in re.split(r"[\s,;，；]+", text.strip()) if t]
    if not 3 <= len(values) <= 1000 or len(set(values)) != len(values):
        raise ValueError("计算电流列表须为3..1000个不同数值")
    pairs = [current_to_ccr(x, resistance_ohm, bus_voltage) for x in values]
    return parse_ccr_pairs(",".join(f"{a}/{b}" for a,b in pairs))


def validate_config(c, *, current_limit_max_A=None):
    scan = c.get('ccr_scan')
    if current_limit_max_A is None:
        # Production CCR scans allow a 5 A protection limit. Legacy
        # fixed-current/manual PWM keeps its 4 A configuration ceiling.
        current_limit_max_A = 5.0 if scan is not None else 4.0
    if not isinstance(c.get('skip_position_deviation', False), bool):
        raise ValueError('磁栅偏移跳过选项须为布尔值')
    position_wait = c.get('position_wait_s', 0.)
    if (isinstance(position_wait, bool) or not isinstance(position_wait, (int, float))
            or not math.isfinite(position_wait) or position_wait < 0):
        raise ValueError('到位等待时间须为有限非负数')
    if c.get('skip_position_deviation') and (scan is None or not c.get('motor_present')):
        raise ValueError('磁栅偏移跳过仅用于带动子的逐点CCR扫描')
    if scan is not None:
        if not isinstance(scan, dict) or any(key in c for key in (
                'current_feedback', 'current_targets_A', 'manual_ccr',
                'phase_ccr_pairs', 'ccr_pairs', 'minimum_ccr', 'maximum_ccr')):
            raise ValueError('逐点CCR扫描不能混用固定电流档位或手动PWM配置')
        mode = scan.get('endpoint_mode', 'current_or_pwm')
        if mode not in ('pwm_limit', 'current_or_pwm'):
            raise ValueError('未知CCR扫描端点模式')
        bounds = [('step_ccr', 1, 4199),
                  ('stability_A', .001, .1), ('zero_tolerance_A', .005, .2),
                  ('timeout_s', 1., 60.)]
        if mode == 'current_or_pwm':
            bounds.append(('max_abs_current_A', .05, current_limit_max_A))
        elif scan.get('max_abs_current_A') is not None:
            raise ValueError('按CCR上限回扫不设置固定电流扫描边界')
        for key, low, high in bounds:
            value = scan.get(key, float('nan'))
            if not isinstance(value, (int, float)) or not math.isfinite(value) or not low <= value <= high:
                raise ValueError('逐点CCR扫描参数超出范围：'+key)
        if int(scan['step_ccr']) != scan['step_ccr']:
            raise ValueError('CCR步长须为整数')
        if mode == 'current_or_pwm' and scan['max_abs_current_A'] > c['current_limit_A']:
            raise ValueError('扫描回扫电流不能超过硬停止电流上限')
        if not c.get('reverse'):
            raise ValueError('逐点CCR扫描必须包含正负回扫')
        if scan['timeout_s'] < c['settle_s']+c['sample_s']:
            raise ValueError('单点超时须覆盖等待和完整采样窗口')
    if "phase_ccr_pairs" in c:
        c["phase_ccr_pairs"] = {str(p): parse_ccr_pairs(",".join(f"{a}/{b}" for a,b in c["phase_ccr_pairs"][str(p)])) for p in c["phases"]}
    if "ccr_pairs" in c:
        c["ccr_pairs"] = parse_ccr_pairs(",".join(f"{a}/{b}" for a,b in c["ccr_pairs"]))
    elif "phase_ccr_pairs" not in c and scan is None:
        for k in ("minimum_ccr", "maximum_ccr", "step_ccr"):
            if not math.isfinite(c[k]) or int(c[k]) != c[k]:
                raise ValueError("CCR起点、终点和步长必须为整数")
        if not -4199 <= c["minimum_ccr"] < c["maximum_ccr"] <= 4199 or not 1 <= c["step_ccr"] <= 4199:
            raise ValueError("CCR差值范围−4199..4199，起点小于终点，步长1..4199")
    if "manual_ccr" in c:
        command_payload(c["node"], 1, c["manual_ccr"])
    for k in ("settle_s", "sample_s"):
        if not math.isfinite(c[k]) or not .1 <= c[k] <= 10:
            raise ValueError("等待和采样时间须为0.1..10 s")
    if not math.isfinite(c["current_limit_A"]) or not .05 <= c["current_limit_A"] <= current_limit_max_A:
        raise ValueError(f"实测电流停止上限须为0.05..{current_limit_max_A:g} A")
    c["temperature_limit_C"] = parse_temperature_limit(c["temperature_limit_C"])
    if c["node"] not in range(1, 9) or c["phases"] not in ((1,), (2,), (1, 2)):
        raise ValueError("请选择具体节点和A/B相")
    positions = c.get("positions_mm", [None])
    if not 1 <= len(positions) <= 100 or len(set(positions)) != len(positions):
        raise ValueError("位置列表须为1..100个不重复位置")
    if c.get("motor_present"):
        if any(x is None or not math.isfinite(x) for x in positions):
            raise ValueError("带动子位置必须为有限数值")
        for key in ("arrival_mm", "position_stability_mm", "position_speed_mm_s", "point_timeout_s"):
            if not math.isfinite(c[key]) or c[key] <= 0:
                raise ValueError("位置容差、稳定范围、速度和超时须为有限正数")
        if c["position_stability_mm"] > .1 or c["arrival_mm"] > .3:
            raise ValueError("动子偏移上限≤0.1 mm，到位容差≤0.3 mm")
        if any(not 5 <= c[k] <= 10000 for k in ("position_accel", "position_decel")):
            raise ValueError("步进加减速度须为5..10000 rps²")
        force = c.get("force_limit_N")
        if force is not None and (not math.isfinite(force) or force <= 0):
            raise ValueError("受力停止上限须为有限正数")
    elif len(positions) != 1:
        raise ValueError("多位置须启用带动子模式")
    for key, value in PRECHECK_DEFAULTS.items():
        c.setdefault(key, value)
    if (not math.isfinite(c["precheck_ccr_diff"]) or int(c["precheck_ccr_diff"]) != c["precheck_ccr_diff"]
            or not 1 <= c["precheck_ccr_diff"] <= 4199):
        raise ValueError("桥臂自检CCR差值须为1..4199的整数")
    c["precheck_ccr_diff"] = int(c["precheck_ccr_diff"])
    if not .01 <= c["precheck_min_A"] <= 2.:
        raise ValueError("桥臂自检最小实测电流须为0.01..2 A")
    if not .5 <= c["precheck_hall_counts"] <= 200.:
        raise ValueError("桥臂自检霍尔变化门限须为0.5..200 counts")
    if scan is not None:
        per_phase = 4*math.ceil(4199/scan['step_ccr'])+2
    else:
        n = max(len(levels(c, p)) for p in c["phases"])
        if n < 3:
            raise ValueError("至少设置3个不同CCR档位以计算k")
        per_phase = n*(2 if c["reverse"] else 1)+2
    points = len(positions)*len(c["phases"])*per_phase
    if points > 10000 or points*(c["settle_s"]+c["sample_s"]) > 1800:
        raise ValueError("采样窗口合计超过30分钟或点数超过10000，请减少位置或档位")
    feedback = c.get('current_feedback')
    if feedback is not None:
        if not isinstance(feedback, dict) or 'manual_ccr' in c:
            raise ValueError('电流反馈参数无效，手动CCR不能启用自动调流')
        if feedback.get('saturation_policy') != 'use_measured':
            raise ValueError('电流反馈PWM上限处理策略无效')
        targets = c.get('current_targets_A', [])
        if (len(targets) < 3 or any(not math.isfinite(x) or abs(x) >= c['current_limit_A'] for x in targets)
                or targets != sorted(set(targets)) or 0 not in targets):
            raise ValueError('反馈电流档位须递增、包含零，且低于实测电流停止上限')
        for phase in c['phases']:
            pairs = levels(c, phase)
            if len(pairs) != len(targets):raise ValueError('电流档位与各相CCR参考档位数量不一致')
            for target, pair in zip(targets, pairs):
                if not isinstance(pair, (tuple,list)) or (pair[0]-pair[1])*target < 0:
                    raise ValueError('电流反馈需要与目标方向一致的CCR参考档位')
        for key, low, high in (('tolerance_A', .005, .2), ('stability_A', .001, .1),
                               ('settle_s', .1, 1.), ('sample_s', .1, 1.), ('timeout_s', 1., 30.),
                               ('max_step_ccr', 1, 512), ('max_iterations', 1, 200)):
            value = feedback.get(key, float('nan'))
            if not math.isfinite(value) or not low <= value <= high:
                raise ValueError('电流反馈参数超出范围：'+key)
        if any(int(feedback[k]) != feedback[k] for k in ('max_step_ccr','max_iterations')):
            raise ValueError('电流反馈CCR步长和调整次数须为整数')


def levels(c, phase=None):
    if c.get('ccr_scan'):
        # Potential grid only; the actual sweep can turn back sooner on current.
        positive = list(range(int(c['ccr_scan']['step_ccr']), 4199, int(c['ccr_scan']['step_ccr'])))+[4199]
        return [-value for value in reversed(positive)]+[0]+positive
    if "phase_ccr_pairs" in c:
        return list(c["phase_ccr_pairs"][str(phase or c["phases"][0])])
    if "ccr_pairs" in c:
        return list(c["ccr_pairs"])
    points = list(range(int(c["minimum_ccr"]), int(c["maximum_ccr"])+1, int(c["step_ccr"])))
    if points[-1] != c["maximum_ccr"]:
        points.append(int(c["maximum_ccr"]))
    return points


class PwmAckTimeout(RuntimeError):
    """No matching snapshot arrived before the acknowledgement deadline."""


class PwmHallRun:
    # None selects the validator's mode-specific ceiling; subclasses can
    # still set an explicit ceiling (e.g. electrical-angle calibration).
    MAX_CURRENT_LIMIT_A = None

    def __init__(self, client, receiver, config, folder, cancel=None, on_point=lambda _:None, on_status=lambda _:None, positioner=None):
        validate_config(config, current_limit_max_A=self.MAX_CURRENT_LIMIT_A)
        if config.get("motor_present") and positioner is None:
            raise ValueError("带动子须有步进保持和磁栅监测")
        self.client, self.receiver, self.config, self.folder = client, receiver, config, Path(folder)
        self.cancel = cancel or threading.Event()
        self.on_point, self.on_status, self.positioner = on_point, on_status, positioner
        self.rows, self.commands = [], []
        self.skipped_points = []
        self.state, self.error, self.stage = "idle", "", "probe"
        self.power_active = self.shutdown_confirmed = False
        self.stop_errors = []
        self.sequence, self.step, self.phase, self.target = 0, 0, 1, 0
        self.position_index, self.position_target = 1, None
        self.latest, self.last_t = None, -1.
        self.last_adc = None
        self.adc_changed_at = 0.
        self.heartbeat, self.poll_at = 0., 0.
        self.raw_writer = self.raw_file = None
        self.failure_snapshot = None
        self.drive_fault = None
        self.manual_override = None
        self.phase_pair = None
        self.warnings = []
        self.precheck = []
        self.dead_points = 0
        self.start_position_index = 1
        self.on_position_complete = lambda index, rows: None
        self.current_target_A = None

    def output_ccr(self):
        if self.manual_override is not None:
            return self.manual_override
        if self.phase_pair is not None:
            in1, in2 = self.phase_pair
            return (in1, in2, 0, 0) if self.phase == 1 else (0, 0, in2, in1)
        return phase_ccr(self.phase, self.target)

    def send(self, command, new=True, *, query_after_write=True):
        if new:
            self.sequence = (self.sequence+1)&65535
        ccr = self.output_ccr() if command == 1 else (0, 0, 0, 0)
        # Reuse the original 0x206 page's 12-byte output function verbatim.
        # PWC1 is a separate read-only snapshot query, not a new output command.
        query = command_payload(self.config["node"], 2, sequence=self.sequence)
        payload = (bytes((self.config["node"], command)) +
                   (struct.pack("<4H", *ccr) if command == 1 else b"")).ljust(12, b"\0") if command != 2 else query
        record = dict(t=time.monotonic(), host_s=time.time(), command=command, sequence=self.sequence,
                      phase=self.phase, target_ccr=self.target, target_A=self.current_target_A, ccr=ccr, stage=self.stage,
                      request_hex=payload.hex(), readback_query_hex=query.hex() if command == 2 or query_after_write else None,
                      status="attempted")
        self.commands.append(record)
        frame = "readback_query_hex" if command == 2 else "request_hex"
        try:
            if command != 2:
                sent = self.client.send_pwm_direct(command == 1, *ccr)
                if isinstance(sent, bytes):
                    record["request_hex"] = sent.hex()
            if command == 2 or query_after_write:
                frame = "readback_query_hex"
                sent_query = self.client._send(COMMAND_ID, query)
                if isinstance(sent_query, bytes):
                    record["readback_query_hex"] = sent_query.hex()
                    if command == 2:
                        record["request_hex"] = record["readback_query_hex"]
        except Exception as exc:
            record.update(status="failed", failed_frame=frame, error=str(exc))
            if isinstance(getattr(exc, "payload", None), bytes):
                record[frame] = exc.payload.hex()
                if command == 2:
                    record["request_hex"] = record[frame]
            raise
        record["status"] = "sent"
        sent_at = time.monotonic()
        if command == 1:
            self.heartbeat = (sent_at if query_after_write else record["t"]) + .1
        self.poll_at = sent_at + .02

    def drain(self):
        fresh = []
        history = getattr(self.receiver, 'since', None)
        for s in (history(self.last_t) if history else self.receiver.history()):
            if s.t <= self.last_t:
                continue
            self.last_t, self.latest = s.t, s
            self.note_drive_fault(s)
            if self.raw_writer:
                row = asdict(s)
                row.update(stage=self.stage, step=self.step, position_index=self.position_index,
                           target_position_mm=self.position_target, ia_A=s.ia_A, ib_A=s.ib_A)
                self.raw_writer.writerow(row)
            if s.sample_seq != self.last_adc:
                fresh.append(s)
                self.last_adc = s.sample_seq
                self.adc_changed_at = s.t
        if self.raw_file and fresh:
            self.raw_file.flush()
        return fresh

    def note_drive_fault(self, sample):
        if sample.fault_flags & 0x09 and self.drive_fault is None:
            self.drive_fault = (self.stage, asdict(sample))

    @staticmethod
    def mode_diagnostics(s):
        reasons = pwm_fault_names(s.fault_flags)
        detail = (f"active={s.active}, off_mask={s.off_mask}, fault=0x{s.fault_flags:X}, "
                  f"watchdog={s.watchdog_ms} ms, seq={s.command_seq}")
        if s.diagnostics_present:
            detail += (f"；nFAULT故障掩码={s.nfault_mask}, SPI有效掩码={s.spi_valid_mask}, "
                       f"FAULT_SUMMARY A/B=0x{s.fault_summary_a:02X}/0x{s.fault_summary_b:02X}")
        else:
            detail += "；统一测试版 PWC1 不提供 SPI 扩展明细"
        return "、".join(reasons)+"；"+detail

    def check(self, s, *, position=True):
        if self.cancel.is_set():
            raise InterruptedError("测量已中止")
        if s is None or time.monotonic()-s.t > .4:
            raise RuntimeError("PWM/ADC读回过期，停止输出")
        if time.monotonic()-self.adc_changed_at > .4:
            raise RuntimeError("ADC序号超过0.4秒未更新，停止输出")
        if s.fault_flags or s.position_loop or s.current_loop:
            self.note_drive_fault(s)
            raise RuntimeError(f"PWM模式异常：位置环{s.position_loop}/电流环{s.current_loop}；"+self.mode_diagnostics(s))
        if self.power_active and (not s.active or s.off_mask or s.watchdog_ms != 500):
            raise RuntimeError("板端未保持直接PWM模式或驱动被保护关闭；"+self.mode_diagnostics(s))
        ia, ib = s.ia_raw*s.a_per_count, s.ib_raw*s.a_per_count
        current_limit = self.config["current_limit_A"]
        if max(ia, ib) > current_limit:
            raise RuntimeError(f"实测相电流达到本轮停止上限：A 相 {ia:.3f} A，B 相 {ib:.3f} A；"
                               f"停止阈值 {current_limit:g} A，CCR={s.ccr}")
        limit = self.config["temperature_limit_C"]
        if limit is not None and s.temperature_C >= limit:
            raise RuntimeError("板温达到本轮停止上限")
        # A position-only skip must never mask a simultaneous electrical fault.
        if position and self.positioner is not None:
            self.positioner.check()

    def wait_ack(self, command, timeout=1.2, *, query_only=False, after_sample=None):
        start = time.monotonic()
        if query_only:
            from hcanbus_fd import CanTransmitError
        last_query_error = ''
        expected = self.output_ccr() if command == 1 else (0, 0, 0, 0)
        while time.monotonic()-start < timeout:
            if self.cancel.is_set() and command != 0:
                raise InterruptedError("测量已中止")
            self.drain()
            s = self.latest
            if s and s.t >= start and s.command_seq == self.sequence:
                if command == 1:
                    self.check(s)
                advanced = (after_sample is None or
                    (0 < (s.sample_seq-after_sample.sample_seq) % (1 << 32) < (1 << 31) and
                     (s.device_ms-after_sample.device_ms) % (1 << 32) < (1 << 31)))
                if (command == 1 and after_sample is not None and s.fault_history_present
                        and after_sample.fault_history_present and s.fault_sequence != after_sample.fault_sequence):
                    raise RuntimeError("通信中断期间板端记录了新的保护动作")
                if (advanced and s.ccr == expected and s.active == (command == 1)
                        and (command == 1 or s.off_mask == 3)):
                    if s.position_loop or s.current_loop:
                        raise RuntimeError("板端位置环/电流环未关闭")
                    return s
            if time.monotonic() >= self.poll_at:
                if query_only:
                    # A new vector is still stationary here. Retry only its readback
                    # before the existing acknowledgement deadline.
                    try:
                        self.send(2, new=False)
                    except CanTransmitError as exc:
                        last_query_error = str(exc)
                        self.poll_at = time.monotonic() + .025
                else:
                    self.send(command, new=False)
            self.cancel.wait(.01) if command else time.sleep(.01)
        raise PwmAckTimeout(f"Motor {self.config['node']} 在 {timeout:g} s 内未返回匹配的 0x206 CCR 状态"
                            f"（序号 {self.sequence}）"+("；"+self.receiver.error if self.receiver.error else "")
                            + ("；"+last_query_error if last_query_error else ""))

    def window(self, seconds, collect=False, minimum_samples=0):
        start, samples = time.monotonic(), []
        if collect and self.positioner:
            self.positioner.begin_window(start)
        while (time.monotonic()-start < seconds or
               (len(samples) < minimum_samples and time.monotonic()-start < seconds+.25)):
            fresh = self.drain()
            self.check(self.latest)
            for s in fresh:
                if s.t >= start and s.command_seq == self.sequence and s.ccr == self.output_ccr():
                    self.check(s)
                    samples.append(s)
            self.poll_output()
            self.cancel.wait(.01)
        return samples

    def poll_output(self):
        if time.monotonic() >= self.heartbeat:
            self.send(1, new=False)
        elif time.monotonic() >= self.poll_at:
            self.send(2, new=False)

    def write_ccr(self, target):
        """Write one bounded CCR setpoint and require a matching readback."""
        self.phase_pair = tuple(target) if isinstance(target, (list, tuple)) else None
        self.target = self.phase_pair[0]-self.phase_pair[1] if self.phase_pair else int(target)
        self.stage = "write_ccr"
        self.send(1)
        self.wait_ack(1)

    def stage_send_zero(self):
        """Enable direct PWM with all four CCRs at zero; also arms the firmware guard."""
        self.phase_pair, self.target = None, 0
        self.stage = "enable_zero_pwm"
        self.power_active, self.shutdown_confirmed = True, False
        self.send(1)
        self.wait_ack(1)

    @staticmethod
    def _block_mean(samples, field):
        values = [float(getattr(s, field)) for s in samples]
        return st.fmean(values) if values else float("nan")

    def sample_block(self, pair, settle=None, sample=None):
        """Apply one IN1/IN2 pair and return the fresh frames of the sampling window."""
        self.write_ccr(pair)
        self.window(self.config["settle_s"] if settle is None else settle)
        self.stage = "sample"
        samples = self.window(self.config["sample_s"] if sample is None else sample, True, minimum_samples=5)
        if len(samples) < 5:
            raise RuntimeError("桥臂自检样本不足5帧，已保存原始数据")
        return samples

    def strongest_scan_diff(self):
        """Largest |IN1-IN2| this run will ever apply, so the self-test never exceeds it."""
        best = 0
        for phase in self.config["phases"]:
            for item in levels(self.config, phase):
                delta = (int(item[0])-int(item[1])) if isinstance(item, (list, tuple)) else int(item)
                best = max(best, abs(delta))
        return best

    def precheck_bridge(self):
        """Prove that a non-zero CCR difference really drives current before scanning.

        A dead bridge and a dead current-sense channel produce the same 'measured 0 A'
        symptom, so the same window also compares the raw Hall value: real current bends
        the Hall ADC, a broken ADC/decimation path leaves it untouched.
        """
        configured = int(self.config["precheck_ccr_diff"])
        diff = min(configured, self.strongest_scan_diff() or configured)
        min_a = float(self.config["precheck_min_A"])
        hall_gate = float(self.config["precheck_hall_counts"])
        phase_ccr_pairs = dict(self.config.get("phase_ccr_pairs") or {})
        verdicts, failures = [], []
        for phase in self.config["phases"]:
            self.phase = phase
            channel = "ia_A" if phase == 1 else "ib_A"
            label = "A(DRV1)" if phase == 1 else "B(DRV2)"
            zero = self.sample_block((0, 0))
            plus = self.sample_block(pair_from_diff(diff))
            minus = self.sample_block(pair_from_diff(-diff))
            i0, ip, im = (self._block_mean(b, channel) for b in (zero, plus, minus))
            sin0, cosp = self._block_mean(zero, "hall_sin"), self._block_mean(zero, "hall_cos")
            d_sin = max(abs(self._block_mean(b, "hall_sin")-sin0) for b in (plus, minus))
            d_cos = max(abs(self._block_mean(b, "hall_cos")-cosp) for b in (plus, minus))
            hall_moved = max(d_sin, d_cos) >= hall_gate
            sign_ok = (ip >= min_a and im <= -min_a)
            present = abs(ip) >= min_a or abs(im) >= min_a
            if present and sign_ok:
                verdict, detail = "ok", "正反向实测电流跟随CCR差值"
            elif present:
                verdict, detail = "one_way", "只有一个方向有实测电流，另一方向无电流"
            elif hall_moved:
                verdict, detail = "sense_only", "电流通道读0但霍尔已随CCR变化：电流存在，采样/换算链路有问题"
            else:
                verdict, detail = "dead", "正反向CCR差值都没有实测电流，霍尔也没有变化：线圈没有电流"
            entry = dict(position_index=self.position_index, phase=phase, channel=label,
                         ccr_diff=diff, min_A=min_a, zero_A=i0, plus_A=ip, minus_A=im,
                         hall_sin_zero=sin0, hall_cos_zero=cosp, hall_sin_delta=d_sin,
                         hall_cos_delta=d_cos, hall_moved=hall_moved, verdict=verdict, detail=detail,
                         ccr_pairs=phase_ccr_pairs.get(str(phase)), stage="bridge_precheck")
            self.precheck.append(entry)
            verdicts.append(f"{label} {ip:+.3f}/{im:+.3f} A → {verdict}")
            if verdict != "ok":
                failures.append(entry)
        self.phase_pair, self.target = None, 0
        self.stage = "bridge_precheck"
        self.on_status("桥臂电流自检："+"；".join(verdicts))
        if not failures:
            return
        first = failures[0]
        sample = self.latest
        text = (f"桥臂电流自检未通过：{first['channel']} 相施加 ±{first['ccr_diff']} CCR差值后实测 "
                f"{first['plus_A']:+.3f}/{first['minus_A']:+.3f} A（门限{first['min_A']:g} A），"
                f"霍尔变化 {first['hall_sin_delta']:.1f}/{first['hall_cos_delta']:.1f} counts。")
        if first["verdict"] == "sense_only":
            text += "霍尔已随CCR变化，说明线圈确有电流，问题在电流采样或换算链路。"
        elif first["verdict"] == "one_way":
            text += "只有一个方向有电流，检查对应半桥、IN引脚与驱动使能。"
        else:
            text += ("两种可能：①线圈/功率回路没有电流——检查24V电机电源、线圈插头与线束、"
                     "DRV8243的VM与DRVOFF电平、nFAULT；②电流存在但采样链路坏——用万用表/示波器测IPROPI或串入电流表确认。"
                     "确认前不要继续整轮扫描。")
        if sample is not None:
            text += (f"（驱动状态：nFAULT掩码={sample.nfault_mask}，"
                     f"FAULT_SUMMARY A/B=0x{sample.fault_summary_a:02X}/0x{sample.fault_summary_b:02X}）")
        if self.config.get("abort_on_dead_current", True):
            raise RuntimeError(text + " 自检结果已保存到 bridge_precheck.json。")
        self.warnings.append(text)

    def hold_manual(self):
        off = self.confirm_off()
        if self.positioner:
            self.positioner.hold(off)
        self.target = 0
        self.power_active, self.shutdown_confirmed = True, False
        self.send(1)
        self.wait_ack(1)
        self.manual_override = tuple(self.config["manual_ccr"])
        self.stage = "manual_ccr"
        self.send(1)
        self.wait_ack(1)
        while True:
            self.window(.2)
            s = self.latest
            self.on_status(f"直接CCR保持 {s.ccr} | A {s.ia_A:+.4f} A / B {s.ib_A:+.4f} A；点击关闭停止，原始数据持续保存")

    def sample_target_current(self, target_A):
        """Adjust the current output in small steps using fresh current feedback.

        Every write/window uses the existing ack, freshness, current, position,
        stop and firmware-watchdog guards. Never change ADC scale or use the
        requested current as the fitted/measured current.
        """
        feedback = self.config['current_feedback']
        tolerance, stability = feedback['tolerance_A'], feedback['stability_A']
        sign = 1 if target_A >= 0 else -1
        goal = abs(target_A)
        if self.cancel.is_set():raise InterruptedError('测量已中止')
        self.stage = 'current_output_readback'
        if self.power_active and self.latest is not None:
            self.drain()
            self.check(self.latest)
        # Continue the live output for a same-polarity sweep. A disabled phase,
        # new run, zero target or polarity change starts at acknowledged zero.
        # No previous point, position, motor or PWM/current curve is consulted.
        live_delta = 0
        if self.power_active and self.latest is not None and self.latest.active:
            ccr = self.latest.ccr
            live_delta = ccr[0]-ccr[1] if self.phase == 1 else ccr[3]-ccr[2]
        magnitude = abs(live_delta) if goal and live_delta*target_A > 0 else 0
        step = int(feedback['max_step_ccr'])
        previous_adjustment = 0
        deadline = time.monotonic() + feedback['timeout_s']
        measured, spread = float('nan'), float('nan')
        channel = 'ia_A' if self.phase == 1 else 'ib_A'
        label = 'A' if self.phase == 1 else 'B'
        self.current_target_A = target_A
        if live_delta * target_A < 0:
            self.write_ccr((0, 0))
            self.stage = 'current_polarity_zero'
            self.window(feedback['settle_s'])
        self.on_status(f'位置{self.position_index} {label}相：按实时回读电流逐步调节，'
                       f'目标{target_A:+.3f} A，当前CCR差值{live_delta:+d}')

        def stats(samples):
            if len(samples) < 5:raise RuntimeError('电流反馈的有效ADC样本不足5帧')
            values = [getattr(s, channel) for s in samples]
            if not all(math.isfinite(x) for x in values):raise RuntimeError('实测相电流包含无效数值')
            return st.fmean(values), st.pstdev(values)

        reason = '调整超时或未能稳定'
        for iteration in range(1, int(feedback['max_iterations'])+1):
            if self.cancel.is_set():raise InterruptedError('测量已中止')
            if time.monotonic() >= deadline:break
            delta = sign * magnitude if goal else 0
            self.write_ccr(pair_from_diff(delta) if delta else (0,0))
            self.stage = 'current_feedback_settle'
            self.window(feedback['settle_s'])
            self.stage = 'current_feedback'
            samples = self.window(feedback['sample_s'], True, minimum_samples=5)
            measured, spread = stats(samples)
            self.on_status(f'位置{self.position_index} {label}相调流：目标{target_A:+.3f} A，'
                           f'实测{measured:+.3f} A，CCR差值{self.target:+d}')
            saturated = bool(goal and magnitude == 4199 and sign*measured < goal-tolerance)
            if (abs(measured-target_A) <= tolerance or saturated) and spread <= stability:
                self.stage = 'settle'
                self.window(self.config['settle_s'])
                self.stage = 'sample'
                samples = self.window(self.config['sample_s'], True, minimum_samples=5)
                measured, spread = stats(samples)
                saturated = bool(goal and magnitude == 4199 and sign*measured < goal-tolerance)
                if ((abs(measured-target_A) <= tolerance or saturated) and spread <= stability
                        and time.monotonic() <= deadline):
                    if saturated:
                        self.on_status(f'位置{self.position_index} {label}相：PWM已到上限，目标{target_A:+.3f} A，'
                                       f'按实测{measured:+.3f} A继续采集')
                    return samples, iteration, saturated
            # A noisy window is not evidence for a larger PWM command.
            if not goal or abs(measured-target_A) <= tolerance or spread > stability:continue
            oriented = sign * measured
            adjustment = 1 if oriented < goal else -1
            if previous_adjustment and adjustment != previous_adjustment:
                if step == 1:
                    reason = '当前PWM分辨率或电流波动无法满足误差要求';break
                step = max(1, step // 2)
            # Only this point's adjustment direction/step is retained. There is
            # no current-to-PWM interpolation or estimate for the next point.
            previous_adjustment = adjustment
            magnitude = max(0, min(4199, magnitude + adjustment*step))
        raise RuntimeError(f'{label}相电流未达标：目标{target_A:+.3f} A，实测{measured:+.3f} A，'
                           f'波动标准差{spread:.3f} A，允许误差±{tolerance:g} A；{reason}；'
                           f'CCR差值{self.target:+d}，请核对功率电源及限流、接线和电流采样')

    def point(self, target, leg):
        self.step += 1
        feedback = self.config.get('current_feedback')
        extra = None
        if feedback:
            target_A = (0. if leg in ('baseline','final_zero') else
                        self.config['current_targets_A'][levels(self.config,self.phase).index(target)])
            samples, iterations, saturated = self.sample_target_current(target_A)
            extra = dict(target_A=target_A,
                         current_error_A=st.mean(s.ia_A if self.phase == 1 else s.ib_A for s in samples)-target_A,
                         current_target_reached=not saturated, current_pwm_saturated=saturated,
                         current_tolerance_A=feedback['tolerance_A'], current_feedback_iterations=iterations)
        else:
            self.write_ccr(target)
            self.stage = "settle"
            self.window(self.config["settle_s"])
            self.stage = "sample"
            samples = self.window(self.config["sample_s"], True, minimum_samples=5)
        return self._record_point(samples, leg, extra)

    def ccr_scan_point(self, delta, segment):
        self.step += 1
        self.current_target_A = None
        started = time.monotonic()
        try:
            return self._capture_ccr_scan_point(delta, segment)
        except PhasePositionDeviation as exc:
            if not self.config.get('skip_position_deviation'):
                raise
            return self._skip_position_point(delta, segment, started, exc)

    @staticmethod
    def _ccr_scan_leg(segment):
        return {'positive_out': 'increase', 'positive_return': 'decrease',
                'negative_out': 'decrease', 'negative_return': 'increase'}.get(segment, segment)

    def _ccr_scan_endpoint(self, delta, segment, measured):
        if not delta:
            return 'zero'
        if segment.endswith('_out'):
            scan = self.config['ccr_scan']
            if (scan.get('endpoint_mode') != 'pwm_limit' and measured is not None
                    and (1 if delta > 0 else -1)*measured >= scan['max_abs_current_A']):
                return 'current_limit'
            if abs(delta) == 4199:
                return 'pwm_limit'
        return ''

    def _save_skipped_points(self):
        file = self.folder/'skipped_points.json'
        temporary = file.with_suffix('.json.tmp')
        temporary.write_text(json.dumps(self.skipped_points, ensure_ascii=False, indent=2,
                                        allow_nan=False), encoding='utf8')
        temporary.replace(file)

    def _skip_position_point(self, delta, segment, started, exc):
        sample = self.latest
        expected = phase_ccr(self.phase, delta)
        confirmed = bool(sample and sample.t >= started and time.monotonic()-sample.t <= .4
                         and sample.command_seq == self.sequence and sample.ccr == expected
                         and sample.active and not sample.off_mask)
        measured = (sample.ia_A if self.phase == 1 else sample.ib_A) if confirmed else None
        reason = self._ccr_scan_endpoint(delta, segment, measured)
        row = dict(step=self.step, position_index=self.position_index, target_position_mm=self.position_target,
                   phase='A' if self.phase == 1 else 'B', leg=self._ccr_scan_leg(segment), target_ccr=delta,
                   scan_segment=segment, scan_segment_end=bool(reason), scan_endpoint_reason=reason,
                   skipped=True, skip_kind='position_deviation', skip_reason=str(exc), stage=self.stage,
                   ccr_confirmed=confirmed, observed_current_A=measured,
                   position_mm=exc.sample.value, position_anchor_mm=exc.anchor.value,
                   position_delta_mm=exc.delta_mm, position_limit_mm=exc.limit,
                   scale_reference_mm=exc.sample.reference_mm, coordinate_sign=exc.sample.coordinate_sign,
                   scale_seq=exc.sample.seq, scale_host_s=exc.sample.host_s,
                   off_confirmed=False)
        self.skipped_points.append(row)
        self._save_skipped_points()
        self.on_status(f"位置{self.position_index} {row['phase']}相 CCR差值{delta:+d}：{exc}；"
                       "跳过本档，关闭输出后继续下一档")
        off = self.confirm_off()
        self.check(off, position=False)
        row['off_confirmed'] = True
        self._save_skipped_points()
        self.positioner.finish_skipped_point(off)
        return row

    def _capture_ccr_scan_point(self, delta, segment):
        """Record a stable window at this exact CCR; never tune between samples."""
        scan = self.config['ccr_scan']
        if self.cancel.is_set():raise InterruptedError('测量已中止')
        self.stage = 'ccr_output_readback'
        if self.latest is not None:
            self.drain()
            self.check(self.latest)
        if not self.power_active:
            self.stage_send_zero()
        deadline = time.monotonic()+scan['timeout_s']
        self.write_ccr(pair_from_diff(delta) if delta else (0, 0))
        channel = 'ia_A' if self.phase == 1 else 'ib_A'
        measured = spread = float('nan')
        while time.monotonic() < deadline:
            if self.cancel.is_set():raise InterruptedError('测量已中止')
            self.stage = 'settle'
            self.window(self.config['settle_s'])
            self.stage = 'sample'
            samples = self.window(self.config['sample_s'], True, minimum_samples=5)
            if len(samples) < 5:raise RuntimeError('本点不同ADC序号样本不足5帧，已保存原始数据')
            amps = [getattr(s, channel) for s in samples]
            if not all(math.isfinite(value) for value in amps):
                raise RuntimeError('实测相电流包含无效数值')
            measured, spread = st.fmean(amps), st.pstdev(amps)
            if delta and delta*measured < -abs(delta)*scan['zero_tolerance_A']:
                raise RuntimeError('实测相电流方向与CCR差值不一致，停止逐点扫描')
            if (spread <= scan['stability_A']
                    and (delta or abs(measured) <= scan['zero_tolerance_A'])
                    and time.monotonic() <= deadline):
                break
            self.on_status(f'位置{self.position_index} {"A" if self.phase == 1 else "B"}相 '
                           f'CCR差值{delta:+d}：等待电流稳定，实测{measured:+.3f} A，'
                           f'标准差{spread:.3f} A')
        else:
            raise RuntimeError(f'CCR差值{delta:+d}采样超时：实测{measured:+.3f} A，'
                               f'标准差{spread:.3f} A；要求标准差≤{scan["stability_A"]:g} A，'
                               f'零点电流≤{scan["zero_tolerance_A"]:g} A')
        reason = self._ccr_scan_endpoint(delta, segment, measured)
        return self._record_point(samples, self._ccr_scan_leg(segment), dict(
            scan_segment=segment, scan_segment_end=bool(reason), scan_endpoint_reason=reason,
            current_pwm_saturated=reason == 'pwm_limit'))

    def _scan_phase(self):
        """Zero -> positive endpoint -> zero -> negative endpoint -> zero."""
        step = int(self.config['ccr_scan']['step_ccr'])
        self.ccr_scan_point(0, 'baseline')
        for sign, prefix in ((1, 'positive'), (-1, 'negative')):
            magnitude = 0
            while magnitude < 4199:
                magnitude = min(4199, magnitude+step)
                row = self.ccr_scan_point(sign*magnitude, prefix+'_out')
                if row['scan_segment_end']:break
            # Revisit the outgoing grid, without duplicating its turning point.
            # The last timer-limited step returns to the preceding grid point.
            for back in range(((magnitude-1)//step)*step, -1, -step):
                self.ccr_scan_point(sign*back, prefix+'_return')
        self.ccr_scan_point(0, 'final_zero')

    def _record_point(self, samples, leg, extra=None):
        if len(samples) < 5:
            raise RuntimeError("本点不同ADC序号样本不足5帧，已保存原始数据")
        amps = [s.ia_A if self.phase == 1 else s.ib_A for s in samples]
        row = dict(step=self.step, phase="A" if self.phase == 1 else "B", leg=leg,
                   target_ccr=self.target, ccr_confirmed=True,
                   ccr_pa0=samples[-1].ccr[0], ccr_pa1=samples[-1].ccr[1], ccr_pa25=samples[-1].ccr[2], ccr_pa22=samples[-1].ccr[3],
                   measured_A=st.mean(amps), current_std_A=st.pstdev(amps),
                   hall_sin=st.mean(s.hall_sin for s in samples), hall_cos=st.mean(s.hall_cos for s in samples),
                   hall_sin_std=st.pstdev(s.hall_sin for s in samples), hall_cos_std=st.pstdev(s.hall_cos for s in samples),
                   ia_A=st.mean(s.ia_A for s in samples), ib_A=st.mean(s.ib_A for s in samples),
                   ia_raw_mean=st.mean(s.ia_raw for s in samples), ib_raw_mean=st.mean(s.ib_raw for s in samples),
                   sample_count=len(samples), sample_first=samples[0].sample_seq, sample_last=samples[-1].sample_seq,
                   temperature_C=st.mean(s.temperature_C for s in samples), command_seq=self.sequence,
                   position_index=self.position_index, target_position_mm=self.position_target,
                   position_mm=None, position_std_mm=None, position_min_mm=None, position_max_mm=None,
                   position_samples=0, position_anchor_mm=None, scale_reference_mm=None, coordinate_sign=None, motor_present=False)
        if extra:
            row.update(extra)
        if self.positioner:
            row.update(self.positioner.point_metadata())
        self.rows.append(row)
        with (self.folder/"points.csv").open("a", newline="", encoding="utf-8-sig") as f:
            writer = csv.DictWriter(f, fieldnames=list(row))
            if len(self.rows) == 1:
                writer.writeheader()
            writer.writerow(row)
        self.on_point(row)
        target_text = (f"目标{row['target_A']:+.3f} A，"+('PWM上限，按实测采集；' if row['current_pwm_saturated'] else '')) if 'target_A' in row else ''
        label = {'baseline':'零点基线', 'positive_out':'正向扫描', 'positive_return':'正向回扫',
                 'negative_out':'负向扫描', 'negative_return':'负向回扫', 'final_zero':'结束零点',
                 'increase':'增扫', 'decrease':'减扫'}.get(row.get('scan_segment',leg),leg)
        self.on_status(f"位置{self.position_index} {row['phase']}相 {label} | {target_text}CCR差值{self.target:+d}，实测{row['measured_A']:+.3f} A | 已记录{len(self.rows)}点")
        # Guard: a bridge that dies mid-run (thermal/fault) looks exactly like this.
        guard = self.config.get("precheck_enabled") and abs(self.target) >= self.config["precheck_ccr_diff"]*0.5
        if guard and abs(row["measured_A"]) < self.config["precheck_min_A"]:
            self.dead_points += 1
            if self.dead_points >= 3 and self.config.get("abort_on_dead_current", True):
                raise RuntimeError(
                    f"连续{self.dead_points}个 |CCR差值|≥{self.config['precheck_ccr_diff']*0.5:.0f} 的档位实测电流小于"
                    f"{self.config['precheck_min_A']:g} A，桥臂电流已消失；本轮停止，已保存的数据在 {self.folder.name}")
        else:
            self.dead_points = 0
        return row

    def shutdown(self):
        self.stage = "stop"
        self.shutdown_confirmed = False
        try:
            self.send(0)
            self.wait_ack(0)
        finally:
            self.client.send_motor_pwr(False)
        self.shutdown_confirmed = True
        self.power_active = False

    def confirm_off(self):
        self.shutdown()
        first_seq = self.latest.sample_seq
        deadline = time.monotonic()+1.2
        while time.monotonic() < deadline:
            if self.cancel.is_set():
                raise InterruptedError("测量已中止")
            self.send(0)
            self.wait_ack(0)
            s = self.latest
            if s.sample_seq != first_seq and max(s.ia_raw, s.ib_raw)*s.a_per_count <= .05:
                return s
        raise RuntimeError("关断后实测电流未降至0.05 A以内，禁止移动")

    def write_config(self):
        document = dict(config=self.config, control="Direct 0x206 timer CCR assignments, no ampere target or host current controller; firmware position/current loops disabled; no HIC1 or SPI health-check handshake",
                        phase_mapping="Unified FOC mapping: A=DRV1 (PA0,PA1 legacy names; actual pins PB4/PB8); B=DRV2 (PA22,PA25 legacy names; actual pins PB3/PA15).",
                        pwm="Explicit IN1/IN2 list passed unchanged to original PWM function; inactive phase and OFF baseline=(0,0). Legacy delta profiles retained for old saved configurations only.",
                        alignment="Interrupt-locked snapshot of one latest injected ADC sequence plus timer CCR registers. ADC rank conversions are sequential. Host timestamp is reception, not hardware timestamp.",
                        current_sign="IPROPI magnitude signed by actual CCR difference; both unsigned ADC values retained; no Hall compensation applied to raw Sin/Cos",
                        position_bench=self.positioner.metadata() if self.positioner else None)
        if self.config.get('current_feedback'):
            document.update(control='Host measured-phase-current feedback over 0x206 CCR; firmware position/current loops disabled',
                            pwm='Incremental steps from the live same-phase/polarity CCR readback using fresh measured current; zero before polarity reversal; step reduced after overshoot; no stored PWM/current model; fixed CCR during accepted Hall sampling; OFF baseline=(0,0).')
        elif self.config.get('ccr_scan'):
            document.update(control='Direct CCR step scan over 0x206; measured current determines turnaround, not discrete current targets; firmware position/current loops disabled',
                            pwm='Record every stable CCR step, including partial step at timer limit 4199. Zero -> positive current/PWM endpoint -> zero -> negative current/PWM endpoint -> zero; return along the outgoing CCR grid. No stored PWM/current model. Fixed CCR during every Hall window; zero=(0,0).')
            if self.config['ccr_scan'].get('endpoint_mode') == 'pwm_limit':
                document.update(control='Direct CCR step scan over 0x206 to both timer limits; measured current only enforces the independent stop limit; firmware position/current loops disabled',
                                pwm='Zero -> +4199 -> zero -> -4199 -> zero, including the final partial step at 4199; return along the outgoing grid. Current boundaries are the measured endpoint currents, not preset targets. Fixed CCR during every Hall window; zero=(0,0).')
        (self.folder/"config.json").write_text(json.dumps(document, ensure_ascii=False, indent=2), encoding="utf8")

    def check_position_wait_sample(self, sample):
        self.check(sample)
        if (self.power_active or sample.active or sample.off_mask != 3
                or any(sample.ccr) or max(sample.ia_raw, sample.ib_raw)*sample.a_per_count > .05):
            raise RuntimeError('到位等待期间未保持两相关断或电流超过0.05 A，停止测量')

    def poll_position_wait(self):
        self.send(2, new=False)

    def wait_before_position_measurement(self):
        """Rest at the arrived position with both bridges OFF and live guards."""
        seconds = self.config.get('position_wait_s', 0.)
        if seconds <= 0:
            return
        self.stage = 'position_wait'
        deadline = time.monotonic() + seconds
        last_remaining = None
        while True:
            fresh = self.drain()
            for sample in fresh or [self.latest]:
                self.check_position_wait_sample(sample)
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            countdown = math.ceil(remaining)
            if countdown != last_remaining:
                self.on_status(f'位置{self.position_index}已到位，两相关断；'
                               f'等待结束再上电测量，剩余 {countdown} 秒')
                last_remaining = countdown
            # Read-only queries keep telemetry fresh. The normal sampling
            # window renews PWM ON, so it must not be used for this OFF wait.
            if time.monotonic() >= self.poll_at:
                self.poll_position_wait()
            self.cancel.wait(min(.02, remaining))
        self.confirm_off()

    def execute(self):
        # Production Workpiece.start creates the fixed category directory
        # before the worker starts; the reference standalone page creates it
        # here. Both paths are safe because Workpiece archives old contents.
        self.folder.mkdir(parents=True, exist_ok=True)
        self.state = "running"
        try:
            self.write_config()
            with (self.folder/"raw_frames.csv").open("x", newline="", encoding="utf-8-sig") as f:
                self.raw_file = f
                self.raw_writer = csv.DictWriter(f, fieldnames=list(PwmSample.__dataclass_fields__)+["stage", "step", "position_index", "target_position_mm", "ia_A", "ib_A"])
                self.raw_writer.writeheader()
                self.receiver.clear()
                self.confirm_off()
                if self.positioner:
                    self.positioner.prepare(self.folder)
                if "manual_ccr" in self.config:
                    self.hold_manual()
                for self.position_index, self.position_target in enumerate(self.config.get("positions_mm", [None]), 1):
                    if self.position_index < self.start_position_index:
                        continue
                    off = self.confirm_off()
                    if self.positioner:
                        self.stage = "move"
                        self.on_status(f"两相关断，步进移动至{self.position_target:g} mm…")
                        self.positioner.move(self.position_index, self.position_target, off)
                        self.confirm_off()
                    # Initial/restarted position starts directly. Only moves
                    # following a completed position require the OFF rest.
                    if self.position_index > self.start_position_index:
                        self.wait_before_position_measurement()
                    if self.config.get("precheck_enabled"):
                        self.on_status(f"位置{self.position_index}：桥臂电流自检（正/反CCR档，各约0.8 s）…")
                        self.stage = "bridge_precheck"
                        self.target = 0
                        self.stage_send_zero()
                        self.precheck_bridge()
                    for self.phase in self.config["phases"]:
                        self.current_target_A = None
                        if self.config.get('ccr_scan'):
                            self._scan_phase()
                        else:
                            self.stage_send_zero()
                            self.point(0, "baseline")
                            for target in levels(self.config, self.phase):
                                self.point(target, "increase")
                            if self.config["reverse"]:
                                for target in reversed(levels(self.config, self.phase)):
                                    self.point(target, "decrease")
                            self.point(0, "final_zero")
                        self.confirm_off()
                    self.on_position_complete(self.position_index,
                        [r for r in self.rows if r.get("position_index")==self.position_index])
                self.state = "completed"
                if self.rows and all(r["ia_raw_mean"] == 0 and r["ib_raw_mean"] == 0 for r in self.rows):
                    self.warnings.append("CCR档位已采集，但两相电流ADC原码全零；没有实测电流跨度，k无效")
        except InterruptedError as exc:
            self.state, self.error = "stopped", str(exc)
            self.on_status("测量已停止；正在关断PWM、停止步进并保存已采集数据…")
        except Exception as exc:
            self.state, self.error = "failed", str(exc)
            self.failure_snapshot = asdict(self.latest) if self.latest else None
            self.on_status(self.error + "；正在关断PWM、停止步进并保存已采集数据…")
        finally:
            self.raw_writer = self.raw_file = None
            try:
                self.shutdown()
            except Exception as exc:
                self.shutdown_confirmed = False
                self.stop_errors.append("PWM 关闭读回未确认："+str(exc))
                self.state = "failed"
                self.error += "；关闭读回未确认："+str(exc)+"；已停止心跳，实际关断状态待核实"
            if self.positioner:
                try:
                    self.positioner.finish()
                except Exception as exc:
                    self.stop_errors.append("步进停止失败："+str(exc))
                    self.state, self.error = "failed", self.error+"；步进停止失败："+str(exc)
            self.write_config()
            from bench_phase_hall_fit import export_fits
            from bench_phase_hall_plot import export_plots
            export_errors = []
            for export in (export_fits, export_plots):
                try:
                    export(self.folder, self.rows)
                except Exception as exc:
                    export_errors.append(str(exc))
            if export_errors:
                self.state = "failed"
                self.error += "；拟合/绘图导出失败："+"；".join(export_errors)
            (self.folder/"commands.json").write_text(json.dumps(self.commands, ensure_ascii=False, indent=2), encoding="utf8")
            if self.precheck:
                (self.folder/"bridge_precheck.json").write_text(json.dumps(
                    dict(ccr_diff=self.config.get("precheck_ccr_diff"), min_A=self.config.get("precheck_min_A"),
                         hall_counts=self.config.get("precheck_hall_counts"), results=self.precheck),
                    ensure_ascii=False, indent=2), encoding="utf8")
                bad = [r for r in self.precheck if r["verdict"] != "ok"]
                if bad and not any("桥臂" in w for w in self.warnings):
                    self.warnings.append("桥臂电流自检未通过："+bad[0]["detail"])
            (self.folder/"result.json").write_text(json.dumps(dict(state=self.state, error=self.error, points=len(self.rows),
                skipped_points=len(self.skipped_points),
                shutdown_confirmed=self.shutdown_confirmed, stop_errors=self.stop_errors,
                receiver_error=self.receiver.error, failure_snapshot=self.failure_snapshot,
                warnings=self.warnings, export_errors=export_errors, partial=self.state != "completed"), ensure_ascii=False, indent=2), encoding="utf8")


class PhaseHallPwmRun(PwmHallRun):
    """Production third-stage transport on the board's 500 ms PWM watchdog."""

    def __init__(self, *args, can_link=None, **kwargs):
        super().__init__(*args, **kwargs)
        self.can_link = can_link
        self.bus = self.client.bus
        self.recovered_wait_position = None

    def check_link(self):
        if (self.client.bus is not self.bus or self.client.motor_id != self.config['node'] or
                self.can_link is not None and (self.can_link.client is not self.client or
                self.can_link.bus is not self.bus or self.can_link.pwm_receiver is not self.receiver or
                not self.can_link.running)):
            raise RuntimeError('本次测量的电机、CAN 通道或状态接收会话已改变')

    def check_recorded_fault(self):
        if self.drive_fault:
            flags = self.drive_fault[1]['fault_flags']
            raise RuntimeError(f'板端保护 0x{flags:X}（{"、".join(pwm_fault_names(flags))}），停止本次测量')

    def check(self, sample, *, position=True):
        self.check_recorded_fault()
        super().check(sample, position=position)

    def send(self, command, new=True):
        self.check_link()
        if command == 1:
            self.check_recorded_fault()
            if self.cancel.is_set():
                raise InterruptedError('测量已中止')
            if not new and time.monotonic() >= self.heartbeat + .25:
                raise RuntimeError('已超过当前 CCR 的安全续期窗口')
        # A renewal writes CCRs once. Request its snapshot in a separate bus slot.
        return super().send(command, new, query_after_write=False)

    def wait_ack(self, command, timeout=1.2, *, after_sample=None):
        return super().wait_ack(command, min(timeout, .25) if command == 1 else timeout,
                                query_only=True, after_sample=after_sample)

    def poll_position_wait(self):
        from hcanbus_fd import CanTransmitError
        try:
            self.send(2, new=False)
        except CanTransmitError as error:
            if (self.recovered_wait_position == self.position_index or not self.shutdown_confirmed
                    or self.power_active):
                raise
            previous = self.latest
            self.check_position_wait_sample(previous)
            self.check_link()
            self.recovered_wait_position = self.position_index
            self.shutdown_confirmed = False
            self.on_status(f'位置{self.position_index}保持关断，正在原 CAN 通道复核 PWM 和电流…')
            self.bus.recover_canfd()
            if self.cancel.wait(.06):
                raise InterruptedError('测量已中止')
            # A new request sequence excludes snapshots queued before the reset.
            # Remain OFF throughout: there is no PWM watchdog to renew here.
            self.send(2)
            deadline = time.monotonic() + .30
            while time.monotonic() < deadline:
                self.check_link()
                if self.cancel.is_set():
                    raise InterruptedError('测量已中止')
                if self.positioner:
                    self.positioner.check()
                confirmed = False
                for sample in self.drain():
                    self.check_position_wait_sample(sample)
                    if (previous.fault_history_present and sample.fault_history_present
                            and sample.fault_sequence != previous.fault_sequence):
                        raise RuntimeError('到位等待通信中断期间板端记录了新的保护动作') from error
                    if (sample.command_seq == self.sequence
                            and 0 < (sample.sample_seq-previous.sample_seq) % (1 << 32) < (1 << 31)
                            and (sample.device_ms-previous.device_ms) % (1 << 32) < (1 << 31)):
                        confirmed = True
                if confirmed:
                    self.shutdown_confirmed = True
                    break
                self.cancel.wait(.01)
            else:
                raise RuntimeError(f'{error}；原通道恢复后未收到新序号的两相关断回读') from error
        self.poll_at = time.monotonic() + .10

    def poll_output(self):
        from hcanbus_fd import CanTransmitError
        now = time.monotonic()
        if now < self.poll_at or 0 < self.heartbeat-now < .02:
            return
        command = 1 if now >= self.heartbeat else 2
        previous = self.latest
        try:
            self.send(command, new=False)
        except CanTransmitError as transmit_error:
            # Verify the existing setpoint with a new read-only sequence before any
            # renewal; the board must not have reset, tripped or reached its watchdog.
            self.sequence = (self.sequence+1) & 65535
            self.poll_at = time.monotonic() + .02
            budget = min(.20, self.heartbeat + .25 - time.monotonic())
            try:
                self.wait_ack(1, budget, after_sample=previous)
                if command == 1:
                    self.cancel.wait(max(0., self.poll_at-time.monotonic()))
                    self.check(self.latest)
                    self.send(1, new=False)
            except InterruptedError:
                raise
            except Exception as exc:
                raise RuntimeError(f'{transmit_error}；当前 CCR 复核失败：{exc}') from exc

    def _shutdown_once(self):
        self.check_link()
        try:
            self.send(0)
        finally:
            self.check_link()
            self.client.send_motor_pwr(False)
        first = self.wait_ack(0)
        deadline = time.monotonic()+1.2
        while time.monotonic() < deadline:
            self.sequence = (self.sequence+1) & 65535
            sample = self.wait_ack(0, deadline-time.monotonic(), after_sample=first)
            if max(sample.ia_raw, sample.ib_raw)*sample.a_per_count <= .05:
                return sample
            first = sample
        raise RuntimeError('关断后两相实测电流未降至 0.05 A 以内')

    def shutdown(self):
        from hcanbus_fd import CanTransmitError
        self.stage, self.shutdown_confirmed = 'stop', False
        try:
            sample = self._shutdown_once()
        except (CanTransmitError, PwmAckTimeout) as first_error:
            self.on_status('电流霍尔测量正在原 CAN 通道重新确认两相关断…')
            try:
                self.check_link()
                self.bus.recover_canfd()
                time.sleep(.10)
                sample = self._shutdown_once()
            except Exception as exc:
                raise RuntimeError(f'{first_error}；原通道恢复后仍未确认两相关断：{exc}') from exc
        self.shutdown_confirmed, self.power_active = True, False
        if self.state == 'completed' and self.drive_fault:
            self.state = 'failed'
            self.error = '结束关断时板端报告'+'、'.join(pwm_fault_names(self.drive_fault[1]['fault_flags']))
        return sample

    def confirm_off(self):
        sample = self.shutdown()
        self.check_recorded_fault()
        if self.cancel.is_set():
            raise InterruptedError('测量已中止')
        if sample.fault_flags:
            raise RuntimeError('被测电机已关断，板端仍报告保护：'+self.mode_diagnostics(sample))
        return sample


def collect_current_window(history, seconds=.2, clock=time.monotonic, pause=time.sleep):
    """Only distinct received frames in this window; never re-average a UI cache."""
    start, seen, packets = clock(), set(), []
    while clock()-start < seconds:
        for sample in history():
            if sample.t < start or sample.seq in seen:
                continue
            seen.add(sample.seq)
            packet = decode_telemetry(bytes.fromhex(sample.raw_hex))
            if packet["telemetry_format"] != "TLM4" or packet["ia_amps"] is None:
                raise RuntimeError("单点电流记录需要携带A/count的TLM4遥测")
            packet.update(receive_t=sample.t, receive_host_s=sample.host_s, receive_seq=sample.seq)
            packets.append(packet)
        pause(.005)
    if len(packets) < 5:
        raise RuntimeError("本窗口新鲜TLM4帧不足5帧；不使用旧电流缓存")
    return packets
