"""Stationary A/B phase-current versus raw Hall capture, dedicated HIC1 frames.

No serial dependency. Never pairs a current UI cache with a Hall UI cache:
every row is one device snapshot of the same four-rank ADC sequence.
"""
from collections import deque
from dataclasses import asdict, dataclass
import csv
import json
import math
from pathlib import Path
import statistics as st
import struct
import threading
import time

COMMAND_ID = 0x226
TELEMETRY_BASE = 0x380
MAX_A = 2.0


def command_payload(node, command, phase, amps, sequence):
    if not 1 <= node <= 8 or command not in (0, 1, 2, 3):
        raise ValueError("须选择具体节点1..8和有效测量命令")
    if not math.isfinite(amps) or abs(amps) > MAX_A:
        raise ValueError("相电流范围为 −2..+2 A")
    if command in (1, 2) and phase not in (1, 2):
        raise ValueError("请选择A相或B相")
    if command == 1 and amps != 0:
        raise ValueError("测量模式必须从0 A启动")
    return struct.pack("<BBBBfI4s", node, command, phase, 1, amps, sequence, b"HIC1")


@dataclass(frozen=True)
class PhaseSample:
    t: float
    host_s: float
    sample_seq: int
    command_seq: int
    active: int
    phase: int
    status: int
    off_mask: int
    ia_counts: int
    ib_counts: int
    hall_sin: int
    hall_cos: int
    target_A: float
    ia_raw: int
    ib_raw: int
    temperature_C: float
    va_pwm: float
    vb_pwm: float
    a_per_count: float
    firmware_limit_A: float
    watchdog_ms: int
    raw_hex: str
    arm_diagnostic: int = 0

    @property
    def ia_A(self):
        return self.ia_counts * self.a_per_count

    @property
    def ib_A(self):
        return self.ib_counts * self.a_per_count


def decode_snapshot(data, t=None, host_s=None):
    if len(data) != 64 or data[:4] != b"HIC1" or struct.unpack_from("<I", data, 60)[0] != 1:
        raise ValueError("需要新固件的HIC1同序列遥测")
    seq, command = struct.unpack_from("<II", data, 4)
    active, phase, status, off_mask = data[12:16]
    ia, ib, sin, cos = struct.unpack_from("<iiHH", data, 16)
    target = struct.unpack_from("<f", data, 28)[0]
    ar, br = struct.unpack_from("<HH", data, 32)
    temp, va, vb, scale, limit = struct.unpack_from("<fffff", data, 36)
    watchdog = struct.unpack_from("<I", data, 56)[0]
    arm_diagnostic = watchdog if status == 6 else 0
    if status == 6:
        watchdog = 0
    if active not in (0, 1) or phase not in (0, 1, 2) or status > 6 or off_mask > 3:
        raise ValueError("HIC1状态字段无效")
    if not all(math.isfinite(x) for x in (target, temp, va, vb, scale, limit)) or not 0 < scale < .01 or not 0 < limit <= 2.001:
        raise ValueError("HIC1量程/数值无效")
    if max(sin, cos, ar, br, abs(ia), abs(ib)) > 4095:
        raise ValueError("HIC1 ADC超量程")
    return PhaseSample(time.monotonic() if t is None else t, time.time() if host_s is None else host_s,
                       seq, command, active, phase, status, off_mask, ia, ib, sin, cos, target,
                       ar, br, temp, va, vb, scale, limit, watchdog, data.hex(), arm_diagnostic)


def arm_rejection_reason(sample):
    flags = sample.arm_diagnostic
    names = ((1, "启动前两相未全部关闭"), (2, "过流保护未解除"), (4, "温度保护未解除"),
             (8, "DRV8243驱动未就绪/故障"), (16, "ARM电流必须为0 A"), (32, "驱动使能后关闭掩码未解除"))
    reasons = "、".join(text for bit,text in names if flags & bit) or "未提供拒绝原因"
    pins = ((flags >> 8)&1, (flags >> 9)&1)
    faults = ((flags >> 16)&255, (flags >> 24)&255)
    return (f"板端拒绝ARM测量使能：{reasons}；nFAULT A/B={pins[0]}/{pins[1]}（0为故障），"
            f"FAULT_SUMMARY A/B=0x{faults[0]:02X}/0x{faults[1]:02X}，启动前关闭掩码={(flags >> 10)&3}。"
            "请检查驱动功率电源、故障状态与保护；保持输出关闭，不自动清故障或强行使能")


class PhaseReceiver:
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
            sample = decode_snapshot(bytes(data))
        except ValueError as exc:
            with self.lock:
                self.error = str(exc)
            return
        with self.lock:
            # Device snapshots can be transmitted twice; never count them twice.
            if not self.samples or self.samples[-1].sample_seq != sample.sample_seq:
                self.samples.append(sample)
            self.error = ""

    def history(self):
        with self.lock:
            return list(self.samples)


def parse_temperature_limit(value):
    """None is an explicit disabled host stop threshold, saved as JSON null."""
    if value is None or str(value).strip().lower() in ("", "无上限", "不限", "none"):
        return None
    limit = float(value)
    if not math.isfinite(limit) or limit < 20:
        raise ValueError("板温停止上限须为不低于20℃的有限数值，或填写无上限/留空")
    return limit


def validate_config(c):
    for key in ("minimum_A", "maximum_A", "step_A", "settle_s", "sample_s", "ramp_A_s"):
        if not math.isfinite(c[key]):
            raise ValueError("测量参数必须为有限数值")
    if not -MAX_A <= c["minimum_A"] < c["maximum_A"] <= MAX_A:
        raise ValueError("扫描范围须在 −2..+2 A内且下限小于上限")
    if not .01 <= c["step_A"] <= 1 or not .1 <= c["settle_s"] <= 10 or not .1 <= c["sample_s"] <= 10:
        raise ValueError("步长0.01..1 A，等待/采样时间0.1..10 s")
    if not .1 <= c["ramp_A_s"] <= 2:
        raise ValueError("升降电流速率0.1..2 A/s")
    c["temperature_limit_C"] = parse_temperature_limit(c["temperature_limit_C"])
    if c["phases"] not in ((1,), (2,), (1, 2)):
        raise ValueError("请选择A相、B相或依次测量A/B")
    if c["node"] not in range(1, 9):
        raise ValueError("须选择具体节点1..8")
    points = int(math.ceil((c["maximum_A"]-c["minimum_A"])/c["step_A"]))+1
    positions = c.get("positions_mm", [None])
    if (not isinstance(positions, (list, tuple)) or not 1 <= len(positions) <= 100
            or any(x is not None and not math.isfinite(x) for x in positions)
            or (c.get("motor_present") and any(x is None for x in positions))):
        raise ValueError("位置列表须包含1..100个有限位置")
    if len(set(positions)) != len(positions):
        raise ValueError("位置列表不能重复")
    if len(positions) > 1 and not c.get("motor_present"):
        raise ValueError("多位置测量须启用带动子台架模式")
    if c.get("motor_present"):
        for key in ("arrival_mm", "position_stability_mm", "position_speed_mm_s", "point_timeout_s"):
            if not math.isfinite(c[key]) or c[key] <= 0:
                raise ValueError("位置容差、稳定范围、速度和超时须为有限正数")
        if not 0 < c["position_stability_mm"] <= .1 or not 0 < c["arrival_mm"] <= .3:
            raise ValueError("动子偏移上限须≤0.1 mm，到位容差须≤0.3 mm")
        if any(not 5 <= c[k] <= 10000 for k in ("position_accel", "position_decel")):
            raise ValueError("步进加减速度须为5..10000 rps²")
        limit = c.get("force_limit_N")
        if limit is not None and (not math.isfinite(limit) or limit <= 0):
            raise ValueError("受力停止上限须为有限正数")
    duration = len(positions)*len(c["phases"])*(points*(2 if c["reverse"] else 1)*(c["settle_s"]+c["sample_s"])
                   + (2*max(abs(c["minimum_A"]), abs(c["maximum_A"]))+2*(c["maximum_A"]-c["minimum_A"]))/c["ramp_A_s"]+2*(c["settle_s"]+c["sample_s"]))
    if duration > 1800:
        raise ValueError("本轮预计采集超过30分钟，请增大步长或缩短窗口")


def levels(c):
    n = int(math.floor((c["maximum_A"]-c["minimum_A"])/c["step_A"]+1e-8))
    points = [round(c["minimum_A"]+i*c["step_A"], 8) for i in range(n+1)]
    if abs(points[-1]-c["maximum_A"]) > 1e-7:
        points.append(c["maximum_A"])
    return points


class PhaseHallRun:
    def __init__(self, client, receiver, config, folder, cancel=None, on_point=lambda _: None, on_status=lambda _: None, positioner=None):
        validate_config(config)
        if config.get("motor_present") and positioner is None:
            raise ValueError("带动子测量必须连接步进台架与磁栅位置监测")
        self.positioner = positioner
        self.position_index, self.position_target = 1, None
        self.client, self.receiver, self.config = client, receiver, config
        self.folder = Path(folder)
        self.cancel = cancel or threading.Event()
        self.on_point, self.on_status = on_point, on_status
        self.rows = []
        self.state, self.error = "idle", ""
        self.power_active = False
        self.shutdown_confirmed = False
        self.sequence = int(time.time_ns() & 0x7FFFFFFF)
        self.target, self.phase = 0., 1
        self.last_key = None
        self.heartbeat = 0.
        self.latest = None
        self.raw_writer = self.raw_file = None
        self.step = 0
        self.stage = "probe"
        self.commands = []
        self.ack_failures = []

    def send(self, command, phase=0, amps=0, new_sequence=True):
        if new_sequence:
            self.sequence = (self.sequence+1) & 0xFFFFFFFF
        if command in (1, 2) and self.positioner is not None:
            self.positioner.check()
        payload = command_payload(self.config["node"], command, phase, amps, self.sequence)
        record = dict(host_s=time.time(), t=time.monotonic(), stage=self.stage, command=command,
                      phase=phase, target_A=amps, command_seq=self.sequence, request_hex=payload.hex(), status="attempted")
        self.commands.append(record)
        try:
            self.client._send(COMMAND_ID, payload)
        except Exception as exc:
            record.update(status="unconfirmed", error=str(exc))
            raise
        record["status"] = "sent"
        self.heartbeat = time.monotonic()+.10

    def drain(self):
        fresh = []
        for sample in self.receiver.history():
            key = (sample.t, sample.sample_seq)
            if self.last_key is not None and key <= self.last_key:
                continue
            self.last_key = key
            self.latest = sample
            fresh.append(sample)
            if self.raw_writer:
                row = asdict(sample)
                row.update(stage=self.stage, step=self.step, ia_A=sample.ia_A, ib_A=sample.ib_A,
                           position_index=self.position_index, target_position_mm=self.position_target)
                self.raw_writer.writerow(row)
                self.raw_file.flush()
        return fresh

    def wait_ack(self, command, active, timeout=1.2):
        start = time.monotonic()
        while time.monotonic()-start < timeout:
            if self.cancel.is_set() and command != 3:
                raise InterruptedError("测量已中止")
            if command in (1, 2) and self.positioner is not None:
                self.positioner.check()
            self.drain()
            s = self.latest
            if s and s.t >= start and s.command_seq == self.sequence and command == 1 and s.status == 6 and not s.active:
                detail = arm_rejection_reason(s)
                self.ack_failures.append(dict(command=command, expected_sequence=self.sequence,
                                             error=detail, received=asdict(s)))
                raise RuntimeError(detail)
            if s and s.t >= start and s.command_seq == self.sequence and s.active == active:
                expected_target = self.target if command == 2 else 0.
                if active and (s.phase != self.phase or abs(s.target_A-expected_target) > 1e-5):
                    time.sleep(.01)
                    continue
                if active and (s.status != 1 or s.off_mask != 0):
                    raise RuntimeError(f"板端未进入测量模式：状态{s.status}，关闭掩码{s.off_mask}")
                if not active and s.off_mask != 3:
                    time.sleep(.01)
                    continue
                return s
            if time.monotonic() >= self.heartbeat:
                self.send(command, self.phase if command in (1, 2) else 0,
                          self.target if command == 2 else 0., new_sequence=False)
            time.sleep(.01)
        if self.latest is None:
            detail = "未收到有效HIC1回应；请检查节点、CAN FD与固件版本"
            if self.receiver.error:
                detail += "；解码错误："+self.receiver.error
        else:
            s = self.latest
            detail = (f"已收到HIC1，但{'ARM测量使能' if command == 1 else '命令'+str(command)}未匹配："
                      f"期望序号{self.sequence}/active={active}，收到序号{s.command_seq}/active={s.active}/"
                      f"phase={s.phase}/status={s.status}/off_mask={s.off_mask}，帧龄{time.monotonic()-s.t:.3f}s")
            if command == 1 and not s.active:
                detail += "；板端未进入测量模式，请核对驱动功率电源和故障状态。旧版固件可能静默拒绝ARM，需新版诊断固件报告具体原因"
        self.ack_failures.append(dict(command=command, expected_sequence=self.sequence, error=detail,
                                     received=asdict(self.latest) if self.latest else None))
        raise RuntimeError(detail)

    def check(self, s):
        if self.positioner is not None:
            self.positioner.check()
        if not s or time.monotonic()-s.t > .4:
            raise RuntimeError("HIC1遥测过期，停止施加电流")
        if s.active != 1 or s.status != 1 or s.off_mask:
            raise RuntimeError(f"板端测量已停止：状态{s.status}，关闭掩码{s.off_mask}")
        limit = self.config["temperature_limit_C"]
        if limit is not None and s.temperature_C >= limit:
            raise RuntimeError("采集温度达到本轮停止上限")
        current_limit = float(self.config.get("current_limit_A", 2.25))
        if max(s.ia_raw, s.ib_raw)*s.a_per_count > current_limit:
            raise RuntimeError(f"实测相电流超过{current_limit:g} A，停止测量")

    def window(self, seconds, collect=False):
        start = time.monotonic()
        samples = []
        if collect and self.positioner is not None:
            self.positioner.begin_window(start)
        while time.monotonic()-start < seconds:
            if self.cancel.is_set():
                raise InterruptedError("测量已中止")
            fresh = self.drain()
            self.check(self.latest)
            for s in fresh:
                if s.t >= start and s.command_seq == self.sequence and s.phase == self.phase and abs(s.target_A-self.target) < 1e-5:
                    self.check(s)
                    samples.append(s)
            if time.monotonic() >= self.heartbeat:
                self.send(2, self.phase, self.target, new_sequence=False)
            self.cancel.wait(.01)
        return samples

    def set_target(self, target):
        self.target = float(target)
        self.send(2, self.phase, self.target)
        self.wait_ack(2, 1)

    def ramp(self, target):
        self.stage = "ramp"
        while abs(target-self.target) > 1e-6:
            increment = self.config["ramp_A_s"]*.1
            self.set_target(self.target+max(-increment, min(increment, target-self.target)))
            self.window(.1)

    def point(self, target, leg):
        self.ramp(target)
        self.step += 1
        self.stage = "settle"
        self.window(self.config["settle_s"])
        self.stage = "sample"
        samples = self.window(self.config["sample_s"], True)
        if len(samples) < 5:
            raise RuntimeError("本点新鲜同序列样本不足5帧，已保存原始数据")
        current = [s.ia_A if self.phase == 1 else s.ib_A for s in samples]
        row = dict(step=self.step, phase="A" if self.phase == 1 else "B", leg=leg,
                   target_A=target, measured_A=st.mean(current), current_std_A=st.pstdev(current),
                   hall_sin=st.mean(s.hall_cos for s in samples), hall_cos=st.mean(s.hall_sin for s in samples),
                   hall_sin_std=st.pstdev(s.hall_cos for s in samples), hall_cos_std=st.pstdev(s.hall_sin for s in samples),
                   ia_A=st.mean(s.ia_A for s in samples), ib_A=st.mean(s.ib_A for s in samples),
                   ia_raw_mean=st.mean(s.ia_raw for s in samples), ib_raw_mean=st.mean(s.ib_raw for s in samples),
                   sample_count=len(samples), sample_first=samples[0].sample_seq, sample_last=samples[-1].sample_seq,
                   temperature_C=st.mean(s.temperature_C for s in samples),
                   command_seq=self.sequence, target_reached=abs(st.mean(current)-target) <= .05)
        row.update(position_index=self.position_index, target_position_mm=self.position_target,
                   position_mm=None, position_std_mm=None, position_min_mm=None, position_max_mm=None,
                   position_samples=0, position_anchor_mm=None, scale_reference_mm=None,
                   coordinate_sign=None, motor_present=False)
        if self.positioner is not None:
            row.update(self.positioner.point_metadata())
        self.rows.append(row)
        with (self.folder/"points.csv").open("a", newline="", encoding="utf-8-sig") as f:
            writer = csv.DictWriter(f, fieldnames=list(row))
            if len(self.rows) == 1:
                writer.writeheader()
            writer.writerow(row)
        self.on_point(row)
        note = " | 未到设定，按实测值记录" if not row["target_reached"] else ""
        self.on_status(f"{row['phase']}相 {leg} | 设定{target:+.2f} A，实测{row['measured_A']:+.3f} A | 已记录{len(self.rows)}点"+note)

    def shutdown(self):
        self.stage = "stop"
        if not self.power_active:
            self.client.send_motor_pwr(False)
            self.shutdown_confirmed = True
            return
        self.send(3)
        try:
            self.wait_ack(3, 0)
            self.shutdown_confirmed = True
            self.power_active = False
        finally:
            # The old all-driver OFF remains an independent final stop path.
            self.client.send_motor_pwr(False)

    def confirm_off(self):
        """Explicit HIC1 OFF and measured current decay precede every move."""
        self.stage = "confirm_off"
        self.send(3)
        self.wait_ack(3, 0)
        self.power_active = False
        self.shutdown_confirmed = True
        deadline = time.monotonic()+1.2
        while time.monotonic() < deadline:
            if self.cancel.is_set():
                raise InterruptedError("测量已中止")
            self.drain()
            s = self.latest
            if (s and time.monotonic()-s.t <= .4 and not s.active and s.off_mask == 3
                    and max(s.ia_raw, s.ib_raw)*s.a_per_count <= .05):
                return s
            if time.monotonic() >= self.heartbeat:
                self.send(3, new_sequence=False)
            self.cancel.wait(.01)
        raise RuntimeError("两相关闭后实测电流未降至0.05 A以内，禁止换位置")

    def write_config(self):
        (self.folder/"config.json").write_text(json.dumps(dict(config=self.config,
            alignment="One HIC1 frame = one four-rank injected ADC sequence; rank conversions are sequential, not simultaneous hardware channels.",
            current_sign="IPROPI magnitude, signed by bridge PWM polarity; retain unsigned raw ADC too.",
            compensation="No current-to-Hall correction applied; raw Hall ADC retained.",
            position_bench=self.positioner.metadata() if self.positioner else None), ensure_ascii=False, indent=2), encoding="utf8")

    def execute(self):
        self.folder.mkdir(parents=True, exist_ok=False)
        self.state = "running"
        try:
            self.write_config()
            with (self.folder/"raw_frames.csv").open("x", newline="", encoding="utf-8-sig") as f:
                self.raw_file = f
                fields = list(PhaseSample.__dataclass_fields__)+["stage", "step", "ia_A", "ib_A", "position_index", "target_position_mm"]
                self.raw_writer = csv.DictWriter(f, fieldnames=fields)
                self.raw_writer.writeheader()
                self.receiver.clear()
                self.client.send_motor_pwr(False)
                self.send(0)
                self.wait_ack(0, 0)  # Older firmware fails here, before enabling/moving.
                if self.cancel.is_set():
                    raise InterruptedError("测量已中止")
                if self.positioner is not None:
                    self.confirm_off()
                    self.positioner.prepare(self.folder)
                    self.write_config()
                for self.position_index, self.position_target in enumerate(self.config.get("positions_mm", [None]), 1):
                    if self.cancel.is_set():
                        raise InterruptedError("测量已中止")
                    if self.positioner is not None:
                        off = self.confirm_off()
                        self.on_status(f"位置{self.position_index}：关断已确认，移动至{self.position_target:g} mm…")
                        self.stage = "move"
                        actual = self.positioner.move(self.position_index, self.position_target, off)
                        self.confirm_off()
                        self.on_status(f"位置{self.position_index}：磁栅停稳{actual:.5f} mm，开始扫描相电流")
                    self.phase, self.target = self.config["phases"][0], 0.
                    self.stage = "arm"
                    self.power_active = True  # A sent ARM is potentially energized.
                    self.shutdown_confirmed = False
                    self.send(1, self.phase, 0.)
                    self.wait_ack(1, 1)
                    for self.phase in self.config["phases"]:
                        self.set_target(0.)
                        self.point(0., "baseline")
                        for target in levels(self.config):
                            self.point(target, "increase")
                        if self.config["reverse"]:
                            for target in reversed(levels(self.config)[:-1]):
                                self.point(target, "decrease")
                        self.point(0., "final_zero")
                    self.shutdown()  # No energized transfer to the next position.
                self.state = "completed"
        except InterruptedError as exc:
            self.state, self.error = "stopped", str(exc)
        except Exception as exc:
            self.state, self.error = ("stopped" if self.cancel.is_set() else "failed"), str(exc)
        finally:
            self.raw_writer = self.raw_file = None
            try:
                self.shutdown()
            except Exception as exc:
                self.state = "failed"
                self.error += ("；" if self.error else "")+"关闭未确认："+str(exc)+"；已停止心跳，板端500 ms超时关断"
            if self.positioner is not None:
                try:
                    self.positioner.finish()
                    self.write_config()
                except Exception as exc:
                    self.state = "failed"
                    self.error += ("；" if self.error else "")+"台架停止/留档失败："+str(exc)
            from bench_phase_hall_fit import export_fits
            from bench_phase_hall_plot import export_plots
            plot_error, fit_error, fits = "", "", []
            try:
                fits = export_fits(self.folder, self.rows)
            except Exception as exc:
                fit_error = str(exc)
            try:
                export_plots(self.folder, self.rows)
            except Exception as exc:
                plot_error = str(exc)
            (self.folder/"commands.json").write_text(json.dumps(self.commands, ensure_ascii=False, indent=2), encoding="utf8")
            (self.folder/"result.json").write_text(json.dumps(dict(state=self.state, error=self.error,
                ack_failures=self.ack_failures, receiver_error=self.receiver.error,
                points=len(self.rows), positions_completed=len({r["position_index"] for r in self.rows if r["leg"] == "final_zero" and r["phase"] == ("A" if self.config["phases"][-1] == 1 else "B")}),
                shutdown_confirmed=self.shutdown_confirmed, plot_error=plot_error, fit_error=fit_error,
                valid_fits=sum(r["valid"] for r in fits), fits_from_partial_run=self.state != "completed"),
                ensure_ascii=False, indent=2), encoding="utf8")
