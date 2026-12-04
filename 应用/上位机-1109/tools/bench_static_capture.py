"""Stop-and-sample acquisition with independent CAN and RS485 timestamps."""
from __future__ import annotations

from dataclasses import asdict, dataclass
import csv
import json
import math
from pathlib import Path
import statistics
import threading
import time
from bench_stepper import wait_stopped


@dataclass(frozen=True)
class HallSample:
    t: float
    host_s: float
    sin_raw: int
    cos_raw: int
    hall_mm: float
    raw_hex: str
    seq: int = 0
    telemetry_format: str = ""
    hall_angle_rad: float | None = None
    hall_zero_angle_rad: float | None = None
    iq_meas: float | None = None
    iq_ref: float | None = None
    ia_counts: int | None = None
    ib_counts: int | None = None


def plan_points(start, end, step):
    if not all(math.isfinite(x) for x in (start, end, step)) or step <= 0:
        raise ValueError("起止位置须为有限数，步长须大于 0")
    if abs(end-start) < 1e-12:
        return [start]
    count = math.floor(abs(end-start)/step)
    if count > 10000:
        raise ValueError("单次标定最多 10001 个点，请增大步长")
    sign = 1 if end > start else -1
    points = [start+sign*i*step for i in range(count+1)]
    if abs(points[-1]-end) > 1e-9:
        points.append(end)
    else:
        points[-1] = end
    if len(points) > 10001:
        raise ValueError("单次标定最多 10001 个点，请增大步长")
    return points


POINT_FIELDS = ("点序号", "目标位置mm", "时间", "采样开始host_s", "采样结束host_s",
    "编码器计数值", "编码器位置mm", "编码器位置标准差mm", "编码器位移范围mm",
    "霍尔Sin", "霍尔Cos", "霍尔Sin标准差", "霍尔Cos标准差", "霍尔位置mm",
    "力原始值", "力原始单位", "力N", "力标准差N", "步进实际位置pulse",
    "步进目标位置pulse", "步进实际速度rps", "驱动器故障", "驱动器状态",
    "霍尔样本数", "磁栅样本数", "力样本数", "步进样本数",
    "磁栅平均采样host_s", "霍尔平均采样host_s", "力平均采样host_s",
    "磁栅与霍尔平均时间差ms", "到位误差mm", "磁栅绝对读数mm", "磁栅参考读数mm")


def stationary_motion_ok(motors, grace_s=.8, max_speed_rps=.1, max_position_delta=2):
    """Allow a brief low-speed closed-loop correction in a static window."""
    motors = list(motors or [])
    if not motors:
        return False
    if any(m.alarm or m.state != 2 or not math.isfinite(m.speed_rps) for m in motors):
        return False
    moving = [m for m in motors if abs(m.speed_rps) > .01]
    if not moving:
        return True
    if max(abs(m.speed_rps) for m in moving) > max_speed_rps:
        return False
    if max(m.position for m in motors) - min(m.position for m in motors) > max_position_delta:
        return False
    timestamps = [m.t for m in moving if math.isfinite(m.t)]
    return not timestamps or max(timestamps) - min(timestamps) <= grace_s


def summarize(target, index, start, end, halls, scales, forces, motors, tolerance, stability,
              motion_grace_s=.8):
    if len(halls) < 5 or len(scales) < 2 or len(forces) < 2 or not motors:
        raise RuntimeError(f"新鲜样本不足：霍尔{len(halls)}、磁栅{len(scales)}、力{len(forces)}、步进{len(motors)}；请增加每点采样时长")
    if not stationary_motion_ok(motors, grace_s=motion_grace_s):
        raise RuntimeError("采样窗口内步进未停止或存在故障")
    x = [s.value for s in scales]
    if max(x)-min(x) > stability or any(abs(v-target) > tolerance for v in x):
        raise RuntimeError("采样窗口内磁栅位置未稳定或未到位")
    if len({s.unit_code for s in forces}) != 1:
        raise RuntimeError("采样窗口内力单位变化")
    if len({s.reference_mm for s in scales}) != 1:
        raise RuntimeError("采样窗口内磁栅相对零点变化")
    mean = statistics.fmean
    std = statistics.pstdev
    hs = mean(s.host_s for s in halls)
    ss = mean(s.host_s for s in scales)
    return dict(zip(POINT_FIELDS, (
        index, target, time.strftime("%Y-%m-%d %H:%M:%S", time.localtime((start+end)/2)), start, end,
        mean(s.raw for s in scales), mean(x), std(x), max(x)-min(x),
        mean(s.sin_raw for s in halls), mean(s.cos_raw for s in halls),
        std(s.sin_raw for s in halls), std(s.cos_raw for s in halls), mean(s.hall_mm for s in halls),
        mean(s.raw for s in forces), forces[0].unit, mean(s.value for s in forces), std(s.value for s in forces),
        mean(s.position for s in motors), motors[-1].target, mean(s.speed_rps for s in motors),
        motors[-1].alarm, motors[-1].state, len(halls), len(scales), len(forces), len(motors),
        ss, hs, mean(s.host_s for s in forces), (ss-hs)*1000, mean(x)-target,
        mean(s.absolute_mm if s.absolute_mm is not None else s.value for s in scales), scales[0].reference_mm)))


class Stopped(Exception):
    pass


class StaticCapture:
    def __init__(self, service, hall_history, can_check, release_dut, mechanics, config, folder, log=lambda _: None):
        self.service, self.hall_history, self.can_check = service, hall_history, can_check
        self.release_dut, self.mechanics, self.config = release_dut, mechanics, dict(config)
        self.folder, self.log = Path(folder), log
        self.cancel = threading.Event()
        self.rows = []
        self.state = "idle"
        self.error = ""
        self.files, self.writers = {}, {}
        self.last_seq = {}
        self.last_hall_t = None
        self.error_baseline = service.error_totals()
        self._motion_since = None
        self.motion_grace_s = float(self.config.get("stationary_motion_grace_s", .8))

    def request_stop(self):
        self.cancel.set()
        return self.service.stop_motion()

    def _guard_data(self):
        return self.service._guard_check()

    def check(self):
        if self.cancel.is_set():
            raise Stopped("用户停止")
        self.can_check()
        data = self._guard_data()
        for role, count in self.service.error_totals().items():
            if count > self.error_baseline.get(role, 0):
                raise RuntimeError(f"{role} 在本轮出现通信错误，请检查后重采")
        halls = self.hall_history()
        if not halls or time.monotonic()-halls[-1].t > self.config["stale_s"]:
            raise RuntimeError("CAN 霍尔数据缺失或过期")
        return data

    def _row(self, name, data, fields=None):
        if name not in self.files:
            f = open(self.folder/(name+".csv"), "x", encoding="utf-8-sig", newline="")
            self.files[name] = f
            self.writers[name] = csv.DictWriter(f, fieldnames=fields or list(data))
            self.writers[name].writeheader()
        self.writers[name].writerow(data)
        self.files[name].flush()

    def drain_raw(self):
        for role in ("scale", "force", "stepper"):
            for sample in self.service.readings_since(role, self.last_seq.get(role)):
                self.last_seq[role] = sample.seq
                self._row("raw_"+role, asdict(sample))
        for sample in self.hall_history():
            if self.last_hall_t is None or sample.t > self.last_hall_t:
                self._row("raw_hall", asdict(sample))
                self.last_hall_t = sample.t

    def wait(self, seconds, target=None):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            data = self.check()
            if target is not None:
                m = data["stepper"]
                deviation = abs(data["scale"].value-target)
                if m.alarm or m.state != 2 or not math.isfinite(deviation) or deviation > self.config["arrival_mm"] + 1e-9:
                    raise RuntimeError(f"停稳/采样窗口内运动或到位状态发生变化：步进状态 {m.state}，"
                                       f"速度 {m.speed_rps:.5f} rps；磁栅实测 {data['scale'].value:.6f} mm，"
                                       f"目标 {target:.6f} mm，容差 ±{self.config['arrival_mm']:.3f} mm")
                if abs(m.speed_rps) > .01:
                    now = time.monotonic()
                    if self._motion_since is None:
                        self._motion_since = now
                    elif now - self._motion_since > self.motion_grace_s:
                        raise RuntimeError(f"停稳/采样窗口内运动或到位状态发生变化：步进状态 {m.state}，"
                                           f"速度 {m.speed_rps:.5f} rps；磁栅实测 {data['scale'].value:.6f} mm，"
                                           f"目标 {target:.6f} mm，容差 ±{self.config['arrival_mm']:.3f} mm")
                else:
                    self._motion_since = None
            self.drain_raw()
            self.cancel.wait(min(.01, max(0, deadline-time.monotonic())))

    def arrive(self, target):
        if self.config.get('allow_arrival_correction', False):
            from bench_travel import ManualMove
            return ManualMove.arrive(self, target)
        c = self.config
        deadline = time.monotonic()+c["point_timeout_s"]
        while True:
            data = self.check()
            motor = data["stepper"]
            if motor.state == 2 and abs(motor.speed_rps) <= .01 and abs(data["scale"].value-target) <= c["arrival_mm"]:
                return
            if motor.state != 2:
                raise RuntimeError("开始下一点前步进驱动器仍在运动")
            before = motor.seq
            delta = abs(target-data["scale"].value)
            self.log(f"移动至 {target:.6f} mm，磁栅当前 {data['scale'].value:.6f} mm")
            self.service.move_to(target, self.mechanics)
            # Wait for NEW feedback after the ACK, not a previous cached 'stopped' state.
            launched_at = time.monotonic()
            stopped_at = None
            while True:
                data = self.check()
                motor = data["stepper"]
                if motor.seq > before and motor.t > launched_at + .1 and motor.state == 2 and abs(motor.speed_rps) <= .01:
                    if stopped_at is None:
                        stopped_at = motor.t
                else:
                    stopped_at = None
                # The magnetic sample must be newer than the stopped feedback.
                if stopped_at is not None and data["scale"].t > stopped_at:
                    if abs(data["scale"].value-target) <= c["arrival_mm"]:
                        return
                    raise RuntimeError(f"步进已停止但磁栅未到位：目标 {target:.6f}，实测 {data['scale'].value:.6f} mm；请核对导程、方向与机械连接")
                if time.monotonic() >= deadline:
                    raise RuntimeError(f"到位超时（本次距离约 {delta:.6f} mm）")
                self.drain_raw()
                self.cancel.wait(.01)

    def sample_current(self, target, index):
        self.wait(self.config["settle_s"], target)
        start_mono, start_host = time.monotonic(), time.time()
        self.wait(self.config["sample_s"], target)
        end_mono, end_host = time.monotonic(), time.time()
        halls = [s for s in self.hall_history() if start_mono <= s.t <= end_mono]
        window = lambda role: [s for s in self.service.readings_since(role, None) if start_mono <= s.t <= end_mono]
        row = summarize(target, index, start_host, end_host, halls, window("scale"), window("force"), window("stepper"),
                        self.config["arrival_mm"], self.config["stability_mm"], self.motion_grace_s)
        self.rows.append(row)
        self._row("static_points", row, POINT_FIELDS)
        self.log(f"已采点 {index}：磁栅 {row['编码器位置mm']:.6f} mm | Sin {row['霍尔Sin']:.2f} | Cos {row['霍尔Cos']:.2f} | 力 {row['力N']:.4f} N")

    def execute(self, targets, move=True):
        self.folder.mkdir(parents=True, exist_ok=False)
        self.state = "running"
        metadata = dict(config=self.config, mechanics=asdict(self.mechanics), bus=self.service.metadata(),
                        sampling="independent COM polling, sequential within each COM; stationary-window statistics; CAN Hall raw ADC",
                        force_tare="software offset in bus.force_zero; original transmitter values preserved")
        self.last_hall_t = self.hall_history()[-1].t if self.hall_history() else None
        for role, s in self.service.snapshot()[0].items():
            self.last_seq[role] = s.seq
        (self.folder/"config.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
        stop_future = None
        try:
            self.check()
            if move:
                self.release_dut()
                self.wait(.1)
            for i, target in enumerate(targets, 1):
                if move:
                    self.arrive(target)
                self.sample_current(target, i)
            self.state = "completed"
        except Stopped as exc:
            self.state, self.error = "stopped", str(exc)
        except Exception as exc:
            self.state, self.error = "failed", str(exc)
        finally:
            try:
                stop_future = self.service.stop_motion()
                stop_future.result(2)
                wait_stopped(self.service)
            except Exception as exc:
                self.service.stop_unconfirmed = True
                self.error += ("；" if self.error else "") + "步进停止未确认：" + str(exc)
                self.state = "failed"
            try:
                self.drain_raw()
            except Exception as exc:
                self.state = "failed"
                self.error += ("；" if self.error else "") + "原始数据写入失败：" + str(exc)
            finally:
                for f in self.files.values():
                    f.close()
            (self.folder/"commands.json").write_text(json.dumps(self.service.command_log, ensure_ascii=False, indent=2), encoding="utf-8")
            (self.folder/"result.json").write_text(json.dumps(dict(state=self.state, error=self.error, points=len(self.rows)),
                ensure_ascii=False, indent=2), encoding="utf-8")
        return self.rows
