"""Raw CAN Hall logging and host-clock Hall/BS2T alignment.

CAN has no device sampling timestamp. Its receive timestamp is paired with
the midpoint of BS2T request/response, with no extrapolation. This is an
estimate on the host clock, not simultaneous hardware-triggered sampling.
"""
from collections import deque
from dataclasses import asdict
import csv
import json
import math
from bench_telemetry import decode_telemetry, require_hall
import time

from bench_static_capture import HallSample, Stopped
from bench_force_sweep import ForceSweep, bracket, validate_sweep_config
from bench_stepper import wait_stopped
from bench_travel import ManualMove


def require_hall_origin(scale, config):
    """Resolve BS2T coordinates without moving or silently changing the zero."""
    if scale.reference_mm is None or scale.coordinate_sign not in (-1, 1):
        raise RuntimeError("尚未建立磁栅相对零点")
    if not math.isfinite(scale.value) or not math.isfinite(scale.reference_mm):
        raise RuntimeError("磁栅位置 / 零点无效")
    expected = config.get("scale_reference_mm")
    if expected is not None and (scale.reference_mm, scale.coordinate_sign) != (expected, config["coordinate_sign"]):
        raise RuntimeError("磁栅零点或坐标方向已改变，请重新核对本次终点")
    if abs(scale.value-config["start_mm"]) > config["arrival_mm"]:
        raise RuntimeError(f"磁栅当前相对位置 {scale.value:.6f} mm，不在本次起点 {config['start_mm']:.6f} mm；"
                           "不会自动回旧零点。请人工移到起点，或停稳后重新设置当前位置为相对零点，并核对终点")
    return dict(scale_reference_mm=scale.reference_mm, coordinate_sign=scale.coordinate_sign,
                absolute_start_mm=scale.reference_mm+config["start_mm"]*scale.coordinate_sign,
                absolute_end_mm=scale.reference_mm+config["end_mm"]*scale.coordinate_sign,
                confirmed_start_mm=scale.value)


def sample_key(sample):
    return sample.t, sample.seq


class HallReceiver:
    """Called by the existing selected-node CAN receive path, never polls CAN."""
    def __init__(self, app):
        self.app = app
        self.seq = 0
        self.last_rx = None
        self.payload_len = 0
        self.error = "尚未收到选定节点遥测；请检查 Motor ID、CAN FD 和控制板供电"

    def reset(self):
        with self.app.hall_lock:
            self.app.halls.clear()
            self.last_rx = None
            self.payload_len = 0
            self.error = "尚未收到选定节点遥测；请检查 Motor ID、CAN FD 和控制板供电"

    def note_telem(self, data):
        # Stamp before decoding/GUI processing. Keep ADC even if Hall position
        # is unavailable before homing; position feedback comes from BS2T.
        t, host = time.monotonic(), time.time()
        with self.app.hall_lock:
            self.last_rx, self.payload_len = t, len(data)
            try:
                p = require_hall(decode_telemetry(data))
            except ValueError as exc:
                self.error = str(exc)
                return
            self.seq += 1
            self.app.halls.append(HallSample(
                t, host, p["hall_sin_raw"], p["hall_cos_raw"], p["pos_act"], data.hex(), self.seq,
                telemetry_format=p["telemetry_format"], hall_angle_rad=p["hall_angle_rad"],
                hall_zero_angle_rad=p["hall_zero_angle_rad"], iq_meas=p["iq_meas"], iq_ref=p["iq_ref"],
                ia_counts=p["ia_counts"], ib_counts=p["ib_counts"]))
            self.error = ""

    def require(self, stale_s=1.):
        with self.app.hall_lock:
            if self.last_rx is None or time.monotonic()-self.last_rx > stale_s:
                raise RuntimeError("选定 Motor ID 的 CAN 遥测缺失 / 过期；检查控制板与霍尔供电、节点及 CAN FD")
            if self.error:
                raise RuntimeError(self.error)
            if not self.app.halls or time.monotonic()-self.app.halls[-1].t > stale_s:
                raise RuntimeError("原始霍尔数据缺失 / 过期")

    def status(self):
        try:
            self.require()
        except RuntimeError as exc:
            return str(exc)
        with self.app.hall_lock:
            s = self.app.halls[-1]
            return f"Sin {s.sin_raw}   Cos {s.cos_raw}\n{s.telemetry_format} | {self.payload_len}B | 接收时刻 {s.host_s:.3f}"


FREE_FIELDS = ("时间s", "霍尔Sin", "霍尔Cos", "CAN接收host_s", "CAN接收mono_s", "帧序号", "原始CAN数据hex",
               "telemetry_format", "hall_angle_rad", "hall_zero_angle_rad", "reported_position_mm",
               "iq_meas", "iq_ref", "ia_counts", "ib_counts", "motor_id", "motor_size")


def record_free(path, history, check, stop, on_status=lambda _: None, start_t=None, metadata=None):
    """Exactly one row per newly received frame; never repeat a UI snapshot."""
    metadata = metadata or {}
    start = time.monotonic() if start_t is None else start_t
    last_key = (start, -1)
    n = 0
    last_ui = start
    with open(path, "w", newline="", encoding="utf-8-sig") as handle:
        writer = csv.writer(handle)
        writer.writerow(FREE_FIELDS)
        while True:
            stopping = stop.is_set()
            cutoff = time.monotonic() if stopping else None
            if not stopping:
                check()
            samples = history()
            if samples and sample_key(samples[0]) > last_key and last_key[0] > start:
                raise RuntimeError("霍尔接收缓冲溢出；已保存部分数据，请降低遥测速率")
            for s in samples:
                if sample_key(s) <= last_key:
                    continue
                if cutoff is not None and s.t > cutoff:
                    continue
                writer.writerow((s.t-start, s.sin_raw, s.cos_raw, s.host_s, s.t, s.seq, s.raw_hex,
                                 s.telemetry_format, s.hall_angle_rad, s.hall_zero_angle_rad, s.hall_mm,
                                 s.iq_meas, s.iq_ref, s.ia_counts, s.ib_counts,
                                 metadata.get("motor_id"), metadata.get("motor_size")))
                last_key = sample_key(s)
                n += 1
            if stopping:
                break
            now = time.monotonic()
            if now-last_ui >= .2:
                handle.flush()
                on_status(f"驱动未使能，逐帧记录 {n} 点（Sin / Cos 原始 ADC）")
                last_ui = now
            stop.wait(.01)
    return n


FIELDS = ("cycle", "direction", "phase", "hall_seq", "host_s", "hall_t", "time_s", "motor_id",
          "hall_sin_raw", "hall_cos_raw", "can_payload_hex", "position_mm", "absolute_position_mm",
          "reference_mm", "coordinate_sign", "stroke_mm", "scale_velocity_mm_s", "motor_speed_rps",
          "scale_left_seq", "scale_right_seq", "scale_left_t", "scale_right_t", "scale_left_raw",
          "scale_right_raw", "scale_left_position_mm", "scale_right_position_mm", "scale_left_tx_s",
          "scale_left_rx_s", "scale_right_tx_s", "scale_right_rx_s", "scale_gap_ms", "scale_left_dt_ms",
          "scale_right_dt_ms", "interpolation_fraction", "motor_gap_ms", "valid_pair", "cruise", "pair_error",
          "telemetry_format", "hall_angle_rad", "hall_zero_angle_rad", "reported_position_mm",
          "iq_meas", "iq_ref", "ia_counts", "ib_counts", "motor_size")


def pair_hall(hall, scales, motors, segment, c, mechanics, start_t):
    row = dict.fromkeys(FIELDS)
    row.update(cycle=segment["cycle"] if segment else 0, direction=segment["direction"] if segment else "idle",
               phase="nonuniform" if segment else "idle", hall_seq=hall.seq, host_s=hall.host_s,
               hall_t=hall.t, time_s=hall.t-start_t, motor_id=c["can_motor_id"], hall_sin_raw=hall.sin_raw,
               hall_cos_raw=hall.cos_raw, can_payload_hex=hall.raw_hex, valid_pair=False, cruise=False, pair_error="",
               telemetry_format=hall.telemetry_format, hall_angle_rad=hall.hall_angle_rad,
               hall_zero_angle_rad=hall.hall_zero_angle_rad, reported_position_mm=hall.hall_mm,
               iq_meas=hall.iq_meas, iq_ref=hall.iq_ref, ia_counts=hall.ia_counts, ib_counts=hall.ib_counts,
               motor_size=c.get("motor_size"))
    sign = 1 if c["end_mm"] > c["start_mm"] else -1
    try:
        a, b, u = bracket(scales, hall.t, c["pair_gap_s"])
        if (a.reference_mm, a.coordinate_sign) != (b.reference_mm, b.coordinate_sign):
            raise ValueError("磁栅零点或坐标方向改变，不能跨参考点配对")
        p = a.value+(b.value-a.value)*u
        absolute_a = a.absolute_mm if a.absolute_mm is not None else a.value
        absolute_b = b.absolute_mm if b.absolute_mm is not None else b.value
        velocity = (b.value-a.value)/(b.t-a.t) if b.t > a.t else None
        row.update(position_mm=p, absolute_position_mm=absolute_a+(absolute_b-absolute_a)*u,
                   reference_mm=a.reference_mm, coordinate_sign=a.coordinate_sign, stroke_mm=(p-c["start_mm"])*sign,
                   scale_velocity_mm_s=velocity, scale_left_seq=a.seq, scale_right_seq=b.seq,
                   scale_left_t=a.t, scale_right_t=b.t, scale_left_raw=a.raw, scale_right_raw=b.raw,
                   scale_left_position_mm=a.value, scale_right_position_mm=b.value,
                   scale_left_tx_s=a.request_host_s, scale_left_rx_s=a.receive_host_s,
                   scale_right_tx_s=b.request_host_s, scale_right_rx_s=b.receive_host_s,
                   scale_gap_ms=(b.t-a.t)*1000, scale_left_dt_ms=(hall.t-a.t)*1000,
                   scale_right_dt_ms=(b.t-hall.t)*1000, interpolation_fraction=u, valid_pair=True)
    except ValueError as exc:
        row.update(phase="unpaired", pair_error=str(exc))
        return row
    try:
        ma, mb, u = bracket(motors, hall.t, c["pair_gap_s"])
        row.update(motor_speed_rps=ma.speed_rps+(mb.speed_rps-ma.speed_rps)*u, motor_gap_ms=(mb.t-ma.t)*1000)
        if segment:
            travel_sign = sign*(1 if segment["direction"] == "outbound" else -1)
            expected = travel_sign*mechanics.direction*c["actual_speed_mm_s"]/mechanics.mm_per_rev
            cruise = (ma.state == mb.state == 3 and not ma.alarm and not mb.alarm
                      and abs(ma.speed_rps-expected) <= abs(expected)*c["speed_tolerance"]
                      and abs(mb.speed_rps-expected) <= abs(expected)*c["speed_tolerance"]
                      and velocity is not None and velocity*travel_sign > 0)
            row.update(cruise=cruise, phase="cruise" if cruise else "nonuniform")
    except ValueError:
        if segment:
            row["phase"] = "speed_unknown"
    return row


class HallSweep(ForceSweep):
    """Reuse finite-motion guards; record Hall/scale instead of force pairs."""
    def __init__(self, service, mechanics, config, folder, history, can_check, release_dut,
                 log=lambda _: None, on_progress=lambda _: None):
        super().__init__(service, mechanics, config, folder, log)
        self.hall_history, self.can_check, self.release_dut = history, can_check, release_dut
        self.pending_hall = deque()
        self.last_key = None
        self.start_t = None
        self.on_progress = on_progress
        self.next_progress = 0.

    def check(self):
        data = super().check()
        expected = self.config.get("scale_reference_mm")
        scale = data["scale"]
        if expected is not None and (scale.reference_mm, scale.coordinate_sign) != (expected, self.config["coordinate_sign"]):
            raise RuntimeError("往返过程中磁栅零点 / 方向改变，停止采集")
        self.can_check()
        halls = self.hall_history()
        if not halls or time.monotonic()-halls[-1].t > self.config["stale_s"]:
            raise RuntimeError("CAN 原始霍尔缺失 / 过期")
        return data

    def arrive(self, target):
        # Use the proven BS2T stable-window and exact-pulse verification path
        # used by manual travel moves. Never close a position loop on Hall mm.
        return ManualMove.arrive(self, target)

    def drain_raw(self, final=False):
        for role, buffer in (("scale", self.scale_buffer), ("stepper", self.motor_buffer)):
            for s in self.service.readings_since(role, self.last_seq.get(role)):
                if self.last_seq.get(role) is not None and s.seq != self.last_seq[role]+1:
                    raise RuntimeError(f"{role} 接收缓冲溢出；已保存部分数据")
                self.last_seq[role] = s.seq
                buffer.append(s)
                self._row("raw_"+role, asdict(s))
        halls = self.hall_history()
        for s in halls:
            if sample_key(s) <= self.last_key:
                continue
            if self.last_key[1] > 0 and s.seq > 0 and s.seq != self.last_key[1]+1:
                raise RuntimeError("霍尔接收缓冲溢出；已保存部分数据")
            self.last_key = sample_key(s)
            self.pending_hall.append(s)
        while self.pending_hall:
            h = self.pending_hall[0]
            ready = (self.scale_buffer and self.scale_buffer[-1].t >= h.t and
                     ((self.motor_buffer and self.motor_buffer[-1].t >= h.t) or
                      time.monotonic()-h.t >= self.config["pair_gap_s"]))
            if not ready and not final and time.monotonic()-h.t < self.config["pair_gap_s"]:
                break
            self.pending_hall.popleft()
            row = pair_hall(h, list(self.scale_buffer), list(self.motor_buffer), self.segment_at(h.t),
                            self.config, self.mechanics, self.start_t)
            self.rows.append(row)
            self._row("hall_scale_samples", row, FIELDS)
            for buffer in (self.scale_buffer, self.motor_buffer):
                while len(buffer) > 2 and buffer[1].t < h.t-self.config["pair_gap_s"]:
                    buffer.popleft()
        if time.monotonic() >= self.next_progress:
            self.on_progress((len(self.rows), sum(r["valid_pair"] for r in self.rows)))
            self.next_progress = time.monotonic()+.3

    def execute(self):
        c = self.config
        _, c["actual_speed_mm_s"] = validate_sweep_config(c, self.mechanics)
        self.folder.mkdir(parents=True, exist_ok=False)
        self.state = "running"
        self.start_t = time.monotonic()
        self.last_key = (self.start_t, -1)
        initial = self.service.snapshot()[0]
        for role, s in initial.items():
            self.last_seq[role] = s.seq
        if "scale" in initial:
            self.scale_buffer.append(initial["scale"])
        if "stepper" in initial:
            self.motor_buffer.append(initial["stepper"])
        metadata = dict(config=c, mechanics=asdict(self.mechanics), bus=self.service.metadata(),
                        start_mono_s=self.start_t, start_host_s=time.time(),
                        alignment="CAN host receive monotonic timestamp; BS2T request/response midpoint; bracketing interpolation only; no hardware synchronisation or internal delay compensation",
                        raw_hall="unmodified ADC; one row per received selected-node frame; TLM2/TLM3 uint16 at 44/46, legacy32 at 24/26",
                        reported_position="firmware position feedback; may include Hall-Iq compensation; use BS2T position_mm as independent reference",
                        hall_angles="TLM3 atan2 Hall angle and unwrapped zero in rad; missing fields remain empty",
                        phases="idle / cruise / nonuniform / speed_unknown / unpaired",
                        power_off="operator confirms physical power-stage disconnection; retain MCU, CAN and Hall supply")
        (self.folder/"config.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf8")
        # Create the main CSV even if acquisition is aborted before the first frame.
        handle = open(self.folder/"hall_scale_samples.csv", "x", newline="", encoding="utf-8-sig")
        self.files["hall_scale_samples"] = handle
        self.writers["hall_scale_samples"] = csv.DictWriter(handle, fieldnames=FIELDS)
        self.writers["hall_scale_samples"].writeheader()
        handle.flush()
        try:
            c.update(require_hall_origin(self.check()["scale"], c))
            self.release_dut()
            self.wait(.1)
            # Start was explicitly checked at the magnetic zero. No hidden
            # positioning leg to a stale zero before the requested round trip.
            require_hall_origin(self.check()["scale"], c)
            self.wait(c["dwell_s"], c["start_mm"])
            for cycle in range(1, c["cycles"]+1):
                for direction, target in (("outbound", c["end_mm"]), ("return", c["start_mm"])):
                    self.check()
                    segment = dict(cycle=cycle, direction=direction, target_mm=target,
                                   start_t=time.monotonic(), end_t=None)
                    self.segments.append(segment)
                    self.log(f"霍尔往返 {cycle}/{c['cycles']} · {direction} → {target:g} mm")
                    try:
                        self.arrive(target)
                    finally:
                        segment["end_t"] = time.monotonic()
                    self.wait(c["dwell_s"], target)
            self.state = "completed"
        except Stopped as exc:
            self.state, self.error = "stopped", str(exc)
        except Exception as exc:
            self.state, self.error = "failed", str(exc)
        finally:
            # Queue the stepper stop immediately, independently of CAN OFF.
            stop_future, stop_request_error = None, ""
            try:
                stop_future = self.service.stop_motion()
            except Exception as exc:
                stop_request_error = str(exc)
            try:
                self.release_dut()
            except Exception as exc:
                self.state = "failed"
                self.error += ("；" if self.error else "")+"被测电机关闭指令发送失败："+str(exc)
            try:
                if stop_future is None:
                    raise RuntimeError("步进停止请求未提交："+stop_request_error)
                stop_future.result(2)
                stopped = wait_stopped(self.service, allow_disabled=True)
                if stopped.state == 1:
                    self.log(f"步进已脱机停稳（故障 {stopped.alarm} / 0x{stopped.alarm:04X} 保留）；未自动清警或重新使能")
            except Exception as exc:
                self.service.stop_unconfirmed = True
                self.state = "failed"
                self.error += ("；" if self.error else "")+"步进停止未确认："+str(exc)
            try:
                self.drain_raw(final=True)
            except Exception as exc:
                self.state = "failed"
                self.error += ("；" if self.error else "")+"数据保存失败："+str(exc)
            finally:
                for f in self.files.values():
                    f.close()
            valid_counts = {d: sum(r["valid_pair"] and r["direction"] == d for r in self.rows)
                            for d in ("outbound", "return")}
            if self.state == "completed" and any(n < 2 for n in valid_counts.values()):
                self.state, self.error = "failed", "去程或回程有效霍尔—磁栅样本不足；检查采样率与对齐间隔"
            cruise_counts = {d: sum(r["cruise"] and r["direction"] == d for r in self.rows) for d in valid_counts}
            warnings = []
            if self.state == "completed" and any(n < 2 for n in cruise_counts.values()):
                warnings.append("去程或回程可确认的匀速样本不足；加减速、换向与速度未知数据已保留")
                self.log(warnings[-1])
            for name, content in (("segments", self.segments), ("commands", self.service.command_log),
                                  ("result", dict(state=self.state, error=self.error, samples=len(self.rows),
                                                  valid_samples=valid_counts, cruise_samples=cruise_counts,
                                                  invalid_pairs=sum(not r["valid_pair"] for r in self.rows), warnings=warnings))):
                (self.folder/(name+".json")).write_text(json.dumps(content, ensure_ascii=False, indent=2), encoding="utf8")
        return self.rows
