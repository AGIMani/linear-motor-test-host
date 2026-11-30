"""One operator-requested move, current setting or stationary force window at a time."""
from bench_dut_safety import disable_dut
from dataclasses import asdict
import json
import math
import statistics
import struct
import time

from bench_static_capture import Stopped, stationary_motion_ok
from bench_stepper import wait_stopped
from bench_rs485 import force_before_zero
from bench_travel import ManualMove, stable_scale
from bench_telemetry import decode_telemetry

A_PER_COUNT = 0.001374  # User/App/Inc/app_current_sample.h


class TransientStepperSpeedWindow(RuntimeError):
    """Discard this window; a caller may wait for rest and acquire a new one."""


def isolated_stepper_speed_spike(motors):
    """Only an isolated speed report with unchanged stopped position is retryable."""
    if len(motors) < 3:
        return False
    if any(m.alarm or m.state != 2 or not math.isfinite(m.speed_rps)
           or not math.isfinite(m.position) for m in motors):
        return False
    if len({m.target for m in motors}) != 1:
        return False
    if max(m.position for m in motors) - min(m.position for m in motors) > 2:
        return False
    moving = [m for m in motors if abs(m.speed_rps) > .01]
    return len(moving) == 1 and abs(moving[0].speed_rps) > .1


def validate_config(config, mechanics, moving=False):
    mechanics.validate()
    if moving:mechanics.check_position(config["end_mm"])
    for key in ("sample_s", "arrival_mm", "stability_mm", "point_timeout_s", "a_per_count"):
        if not math.isfinite(config[key]) or config[key] <= 0:
            raise ValueError("采样时间、容差、稳定范围、超时和电流换算须为有限正数")
    if not math.isfinite(config["settle_s"]) or config["settle_s"] < 0:
        raise ValueError("停稳时间须为有限非负数")
    if moving:return mechanics.speed(config["speed_mm_s"])


def iq_counts(amps, a_per_count):
    if not math.isfinite(amps) or not math.isfinite(a_per_count) or a_per_count <= 0:
        raise ValueError("Iq 和电流换算须为有限数，换算须大于 0")
    counts = amps/a_per_count
    if abs(counts) > 3000:
        raise ValueError("所填 Iq 超过固件默认 ±3000 counts 限幅；请减小电流")
    return counts


def current_sample(sample, a_per_count):
    packet = decode_telemetry(bytes.fromhex(sample.raw_hex))
    return packet["iq_meas"]*a_per_count, packet["iq_ref"]


def hall_summary(halls, a_per_count, required=False):
    """Summarize original ADC, never substitute a corrected/reconstructed value."""
    fields = ("hall_sin_raw", "hall_cos_raw", "hall_sin_std", "hall_cos_std",
              "ia_counts", "ib_counts", "ia_measured_A", "ib_measured_A", "ia_std_A", "ib_std_A",
              "reported_position_mm", "reported_position_std_mm", "hall_zero_angle_rad",
              "mcu_temperature_c", "telemetry_format")
    result = dict.fromkeys(fields, "")
    result.update(hall_samples=0, hall_note="")
    packets, invalid = [], 0
    for sample in halls:
        try:
            packet = decode_telemetry(bytes.fromhex(sample.raw_hex))
            if not packet["hall_valid"]:raise ValueError("缺少原始霍尔")
            packets.append(packet)
        except (ValueError, TypeError, struct.error):
            invalid += 1
    if len(packets) < 5 or invalid:
        note = f"新鲜有效霍尔样本 {len(packets)} 帧、无效 {invalid} 帧；至少需要 5 帧且窗口内全部有效"
        if required:raise RuntimeError(note)
        result["hall_note"] = note
        return result
    if len({p["telemetry_format"] for p in packets}) != 1:
        raise RuntimeError("采样窗口内 CAN 遥测格式改变")
    zeros = [p["hall_zero_angle_rad"] for p in packets if p["hall_zero_angle_rad"] is not None]
    if zeros and max(zeros)-min(zeros) > 1e-6:
        raise RuntimeError("采样窗口内板端霍尔零位改变")
    mean, std = statistics.fmean, statistics.pstdev
    for field, key in (("hall_sin_raw", "hall_sin_raw"), ("hall_cos_raw", "hall_cos_raw"),
                       ("ia_counts", "ia_counts"), ("ib_counts", "ib_counts"),
                       ("reported_position_mm", "pos_act"), ("mcu_temperature_c", "mcu_temperature_c")):
        result[field] = mean(p[key] for p in packets)
    for field, key in (("hall_sin_std", "hall_sin_raw"), ("hall_cos_std", "hall_cos_raw"),
                       ("reported_position_std_mm", "pos_act")):
        result[field] = std(p[key] for p in packets)
    for phase in ("ia", "ib"):
        result[phase+"_measured_A"] = result[phase+"_counts"]*a_per_count
        result[phase+"_std_A"] = std(p[phase+"_counts"]*a_per_count for p in packets)
    result.update(hall_samples=len(packets), telemetry_format=packets[0]["telemetry_format"],
                  hall_zero_angle_rad=mean(zeros) if zeros else "")
    return result


def compare_hall_baseline(row, baseline, tolerance):
    fields = ("baseline_hall_sin_raw", "baseline_hall_cos_raw", "hall_sin_change_counts",
              "hall_cos_change_counts", "magnetic_position_change_mm", "reported_position_change_mm",
              "hall_baseline_folder")
    result = dict.fromkeys(fields, "")
    result["hall_baseline_note"] = "" if row["phase"] == "baseline" or not row["hall_samples"] else "未找到同位置的有效 0 A 霍尔基线"
    if not baseline or not row["hall_samples"] or not baseline.get("hall_samples"):return result
    if baseline.get("iq_reference_matches") is not True:return result
    if (baseline["reference_mm"], baseline["coordinate_sign"], baseline["can_motor_id"]) != (
            row["reference_mm"], row["coordinate_sign"], row["can_motor_id"]):return result
    if abs(baseline["position_mm"]-row["position_mm"]) > tolerance:return result
    if baseline["telemetry_format"] != row["telemetry_format"]:return result
    result.update(baseline_hall_sin_raw=baseline["hall_sin_raw"], baseline_hall_cos_raw=baseline["hall_cos_raw"],
                  hall_sin_change_counts=row["hall_sin_raw"]-baseline["hall_sin_raw"],
                  hall_cos_change_counts=row["hall_cos_raw"]-baseline["hall_cos_raw"],
                  magnetic_position_change_mm=row["position_mm"]-baseline["position_mm"],
                  hall_baseline_folder=baseline["folder"], hall_baseline_note="")
    zero, base_zero = row["hall_zero_angle_rad"], baseline["hall_zero_angle_rad"]
    if zero != "" and base_zero != "" and abs(zero-base_zero) <= 1e-6:
        result["reported_position_change_mm"] = row["reported_position_mm"]-baseline["reported_position_mm"]
    else:
        result["hall_baseline_note"] = "霍尔零位未知或改变；原始 Sin/Cos 差保留，板端位置差留空"
    return result


class RatedThrust(ManualMove):
    def __init__(self, service, mechanics, config, folder, client=None, hall_history=lambda:[],
                 can_check=lambda:None, log=lambda _:None, on_row=lambda _:None, on_status=lambda _:None):
        super().__init__(service, mechanics, config, folder, log)
        self.client, self.hall_history, self.can_check = client, hall_history, can_check
        self.on_row, self.on_status = on_row, on_status
        self.coordinate_frame = (service.position_reference_mm, service.position_axis_sign)
        self.can_commands = []
        self.target_mm = None
        self.power_active = False
        self.iq_A = 0.
        self.require_hall_data = False

    def check(self):
        data = super().check()
        if self.require_hall_data:
            self.can_check()
            halls = self.hall_history()
            if not halls or time.monotonic()-halls[-1].t > 1.:
                raise RuntimeError("CAN 原始霍尔数据缺失 / 过期；未记录霍尔测点")
        if (data["scale"].reference_mm, data["scale"].coordinate_sign) != self.coordinate_frame:
            raise RuntimeError("测量期间磁栅零点 / 坐标方向改变")
        if not all(math.isfinite(data[r].value) for r in ("scale", "force")):
            raise RuntimeError("磁栅 / 力数据不是有限数")
        if self.target_mm is not None:
            m = data["stepper"]
            if m.state != 2 or abs(m.speed_rps) > .01 or abs(data["scale"].value-self.target_mm) > self.config["arrival_mm"]:
                raise RuntimeError("施加电流 / 测力期间台架未保持在已确认位置")
        return data

    def send(self, name, *args):
        entry = dict(host_s=time.time(), command=name, arguments=args, state="attempted")
        self.can_commands.append(entry)
        try:
            getattr(self.client, name)(*args)
            entry["state"] = "sent"
        except Exception as exc:
            entry.update(state="unconfirmed", error=str(exc));raise

    def shutdown_dut(self):
        if self.client is None:
            if self.power_active:raise RuntimeError("被测电机可能仍上电，但没有可用的 CAN 客户端")
            return
        errors = []
        for name, args in (("send_motor_pwr", (False, 3)), ("send_iq_direct", (False, 0.))):
            try:self.send(name, *args)
            except Exception as exc:errors.append(str(exc))
        if errors:raise RuntimeError("关闭被测电机指令未确认："+"；".join(errors))
        self.power_active = False
        self.iq_A = 0.

    def release_for_baseline(self):
        if self.client is None:
            if not self.config.get("physical_power_off_confirmed"):
                raise RuntimeError("无 CAN 时请物理断开被测电机功率电源并勾选确认")
            return
        disable_dut(self.client, send=self.send)
        self.power_active = False
        self.iq_A = 0.

    def telemetry(self, halls, expected_A):
        values, notes = [], []
        for h in halls:
            try:values.append(current_sample(h, self.config["a_per_count"]))
            except (ValueError, TypeError, struct.error):notes.append("遥测布局 / 数值无效")
        if not values:
            return dict(iq_measured_A="", iq_std_A="", can_samples=0,
                        iq_reference_matches="", telemetry_note="未收到有效 CAN 遥测；实测电流未知")
        expected_counts = expected_A/self.config["a_per_count"]
        direct_error = max(abs(ref-expected_counts) for _,ref in values)
        reverse_error = max(abs(ref+expected_counts) for _,ref in values)
        match_direct = direct_error <= .5
        match_reversed = abs(expected_counts) > .5 and reverse_error <= .5
        match = match_direct or match_reversed
        if match_reversed:
            notes.append("IqRef 幅值与设定一致但符号相反；按实测有符号电流继续记录")
        elif not match:
            notes.append("IqRef 回读幅值与设定不符；力值已保留，请核对电流")
        return dict(iq_measured_A=statistics.fmean(v for v,_ in values),
                    iq_std_A=statistics.pstdev(v for v,_ in values), can_samples=len(values),
                    iq_reference_matches=match, telemetry_note="；".join(sorted(set(notes))))

    def sample_force(self, phase, baseline=None):
        self.wait(self.config["settle_s"], self.target_mm)
        start, start_host = time.monotonic(), time.time()
        self.wait(self.config["sample_s"], self.target_mm)
        end, end_host = time.monotonic(), time.time()
        self.check()
        window = {r:[s for s in self.service.readings_since(r, None)
                     if start <= s.t <= end and s.request_host_s >= start_host
                     and s.receive_host_s <= end_host] for r in ("scale", "force", "stepper")}
        scales, forces, motors = (window[r] for r in ("scale", "force", "stepper"))
        if len(scales) < 3 or len(forces) < 2 or not motors:
            raise RuntimeError(f"新鲜 RS485 样本不足：磁栅{len(scales)}、力{len(forces)}、步进{len(motors)}；请增加采样时间")
        overlapping = [m for m in self.service.readings_since("stepper", None)
                       if m.request_host_s <= end_host and m.receive_host_s >= start_host]
        motion_grace_s = float(self.config.get("stationary_motion_grace_s", .8))
        x = [s.value for s in scales]
        if any((s.reference_mm,s.coordinate_sign) != self.coordinate_frame for s in scales):
            raise RuntimeError("采样窗口内零点改变")
        if not all(math.isfinite(v) for v in x+[s.value for s in forces]+[s.raw for s in forces]):
            raise RuntimeError("采样窗口包含非有限数")
        if max(x)-min(x) > self.config["stability_mm"] or any(abs(v-self.target_mm) > self.config["arrival_mm"] for v in x):
            raise RuntimeError("测力时磁栅未保持静止")
        if len({s.unit_code for s in forces}) != 1:raise RuntimeError("测力窗口内力单位改变")
        limit = self.config.get("force_limit_N")
        if limit is not None and any(abs(force_before_zero(s)) > limit for s in forces):raise RuntimeError("采样窗口内受力超限")
        if (any(m.target != motors[0].target for m in overlapping)
                or not stationary_motion_ok(overlapping, grace_s=motion_grace_s)):
            # Do not accept the suspect force/current window. Only permit a
            # retry after the magnetic frame, stability and load checks passed.
            if isolated_stepper_speed_spike(overlapping):
                peak = max(overlapping, key=lambda m: abs(m.speed_rps)).speed_rps
                raise TransientStepperSpeedWindow(
                    f"测力窗口出现单帧步进速度 {peak:+.3f} rps，位置稳定；本窗口已丢弃")
            raise RuntimeError("测力窗口内步进运动 / 故障 / 位置改变")
        mean, std = statistics.fmean, statistics.pstdev
        row = dict(phase=phase, iq_set_A=self.iq_A, iq_command_counts=self.iq_A/self.config["a_per_count"],
                   measurement="hall" if self.require_hall_data else "force",
                   target_mm=self.target_mm, position_mm=mean(x), scale_range_mm=max(x)-min(x),
                   reference_mm=self.coordinate_frame[0], coordinate_sign=self.coordinate_frame[1],
                   force_N=mean(s.value for s in forces), force_std_N=std(s.value for s in forces),
                   force_min_N=min(s.value for s in forces), force_max_N=max(s.value for s in forces),
                   force_raw=mean(s.raw for s in forces), force_unit=forces[0].unit,
                   sample_start_host_s=start_host, sample_end_host_s=end_host,
                   scale_samples=len(scales), force_samples=len(forces), motor_samples=len(motors),
                   motor_position_pulse=mean(m.position for m in motors), motor_target_pulse=motors[-1].target,
                   can_motor_id=self.client.motor_id if self.client else "",
                   baseline_force_N="", force_difference_N="", baseline_folder="", folder=str(self.folder))
        halls = [s for s in self.hall_history() if start <= s.t <= end]
        row.update(self.telemetry(halls, self.iq_A))
        row.update(hall_summary(halls, self.config["a_per_count"], self.require_hall_data))
        row.update(compare_hall_baseline(row, baseline, self.config["arrival_mm"]))
        if baseline and (baseline["reference_mm"], baseline["coordinate_sign"]) == self.coordinate_frame and abs(baseline["position_mm"]-row["position_mm"]) <= self.config["arrival_mm"]:
            row.update(baseline_force_N=baseline["force_N"], force_difference_N=row["force_N"]-baseline["force_N"],
                       baseline_folder=baseline["folder"])
        self._row("rated_thrust_points", row)
        self.rows.append(row);self.on_row(row)

    def execute(self, action, iq_A=0., baseline=None):
        if action not in ("move", "baseline", "apply", "force", "hall", "off"):raise ValueError("未知手动操作")
        self.require_hall_data = action == "hall"
        self.folder.mkdir(parents=True, exist_ok=False)
        self.state = "running"
        try:
            validate_config(self.config, self.mechanics, moving=action=="move")
            self.last_seq = {r:s.seq for r,s in self.service.snapshot()[0].items()}
            halls = self.hall_history();self.last_hall_t = halls[-1].t if halls else None
            self.check()
            if action == "off":self.shutdown_dut()
            elif action == "move":
                self.release_for_baseline()
                self.on_status("关闭被测电机驱动；只移动至所填相对终点…")
                self.arrive(self.config["end_mm"])
            elif action == "baseline":
                self.release_for_baseline()
                self.iq_A = 0.
                self.target_mm = stable_scale(self.service, check=self.check, drain=self.drain_raw).value
                self.on_status("原地记录 0 A 基线平均力…")
                self.sample_force("baseline")
            elif action == "apply":
                counts = iq_counts(iq_A, self.config["a_per_count"])
                if self.client is None:raise RuntimeError("施加 Iq 需要连接 CAN 并选择具体 Motor ID")
                self.can_check()
                self.target_mm = stable_scale(self.service, check=self.check, drain=self.drain_raw).value
                self.check()
                self.iq_A = iq_A
                # Mark before transmission: a lost reply does not imply no current.
                self.power_active = True
                self.send("send_sine_ref", False, 0, 0, 0)
                self.send("send_grav_comp", False)
                self.send("send_iq_direct", True, counts)
                self.send("send_motor_pwr", True, 3)
                self.on_status(f"已发送 Iq = {iq_A:g} A；请手动记录当前力 / 两路霍尔，或关闭驱动")
            elif action == "force":
                if not self.power_active:raise RuntimeError("请先点击“施加 Iq”")
                self.check()
                self.on_status("原地记录已施加 Iq 下的平均力…")
                self.sample_force("powered", baseline)
            elif action == "hall":
                if self.client is None:raise RuntimeError("记录两路霍尔需要 CAN 和具体 Motor ID")
                if self.target_mm is None:
                    self.target_mm = stable_scale(self.service, check=self.check, drain=self.drain_raw).value
                self.on_status("原地记录原始 Sin / Cos、A/B 相实测电流及参考数据…")
                self.sample_force("baseline" if self.iq_A == 0. else "powered", baseline)
            self.check()
            self.state = "completed"
        except Stopped as exc:self.state, self.error = "stopped", str(exc)
        except Exception as exc:self.state, self.error = "failed", str(exc)
        finally:
            if self.state != "completed":
                try:self.shutdown_dut()
                except Exception as exc:self.error += "；"+str(exc)
            for cleanup in (self._stop_stepper, self.drain_raw):
                try:cleanup()
                except Exception as exc:
                    self.state = "failed";self.error += ("；" if self.error else "")+str(exc)
            if self.state != "completed" and self.power_active:
                try:self.shutdown_dut()
                except Exception as exc:self.error += "；"+str(exc)
            for f in self.files.values():f.close()
            metadata = dict(action=action, config=self.config, mechanics=asdict(self.mechanics),
                            bus=self.service.metadata(), iq_set_A=self.iq_A,
                            requested_iq_A=iq_A if action=="apply" else None,
                            current_source="operator Iq setpoint; signed measured IA/IB from CAN; telemetry required for hall action", baseline=baseline,
                            hall_values="raw ADC before compensation; no reconstructed ADC",
                            hall_comparison="raw Sin/Cos difference from same-position 0 A baseline; scale/position/force are references",
                            force_tare="software offset in bus.force_zero; signed raw transmitter values preserved")
            for name, payload in (("config",metadata),("commands",dict(rs485=self.service.command_log,can=self.can_commands)),
                                   ("result",dict(state=self.state,error=self.error,points=len(self.rows),power_active=self.power_active))):
                (self.folder/(name+".json")).write_text(json.dumps(payload,ensure_ascii=False,indent=2),encoding="utf8")
        return self.rows

    def _stop_stepper(self):
        try:self.service.stop_motion().result(2);wait_stopped(self.service)
        except Exception:
            self.service.stop_unconfirmed = True;raise
