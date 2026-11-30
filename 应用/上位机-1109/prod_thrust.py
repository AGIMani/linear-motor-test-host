"""单个位置的多档电流测试。

继承原工程的 RatedThrust，复用它已经验证过的定位、施加 Iq、静止窗口采样与
电流归零逻辑；电流档位由工件规格对应的 recipe 提供，并确认每档关闭状态。
"""
from __future__ import annotations

import json
import math
import time

from bench_rated_thrust import (RatedThrust, iq_counts, validate_config, current_sample,
                                TransientStepperSpeedWindow)
from bench_static_capture import Stopped
from bench_stepper import wait_stopped
from bench_travel import ManualMove, stable_scale
from prod_thrust_diagnostics import ThrustDiagnosticError


class ThrustPositionDrift(RuntimeError):
    """Only a confirmed-position deviation may discard one current level."""
    def __init__(self, actual_mm, target_mm, tolerance_mm):
        self.actual_mm = float(actual_mm)
        self.target_mm = float(target_mm)
        self.tolerance_mm = float(tolerance_mm)
        self.deviation_mm = abs(self.actual_mm - self.target_mm)
        super().__init__(
            f"台架偏离已确认位置：磁栅 {self.actual_mm:+.4f} mm，"
            f"目标 {self.target_mm:+.4f} mm，偏差 {self.deviation_mm:.4f} mm"
            f"（允许 {self.tolerance_mm:.3f} mm）")


class ThrustRun(RatedThrust):
    def __init__(self, *args, **kwargs):
        self.on_level = kwargs.pop('on_level',lambda *_:None)
        self.retryable = True
        super().__init__(*args, **kwargs)
        self.level_rows: list[dict] = []
        self.drive_off_state = ""
        self.measured_position_mm = ""
        self.position_name = ""
        self.requested_target_mm = None
        self._moving_since = None

    # ---- 位置保持判定 ----
    def check(self):
        """允许瞬时闭环修正，并区分单档位置偏差与其他故障。

        原 RatedThrust.check 只要步进状态不是 2（停止）就中止；实测在中央位置
        加 1 A 后步进会做几十毫秒的闭环修正（状态 3、位移几微米），于是整轮被中止。
        这里改为：
          - 驱动器报警 → 失败；磁栅超出容差 → 由逐档循环关断后跳过当前档；
          - 步进短暂运动（< 1 s）且位置仍在容差内 → 允许，等它自己停稳；
          - 持续运动超过 1 s → 失败。
        """
        self.can_check()
        data = ManualMove.check(self)
        frame = (data["scale"].reference_mm, data["scale"].coordinate_sign)
        if frame != self.coordinate_frame:
            raise RuntimeError("测量期间磁栅零点 / 坐标方向改变")
        if not all(math.isfinite(data[r].value) for r in ("scale", "force")):
            raise RuntimeError("磁栅 / 力数据不是有限数")
        if self.target_mm is not None:
            motor = data["stepper"]
            deviation = abs(data["scale"].value - self.target_mm)
            if motor.alarm:
                raise RuntimeError(f"步进驱动器报警 {motor.alarm}，已中止")
            if deviation > self.config["arrival_mm"] + 1e-9:
                raise ThrustPositionDrift(data['scale'].value, self.target_mm,
                                          self.config['arrival_mm'])
            moving = motor.state != 2 or abs(motor.speed_rps) > .01
            if moving:
                now = time.monotonic()
                if self._moving_since is None:
                    self._moving_since = now
                elif now - self._moving_since > 1.0:
                    raise RuntimeError(
                        f"步进持续运动超过 1 s：状态 {motor.state}、"
                        f"速度 {motor.speed_rps:+.3f} rps、"
                        f"磁栅 {data['scale'].value:+.4f} mm / 目标 {self.target_mm:+.4f} mm")
            else:
                self._moving_since = None
        return data

    def wait_hold(self) -> None:
        """等步进回到停止；超过 1 s 仍未停止会由 check() 抛出带数值的错误。"""
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            data = self.check()
            motor = data["stepper"]
            if motor.state == 2 and abs(motor.speed_rps) <= .01:
                self._moving_since = None
                return
            time.sleep(0.02)
        raise RuntimeError("等待步进保持位置超时")

    # ---- 电流归零 / 关闭驱动 ----
    def shutdown_and_verify(self) -> None:
        """完整 OFF 序列，且只接受最后一条关闭指令之后的新鲜零电流遥测。"""
        from bench_dut_safety import disable_dut
        self.drive_off_state = '关闭确认中'
        try:
            disable_dut(self.client, send=self.send)
        except Exception as exc:
            self.drive_off_state = '关闭命令失败：' + str(exc)
            raise ThrustDiagnosticError(self.drive_off_state) from exc
        sent_at = time.monotonic()
        self.power_active = False
        self.iq_A = 0.0
        # Original force workflow: one OFF sequence, then fresh zero-Iq TLM.
        # No IQW1 heartbeat, PWC1 polling, or added 6 s OFF/retry window.
        deadline = sent_at + float(self.config.get('current_zero_wait_s', 3.0))
        limit = float(self.config.get('current_zero_limit_A', .05))
        while time.monotonic() < deadline:
            now = time.monotonic()
            halls = [h for h in self.hall_history() if sent_at < h.t <= now]
            if len(halls) >= 2 and now-halls[-1].t < .5:
                latest = halls[-2:]
                if all(all(math.isfinite(h.packet.get(k, float('nan'))) for k in ('iq_ref','iq_meas'))
                       and abs(h.packet['iq_ref']) <= .5
                       and abs(h.packet['iq_meas']*self.config['a_per_count']) <= limit for h in latest):
                    self.drive_off_state = '关闭指令已发送，已收到新鲜零电流遥测'
                    return
            time.sleep(.03)
        self.drive_off_state = '关闭后零电流未确认，请检查电源和 CAN；本轮中止'
        raise ThrustDiagnosticError(self.drive_off_state)

    def telemetry(self, halls, expected_A):
        result = super().telemetry(halls, expected_A)
        refs = []
        measured = []
        for hall in halls:
            try:
                amps, reference_counts = current_sample(hall, self.config['a_per_count'])
                refs.append(reference_counts*self.config['a_per_count'])
                measured.append(amps)
            except (ValueError, TypeError):
                pass
        limit = float(self.config.get('current_zero_limit_A', .05))
        result.update(iq_reference_A=sum(refs)/len(refs) if refs else '',
                      iq_reference_min_A=min(refs) if refs else '',
                      iq_reference_max_A=max(refs) if refs else '',
                      iq_output_not_established=(abs(expected_A) > limit
                          and result.get('iq_reference_matches') is False
                          and len(refs) == len(halls) and len(refs) >= 5
                          and all(abs(x) <= limit for x in refs)
                          and all(abs(x) <= limit for x in measured)))
        if abs(expected_A) < 1e-12:
            try:
                zero = bool(halls) and all(abs(current_sample(h, self.config['a_per_count'])[0]) <= limit for h in halls)
            except (ValueError, TypeError):
                zero = False
            if not zero:
                result.update(iq_reference_matches=False, telemetry_note='F0 采样窗口内实测电流未归零')
        return result

    def invalid_level_reason(self, row, baseline, current):
        reasons = []
        if row.get('can_samples', 0) < 5:
            reasons.append(f"有效遥测仅 {row.get('can_samples', 0)} 帧")
        if row.get('iq_reference_matches') is not True:
            reasons.append(f"Iq 给定回读不匹配：设定 {current:g} A，"
                           f"板端给定 {row.get('iq_reference_A', '未知')} A，"
                           f"实测 {row.get('iq_measured_A', '未知')} A")
            if row.get('iq_output_not_established'):
                reasons.append(f"八位置推力系数 · Motor {row.get('can_motor_id', '未知')} 的 {row['can_samples']} 帧"
                               "回读中给定和实测电流均在零电流范围内。请核对驱动功率级和故障状态后续测")
        if current and row.get('baseline_force_N') != baseline['force_N']:
            reasons.append(f"F0 配对位置不匹配：F0 {baseline['position_mm']:.6f} mm，"
                           f"带电 {row['position_mm']:.6f} mm，允许 {self.config['arrival_mm']:g} mm")
        if not reasons:
            reasons.append(row.get('telemetry_note') or '力值或电流数值无效')
        return f'{current:g} A 档无效：'+'；'.join(reasons)+'；已保留原始数据，不计算推力系数'

    @staticmethod
    def valid_force_row(row):
        return (all(isinstance(row.get(k), (int, float)) and math.isfinite(row[k])
                    for k in ('iq_measured_A', 'force_N'))
                and row.get('iq_reference_matches') is True and row.get('can_samples', 0) >= 5)

    def _row(self, name, row, fields=None):
        if name == 'rated_thrust_points':
            row['baseline_method'] = 'per_current'
            row['paired_iq_set_A'] = self.baseline_for_current
        return super()._row(name, row, fields)

    def sample_level_force(self, phase, baseline=None):
        # Raw windows are logged, but only completed pairs advance UI progress.
        callback = self.on_row
        self.on_row = lambda _: None
        try:
            for attempt in range(3):
                try:
                    self.sample_force(phase, baseline)
                    return self.rows[-1]
                except TransientStepperSpeedWindow as exc:
                    if attempt == 2:
                        raise RuntimeError(f"{exc}；重采2次后仍异常，已中止") from exc
                    label = 'F0' if phase == 'baseline' else '带电力值'
                    self.on_status(f"{exc}；等待停稳后重采{label}（{attempt + 1}/2）")
                    self.wait_hold()
        finally:
            self.on_row = callback

    def _record_position_skip(self, current, error):
        # Never commit a skip or start another level until OFF is confirmed.
        self.shutdown_and_verify()
        target = self.target_mm
        self.target_mm = None
        try:
            self.check()  # Cancellation, CAN, frame and bench guards still apply.
        finally:
            self.target_mm = target
        row = dict(iq_set_A=current, valid=False, skipped=True,
                   skip_reason='position_drift', note=str(error),
                   baseline_method='per_current', shutdown_verified=True,
                   off_state=self.drive_off_state, host_s=time.time(),
                   requested_position_mm=self.requested_target_mm,
                   confirmed_position_mm=error.target_mm,
                   position_mm=error.actual_mm, deviation_mm=error.deviation_mm,
                   tolerance_mm=error.tolerance_mm, folder=str(self.folder),
                   iq_A='', force_N='', baseline_force_N='', delta_force_N='',
                   baseline_iq_A='')
        self.level_rows.append(row)
        self.log(f'{self.position_name} {current:g} A 已跳过：{error}；输出已确认关闭')
        self.on_level(self.level_rows, self.measured_position_mm, self.drive_off_state)
        self.on_row(dict(row))

    def _restore_position_after_skip(self, target):
        # Restore the same anchor while OFF; never accept drift as a new target.
        # Positioning faults propagate normally instead of skipping later levels.
        self.target_mm = None
        self._moving_since = None
        self.check()
        self.on_status('已跳过上一电流档；关闭输出状态下重新确认本位置')
        self.arrive(target)
        stable_scale(self.service, check=self.check, drain=self.drain_raw)
        self.target_mm = target
        self.wait_hold()

    # ---- 一个位置 ----
    def run_position(self, name: str, target_mm: float, iq_levels: list[float], previous_levels=None) -> list[dict]:
        config = self.config
        config["baseline_method"] = "per_current"
        # Allow a short, low-speed closed-loop correction while the magnetic
        # scale is still inside the arrival tolerance. Alarms and sustained
        # motion remain failures; drift skips only this level.
        config.setdefault("stationary_motion_grace_s", .8)
        config["end_mm"] = float(target_mm)
        self.position_name = name
        self.requested_target_mm = float(target_mm)
        self.level_rows = [dict(row) for row in (previous_levels or [])]
        from prod_checkpoint import thrust_level_completed
        for index,row in enumerate(self.level_rows):
            if index>=len(iq_levels) or row.get('iq_set_A')!=iq_levels[index] or not thrust_level_completed(row):
                raise ValueError('续测档位必须为有效采样或已确认跳过的连续前缀')
        self.folder.mkdir(parents=True, exist_ok=False)
        self.state = "running"
        (self.folder / "config.json").write_text(json.dumps({
            "position_name": name, "requested_position_mm": float(target_mm),
            "iq_levels_A": list(iq_levels), "config": config,
            "mechanics": {
                "mm_per_rev": self.mechanics.mm_per_rev,
                "pulses_per_rev": self.mechanics.pulses_per_rev,
                "direction": self.mechanics.direction,
                "minimum_mm": self.mechanics.minimum_mm,
                "maximum_mm": self.mechanics.maximum_mm},
            "bus": self.service.metadata(),
            "current_source": "设定 Iq + CAN 遥测实测 iq；不使用设定值代替实测值",
            "iq_control": "0x207 8B，一次给定保持到显式 OFF，不启用 IQW1 续期",
        }, ensure_ascii=False, indent=2), encoding="utf-8")

        try:
            self.last_seq = {role: s.seq for role, s in self.service.snapshot()[0].items()}
            halls = self.hall_history()
            self.last_hall_t = halls[-1].t if halls else None
            validate_config(config, self.mechanics, moving=True)
            self.shutdown_and_verify()
            self.check()
            self.on_status("定位中")
            self.arrive(float(target_mm))
            start = stable_scale(self.service, check=self.check, drain=self.drain_raw)
            self.target_mm = start.value
            self.measured_position_mm = start.value

            restore_target = None
            for level in iq_levels[len(self.level_rows):]:
                if restore_target is not None:
                    self._restore_position_after_skip(restore_target)
                    restore_target = None
                current = float(level)
                try:
                    self.check()
                    self.require_hall_data = False
                    self.baseline_for_current = current
                    self.on_status(f"{current:g} A 档：关闭输出、归零并测量本档 F0")
                    self.shutdown_and_verify()
                    self.wait_hold()
                    baseline = dict(self.sample_level_force("baseline"))
                    if not self.valid_force_row(baseline):
                        raise RuntimeError("本档 F0 的零电流回读或采样无效；未施加下一档电流")
                    self.check()
                    if abs(current) < 1e-12:
                        row = baseline
                    else:
                        counts = iq_counts(current, config["a_per_count"])
                        self.can_check()
                        self.on_status(f"等待稳定并采集：{current:g} A")
                        self.iq_A = current
                        self.power_active = True
                        self.send("send_sine_ref", False, 0, 0, 0)
                        self.send("send_grav_comp", False)
                        self.send("send_iq_direct", True, counts)
                        self.send("send_motor_pwr", True, 3)
                        self.wait_hold()
                        row = self.sample_level_force("powered", baseline)

                    iq_value, force_value = row.get("iq_measured_A", ""), row.get("force_N", "")
                    valid = (self.valid_force_row(row) and
                             (abs(current) < 1e-12 or row.get("baseline_force_N") == baseline["force_N"]))
                    self.level_rows.append({
                        "iq_set_A": current,
                        "iq_A": iq_value,
                        "force_N": force_value,
                        "valid": valid,
                        "note": row.get("telemetry_note", "") or "",
                        "position_mm": row['position_mm'],
                        "baseline_method": "per_current",
                        "baseline_force_N": baseline['force_N'],
                        "delta_force_N": force_value-baseline['force_N'] if valid else "",
                        "baseline_iq_A": baseline['iq_measured_A'],
                        "baseline_position_mm": baseline['position_mm'],
                        "baseline_sample_start_host_s": baseline['sample_start_host_s'],
                        "baseline_sample_end_host_s": baseline['sample_end_host_s'],
                        "sample_start_host_s": row['sample_start_host_s'],
                        "sample_end_host_s": row['sample_end_host_s'],
                        "baseline_folder": baseline['folder'],
                    })
                    self.shutdown_and_verify()
                    if not valid:
                        reason = self.invalid_level_reason(row, baseline, current)
                        if row.get('iq_output_not_established'):
                            raise ThrustDiagnosticError(reason)
                        raise RuntimeError(reason)
                    self.on_level(self.level_rows,self.measured_position_mm,self.drive_off_state)
                    self.on_row(dict(row, **self.level_rows[-1]))
                except ThrustPositionDrift as exc:
                    self._record_position_skip(current, exc)
                    restore_target = exc.target_mm
            self.state = "completed"
        except Stopped as exc:
            self.state, self.error = "stopped", str(exc)
        except Exception as exc:
            self.state, self.error = "failed", str(exc)
            self.retryable = getattr(exc, 'retryable', True)
        finally:
            try:
                self.shutdown_and_verify()
            except Exception as exc:
                if str(exc) not in self.error:
                    self.error += ("；" if self.error else "") + "关闭驱动：" + str(exc)
                self.retryable = self.retryable and getattr(exc, 'retryable', True)
                self.state = "failed"
            try:
                self.service.stop_motion().result(2)
                wait_stopped(self.service)
            except Exception as exc:
                self.service.stop_unconfirmed = True
                self.state = "failed"
                self.error += ("；" if self.error else "") + "停止未确认：" + str(exc)
            try:
                for handle in self.files.values():
                    handle.close()
            finally:
                (self.folder / "commands.json").write_text(json.dumps(
                    {"rs485": self.service.command_log, "can": self.can_commands},
                    ensure_ascii=False, indent=2), encoding="utf-8")
                (self.folder / "结果.json").write_text(json.dumps({
                    "state": self.state, "error": self.error, "points": len(self.rows),
                    "measured_position_mm": self.measured_position_mm,
                    "drive_off_state": self.drive_off_state,
                    "retryable": self.retryable,
                    "skipped_levels": [r for r in self.level_rows if r.get("skipped")],
                }, ensure_ascii=False, indent=2), encoding="utf-8")
        return self.rows
