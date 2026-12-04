"""Production integration for the direct-CCR current/Hall experiment.

The reference bench page exposes many engineering fields.  Production keeps
the same measurement path but derives the repeatable values from the selected
motor profile so the operator only starts/stops the experiment and opens its
result folder.
"""
from __future__ import annotations

import csv
import json
import math
import statistics
import threading
import time
from pathlib import Path


# Retained only for explicitly loaded legacy fixed-current configurations.
# New production runs step CCR to its full positive/negative range.
PHASE_CURRENT_LEVELS_A = {
    "large": (-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0),
    "medium": (-2.5, -2.0, -1.0, 0.0, 1.0, 2.0, 2.5),
    "small": (-2.0, -1.0, 0.0, 1.0, 2.0),
}
# Measured-current protection; this does not define the scan endpoint.
PHASE_CURRENT_LIMIT_A = {"large": 5.0, "medium": 5.0, "small": 4.0}
PHASE_CCR_SCAN_STEP = 700
# Compatibility default for callers that do not provide profile metadata.
CURRENT_LEVELS_A = PHASE_CURRENT_LEVELS_A["large"]
PHASE_RESISTANCE_OHM = {"large": 5.3, "medium": 5.5, "small": 7.1}
PHASE_POSITIONS_MM = {
    "large": (0.0, 3.0, 6.0, 9.0, 12.0, 15.0, 18.0),
    "medium": (0.0, 3.0, 6.0, 9.0, 12.0, 15.0),
    "small": (0.0, 3.0, 6.0, 9.0, 12.0),
}
PHASE_VBUS_V = 24.0
PHASE_SETTLE_S = 0.30
PHASE_SAMPLE_S = 0.50
PHASE_TEMPERATURE_LIMIT_C = None
PHASE_POSITION_SPEED_MM_S = 6.0
PHASE_POSITION_WAIT_S = 20.0
PHASE_POSITION_ARRIVAL_MM = 0.03
PHASE_POSITION_STABILITY_MM = 0.1
PHASE_PRECHECK_ENABLED = False
PHASE_PRECHECK_CCR_DIFF = 1855
PHASE_PRECHECK_MIN_A = 0.15
PHASE_REVERSE = True
# Compatibility settings for the legacy target-current scan only. New
# production defaults do not use target-current feedback or PWM predictions.
PHASE_CURRENT_FEEDBACK = dict(tolerance_A=0.05, stability_A=0.03,
    settle_s=0.15, sample_s=0.10, timeout_s=12.0, max_step_ccr=200, max_iterations=64,
    saturation_policy='use_measured')

# Legacy records may contain nine-point compensation tables. New CCR scans
# retain and fit every sampled level instead of inventing nine fixed knots.
NINE_POINT_CCR_DIFFERENCES = (-2781, -1855, -927, -463, 0, 463, 927, 1855, 2781)


def _phase_pwm():
    # Imported lazily because the production app adds its bundled tools path
    # after reading configuration.
    from bench_phase_pwm import current_profile
    return current_profile


def phase_hall_positions(profile: str, travel_mm=None) -> list[float]:
    """Orient the profile's 3 mm grid and keep every point inside the travel."""
    if profile not in PHASE_POSITIONS_MM:
        raise ValueError(f"不支持的电机规格：{profile}")
    positions = PHASE_POSITIONS_MM[profile]
    if travel_mm is None:
        return list(positions)
    travel = float(travel_mm)
    if not math.isfinite(travel) or travel == 0:
        raise ValueError('电流对霍尔影响试验行程须为有限非零数')
    sign = 1 if travel > 0 else -1
    return [sign * x for x in positions if x <= abs(travel)]


def phase_hall_defaults(profile: str, *, node: int, mechanics: dict | None = None,
                        force_limit_N=None, travel_mm=None) -> tuple[dict, dict]:
    """Return the hidden production recipe and a human-readable summary."""
    if profile not in PHASE_RESISTANCE_OHM:
        raise ValueError(f"不支持的电机规格：{profile}")
    current_limit = PHASE_CURRENT_LIMIT_A[profile]
    scan = dict(step_ccr=PHASE_CCR_SCAN_STEP,
                endpoint_mode='pwm_limit',
                stability_A=.03, zero_tolerance_A=.05, timeout_s=12.0)
    mechanics = mechanics or {}
    cfg = dict(
        node=int(node), phases=(1, 2), reverse=PHASE_REVERSE,
        ccr_scan=dict(scan),
        positions_mm=phase_hall_positions(profile, travel_mm), motor_present=True,
        settle_s=PHASE_SETTLE_S, sample_s=PHASE_SAMPLE_S,
        current_limit_A=current_limit,
        temperature_limit_C=PHASE_TEMPERATURE_LIMIT_C,
        position_speed_mm_s=PHASE_POSITION_SPEED_MM_S,
        position_wait_s=PHASE_POSITION_WAIT_S,
        arrival_mm=PHASE_POSITION_ARRIVAL_MM, allow_arrival_correction=True,
        position_stability_mm=PHASE_POSITION_STABILITY_MM,
        skip_position_deviation=True,
        position_accel=int(mechanics.get("accel_rps2", 100)),
        position_decel=int(mechanics.get("decel_rps2", 100)),
        point_timeout_s=120.0, force_limit_N=force_limit_N,
        precheck_enabled=PHASE_PRECHECK_ENABLED,
        precheck_ccr_diff=PHASE_PRECHECK_CCR_DIFF,
        precheck_min_A=PHASE_PRECHECK_MIN_A,
        precheck_hall_counts=5.0, abort_on_dead_current=True,
    )
    meta = dict(profile=profile, positions_mm=list(cfg["positions_mm"]),
                current_limit_A=current_limit, ccr_scan=dict(scan),
                measurement_mode='ccr_scan',
                scan_description=f'每{PHASE_CCR_SCAN_STEP} CCR停稳采集；扫至CCR差值±4199后沿原网格回扫，电流边界由各端点实测值决定；超过相电流停止阈值仍中止')
    return cfg, meta


def _linear_fit_points(points):
    """Fit nine current/Hall-delta knots and keep the result JSON friendly."""
    points = [point for point in points if point.get("current_A") is not None
              and point.get("delta_counts") is not None]
    if len(points) < 3:
        return dict(valid=False, points=len(points), reason="九点数据不足3个有效点")
    xs = [float(point["current_A"]) for point in points]
    ys = [float(point["delta_counts"]) for point in points]
    mean_x = statistics.fmean(xs)
    mean_y = statistics.fmean(ys)
    sxx = sum((x - mean_x) ** 2 for x in xs)
    if sxx <= 1e-12:
        return dict(valid=False, points=len(points), reason="九点电流跨度不足")
    k = sum((x - mean_x) * (y - mean_y) for x, y in zip(xs, ys)) / sxx
    intercept = mean_y - k * mean_x
    residuals = [y - (intercept + k * x) for x, y in zip(xs, ys)]
    sse = sum(value * value for value in residuals)
    syy = sum((y - mean_y) ** 2 for y in ys)
    return dict(valid=True, points=len(points), k_counts_per_A=k,
                intercept_counts=intercept,
                r_squared=(1.0 - sse / syy) if syy > 1e-12 else None,
                rmse_counts=math.sqrt(sse / len(points)),
                max_abs_residual_counts=max(abs(value) for value in residuals),
                current_min_A=min(xs), current_max_A=max(xs))


def _nine_point_knots(rows, phase, channel):
    """Build nine ordered current/Hall-delta knots for one excited phase.

    Increase-sweep rows are used for the production profile.  A zero-current
    baseline is removed independently at each position, then positions are
    averaged.  If the scan has seven measured levels, midpoints are inserted
    into the two intervals adjacent to zero (and any remaining largest gaps),
    matching the firmware nine-point-table convention.
    """
    grouped = {}
    by_current = any(row.get('target_A') is not None for row in rows)
    for row in rows:
        if row.get("phase") != phase or row.get("leg") != "increase":
            continue
        try:
            position = int(row.get("position_index", 1))
            ccr = int(round(float(row.get("target_ccr"))))
            level = float(row['target_A']) if by_current else ccr
            current = float(row.get("measured_A"))
            value = float(row.get(channel))
        except (KeyError, TypeError, ValueError):
            continue
        if not all(math.isfinite(v) for v in (level, current, value)):
            continue
        grouped.setdefault(position, []).append((level, ccr, current, value))

    # Remove each position's own zero-current Hall value before averaging.
    measured = {}
    for position, values in grouped.items():
        zero = [value for level, _ccr, _current, value in values if level == 0]
        if not zero:
            continue
        baseline = statistics.fmean(zero)
        for level, ccr, current, value in values:
            measured.setdefault(level, []).append((current, value - baseline, ccr))
    groups = []
    for level, values in measured.items():
        current = statistics.fmean(item[0] for item in values)
        delta = statistics.fmean(item[1] for item in values)
        point = dict(target_ccr=int(round(statistics.fmean(item[2] for item in values))),
                     current_A=current, delta_counts=delta, measured=True, source_positions=len(values))
        if by_current:point['target_A']=level
        groups.append(point)
    groups.sort(key=lambda item: item["current_A"])
    if not groups:
        return []

    # Ensure a single explicit zero knot when a baseline is present.
    zero = next((item for item in groups if item.get('target_A',item['target_ccr']) == 0), None)
    if zero is None:
        groups.append(dict(target_ccr=0, current_A=0.0, delta_counts=0.0,
                           measured=False, source_positions=0))
        groups.sort(key=lambda item: item["current_A"])

    def midpoint(left, right):
        point = dict(target_ccr=int(round((left["target_ccr"] + right["target_ccr"]) / 2)),
                    current_A=(left["current_A"] + right["current_A"]) / 2.0,
                    delta_counts=(left["delta_counts"] + right["delta_counts"]) / 2.0,
                    measured=False, source_positions=0)
        if by_current:point['target_A']=(left['target_A']+right['target_A'])/2
        return point

    # The standard seven-level scan gets two redundant half-current knots.
    while len(groups) < 9:
        zero_index = min(range(len(groups)), key=lambda i: abs(groups[i]["current_A"]))
        candidates = []
        if zero_index > 0:
            candidates.append((abs(groups[zero_index]["current_A"] - groups[zero_index - 1]["current_A"]),
                               zero_index - 1))
        if zero_index + 1 < len(groups):
            candidates.append((abs(groups[zero_index + 1]["current_A"] - groups[zero_index]["current_A"]),
                               zero_index))
        if not candidates:
            candidates = [(abs(groups[i + 1]["current_A"] - groups[i]["current_A"]), i)
                          for i in range(len(groups) - 1)]
        if not candidates:
            break
        _gap, index = max(candidates)
        groups.insert(index + 1, midpoint(groups[index], groups[index + 1]))

    # If a future scan has more than nine levels, retain the nine points that
    # span the measured range while preserving the zero knot.
    if len(groups) > 9:
        zero_index = min(range(len(groups)), key=lambda i: abs(groups[i]["current_A"]))
        selected = [groups[zero_index]]
        left = list(reversed(groups[:zero_index]))
        right = groups[zero_index + 1:]
        while len(selected) < 9 and (left or right):
            if right:
                selected.append(right.pop(0))
            if len(selected) < 9 and left:
                selected.append(left.pop(0))
        groups = sorted(selected, key=lambda item: item["current_A"])
    for index, item in enumerate(groups, 1):
        item["point"] = index
    return groups


def nine_point_fit(rows, *, ccr_scan=False):
    """Return the two nine-point main-coupling tables used by compensation."""
    if ccr_scan or any(row.get('scan_segment') for row in rows):
        return dict(valid=False, mode='all_sampled_points', tables={}, fits={},
                    channels={"A": "hall_sin", "B": "hall_cos"},
                    current_feedback=False, requested_ccr_differences=[],
                    method='CCR逐点扫描：每个实测PWM档位均保留；按全部已采测点拟合，不生成固定九点补偿表',
                    reason='当前扫描使用全部实测点，无固定九点表')
    tables = {}
    fits = {}
    for phase, channel in (("A", "hall_sin"), ("B", "hall_cos")):
        points = _nine_point_knots(rows, phase, channel)
        tables[phase] = points
        fits[phase] = _linear_fit_points(points)
        fits[phase]["phase"] = phase
        fits[phase]["channel"] = channel
    feedback = any('current_target_reached' in row for row in rows)
    return dict(method="九点法：增扫数据按位置扣除零电流基线；九个电流/Hall差值节点用于补偿表"+
                ('；相同目标电流跨位置取均值，CCR仅为各位置实际值的均值参考' if feedback else ''),
                current_feedback=feedback,
                channels={"A": "hall_sin", "B": "hall_cos"},
                requested_ccr_differences=[] if feedback else list(NINE_POINT_CCR_DIFFERENCES),
                tables=tables, fits=fits,
                valid=all(fit.get("valid") and len(tables[phase]) == 9
                          for phase, fit in fits.items()))


def _summary(rows, fits, state, error="", meta=None, skipped_points=()):
    combined = [fit for fit in fits if fit.get("leg") == "combined"]
    valid = [fit for fit in combined if fit.get("valid")]
    # A computable regression does not establish a valid compensation model.
    # Keep fit availability separate from completion and quality assessment.
    fits_generated = bool(combined) and len(valid) == len(combined)
    positions = len({row.get("position_index") for row in rows})
    attempted_positions = len({row.get('position_index') for row in list(rows)+list(skipped_points)})
    expected_positions = len((meta or {}).get("positions_mm", ()))
    complete = state == "completed" and (not expected_positions or attempted_positions == expected_positions)
    notes = []
    if not complete:
        notes.append("本轮未完成全部预设位置，结果仅供排查，不能作为完整标定")
    if not valid:
        notes.append("实测电流跨度不足或原始霍尔数据不足，k标记为无效")
    notes.append("尚未配置数据质量判定标准；拟合已生成不等于模型有效，须核对原始曲线与拟合残差")
    result = dict(
        state=state, error=error or "", points=len(rows), positions=positions,
        fits=fits, fits_generated=fits_generated,
        quality_assessment="not_assessed", quality_valid=False,
        summary=f"已记录 {len(rows)} 个电流测点，覆盖 {positions} 个位置；"
                f"线性拟合已生成 {len(valid)}/{len(combined)}（每位置、每相、Sin/Cos分别计算）；质量未判定",
        notes=notes,
        config=meta or {},
        skipped_count=len(skipped_points), skipped_points=list(skipped_points),
        attempted_positions=attempted_positions,
    )
    if skipped_points:
        result['summary'] += f'；磁栅偏移超限跳过 {len(skipped_points)} 个档位'
        notes.append('跳过的电流档位记录于 skipped_points.json，不进入 points.csv 或拟合；原始反馈保留')
    scan_mode = bool((meta or {}).get('ccr_scan')) or any(row.get('scan_segment') for row in rows)
    result["nine_point_fit"] = nine_point_fit(rows, ccr_scan=scan_mode)
    if scan_mode:
        result['measurement_mode'] = 'ccr_scan'
        step = ((meta or {}).get('ccr_scan') or {}).get('step_ccr')
        sampling = f'每{step:g} CCR记录' if step is not None else 'CCR逐点记录'
        result['summary'] += '；'+sampling+'，全部已采测点参与拟合'
    saturated = sum(row.get('current_pwm_saturated') is True for row in rows)
    result['pwm_saturated_points'] = saturated
    if saturated:
        result['summary'] += f'；{saturated} 个档位达到PWM上限，按实际电流采集和拟合'
    if scan_mode:
        result['notes'].append('逐点扫描不生成固定九点表；各位置、各相、两路霍尔的全部实测点均保留')
    elif result["nine_point_fit"]["valid"]:
        result["summary"] += "；九点法拟合已生成"
    else:
        result["notes"].append("九点法需要每个位置、每相包含零电流基线和足够的增扫点")
    return result


def save_phase_points(folder, rows):
    """Replace the aggregate table only; raw attempts and their partial points stay intact."""
    fields=list(dict.fromkeys(k for row in rows for k in row))
    file=Path(folder)/'points.csv';temporary=file.with_suffix('.csv.tmp')
    with temporary.open('w',encoding='utf-8-sig',newline='') as f:
        if fields:
            writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader();writer.writerows(rows)
    temporary.replace(file)


def save_phase_skips(folder, rows):
    from prod_report import save_json
    save_json(Path(folder)/'skipped_points.json', list(rows))


class PhaseHallJob(threading.Thread):
    """Run the reference PwmHallRun while keeping Tk work in the main thread."""

    def __init__(self, client, receiver, config, folder, positioner, emit,
                 *, profile_meta=None, can_link=None, checkpoint=None):
        super().__init__(daemon=True, name="production-phase-hall")
        self.task = "phase_hall"
        self.client, self.receiver, self.config = client, receiver, config
        self.folder, self.positioner, self.emit = Path(folder), positioner, emit
        self.profile_meta, self.can_link = profile_meta or {}, can_link
        self.cancel = threading.Event()
        self.state, self.error, self.result = "pending", "", None
        self.stop_errors = []
        self.active_run = None
        self.retryable = True
        self.checkpoint = checkpoint

    def request_stop(self):
        self.cancel.set()
        if self.active_run is not None:
            self.active_run.cancel.set()

    def status(self, message):
        self.emit("phase_status", str(message))

    def point(self, row):
        self.emit("phase_point", row)

    def run(self):  # type: ignore[override]
        self.measurement_started = time.monotonic()
        # The method name is required by threading.Thread; the actual run
        # object is stored as ``active_run`` below to avoid ambiguity.
        self.state = "running"
        retained = self.checkpoint.rows if self.checkpoint else []
        retained_skips = self.checkpoint.skipped_points if self.checkpoint else []
        try:
            from bench_phase_hall_fit import fit_rows, export_fits
            from bench_phase_hall_plot import export_plots
            from bench_phase_pwm import PhaseHallPwmRun, pwm_fault_names

            self.folder.mkdir(parents=True, exist_ok=True)
            attempt = self.checkpoint.begin() if self.checkpoint else self.folder
            if self.checkpoint:
                save_phase_points(self.folder, retained)
                save_phase_skips(self.folder, retained_skips)
            self.receiver.clear()
            if self.can_link is not None:
                self.can_link.attach_pwm_receiver(self.receiver)
            self.active_run = PhaseHallPwmRun(
                self.client, self.receiver, self.config, attempt, self.cancel,
                on_point=self.point, on_status=self.status, positioner=self.positioner, can_link=self.can_link)
            if self.checkpoint:
                self.active_run.start_position_index = self.checkpoint.next_position
                self.active_run.step = len(retained)
                self.active_run.on_position_complete = lambda index, rows: self.checkpoint.commit(
                    index, rows, [r for r in self.active_run.skipped_points if r['position_index']==index])
            # Direct PWM enable is power output even though it bypasses Iq control.
            # Bind it to this worker's cancellation token so a stop/close cannot
            # leave an unowned PWM output active.
            power_session_started = False
            try:
                self.client.begin_power_session(self.cancel, phase_hall=True)
                power_session_started = True
                self.status("正在核验直接 PWM 相电流回读并采集电流—霍尔数据…")
                self.active_run.execute()
            finally:
                self.stop_errors.extend(self.active_run.stop_errors)
                if power_session_started:
                    try:
                        self.client.end_power_session()
                    except Exception as exc:
                        self.stop_errors.append("结束输出会话失败："+str(exc))
                        raise
            self.state = self.active_run.state
            self.error = self.active_run.error or ""
            drive_fault = getattr(self.active_run, 'drive_fault', None)
            if drive_fault:
                self.retryable = False
                self.state = 'failed'
                stage = {'enable_zero_pwm': '零 PWM 使能', 'stop': '关断检查'}.get(drive_fault[0], 'PWM 测量')
                flags = drive_fault[1]['fault_flags']
                reason = '、'.join(pwm_fault_names(flags))
                self.error = (f"电流对霍尔影响 · Motor {self.config['node']} 在{stage}时报告{reason}（0x{flags:X}）。"
                              "请核对相电流、功率级和驱动故障指示，排除后再继续。\n" + self.error)
            rows = retained + self.active_run.rows
            skipped = retained_skips + self.active_run.skipped_points
            save_phase_points(self.folder, rows)
            save_phase_skips(self.folder, skipped)
            fits = fit_rows(rows)
            try:
                export_fits(self.folder, rows)
                export_plots(self.folder, rows)
            except Exception as exc:
                self.error = (self.error + "；" if self.error else "") + "绘图导出失败：" + str(exc)
                self.state = "failed"
            self.result = _summary(rows, fits, self.state, self.error, self.profile_meta, skipped)
            if drive_fault:
                self.result['failure_snapshot'] = drive_fault[1]
            self.result["stop_errors"] = list(self.stop_errors)
            self.result["warnings"] = list(getattr(self.active_run, "warnings", []))
            self.result["folder"] = str(self.folder)
            (self.folder / "结果.json").write_text(
                json.dumps(self.result, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf8")
        except Exception as exc:
            self.state, self.error = "failed", str(exc)
            rows = retained + (self.active_run.rows if self.active_run else [])
            skipped = retained_skips + (self.active_run.skipped_points if self.active_run else [])
            self.result = _summary(rows, [], self.state, self.error, self.profile_meta, skipped)
            self.result["stop_errors"] = list(self.stop_errors)
            self.result["folder"] = str(self.folder)
            try:
                # If archiving/creating the attempt failed, leave the old
                # aggregate untouched so a retry cannot erase legacy data.
                if not self.checkpoint or "attempt" in locals():
                    self.folder.mkdir(parents=True, exist_ok=True)
                    save_phase_points(self.folder, rows)
                    save_phase_skips(self.folder, skipped)
                    (self.folder / "结果.json").write_text(
                        json.dumps(self.result, ensure_ascii=False, indent=2), encoding="utf8")
            except OSError:
                pass
        finally:
            # Cleanup must never suppress the completion event.  A receiver
            # detach can fail during USB/CAN shutdown; the durable result has
            # already been written and the UI still needs to unlock, save the
            # workpiece record and show the completion notice.
            try:
                if self.can_link is not None:
                    self.can_link.detach_pwm_receiver(self.receiver)
            except Exception as exc:
                self.error = (self.error + "；" if self.error else "") + "电流回读清理失败：" + str(exc)
                self.emit("phase_status", "采集已完成，正在清理电流回读通道…")
            finally:
                self.measurement_finished = time.monotonic()
                self.emit("phase_finished", self)


class SimPhaseHallJob(threading.Thread):
    """Deterministic UI/self-check simulation of the production page."""

    def __init__(self, config, folder, emit, *, profile_meta=None, checkpoint=None):
        super().__init__(daemon=True, name="production-sim-phase-hall")
        self.task = "phase_hall"
        self.config, self.folder, self.emit = config, Path(folder), emit
        self.checkpoint = checkpoint
        self.profile_meta = profile_meta or {}
        self.cancel = threading.Event()
        self.state, self.error, self.result = "pending", "", None

    def request_stop(self):
        self.cancel.set()

    def _wait_before_position_measurement(self, index, position):
        remaining = float(self.config.get('position_wait_s', 0.))
        while remaining > 0:
            self.emit('phase_status',
                      f'模拟位置{index}（{position:g} mm）已到位，两相关断；'
                      f'等待结束再上电测量，剩余 {math.ceil(remaining)} 秒')
            duration = min(1., remaining)
            if self.cancel.wait(duration):
                raise InterruptedError('操作者停止；到位等待已取消，未开始本位置测量')
            remaining -= duration

    def _scan_phase_points(self, phase):
        """Generate the same outward/return CCR grid as the device scanner."""
        scan = self.config['ccr_scan']
        step = int(scan['step_ccr'])
        limit = None if scan.get('endpoint_mode') == 'pwm_limit' else float(scan['max_abs_current_A'])
        # The simulated bridge has a deterministic current/CCR relationship;
        # the current is measured from each selected CCR, never a target knot.
        full_scale = float(self.config['current_limit_A']) * .85 * (1. if phase == 'A' else .94)

        def point(ccr, leg, segment, end=False, reason=''):
            return dict(target_ccr=ccr, measured_A=full_scale*ccr/4199.,
                        leg=leg, scan_segment=segment,
                        scan_segment_end=end, scan_endpoint_reason=reason,
                        current_pwm_saturated=reason == 'pwm_limit')

        yield point(0, 'baseline', 'baseline', True, 'zero')
        for sign, prefix, out_leg, return_leg in (
                (1, 'positive', 'increase', 'decrease'),
                (-1, 'negative', 'decrease', 'increase')):
            outward = []
            magnitude = 0
            while magnitude < 4199:
                magnitude = min(4199, magnitude + step)
                ccr = sign*magnitude
                outward.append(ccr)
                current = abs(full_scale*ccr/4199.)
                reason = ('current_limit' if limit is not None and current >= limit else
                          'pwm_limit' if magnitude == 4199 else '')
                yield point(ccr, out_leg, prefix+'_out', bool(reason), reason)
                if reason:
                    break
            for ccr in list(reversed(outward[:-1])) + [0]:
                yield point(ccr, return_leg, prefix+'_return', ccr == 0,
                            'zero' if ccr == 0 else '')
        yield point(0, 'final_zero', 'final_zero', True, 'zero')

    def _scan_row(self, point, phase, index, position, step):
        from bench_phase_pwm import pair_from_diff
        ccr = point['target_ccr']
        in1, in2 = pair_from_diff(ccr) if ccr else (0, 0)
        registers = (in1, in2, 0, 0) if phase == 'A' else (0, 0, in2, in1)
        measured = point['measured_A']
        position_scale = 1.0 + 0.015 * float(position)
        phase_gain = (7.0 if phase == 'A' else -5.0) * position_scale
        return dict(point, step=step, phase=phase, ccr_confirmed=True,
                    ccr_pa0=registers[0], ccr_pa1=registers[1],
                    ccr_pa25=registers[2], ccr_pa22=registers[3],
                    current_std_A=.003,
                    hall_sin=2048.0 + position*2.0 + (phase_gain if phase == 'A' else phase_gain*.2)*measured,
                    hall_cos=2048.0 - position*1.5 + (phase_gain*.2 if phase == 'A' else phase_gain)*measured,
                    hall_sin_std=.7, hall_cos_std=.7,
                    ia_A=measured if phase == 'A' else 0.,
                    ib_A=measured if phase == 'B' else 0.,
                    ia_raw_mean=abs(measured)/.001374 if phase == 'A' else 0.,
                    ib_raw_mean=abs(measured)/.001374 if phase == 'B' else 0.,
                    sample_count=10, sample_first=(step-1)*10,
                    sample_last=step*10-1,
                    temperature_C=25., command_seq=step,
                    position_index=index, target_position_mm=position,
                    position_mm=position, position_std_mm=.001,
                    position_min_mm=position-.001, position_max_mm=position+.001,
                    position_samples=10, position_anchor_mm=position,
                    scale_reference_mm=0., coordinate_sign=1, motor_present=True)

    def run(self):  # type: ignore[override]
        self.measurement_started = time.monotonic()
        from bench_phase_hall_fit import fit_rows, export_fits
        from bench_phase_hall_plot import export_plots
        rows = self.checkpoint.rows if self.checkpoint else []
        self.state = "running"
        try:
            if self.config.get('ccr_scan'):
                from bench_phase_pwm import validate_config
                validate_config(self.config)
            self.folder.mkdir(parents=True, exist_ok=True)
            attempt = self.checkpoint.begin() if self.checkpoint else self.folder
            start_position = self.checkpoint.next_position if self.checkpoint else 1
            retained_count = len(rows)
            levels = list(self.profile_meta.get("current_levels_A", CURRENT_LEVELS_A))
            positions = list(self.profile_meta.get("positions_mm", self.config.get("positions_mm", ())))
            for index, position in enumerate(positions, 1):
                if index < start_position:continue
                if index > start_position:
                    self._wait_before_position_measurement(index, position)
                for phase in ("A", "B"):
                    if self.config.get('ccr_scan'):
                        for point in self._scan_phase_points(phase):
                            if self.cancel.is_set():
                                raise InterruptedError('操作者停止；已采集记录保留')
                            row = self._scan_row(point, phase, index, position, len(rows)+1)
                            rows.append(row)
                            self.emit('phase_point', row)
                            segment_label = {
                                'baseline': '初始零电流检查',
                                'positive_out': '正向增扫',
                                'positive_return': '正向回扫',
                                'negative_out': '负向增扫',
                                'negative_return': '负向回扫',
                                'final_zero': '结束零电流检查',
                            }[point['scan_segment']]
                            self.emit('phase_status',
                                      f"模拟位置{index} {phase}相 {segment_label}："
                                      f"CCR差值{point['target_ccr']:+d}，实测{point['measured_A']:+.3f} A")
                            if self.cancel.wait(.025):
                                raise InterruptedError('操作者停止；已采集记录保留')
                        continue
                    for leg, values in (("increase", levels), ("decrease", list(reversed(levels)))):
                        for current in values:
                            if self.cancel.is_set():
                                raise InterruptedError("操作者停止；已采集记录保留")
                            measured = current * (0.995 if self.config.get('current_feedback') else 0.98)
                            position_scale = 1.0 + 0.015 * float(position)
                            phase_gain = (7.0 if phase == "A" else -5.0) * position_scale
                            sin = 2048.0 + position * 2.0 + (phase_gain if phase == "A" else phase_gain * .2) * measured
                            cos = 2048.0 - position * 1.5 + (phase_gain * .2 if phase == "A" else phase_gain) * measured
                            row = dict(step=len(rows) + 1, phase=phase, leg=leg,
                                       target_A=current, target_ccr=0, ccr_confirmed=True,
                                       measured_A=measured, current_std_A=.003,
                                       hall_sin=sin, hall_cos=cos,
                                       hall_sin_std=.7, hall_cos_std=.7,
                                       ia_A=measured if phase == "A" else 0.,
                                       ib_A=measured if phase == "B" else 0.,
                                       ia_raw_mean=abs(measured) / .001374,
                                       ib_raw_mean=abs(measured) / .001374,
                                       sample_count=10, sample_first=len(rows), sample_last=len(rows) + 9,
                                       temperature_C=25., command_seq=len(rows) + 1,
                                       position_index=index, target_position_mm=position,
                                       position_mm=position, position_std_mm=.001,
                                       position_min_mm=position - .001, position_max_mm=position + .001,
                                       position_samples=10, position_anchor_mm=position,
                                       scale_reference_mm=0., coordinate_sign=1, motor_present=True)
                            if self.config.get('current_feedback'):
                                row.update(current_target_reached=True, current_error_A=measured-current,
                                           current_tolerance_A=self.config['current_feedback']['tolerance_A'])
                            rows.append(row)
                            self.emit("phase_point", row)
                            self.emit("phase_status", f"模拟位置{index} {phase}相 {leg}：{measured:+.2f} A")
                            # Keep simulation observable: a real scan has settling and
                            # sampling time, so let Tk process each batch of events.
                            if self.cancel.wait(0.025):
                                raise InterruptedError("操作者停止；已采集记录保留")
                if self.checkpoint:
                    self.checkpoint.commit(index,[r for r in rows if r["position_index"]==index])
            fits = fit_rows(rows)
            export_fits(self.folder, rows)
            export_plots(self.folder, rows)
            with (self.folder / "points.csv").open("w", newline="", encoding="utf-8-sig") as stream:
                writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
                writer.writeheader(); writer.writerows(rows)
            self.state = "completed"
            self.result = _summary(rows, fits, self.state, "", self.profile_meta)
            self.result["folder"] = str(self.folder)
            (self.folder / "结果.json").write_text(
                json.dumps(self.result, ensure_ascii=False, indent=2), encoding="utf8")
        except InterruptedError as exc:
            self.state, self.error = "stopped", str(exc)
            self.result = _summary(rows, fit_rows(rows), self.state, self.error, self.profile_meta)
            self.result["folder"] = str(self.folder)
        except Exception as exc:
            self.state, self.error = "failed", str(exc)
            self.result = _summary(rows, fit_rows(rows), self.state, self.error, self.profile_meta)
            self.result["folder"] = str(self.folder)
        finally:
            try:
                if "attempt" in locals():
                    save_phase_points(self.folder, rows)
                    if self.checkpoint:
                        save_phase_points(attempt, rows[retained_count:])
                if self.result is not None and "attempt" in locals():
                    (self.folder / "结果.json").write_text(
                        json.dumps(self.result, ensure_ascii=False, indent=2), encoding="utf8")
            except OSError as exc:
                self.state = "failed"
                self.error += "；保存采集数据失败：" + str(exc)
                if self.result is not None:
                    self.result.update(state=self.state, error=self.error, quality_valid=False)
            finally:
                self.measurement_finished = time.monotonic()
                self.emit("phase_finished", self)

