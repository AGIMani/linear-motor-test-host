"""Static electrical-angle alignment in the CURRENT firmware's Park coordinates.

alpha = DRV1 = bench B; beta = DRV2 = bench A. theta_e is the PM d-axis
angle from +alpha towards +beta. At settled positive-d alignment theta_e
approximately equals the excitation vector angle. No Hall feedback drives PWM.
"""
from collections import deque
from dataclasses import asdict
from datetime import datetime
import csv
import hashlib
import json
import math
from pathlib import Path
import re
import statistics as st
import time

from bench_phase_pwm import PwmHallRun, PwmSample, pair_from_diff
from bench_hall_flash import validate_params
from bench_telemetry import decode_telemetry
from hall_main_coupling_profile import delta
from bench_alignment_compare import validate_levels, export_comparison

# The mother tool names the four cardinal vectors alpha+/beta+/alpha-/beta-.
# Keep those names for backwards-compatible result folders, and add the eight
# operator-facing vectors used by the production page.  Electrical angle is
# measured from +alpha (DRV1 / bench B) toward +beta (DRV2 / bench A).
DIRECTIONS = ("alpha+", "beta+", "alpha-", "beta-")
ANGLE_DIRECTIONS = ("angle_0", "angle_45", "angle_90", "angle_135",
                    "angle_180", "angle_m45", "angle_m90", "angle_m135")
ANGLE_DEG = {"angle_0": 0., "angle_45": 45., "angle_90": 90., "angle_135": 135.,
             "angle_180": 180., "angle_m45": -45., "angle_m90": -90., "angle_m135": -135.}
ALL_DIRECTIONS = DIRECTIONS + ANGLE_DIRECTIONS
TARGET_RAD = {"alpha+": 0., "alpha-": math.pi, "beta+": math.pi/2, "beta-": -math.pi/2}
TARGET_RAD.update({key: math.radians(value) for key, value in ANGLE_DEG.items()})
LABELS = {"alpha+": "α+ / DRV1 / 台架B+ / 0°", "alpha-": "α− / DRV1 / 台架B− / 180°",
          "beta+": "β+ / DRV2 / 台架A+ / +90°", "beta-": "β− / DRV2 / 台架A− / −90°"}
LABELS.update({key: f"{value:+g}° 电角度" if value else "0° 电角度" for key, value in ANGLE_DEG.items()})
PWM_SAMPLE_MARGIN = 512  # Each energized input stays high through OC4=32 and the two current ADC ranks.
MAX_ALIGNMENT_DIFF = 4199 - 2*PWM_SAMPLE_MARGIN
WAVEFORM_ID = "centered_pair_current_sampling_v2"

DEFINITION = "theta_e = PM d-axis angle from +alpha(DRV1/bench B) towards +beta(DRV2/bench A); theta_i = current-vector angle in the same frame; settled positive-d alignment assumes theta_e approximately theta_i."


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def circular_mean(values):
    values = list(values)
    if not values:
        raise ValueError("没有角度样本")
    x, y = st.fmean(math.cos(v) for v in values), st.fmean(math.sin(v) for v in values)
    if math.hypot(x, y) < 1e-6:
        raise ValueError("角度分布不集中，不能计算有效圆均值")
    return math.atan2(y, x)


def angle_spread(values):
    values = list(values)
    center = circular_mean(values)
    deviations = [wrap(v-center) for v in values]
    return center, st.pstdev(deviations), max(deviations)-min(deviations)


def stability_metrics(times, angles):
    """Keep raw angular noise, and independently compare time-split circular means."""
    times, angles = list(times), list(angles)
    if len(times)!=len(angles) or len(times)<4:
        return dict(p2p_rad=2*math.pi, mean_shift_rad=None, split_valid=False)
    middle=(times[0]+times[-1])/2
    left=[a for ts,a in zip(times,angles) if ts<middle]
    right=[a for ts,a in zip(times,angles) if ts>=middle]
    try:
        _,_,span=angle_spread(angles)
        if len(left)<2 or len(right)<2:
            return dict(p2p_rad=span,mean_shift_rad=None,split_valid=False)
        shift=abs(wrap(circular_mean(right)-circular_mean(left)))
    except ValueError:
        return dict(p2p_rad=2*math.pi,mean_shift_rad=None,split_valid=False)
    return dict(p2p_rad=span,mean_shift_rad=shift,split_valid=True)


def stability_passed(metrics, config):
    return (metrics["split_valid"] and metrics["p2p_rad"]<=config["stability_rad"]
            and metrics["mean_shift_rad"]<=config["mean_shift_rad"])


def repeat_consistency_report(rows, config):
    """Compare independently energized window means, never individual ADC frames.

    Check compensated angles using the existing mean-shift tolerance. Raw means
    remain diagnostic. Circular spread handles the -180/+180 degree boundary.
    """
    count = int(config['repeats'])
    checked = count > 1 and not config.get('jog_only')
    limit = config.get('repeat_mean_tolerance_rad', config['mean_shift_rad'])
    groups = []
    if checked:
        levels = config.get('current_levels') or [None]
        for level in range(1, len(levels)+1):
            for direction in config['directions']:
                part = [r for r in rows if r.get('current_level', 1) == level
                        and r['direction'] == direction]
                complete = (len(part) == count and
                            {r['repeat'] for r in part} == set(range(1, count+1)))
                group = dict(current_level=level, direction=direction, expected_repeats=count,
                             observed_repeats=[r['repeat'] for r in part], complete=complete)
                for field, label in (('hall_raw_rad', 'raw'), ('hall_current_comp_rad', 'compensated')):
                    values = [r.get(field) for r in part]
                    finite = bool(values) and all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)
                    group[label+'_means_deg'] = [math.degrees(v) if isinstance(v, (int, float)) and math.isfinite(v)
                                                else None for v in values]
                    try:
                        span = angle_spread(values)[2] if finite else None
                    except ValueError:
                        span = None
                    group[label+'_span_deg'] = math.degrees(span) if span is not None else None
                comp_span = group['compensated_span_deg']
                group['passed'] = complete and comp_span is not None and comp_span <= math.degrees(limit)
                groups.append(group)
    return dict(checked=checked, passed=all(g['passed'] for g in groups) if checked else None,
                tolerance_deg=math.degrees(limit), groups=groups,
                criterion='circular peak-to-peak of compensated per-repeat window means',
                scope='repeatability only; not independent electrical-angle accuracy')


def require_repeat_consistency(report):
    if not report['checked'] or report['passed']:
        return
    group = next(g for g in report['groups'] if not g['passed'])
    span = group['compensated_span_deg']
    detail = '重复次数不足或角度无效' if not group['complete'] or span is None else f'均值跨度{span:.3f}°'
    raise RuntimeError(f"{group['expected_repeats']}次重复吸附一致性未通过：{LABELS[group['direction']]}，{detail}"
                       f"（上限{report['tolerance_deg']:.3f}°）；各次原始数据已保留，本次不计入有效拟合")


def direction_ccr(direction, pwm):
    """Return four CCRs for a cardinal or arbitrary fixed current vector.

    ``pwm`` is the vector magnitude.  For intermediate angles both windings
    receive a centered signed CCR difference, so 45°/135° are genuine vector
    excitations instead of aliases of a cardinal direction.  The cardinal
    names retain the exact mother-tool wire mapping for old scripts.
    """
    if direction not in ALL_DIRECTIONS or not isinstance(pwm, int) or not 1 <= pwm <= MAX_ALIGNMENT_DIFF:
        raise ValueError(f"选择有效电角度，励磁CCR幅值为1..{MAX_ALIGNMENT_DIFF}整数（保留电流采样窗口）")
    if direction in DIRECTIONS:
        signed = pwm if direction.endswith("+") else -pwm
        in1, in2 = pair_from_diff(signed)
        if min(in1, in2) < PWM_SAMPLE_MARGIN:
            raise ValueError("励磁PWM没有足够的高侧电流采样窗口")
        return (in1, in2, 0, 0) if direction.startswith("alpha") else (0, 0, in2, in1)
    angle = math.radians(ANGLE_DEG[direction])
    alpha_diff = int(round(pwm * math.cos(angle)))
    beta_diff = int(round(pwm * math.sin(angle)))
    # Preserve the requested vector magnitude after rounding near a cardinal
    # axis.  A zero component is intentionally sent as 0/0, exactly as in the
    # mother tool; every non-zero pair remains centered for ADC sampling.
    alpha_pair = pair_from_diff(alpha_diff) if alpha_diff else (0, 0)
    beta_pair = pair_from_diff(beta_diff) if beta_diff else (0, 0)
    if any(pair != (0, 0) and min(pair) < PWM_SAMPLE_MARGIN for pair in (alpha_pair, beta_pair)):
        raise ValueError("励磁PWM没有足够的高侧电流采样窗口")
    # Wire order is DRV1 IN1/IN2, DRV2 IN2/IN1.
    return (alpha_pair[0], alpha_pair[1], beta_pair[1], beta_pair[0])


def _energized_components(direction):
    """Return which Park-frame phases carry the requested vector."""
    if direction in ("alpha+", "alpha-"):
        return True, False
    if direction in ("beta+", "beta-"):
        return False, True
    angle = math.radians(ANGLE_DEG[direction])
    return abs(math.cos(angle)) > 1e-9, abs(math.sin(angle)) > 1e-9


def load_profile(motor_size, root=None):
    """Read and freeze source parameters, never silently borrow another motor's table."""
    if motor_size not in ("L", "M", "S"):
        raise ValueError("电机规格须为L/M/S")
    root = Path(root) if root else Path(__file__).resolve().parents[1]
    inc = root/"User"/"App"/"Inc"
    table_path = inc/f"app_hall_current_comp_{motor_size.lower()}.h"
    table_text = table_path.read_text(encoding="utf-8-sig")
    table = {}
    for channel in ("Sin", "Cos"):
        pattern = rf"APP_HallCurrentComp_{motor_size}_{channel}Delta\s*\([^)]*\)\s*\{{(.*?)\n\s*\}}"
        match = re.search(pattern, table_text, re.S)
        if not match:
            raise ValueError(f"九点表缺少 {channel} 函数：{table_path}")
        arrays = []
        for axis in ("x", "y"):
            block = re.search(rf"{axis}\[9\]\s*=\s*\{{([^}}]+)\}}", match[1])
            if not block:
                raise ValueError("九点表格式不符")
            values = [float(v.strip().rstrip("fF")) for v in block[1].split(",") if v.strip()]
            if len(values) != 9 or not all(math.isfinite(v) for v in values):
                raise ValueError("九点表必须有9个有限节点")
            arrays.append(values)
        knots = list(map(list, zip(*arrays)))
        if any(a[0] >= b[0] for a, b in zip(knots, knots[1:])):
            raise ValueError("电流节点必须严格递增")
        table[channel] = knots
    names = [table_path.name, "hall_angle.h", "app_hall_current_comp.h",
             "app_hall_position_h24" + ("" if motor_size == "L" else "_"+motor_size.lower()) + ".h"]
    sources = {}
    for name in names:
        content = (inc/name).read_text(encoding="utf-8-sig")
        sources[name] = dict(text=content, sha256=hashlib.sha256(content.encode("utf8")).hexdigest())
    offset_match = re.search(rf"#define\s+HALL_ELEC_ANGLE_OFFSET_RAD_{motor_size}\s+\(\s*([-+\d.eE]+)f?\s*\)", sources["hall_angle.h"]["text"])
    if not offset_match:
        raise ValueError("未找到源程序FOC零偏")
    return dict(motor_size=motor_size, table=table, sources=sources,
                table_sha256=sources[table_path.name]["sha256"],
                expected_hall_sign=1 if motor_size == "S" else -1,
                source_foc_offset_rad=float(offset_match[1]),
                position_six_parameter_applied=False)


def hall_values(sample, config):
    so, co, sa, ca = config["hall_params"]
    # IPROPI only measures magnitude. At zero CCR its sign is unknown.
    # Preserve BOTH magnitudes; use zero for the unexcited near-zero phase only.
    alpha_diff = sample.ccr[0]-sample.ccr[1]
    beta_diff = sample.ccr[3]-sample.ccr[2]
    alpha_magnitude = sample.ib_raw*sample.a_per_count
    beta_magnitude = sample.ia_raw*sample.a_per_count
    alpha = math.copysign(alpha_magnitude, alpha_diff) if alpha_diff else 0.
    beta = math.copysign(beta_magnitude, beta_diff) if beta_diff else 0.
    sin_delta = delta(alpha, config["profile"]["table"]["Sin"])
    cos_delta = delta(beta, config["profile"]["table"]["Cos"])
    sin_used, cos_used = sample.hall_sin-sin_delta, sample.hall_cos-cos_delta
    norm = ((sin_used-so)/sa, (cos_used-co)/ca)
    tables = config["profile"]["table"]
    return dict(hall_angle_valid=math.hypot(*norm)>=.05, hall_raw_rad=math.atan2((sample.hall_sin-so)/sa, (sample.hall_cos-co)/ca),
                hall_current_comp_rad=math.atan2(*norm),
                hall_sin_used=sin_used, hall_cos_used=cos_used,
                sin_delta_counts=sin_delta, cos_delta_counts=cos_delta,
                alpha_magnitude_A=alpha_magnitude, beta_magnitude_A=beta_magnitude,
                alpha_signed_estimate_A=alpha if alpha_diff else None,
                beta_signed_estimate_A=beta if beta_diff else None,
                alpha_comp_input_A=alpha, beta_comp_input_A=beta,
                alpha_sign_known=bool(alpha_diff), beta_sign_known=bool(beta_diff),
                current_table_extrapolated=not (tables["Sin"][0][0] <= alpha <= tables["Sin"][-1][0]
                                                 and tables["Cos"][0][0] <= beta <= tables["Cos"][-1][0]))


def display_target_deg(direction, config):
    """Return the cumulative angle shown in production results.

    CCR polarity still uses TARGET_RAD[direction]; this override only keeps a
    sequence such as 0, 45, 90, 135, 180 visible after vector wrapping.
    """
    override = config.get("target_elec_deg_by_direction", {}).get(direction)
    return float(override) if override is not None else math.degrees(TARGET_RAD[direction])


def validate_alignment_config(config):
    config.setdefault("current_rise_s", .2)
    config.setdefault("min_hold_s", 1.)
    config.setdefault("mean_shift_rad", .01)
    config.setdefault("repeat_mean_tolerance_rad", config['mean_shift_rad'])
    validate_levels(config, MAX_ALIGNMENT_DIFF)
    if config.get("motor_size") not in ("L", "M", "S") or config.get("node") not in range(1, 7):
        raise ValueError("请选择已定义节点1..6及L/M/S电机规格")
    expected_size = {1:"S", 2:"M", 3:"L", 4:"S", 5:"M", 6:"L"}[config["node"]]
    if config["motor_size"] != expected_size:
        raise ValueError("所选电机规格与当前工程节点映射不符：1/4小、2/5中、3/6大")
    if config.get("profile", {}).get("motor_size") != config["motor_size"]:
        raise ValueError("补偿表规格与实验规格不符")
    validate_params(config["hall_params"])
    for direction in config["directions"]:
        direction_ccr(direction, config["pwm"])
    if not config["directions"] or len(set(config["directions"])) != len(config["directions"]):
        raise ValueError("方向列表为空或重复")
    if not isinstance(config["repeats"], int) or not 1 <= config["repeats"] <= 30:
        raise ValueError("重复次数须为1..30整数")
    for key, lo, hi in (("current_rise_s", .05, 2.), ("min_hold_s", 0., 30.), ("before_s", .1, 5.), ("stable_s", .2, 3.), ("sample_s", .1, 5.),
                        ("timeout_s", 1., 60.), ("cooldown_s", .1, 10.),
                        ("stability_rad", .0001, .2), ("mean_shift_rad", .0001, .2),
                        ("repeat_mean_tolerance_rad", .0001, .2), ("current_limit_A", .05, 2.25),
                        ("min_current_A", .01, 2.), ("idle_current_max_A", .005, .2)):
        value = config[key]
        if not math.isfinite(value) or not lo <= value <= hi:
            raise ValueError(f"{key}须为{lo}..{hi}的有限数值")
    if config["min_current_A"] >= config["current_limit_A"]:
        raise ValueError("最小有效电流须小于停止上限")
    if config["timeout_s"] < max(config["current_rise_s"],config["min_hold_s"])+config["stable_s"]+config["sample_s"]+.3:
        raise ValueError("最长励磁须大于max(电流建立等待,最短励磁保持)+稳定窗口+采样窗口+0.3秒")
    limit = config.get("temperature_limit_C")
    if limit is not None and (not math.isfinite(limit) or limit < 20.):
        raise ValueError("温度上限须留空或为≥20℃有限数值")


def fit_alignment(rows, field="hall_current_comp_rad", directions=None):
    """Fit any declared direction set using the fixed alpha/beta convention.

    The default remains the mother tool's four-direction fit.  The production
    page passes the eight angle names, allowing a partial run to stay visible
    while fitting only after all requested angles have valid samples.
    """
    directions = tuple(directions or DIRECTIONS)
    rows = [r for r in rows if r.get("valid") and r.get(field) is not None]
    if {r["direction"] for r in rows} != set(directions):
        return dict(valid=False, reason=f"{len(directions)}个标定角度均须有有效吸附点；不拟合缺失角度")
    # Equal direction weighting, even when an operator repeats one direction more often.
    try:
        centers = {d: circular_mean(r[field] for r in rows if r["direction"] == d) for d in directions}
    except ValueError as exc:
        return dict(valid=False, reason=str(exc))
    candidates = []
    for sign in (-1, 1):
        try:
            offset = circular_mean(TARGET_RAD[d]-sign*centers[d] for d in directions)
        except ValueError:
            continue  # Wrong Hall polarity can give exactly cancelling offset vectors.
        residuals = [wrap(sign*centers[d]+offset-TARGET_RAD[d]) for d in directions]
        candidates.append((math.sqrt(st.fmean(v*v for v in residuals)), sign, offset))
    if not candidates:
        return dict(valid=False, reason="标定角度无法确定一致的极性与零偏")
    rms, sign, offset = min(candidates)
    details = []
    for direction in directions:
        selected = [r for r in rows if r["direction"] == direction]
        center, std, span = angle_spread(r[field] for r in selected)
        details.append(dict(direction=direction, count=len(selected), mean_hall_rad=center,
                            repeatability_std_deg=math.degrees(std) if len(selected)>1 else None,
                            repeatability_p2p_deg=math.degrees(span) if len(selected)>1 else None,
                            residual_deg=math.degrees(wrap(sign*center+offset-TARGET_RAD[direction]))))
    samples_error = [wrap(sign*r[field]+offset-TARGET_RAD[r["direction"]]) for r in rows]
    return dict(valid=True, hall_sign=sign, offset_rad=offset, offset_deg=math.degrees(offset),
                direction_mean_rmse_deg=math.degrees(rms),
                sample_rmse_deg=math.degrees(math.sqrt(st.fmean(v*v for v in samples_error))),
                max_abs_deg=math.degrees(max(abs(v) for v in samples_error)), directions=details,
                fitted_on_same_data=True, position_six_parameter_applied=False,
                reference="nominal four-axis current direction after stable adsorption")


class AlignmentRun(PwmHallRun):
    """Reuse only existing PWM transport/watchdog/shutdown; no stage or encoder required."""
    def __init__(self, client, receiver, config, folder, cancel=None,
                 on_point=lambda _:None, on_status=lambda _:None,
                 can_check=lambda:None, telemetry_history=lambda:[]):
        validate_alignment_config(config)
        # PwmHallRun validates its legacy scan fields; this subclass never runs that scan.
        transport_config = dict(config, minimum_ccr=-1, maximum_ccr=1, step_ccr=1,
                                settle_s=.1, phases=(1, 2), reverse=False, motor_present=False)
        super().__init__(client, receiver, transport_config, folder, cancel, on_point, on_status)
        self.can_check, self.telemetry_history = can_check, telemetry_history
        self.direction, self.repeat = "", 0
        self.excitation_deadline = None
        self.telemetry_writer = self.telemetry_file = None
        self.last_telemetry_seq = None
        self.raw_count = 0
        self.failure_context = None
        self.excitation_started_at = None
        self.point_retry_count = 0
        self.rejected_windows = []
        self.last_stability_metrics = None
        self.stability_status_at = 0.
        self.pwm = config["pwm"]
        self.current_level = 0
        self.current_target_A = None

    def check(self, sample):
        self.can_check()
        if getattr(self, 'temperature_gate', None) is not None:
            self.temperature_gate.require_ready(sample)
        super().check(sample)
        if self.excitation_deadline is not None and time.monotonic() >= self.excitation_deadline:
            detail = ""
            if self.last_stability_metrics:
                m=self.last_stability_metrics
                shift="样本不足" if m["mean_shift_rad"] is None else f"{math.degrees(m['mean_shift_rad']):.3f}°"
                detail=f"；末窗口峰峰值{math.degrees(m['p2p_rad']):.3f}°（上限{math.degrees(self.config['stability_rad']):.3f}°），均值变化{shift}（上限{math.degrees(self.config['mean_shift_rad']):.3f}°）"
            raise RuntimeError(f"超过最长励磁时间{self.config['timeout_s']:g}s，未取得连续稳定数据；本点漂移重试{self.point_retry_count}次，停止本次吸附{detail}")

    def signed_current_check(self, samples):
        alpha_expected, beta_expected = _energized_components(self.direction)
        for sample in samples:
            if not self.config.get('jog_only') and not hall_values(sample, self.config)["hall_angle_valid"]:
                raise RuntimeError("归一化霍尔矢量幅值过小，角度无效")
            alpha = sample.ib_raw * sample.a_per_count
            beta = sample.ia_raw * sample.a_per_count
            checks = ((alpha, alpha_expected, "DRV1/α/台架B"),
                      (beta, beta_expected, "DRV2/β/台架A"))
            for current, expected, driver in checks:
                if expected and current < self.config["min_current_A"]:
                    raise RuntimeError(f"励磁相实测电流不足：{driver}={current:.4f} A（实际CCR={sample.ccr}），"
                                       f"低于门限{self.config['min_current_A']:.4f} A；"
                                       "电流建立等待后仍不足，未作为有效吸附点；请核对实测电流、功率电源与励磁差值")
                if not expected and current > self.config["idle_current_max_A"]:
                    raise RuntimeError(f"未励磁相{driver}电流偏大：{current:.4f} A，四轴矢量方向不可靠；保留原码并停止")

    def drain(self):
        fresh = []
        for sample in self.receiver.history():
            if sample.t <= self.last_t:
                continue
            self.last_t, self.latest = sample.t, sample
            if self.raw_writer:
                # The snapshot stores both current ADCs and raw Hall from one ADC sequence.
                row = asdict(sample)
                row.update(stage=self.stage, step=self.step, direction=self.direction, repeat=self.repeat,
                           current_level=self.current_level, current_target_A=self.current_target_A, pwm_difference=self.pwm,
                           target_elec_rad=math.radians(display_target_deg(self.direction, self.config)),
                           ccr_drv1_in1=sample.ccr[0], ccr_drv1_in2=sample.ccr[1],
                           ccr_drv2_in2=sample.ccr[2], ccr_drv2_in1=sample.ccr[3])
                row.update(hall_values(sample, self.config))
                self.raw_writer.writerow(row)
                self.raw_count += 1
            if sample.sample_seq != self.last_adc:
                self.last_adc, self.adc_changed_at = sample.sample_seq, sample.t
                fresh.append(sample)
        if self.raw_file:
            self.raw_file.flush()
        # Separate asynchronous board telemetry; never pretend this is the PWC1 ADC instant.
        if self.telemetry_writer:
            for sample in self.telemetry_history():
                if self.last_telemetry_seq is not None and sample.seq <= self.last_telemetry_seq:
                    continue
                if sample.t < self.started_at:
                    continue
                row = asdict(sample)
                try:
                    packet = decode_telemetry(bytes.fromhex(sample.raw_hex))
                except ValueError:
                    packet = {}
                row.update(board_elec_angle_rad=packet.get("elec_angle"),
                           drv1_signed_counts=packet.get("ia_counts"), drv2_signed_counts=packet.get("ib_counts"))
                row.update(stage=self.stage, step=self.step, direction=self.direction, repeat=self.repeat,
                           current_level=self.current_level, current_target_A=self.current_target_A, pwm_difference=self.pwm)
                self.telemetry_writer.writerow(row)
                self.last_telemetry_seq = sample.seq
            self.telemetry_file.flush()
        return fresh

    def collect(self, seconds):
        # A late first frame can leave five fresh frames covering too little time.
        # Spend at most the existing 250 ms receive allowance to complete coverage;
        # window() keeps checking cancel, temperature and the original excitation deadline.
        deadline = time.monotonic() + seconds + .25
        samples = self.window(seconds, True, minimum_samples=5)
        while (len(samples) < 5 or samples[-1].t-samples[0].t < seconds*.65):
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            samples.extend(self.window(min(.05, remaining), True))
        if len(samples) < 5:
            raise RuntimeError("窗口不同ADC序号样本不足5帧，原始记录已保留")
        if samples[-1].t-samples[0].t < seconds*.65:
            raise RuntimeError("采样窗口实际覆盖时间不足，禁止仅凭重复或突发帧判定稳定")
        return samples

    def wait_stable(self):
        self.stage = "wait_settle"
        samples = deque()
        start = time.monotonic()
        while True:
            fresh = self.window(.05)
            self.signed_current_check(fresh)
            samples.extend(fresh)
            if not samples:
                continue
            cutoff = samples[-1].t-self.config["stable_s"]
            while len(samples)>1 and samples[1].t <= cutoff:
                samples.popleft()
            if (time.monotonic()-start >= self.config["stable_s"] and len(samples)>=5
                    and samples[-1].t-samples[0].t >= self.config["stable_s"]*.9):
                angles = [hall_values(s, self.config)["hall_current_comp_rad"] for s in samples]
                metrics=stability_metrics([s.t for s in samples],angles)
                self.last_stability_metrics=metrics
                if stability_passed(metrics,self.config):
                    return list(samples)
                if time.monotonic()>=self.stability_status_at:
                    self.stability_status_at=time.monotonic()+.5
                    shift="样本不足" if metrics["mean_shift_rad"] is None else f"{math.degrees(metrics['mean_shift_rad']):.3f}°"
                    self.on_status(f"{LABELS[self.direction]}：测量判稳中，峰峰值{math.degrees(metrics['p2p_rad']):.3f}° / 上限{math.degrees(self.config['stability_rad']):.3f}°；均值变化{shift} / 上限{math.degrees(self.config['mean_shift_rad']):.3f}°")

    def settled_capture(self):
        # Keep the same fixed vector on; holding uses normal polling/keepalive and all guards.
        self.stage = "min_hold"
        self.on_status(f"{LABELS[self.direction]}：保持励磁至至少{self.config['min_hold_s']:g}s，再连续判稳采样…")
        while time.monotonic()-self.excitation_started_at < self.config["min_hold_s"]:
            remaining=self.config["min_hold_s"]-(time.monotonic()-self.excitation_started_at)
            self.signed_current_check(self.window(min(.05,remaining)))
        while True:
            stable=self.wait_stable()
            self.stage="stable_capture"
            samples=self.collect(self.config["sample_s"])
            self.signed_current_check(samples)
            # Check across the boundary as well: two locally quiet windows may have different centers.
            combined=stable+samples
            metrics=stability_metrics([s.t for s in combined],
                                      [hall_values(s,self.config)["hall_current_comp_rad"] for s in combined])
            cross_shift=abs(wrap(circular_mean(hall_values(s,self.config)["hall_current_comp_rad"] for s in samples)
                                 -circular_mean(hall_values(s,self.config)["hall_current_comp_rad"] for s in stable)))
            if metrics["mean_shift_rad"] is not None:
                metrics["mean_shift_rad"]=max(metrics["mean_shift_rad"],cross_shift)
            self.last_stability_metrics=metrics
            span=metrics["p2p_rad"]
            if stability_passed(metrics,self.config):
                return samples,span
            self.point_retry_count+=1
            rejected=dict(step=self.step,direction=self.direction,repeat=self.repeat,
                          current_level=self.current_level,current_target_A=self.current_target_A,pwm=self.pwm,
                          retry=self.point_retry_count,combined_p2p_rad=span,threshold_rad=self.config["stability_rad"],
                          mean_shift_rad=metrics["mean_shift_rad"],mean_shift_limit_rad=self.config["mean_shift_rad"],
                          elapsed_s=time.monotonic()-self.excitation_started_at,
                          stable_first=stable[0].sample_seq,capture_first=samples[0].sample_seq,capture_last=samples[-1].sample_seq,
                          window_start_host_s=stable[0].host_s,window_end_host_s=samples[-1].host_s)
            self.rejected_windows.append(rejected)
            self.on_status(f"{LABELS[self.direction]}：判稳+采样测量超限，峰峰值{math.degrees(span):.3f}°、均值变化{math.degrees(cross_shift):.3f}°，"
                           f"保持原励磁重新判稳（第{self.point_retry_count}次）；最长{self.config['timeout_s']:g}s内完成")
            # The original deadline is deliberately not extended by retries.

    def send(self, command, new=True):
        # Check immediately before every nonzero ON, including keepalives.
        # OFF and read-only queries must remain available when hot/cancelled.
        if command == 1 and any(self.output_ccr()) and getattr(self, 'temperature_gate', None) is not None:
            self.temperature_gate.require_ready(self.latest)
        return super().send(command, new)

    def jog_point(self):
        """One bounded excitation; no stability gate and no calibration point."""
        self.excitation_deadline = None
        try:
            self.confirm_off()
            self.manual_override = (0, 0, 0, 0)
            self.stage_send_zero()
            self.window(self.config['before_s'])
            self.stage = 'jog_apply'
            self.manual_override = direction_ccr(self.direction, self.pwm)
            self.excitation_started_at = time.monotonic()
            self.excitation_deadline = self.excitation_started_at + self.config['timeout_s']
            self.send(1)
            self.wait_ack(1)
            self.window(self.config['current_rise_s'])
            self.stage = 'jog_hold'
            while time.monotonic() - self.excitation_started_at < self.config['min_hold_s']:
                samples = self.window(.05)
                self.signed_current_check(samples)
            self.on_status('准备点动指令已执行；未判定实际位移或采集标定点')
        except Exception:
            self.failure_snapshot = asdict(self.latest) if self.latest else None
            self.failure_context = dict(stage=self.stage, direction=self.direction, jog_only=True)
            raise
        finally:
            self.excitation_deadline = None
            self.manual_override = (0, 0, 0, 0)
            self.shutdown()

    def one_point(self):
        self.confirm_off()
        self.stage_send_zero()
        self.stage = "before"
        before = self.collect(self.config["before_s"])
        before_phi = circular_mean(hall_values(s, self.config)["hall_raw_rad"] for s in before)
        self.manual_override = direction_ccr(self.direction, self.pwm)
        self.stage = "apply_vector"
        self.excitation_started_at = time.monotonic()
        self.excitation_deadline = self.excitation_started_at+self.config["timeout_s"]
        self.point_retry_count = 0
        self.last_stability_metrics = None
        self.stability_status_at = 0.
        try:
            self.send(1)
            self.wait_ack(1)
            self.stage = "current_rise"
            self.on_status(f"{LABELS[self.direction]}：CCR差值{self.pwm}，电流建立等待{self.config['current_rise_s']:.2f}s…")
            self.window(self.config["current_rise_s"])  # Upper-current, mode and cancel guards remain active.
            samples, combined_span = self.settled_capture()
            values = [hall_values(s, self.config) for s in samples]
            raw_mean, raw_std, raw_span = angle_spread(v["hall_raw_rad"] for v in values)
            comp_mean, comp_std, comp_span = angle_spread(v["hall_current_comp_rad"] for v in values)
            profile = self.config["profile"]
            expected_sign, offset = profile["expected_hall_sign"], profile["source_foc_offset_rad"]
            alpha_expected, beta_expected = _energized_components(self.direction)
            active = [v["alpha_magnitude_A"] for v in values if alpha_expected]
            active += [v["beta_magnitude_A"] for v in values if beta_expected]
            idle = [v["alpha_magnitude_A"] for v in values if not alpha_expected]
            idle += [v["beta_magnitude_A"] for v in values if not beta_expected]
            active = active or [0.]
            idle = idle or [0.]
            group = {k:self.config[k] for k in ("node", "motor_size", "hall_params")}
            group["waveform"] = WAVEFORM_ID
            group["table_sha256"] = profile["table_sha256"]
            group["source_foc_offset_rad"] = profile["source_foc_offset_rad"]
            group["expected_hall_sign"] = profile["expected_hall_sign"]
            group["direction_sequence"] = self.config["directions"]
            group["band_tolerance_A"] = self.config.get("current_band_tolerance_A")
            group["settling_protocol"] = "minimum_hold_joint_noise_and_mean_gate_v2"
            group["timing"] = {k:self.config[k] for k in ("min_hold_s","current_rise_s","stable_s","sample_s","stability_rad","mean_shift_rad")}
            comparison_key = hashlib.sha256(json.dumps(group, sort_keys=True).encode("utf8")).hexdigest()
            group["pwm"] = self.pwm
            group["current_target_A"] = self.current_target_A
            group_key = hashlib.sha256(json.dumps(group, sort_keys=True).encode("utf8")).hexdigest()
            active_mean = st.fmean(active)
            band_error = None if self.current_target_A is None else active_mean-self.current_target_A
            within_band = None if band_error is None else abs(band_error)<=self.config["current_band_tolerance_A"]
            target_display_deg = display_target_deg(self.direction, self.config)
            row = dict(analysis_group=group_key, comparison_group=comparison_key,
                       current_level=self.current_level, current_target_A=self.current_target_A,
                       min_hold_s=self.config["min_hold_s"], settling_retries=self.point_retry_count,
                       excitation_elapsed_s=time.monotonic()-self.excitation_started_at,
                       stable_capture_combined_p2p_deg=math.degrees(combined_span),
                       stable_capture_mean_shift_deg=math.degrees(self.last_stability_metrics["mean_shift_rad"]),
                       legacy_001rad_noise_exceeded=combined_span>.01,
                       measurement_stability_only=True,
                       active_current_A=active_mean, current_error_A=band_error, within_current_band=within_band,
                       capture_folder=str(self.folder), step=self.step, repeat=self.repeat, direction=self.direction, node=self.config["node"],
                       motor_size=self.config["motor_size"], pwm=self.pwm, valid=True,
                       target_elec_rad=math.radians(target_display_deg), target_elec_deg=target_display_deg,
                       hall_before_raw_rad=before_phi, hall_raw_rad=raw_mean, hall_current_comp_rad=comp_mean,
                       hall_change_rad=wrap(raw_mean-before_phi),
                       hall_raw_std_deg=math.degrees(raw_std), hall_raw_p2p_deg=math.degrees(raw_span),
                       hall_current_comp_std_deg=math.degrees(comp_std), hall_current_comp_p2p_deg=math.degrees(comp_span),
                       source_foc_raw_rad=wrap(expected_sign*raw_mean+offset),
                       source_foc_current_comp_rad=wrap(expected_sign*comp_mean+offset),
                       source_foc_error_deg=math.degrees(wrap(expected_sign*comp_mean+offset-TARGET_RAD[self.direction])),
                       alpha_magnitude_A=st.fmean(v["alpha_magnitude_A"] for v in values),
                       beta_magnitude_A=st.fmean(v["beta_magnitude_A"] for v in values),
                       alpha_magnitude_std_A=st.pstdev(v["alpha_magnitude_A"] for v in values),
                       beta_magnitude_std_A=st.pstdev(v["beta_magnitude_A"] for v in values),
                       alpha_signed_estimate_A=st.fmean(v["alpha_comp_input_A"] for v in values) if alpha_expected else None,
                       beta_signed_estimate_A=st.fmean(v["beta_comp_input_A"] for v in values) if beta_expected else None,
                       inactive_current_angle_bound_deg=math.degrees(math.atan2(max(idle), min(active))),
                       hall_sin_raw=st.fmean(s.hall_sin for s in samples), hall_cos_raw=st.fmean(s.hall_cos for s in samples),
                       hall_sin_before=st.fmean(s.hall_sin for s in before), hall_cos_before=st.fmean(s.hall_cos for s in before),
                       drv1_current_raw_mean=st.fmean(s.ib_raw for s in samples), drv2_current_raw_mean=st.fmean(s.ia_raw for s in samples),
                       temperature_C=st.fmean(s.temperature_C for s in samples), a_per_count=samples[-1].a_per_count,
                       current_table_extrapolated=any(v["current_table_extrapolated"] for v in values),
                       sample_count=len(samples), sample_first=samples[0].sample_seq, sample_last=samples[-1].sample_seq,
                       window_start_host_s=samples[0].host_s, window_end_host_s=samples[-1].host_s,
                       ccr_drv1_in1=samples[-1].ccr[0], ccr_drv1_in2=samples[-1].ccr[1],
                       ccr_drv2_in2=samples[-1].ccr[2], ccr_drv2_in1=samples[-1].ccr[3],
                       position_six_parameter_applied=False)
            self.rows.append(row)
            with (self.folder/"points.csv").open("a", newline="", encoding="utf-8-sig") as f:
                writer = csv.DictWriter(f, fieldnames=list(row))
                if len(self.rows)==1:
                    writer.writeheader()
                writer.writerow(row)
            self.on_point(row)
            if within_band is False:
                self.on_status(f"目标约{self.current_target_A:g} A，实测{active_mean:.3f} A：未命中±{self.config['current_band_tolerance_A']:g} A档位；已保留数据，后续按实测调整CCR")
        except Exception:
            # Preserve the fault-time ON frame before finally sends OFF and overwrites latest.
            self.failure_snapshot = asdict(self.latest) if self.latest else None
            self.failure_context = dict(stage=self.stage, direction=self.direction,
                                        pwm_difference=self.pwm, current_level=self.current_level,
                                        current_target_A=self.current_target_A,
                                        min_current_A=self.config["min_current_A"],
                                        current_rise_s=self.config["current_rise_s"],
                                        min_hold_s=self.config["min_hold_s"],settling_retries=self.point_retry_count,
                                        stability_metrics=self.last_stability_metrics)
            raise
        finally:
            self.excitation_deadline = None
            self.manual_override = (0, 0, 0, 0)
            self.shutdown()

    def cooldown(self):
        """Wait with confirmed output OFF; poll only, never send PWM keepalives."""
        self.stage = 'cooldown'
        if not self.shutdown_confirmed or self.power_active:
            raise RuntimeError('关断未确认，不能进入重复测量冷却')
        end = time.monotonic() + self.config['cooldown_s']
        status_at = 0.
        while time.monotonic() < end:
            if self.cancel.is_set():
                raise InterruptedError('冷却期间已停止，不再励磁')
            if time.monotonic() >= self.poll_at:
                self.send(2, new=False)
            self.drain()
            self.check(self.latest)
            s = self.latest
            if s.active or s.off_mask != 3 or any(s.ccr):
                raise RuntimeError('冷却期间读回输出未关闭，停止本次测量')
            if time.monotonic() >= status_at:
                limit = self.config.get('temperature_limit_C')
                temperature_rule = f'下一次仍须低于{limit:g}℃' if limit is not None else '未配置温度上限'
                self.on_status(f"已关闭励磁，重复测量间冷却剩余{max(0., end-time.monotonic()):.1f}s"
                               f"；板温{s.temperature_C:.1f}℃，{temperature_rule}")
                status_at = time.monotonic() + .5
            self.cancel.wait(min(.05, max(0., end-time.monotonic())))

    def execute(self):
        self.folder.mkdir(parents=True, exist_ok=False)
        self.started_at = time.monotonic()
        self.state = "running"
        self.write_config()
        from bench_static_capture import HallSample
        try:
            with (self.folder/"raw_frames.csv").open("x", newline="", encoding="utf-8-sig") as raw, (self.folder/"board_telemetry.csv").open("x", newline="", encoding="utf-8-sig") as telemetry:
                self.raw_file, self.telemetry_file = raw, telemetry
                extra = ["stage", "step", "direction", "repeat", "current_level", "current_target_A", "pwm_difference", "target_elec_rad",
                         "ccr_drv1_in1", "ccr_drv1_in2", "ccr_drv2_in2", "ccr_drv2_in1"]
                # Get computed field names without fabricating a hardware measurement.
                computed = ["hall_angle_valid", "hall_raw_rad", "hall_current_comp_rad", "hall_sin_used", "hall_cos_used",
                            "sin_delta_counts", "cos_delta_counts", "alpha_magnitude_A", "beta_magnitude_A",
                            "alpha_signed_estimate_A", "beta_signed_estimate_A", "alpha_comp_input_A", "beta_comp_input_A",
                            "alpha_sign_known", "beta_sign_known", "current_table_extrapolated"]
                self.raw_writer = csv.DictWriter(raw, fieldnames=list(PwmSample.__dataclass_fields__)+extra+computed)
                self.telemetry_writer = csv.DictWriter(telemetry, fieldnames=list(HallSample.__dataclass_fields__)+["board_elec_angle_rad", "drv1_signed_counts", "drv2_signed_counts", "stage", "step", "direction", "repeat", "current_level", "current_target_A", "pwm_difference"])
                self.raw_writer.writeheader()
                self.telemetry_writer.writeheader()
                self.receiver.clear()
                levels = self.config.get("current_levels") or [dict(target_A=self.config.get("single_current_target_A"),pwm=self.config["pwm"])]
                for self.current_level,level in enumerate(levels,1):
                    self.pwm,self.current_target_A = level["pwm"],level["target_A"]
                    for self.repeat in range(1,self.config["repeats"]+1):
                        for direction_index, self.direction in enumerate(self.config["directions"]):
                            self.can_check()
                            self.manual_override = (0, 0, 0, 0)
                            self.step += 1
                            tag = f"档{self.current_level}（约{self.current_target_A:g} A） " if self.current_target_A is not None else ""
                            self.on_status(f"{tag}第{self.repeat}轮 {LABELS[self.direction]}：采集基线 / 等待吸附…")
                            if self.config.get('jog_only'):
                                self.jog_point()
                            else:
                                self.one_point()
                                if (self.repeat < self.config['repeats'] or
                                        direction_index < len(self.config['directions'])-1):
                                    self.cooldown()
                    if self.current_target_A is not None and self.current_level<len(levels):
                        self.stage="level_cooldown"
                        self.on_status(f"第{self.current_level}档已关断；档间等待{self.config['level_cooldown_s']:g}s…")
                        if self.cancel.wait(self.config["level_cooldown_s"]):
                            raise InterruptedError("三档对比已中止")
                self.stage = 'repeat_consistency'
                require_repeat_consistency(repeat_consistency_report(self.rows, self.config))
                self.state = "completed"
        except InterruptedError as exc:
            self.state, self.error = "stopped", str(exc)
        except Exception as exc:
            self.state, self.error = "failed", str(exc)
            if self.failure_context is None:
                self.failure_context = dict(stage=self.stage, direction=self.direction, repeat=self.repeat)
            if self.failure_snapshot is None:
                self.failure_snapshot = asdict(self.latest) if self.latest else None
        finally:
            self.raw_writer = self.raw_file = self.telemetry_writer = self.telemetry_file = None
            self.excitation_deadline = None
            try:
                self.shutdown()
            except Exception as exc:
                self.state = "failed"
                self.error += "；关闭未确认："+str(exc)+"；已停止发送PWM，当前固件不保证失联关断，请人工切断功率"
            self.write_config()
            grouped = {}
            for row in self.rows:
                grouped.setdefault(row["analysis_group"],[]).append(row)
            directions = tuple(self.config.get("directions") or DIRECTIONS)
            group_fits = {key:dict(pwm=part[0]["pwm"],current_target_A=part[0]["current_target_A"],
                                  raw=fit_alignment(part,"hall_raw_rad",directions),current_comp=fit_alignment(part, directions=directions))
                          for key,part in grouped.items()}
            latest_rows = list(grouped.values())[-1] if grouped else []
            fits = dict(raw=fit_alignment(latest_rows,"hall_raw_rad",directions),current_comp=fit_alignment(latest_rows,directions=directions),
                        groups=group_fits, quality_valid=self.state == 'completed' and bool(self.rows),
                        scope="Diagnostic fits retained for each PWM/current level; failed or repeat-inconsistent runs are not valid calibration results")
            export_comparison(self.folder,self.rows)
            consistency = repeat_consistency_report(self.rows, self.config)
            for name, value in (("settling_retries.json", self.rejected_windows), ("fits.json", fits), ("commands.json", self.commands),
                                ("repeat_consistency.json", consistency),
                                ("result.json", dict(state=self.state, error=self.error, points=len(self.rows),
                                 raw_frames=self.raw_count, shutdown_confirmed=self.shutdown_confirmed,
                                 repeat_consistency=consistency,
                                 failure_snapshot=self.failure_snapshot, failure_context=self.failure_context, partial=self.state != "completed"))):
                (self.folder/name).write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf8")

    def write_config(self):
        document = dict(schema="four_direction_alignment_v5", waveform=WAVEFORM_ID,
                        pwm_definition="pwm is IN1-IN2 magnitude, energized pair centered at 4199/2; each CCR >=512; other winding 0/0; direction angles unchanged", created_local=datetime.now().isoformat(),
                        config=self.config, execution_direction_sequence=list(self.config["directions"]),
                        current_levels_control="Each level uses a fixed CCR difference; 0.45/0.8/1.2 A are approximate labels checked against stable-window measurements, with no current servo",
                        angle_definition=DEFINITION,
                        direction_mapping=LABELS, wire_order="DRV1 IN1,DRV1 IN2,DRV2 IN2,DRV2 IN1",
                        firmware_timeout="Current source APP_MotorBridge_PwmTick has NO communication watchdog despite snapshot watchdog_ms=500. This page requires explicit OFF readback; it does NOT claim automatic communication-loss shutdown.",
                        control="Existing 0x206 direct single-phase centered-pair PWM; position/current loops OFF; no Hall angle used to command excitation; no stage/scale required.",
                        current_measurement="PWC1 raw IPROPI magnitudes and A/count from same ADC sequence as Hall; active-phase sign inferred from actual CCR. Inactive-phase sign UNKNOWN, magnitude saved; only near-zero inactive current is assumed zero for compensation.",
                        position_model="Six-parameter headers saved for later offline analysis; NOT applied here. No absolute mechanical position or position-corrected electrical angle is claimed.",
                        timing="PWC1 atomic ADC/CCR snapshot; sequential ADC ranks; host reception timestamps. board_telemetry.csv is asynchronous, not paired with PWC1.",
                        settling="After current rise, hold same vector until min_hold_s from ON; check raw peak-to-peak AND time-split/stable-to-capture circular mean changes of joined stability and capture windows; on drift retry under the ORIGINAL excitation deadline; rejected windows preserved separately.",
                        fitting="Equal weighting across the declared electrical directions, fixed beta+ at +90 degrees; no automatic outlier deletion or firmware/Flash writes. Fitted residuals are not independent accuracy validation.")
        (self.folder/"config.json").write_text(json.dumps(document, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf8")
        sources = self.folder/"calibration_sources"
        sources.mkdir(exist_ok=True)
        for name, value in self.config["profile"]["sources"].items():
            (sources/name).write_text(value["text"], encoding="utf8")
