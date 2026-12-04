"""Production wrapper for the migrated electrical-angle alignment tool.

The reference tool owns the CAN/PWC1 safety protocol. This module hides its
engineering parameters, exposes the two production diagonal directions, and
provides a small simulation job for UI verification without hardware.
"""
from __future__ import annotations

import csv
import json
import math
import threading
import time
from pathlib import Path
from prod_alignment_session import TEMPERATURE_LIMIT_C

ANGLE_DIRECTIONS = ("angle_0", "angle_45", "angle_90", "angle_135",
                    "angle_180", "angle_m45", "angle_m90", "angle_m135")
# The production workflow exposes two incremental commands. Keep the eight
# vector names above for the mother-tool mapping and old result folders.
OPERATOR_DIRECTIONS = ("angle_45", "angle_m45")
# The normal production scan walks from the positive end toward the negative
# end.  Keep the reverse button available, but present the production
# direction first so the operator does not accidentally change scan sense.
STEP_BUTTONS = ("step_neg45", "step_pos45")
STEP_DEG = {"step_pos45": 45., "step_neg45": -45.}
STEP_LABELS = {"step_pos45": "+方向45°", "step_neg45": "−方向45°"}
MOTOR_PITCH_MM = {"L": 13.0, "M": 17.0, "S": 12.4}
ANGLE_DIRECTION_ORDER = {direction: index for index, direction in enumerate(ANGLE_DIRECTIONS)}
ANGLE_DEG = {"angle_0": 0., "angle_45": 45., "angle_90": 90., "angle_135": 135.,
             "angle_180": 180., "angle_m45": -45., "angle_m90": -90., "angle_m135": -135.}
ANGLE_LABELS = {key: f"{value:g}°" for key, value in ANGLE_DEG.items()}


def normalize_electrical_angle(angle_deg):
    """Wrap a cumulative electrical angle to its equivalent vector angle."""
    value = (float(angle_deg) + 180.) % 360. - 180.
    return 180. if abs(value + 180.) < 1e-9 and float(angle_deg) > 0 else value


def direction_for_electrical_angle(angle_deg):
    """Map a 45-degree cumulative step to the mother direction token."""
    wrapped = normalize_electrical_angle(angle_deg)
    nearest = int(round(wrapped / 45.)) * 45
    nearest = 180 if nearest in (-180, 180) else nearest
    wrapped_for_check = 180. if nearest == 180 and abs(wrapped + 180.) < 1e-9 else wrapped
    mapping = {0: "angle_0", 45: "angle_45", 90: "angle_90", 135: "angle_135",
               180: "angle_180", -45: "angle_m45", -90: "angle_m90", -135: "angle_m135"}
    if nearest not in mapping or abs(wrapped_for_check - nearest) > 1e-6:
        raise ValueError("电角度步进必须是45°的整数倍")
    return mapping[nearest]

# Values from the mother page. They deliberately stay here instead of in the
# UI so the two operator buttons cannot drift apart from the CCR logic.
ALIGNMENT_DEFAULTS = dict(
    pwm=2700, repeats=2, before_s=.20, stable_s=.50, sample_s=.30,
    current_rise_s=.20, min_hold_s=1.0, timeout_s=2.5, cooldown_s=.5,
    stability_rad=.05, mean_shift_rad=.01, current_limit_A=2.0,
    repeat_mean_tolerance_rad=.01,
    min_current_A=.10, idle_current_max_A=.05, temperature_limit_C=TEMPERATURE_LIMIT_C,
    current_band_tolerance_A=.10,
    level_cooldown_s=2.0, single_current_target_A=None,
)


def unwrap_display_deg(value_rad, target_deg):
    """Display a wrapped atan2 angle in the branch nearest its target vector."""
    value = math.degrees(float(value_rad))
    while value - target_deg > 180.:
        value -= 360.
    while value - target_deg < -180.:
        value += 360.
    return value


def _row_float(row, key):
    value = row.get(key)
    if value in (None, ''):
        return None
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def _alignment_order(rows):
    """Return valid rows in acquisition order, preserving repeat numbers."""
    ordered = []
    for row in rows or ():
        target = _row_float(row, 'target_elec_deg')
        if not row.get('valid') or target is None:
            continue
        sequence = row.get('alignment_sequence_index')
        try:
            sequence = int(sequence) if sequence not in (None, '') else None
        except (TypeError, ValueError):
            sequence = None
        try:
            repeat = int(float(row.get('repeat', 0) or 0))
        except (TypeError, ValueError):
            repeat = 0
        ordered.append((row, target, repeat, sequence))
    ordered.sort(key=lambda item: (item[3] is None,
                                   item[3] if item[3] is not None else 0,
                                   item[1], item[2],
                                   ANGLE_DIRECTION_ORDER.get(item[0].get('direction', ''), 99)))
    return ordered


def _alignment_hall_params(rows, hall_params=None):
    if hall_params is not None:
        try:
            values = tuple(float(v) for v in hall_params)
            if len(values) == 4 and all(math.isfinite(v) for v in values):
                return values
        except (TypeError, ValueError):
            pass
    keys = ('hall_sin_offset', 'hall_cos_offset', 'hall_sin_amplitude', 'hall_cos_amplitude')
    if rows:
        values = [_row_float(rows[0], key) for key in keys]
        if all(v is not None for v in values) and values[2] > 0 and values[3] > 0:
            return tuple(values)
    motor = str(rows[0].get('motor_size', '')).upper() if rows else ''
    # Fallback only supports old/synthetic rows. Real captures pass board
    # readback through export/draw, so their exact parameters are retained.
    return {'L': (2056., 2065., 347., 354.),
            'M': (2222., 2205., 326., 379.),
            'S': (2191., 2189., 300., 296.)}.get(motor)


def _current_vector_angle(row, target_deg):
    alpha = _row_float(row, 'alpha_signed_estimate_A')
    beta = _row_float(row, 'beta_signed_estimate_A')
    if alpha is not None and beta is not None and math.hypot(alpha, beta) >= 1e-6:
        return math.degrees(math.atan2(beta, alpha))
    # Cardinal vectors have an unenergized component with no reliable sign;
    # the commanded cumulative angle is the exact vector angle in that case.
    return target_deg


def position_angle_fit(rows, *, hall_params=None, motor_size=None):
    """Build the final result: Hall-derived mover position vs current angle.

    Position uses the pre-excitation Sin/Cos window so current-induced Hall
    distortion is not mistaken for mechanical motion.  The first valid point
    is the position origin; subsequent Hall angles are continuously unwrapped
    with the motor's A/B sign and pitch.  The ordinate comes from the measured
    signed A/B current vector where both signs are known, falling back to the
    commanded cumulative vector for cardinal points.
    """
    ordered = _alignment_order(rows)
    params = _alignment_hall_params([item[0] for item in ordered], hall_params)
    if not ordered or params is None:
        return dict(points=[], fit=None, position_points=[], angle_points=[], residuals=[],
                    sequence_fit_residual=[], position_source='无有效的励磁前两路Hall参数')
    so, co, sa, ca = params
    if sa <= 0 or ca <= 0:
        return dict(points=[], fit=None, position_points=[], angle_points=[], residuals=[],
                    sequence_fit_residual=[], position_source='两路Hall幅值参数无效')
    motor = str(motor_size or ordered[0][0].get('motor_size', '')).upper()
    pitch = MOTOR_PITCH_MM.get(motor, 13.0)
    hall_sign = 1 if motor == 'S' else -1
    previous_hall = None
    first_hall = None
    total_hall = 0.0
    points = []
    for row, target, repeat, sequence in ordered:
        # Use the no-current window for position. Older rows without the
        # before fields fall back to the stable raw window for compatibility.
        sin_value = _row_float(row, 'hall_sin_before')
        cos_value = _row_float(row, 'hall_cos_before')
        if sin_value is None or cos_value is None:
            sin_value = _row_float(row, 'hall_sin_raw')
            cos_value = _row_float(row, 'hall_cos_raw')
        if sin_value is None or cos_value is None:
            continue
        hall = math.atan2((sin_value - so) / sa, (cos_value - co) / ca)
        if first_hall is None:
            first_hall = hall
            previous_hall = hall
        else:
            delta = hall - previous_hall
            while delta > math.pi:
                delta -= 2. * math.pi
            while delta < -math.pi:
                delta += 2. * math.pi
            total_hall += delta
            previous_hall = hall
        position_mm = hall_sign * total_hall * pitch / (2. * math.pi)
        angle = unwrap_display_deg(math.radians(_current_vector_angle(row, target)), target)
        points.append((position_mm, angle, repeat, target, sequence))
    if len(points) < 2:
        return dict(points=points, fit=None,
                    position_points=[(p[0], p[1], p[2]) for p in points],
                    angle_points=[(p[0], p[1]) for p in points], residuals=[],
                    sequence_fit_residual=[],
                    position_source='两路Hall位置点不足2个')
    xbar = sum(p[0] for p in points) / len(points)
    ybar = sum(p[1] for p in points) / len(points)
    denominator = sum((p[0] - xbar) ** 2 for p in points)
    fit = None
    if denominator > 1e-12:
        slope = sum((p[0] - xbar) * (p[1] - ybar) for p in points) / denominator
        intercept = ybar - slope * xbar
        errors = [p[1] - (slope * p[0] + intercept) for p in points]
        fit = dict(slope_deg_per_mm=slope, intercept_deg=intercept,
                   rmse_deg=math.sqrt(sum(e * e for e in errors) / len(errors)),
                   max_abs_deg=max(abs(e) for e in errors), pitch_mm=pitch,
                   motor_size=motor)
    residuals = [(p[0], p[1] - (fit['slope_deg_per_mm'] * p[0] + fit['intercept_deg']), p[2])
                 for p in points] if fit else []
    return dict(points=points, fit=fit,
                position_points=[(p[0], p[1], p[2]) for p in points],
                angle_points=[(p[0], p[1]) for p in points], residuals=residuals,
                sequence_fit_residual=[(p[0], p[1] - (fit['slope_deg_per_mm'] * p[0] + fit['intercept_deg']))
                                       for p in points] if fit else [],
                position_source='励磁前两路Hall Sin/Cos连续展开；首点=0 mm')


def raw_alignment_fit(rows):
    """Return the live/static fit for the uncorrected Hall angle only.

    Each stable-window mean is one point.  The angle is unwrapped in *capture
    order*, rather than independently around each commanded vector.  This is
    important for the production workflow: the operator walks the rotor from
    one end to the other by repeatedly pressing the same 45° button, so the
    Hall angle can legitimately cross ±180° while remaining one continuous
    trace.  Choosing a branch independently for every point would turn that
    trace into artificial 360° jumps and invalidate the fit.
    """
    ordered = []
    angle_sources = set()
    for row in rows or ():
        if not row.get('valid') or row.get('target_elec_deg') is None or row.get('hall_raw_rad') is None:
            continue
        try:
            target = float(row['target_elec_deg'])
            # Real captures contain the mother-tool's existing Hall polarity
            # and zero-offset conversion.  That is still the *pre-current-
            # compensation* angle and is the correct orientation for the
            # production result.  Synthetic/legacy rows may only have the
            # sensor atan2 value, so retain that as a fallback.
            source_key = 'source_foc_raw_rad' if row.get('source_foc_raw_rad') not in (None, '') else 'hall_raw_rad'
            raw_deg = math.degrees(float(row[source_key]))
            angle_sources.add(source_key)
        except (TypeError, ValueError):
            continue
        sequence = row.get('alignment_sequence_index')
        try:
            sequence = int(sequence) if sequence not in (None, '') else None
        except (TypeError, ValueError):
            sequence = None
        ordered.append((target, raw_deg, int(row.get('repeat', 0) or 0),
                        row.get('direction', ''), sequence))
    ordered.sort(key=lambda item: (
        item[4] is None,
        item[4] if item[4] is not None else 0,
        item[0], item[2], ANGLE_DIRECTION_ORDER.get(item[3], 99)))

    # Keep one continuous Hall branch over the acquisition sequence.  Repeated
    # samples at the same target are intentionally included; nearest-branch
    # continuation is robust to normal window noise and handles both +45° and
    # -45° walks without assuming the Hall polarity.
    points = []
    previous = None
    for target, raw_deg, repeat, direction, sequence in ordered:
        if previous is None:
            measured = raw_deg
        else:
            measured = raw_deg + 360. * round((previous - raw_deg) / 360.)
        previous = measured
        points.append((target, measured, repeat, direction, sequence))

    fit = None
    if len(points) >= 2:
        xbar = sum(p[0] for p in points) / len(points)
        ybar = sum(p[1] for p in points) / len(points)
        denominator = sum((p[0] - xbar) ** 2 for p in points)
        if denominator > 1e-12:
            slope = sum((p[0] - xbar) * (p[1] - ybar) for p in points) / denominator
            intercept = ybar - slope * xbar
            errors = [p[1] - (slope * p[0] + intercept) for p in points]
            fit = dict(slope=slope, intercept=intercept,
                       rmse_deg=math.sqrt(sum(e * e for e in errors) / len(errors)),
                       max_abs_deg=max(abs(e) for e in errors),
                       # Kept as a compatibility field for old result readers;
                       # it now has the useful meaning of fit residual RMSE.
                       residual_rmse_deg=math.sqrt(sum(e * e for e in errors) / len(errors)),
                       polarity='反向' if slope < 0 else '同向')
    # The chart x-axis is the cumulative commanded electrical angle.  This
    # makes a repeated -45° walk read naturally as 0, -45, -90, ... rather
    # than hiding the direction in categorical tick labels.
    sequence_points = [(p[0], p[1], p[2]) for p in points]
    sequence_target = [(p[0], p[0]) for p in points]
    sequence_fit = ([(p[0], fit['slope'] * p[0] + fit['intercept'])
                     for p in points] if fit else [])
    sequence_fit_residual = ([(p[0], p[1] - (fit['slope'] * p[0] + fit['intercept']))
                              for p in points] if fit else [])
    # Keep the repeat index in this live-chart series for compatibility with
    # the UI event path, which uses it to distinguish repeated stable windows.
    sequence_residuals = ([(p[0], p[1] - (fit['slope'] * p[0] + fit['intercept']), p[2])
                           for p in points] if fit else [])
    if points:
        xmin, xmax = min(p[0] for p in points), max(p[0] for p in points)
        line = [(xmin, fit['slope'] * xmin + fit['intercept']),
                (xmax, fit['slope'] * xmax + fit['intercept'])] if fit else []
        residual_line = [(xmin, fit['slope'] * xmin + fit['intercept'] - xmin),
                         (xmax, fit['slope'] * xmax + fit['intercept'] - xmax)] if fit else []
    else:
        line, residual_line = [], []
    return dict(points=points, fit=fit, line=line, residual_line=residual_line,
                target_line=[(-180., -180.), (180., 180.)],
                angle_source=('母本修正前FOC霍尔电角度' if 'source_foc_raw_rad' in angle_sources
                              else '传感器原始霍尔角'),
                sequence_points=sequence_points, sequence_target=sequence_target,
                sequence_fit=sequence_fit, sequence_fit_residual=sequence_fit_residual,
                sequence_residuals=sequence_residuals,
                residuals=[(p[0], p[1] - p[0], p[2]) for p in points])


def export_raw_alignment_plot(rows, path, title='电角度标定：修正前霍尔电角度拟合', *, model_only=False):
    """Write the final uncorrected Hall-angle result image."""
    data = raw_alignment_fit(rows)
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    plt.rcParams.update({'font.sans-serif': ['Microsoft YaHei', 'SimHei', 'DejaVu Sans'],
                         'axes.unicode_minus': False})
    fig, axes = plt.subplots(2, 1, figsize=(12, 8), sharex=True, layout='constrained')
    ax, error_ax = axes
    motor_codes = {str(row.get('motor_size', '')).upper() for row in rows or ()}
    if 'M' in motor_codes:
        baseline_angle = 180.
        reference_label = '180°参考（−α / DRV1）'
        feedback_label = '修正前霍尔电角度（180°=−α / DRV1） / °'
    elif 'S' in motor_codes:
        baseline_angle = -45.
        reference_label = '−45°首点参考'
        feedback_label = '修正前霍尔电角度（−45°首点） / °'
    else:
        baseline_angle = 0.
        reference_label = '0°参考（+α / DRV1）'
        feedback_label = '修正前霍尔电角度（0°=+α / DRV1） / °'
    axis_label = (f'累计目标电角度 / °（{baseline_angle:g}°后连续按 −方向步进）'
                  if baseline_angle else '累计目标电角度 / °（0°后连续按步进方向）')
    if any(row.get('origin_command_angle_deg') not in (None, '') for row in rows or ()):
        axis_label = '累计励磁指令角 / °（相对起点角另存于 CSV）'
        reference_label = '霍尔坐标零参考（非机械端点）'
        feedback_label = '修正前霍尔电角度 / °'
    points = data['points']
    if points:
        x = [p[0] for p in data['sequence_points']]
        y = [p[1] for p in data['sequence_points']]
        target = list(data['sequence_target'])
        ax.plot(x, y, 'o-', color='#126bb0', label='修正前稳定窗口均值')
        error_ax.plot([p[0] for p in data['sequence_residuals']],
                      [p[1] for p in data['sequence_residuals']], 'o-',
                      color='#126bb0', label='相对拟合残差')
        ax.plot([p[0] for p in target], [p[1] for p in target], '--',
                color='#9aa6b2', label='目标角度')
        ax.axhline(0., linestyle=':', color='#6f7f8f',
                   linewidth=1.4, label=reference_label)
    if data['fit']:
        fit = data['fit']
        fit_points = list(data['sequence_fit'])
        error_points = list(data['sequence_fit_residual'])
        ax.plot([p[0] for p in fit_points], [p[1] for p in fit_points],
                '-', color='#dc8532', linewidth=2, label='修正前拟合')
        error_ax.plot([p[0] for p in error_points], [p[1] for p in error_points], '--',
                      color='#dc8532', linewidth=2, label='拟合误差趋势')
    error_ax.axhline(0., color='#9aa6b2', linestyle='--', linewidth=1)
    ax.set_ylabel(feedback_label)
    error_ax.set(xlabel=axis_label, ylabel='相对线性拟合残差 / °')
    ax.set_title(title)
    for view in axes:
        view.grid(alpha=.25)
        view.legend(loc='best')
    if points:
        ax.set_xlabel(axis_label)
        # The calibration points are discrete electrical-angle commands.
        # Use those exact angles as ticks instead of Matplotlib's rounded
        # 50/100-degree locator, so every measured point can be identified
        # directly from the final figure.
        tick_values = sorted({float(point[0]) for point in data['sequence_points']})
        if tick_values:
            axes[-1].set_xticks(tick_values)
            axes[-1].set_xticklabels([
                '0' if abs(value) < 1e-9 else f'{value:g}' for value in tick_values
            ])
    try:
        if model_only:
            from prod_report_plot_data import figure_model
            return figure_model(fig)
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(path, dpi=150)
        fig.savefig(path.with_suffix('.svg'))
    finally:
        plt.close(fig)
    return data


def motor_size_code(profile: str) -> str:
    return {"large": "L", "medium": "M", "small": "S"}[profile]


def alignment_defaults(profile: str, node: int, directions=OPERATOR_DIRECTIONS) -> dict:
    """Build the complete hidden configuration used by a single angle run."""
    size = motor_size_code(profile)
    cfg = dict(ALIGNMENT_DEFAULTS, motor_size=size, node=int(node),
               directions=tuple(directions), current_levels=None)
    # Exactly the mother table and polarity; never silently substitute a zero
    # table or invented Hall normalization if the source is missing/corrupt.
    from bench_elec_alignment import load_profile
    # Prefer the bundled mother files so a copied/packaged application is
    # self-contained.  Keep the original development checkout as a fallback
    # for older installations that do not yet contain User/App/Inc.
    roots = [Path(__file__).resolve().parent,
             Path(r"E:\Desktop\Linear_Motor_Ctrl_A32-main(2)\Linear_Motor_Ctrl_A32-main")]
    for root in roots:
        if (root / "User" / "App" / "Inc").is_dir():
            cfg["profile"] = load_profile(size, root)
            break
    else:
        raise ValueError('未找到母本电角度补偿表；未启动励磁，请恢复配套参数文件')
    return cfg


def _point_row(direction: str, repeat: int, index: int, noise: float = 0., pwm=2700,
               target_deg=None) -> dict:
    target = ANGLE_DEG[direction] if target_deg is None else float(target_deg)
    # Synthetic feedback intentionally includes a small, visible repeat error
    # so the live chart exercises the same raw/current-comp paths as hardware.
    raw = math.radians(target + 1.8 + noise)
    comp = math.radians(target + .55 + noise * .5)
    return dict(step=index, repeat=repeat, direction=direction, valid=True,
                target_elec_deg=target, target_elec_rad=math.radians(target),
                hall_raw_rad=raw, hall_current_comp_rad=comp,
                source_foc_error_deg=.55 + noise * .5, active_current_A=.98,
                alpha_magnitude_A=.70, beta_magnitude_A=.70, pwm=pwm,
                sample_count=30)


class SimElecAlignmentJob:
    task = "elec_alignment"

    def __init__(self, config, folder, emit):
        self.config, self.folder, self.emit = config, Path(folder), emit
        self.cancel = threading.Event()
        self.state, self.error, self.result = "idle", "", None
        self.rows = []
        self.thread = threading.Thread(target=self.run, name="sim-elec-alignment", daemon=True)

    def start(self):
        self.thread.start()

    def is_alive(self):
        return self.thread.is_alive()

    def request_stop(self):
        self.cancel.set()

    def run(self):
        self.measurement_started = time.monotonic()
        from bench_elec_alignment import repeat_consistency_report, require_repeat_consistency
        try:
            self.folder.mkdir(parents=True, exist_ok=True)
            directions = tuple(self.config["directions"])
            target_map = self.config.get('target_elec_deg_by_direction', {})
            self.emit("alignment_status", "模拟：正在按固定电角度励磁并等待霍尔反馈…")
            for repeat in range(1, int(self.config["repeats"]) + 1):
                for index, direction in enumerate(directions, 1):
                    if self.cancel.is_set():
                        raise InterruptedError("电角度标定已停止")
                    if self.config.get('jog_only'):
                        self.emit('alignment_status', '模拟准备点动：指令已执行，不生成标定点')
                        continue
                    row = _point_row(direction, repeat, index + (repeat - 1) * len(directions),
                                     noise=(repeat - 2) * .4, pwm=self.config['pwm'],
                                     target_deg=target_map.get(direction))
                    row['alignment_sequence_index'] = self.config.get('alignment_sequence_index')
                    row['alignment_step_direction'] = self.config.get('alignment_step_direction')
                    row['origin_command_angle_deg'] = self.config.get('origin_command_angle_deg')
                    origin = self.config.get('origin_command_angle_deg')
                    row['relative_command_deg'] = None if origin is None else row['target_elec_deg'] - origin
                    row['alignment_round_id'] = self.config.get('alignment_round_id')
                    self.rows.append(row)
                    self.emit("alignment_point", row)
                    shown_target = target_map.get(direction, ANGLE_DEG[direction])
                    self.emit("alignment_status", f"第{repeat}/{self.config['repeats']}轮：累计 {shown_target:+g}° 已采集")
                    time.sleep(.035)
            require_repeat_consistency(repeat_consistency_report(self.rows, self.config))
            self.state = "completed"
        except InterruptedError as exc:
            self.state, self.error = "stopped", str(exc)
        except Exception as exc:
            self.state, self.error = "failed", str(exc)
        finally:
            self._write_files()
            self.result = dict(state=self.state, error=self.error, folder=str(self.folder),
                               points=len(self.rows), quality_valid=self.state == "completed" and not self.config.get('jog_only'),
                               shutdown_confirmed=True, excitation_started=True,
                               repeat_consistency=repeat_consistency_report(self.rows, self.config),
                               summary=f"已采集 {len(self.rows)} 个角度反馈点（模拟）")
            self.measurement_finished = time.monotonic()
            self.emit("alignment_finished", self)

    def _write_files(self):
        from bench_elec_alignment import repeat_consistency_report
        self.folder.mkdir(parents=True, exist_ok=True)
        (self.folder / 'config.json').write_text(json.dumps(
            dict(config=self.config, simulated=True), ensure_ascii=False, indent=2), encoding='utf8')
        if self.rows:
            with (self.folder / "points.csv").open("w", newline="", encoding="utf-8-sig") as stream:
                writer = csv.DictWriter(stream, fieldnames=list(self.rows[0]))
                writer.writeheader(); writer.writerows(self.rows)
        consistency = repeat_consistency_report(self.rows, self.config)
        (self.folder / 'repeat_consistency.json').write_text(json.dumps(
            consistency, ensure_ascii=False, indent=2), encoding='utf8')
        (self.folder / "result.json").write_text(json.dumps(
            dict(state=self.state, error=self.error, points=len(self.rows), partial=self.state != "completed",
                 repeat_consistency=consistency, jog_only=bool(self.config.get('jog_only'))),
            ensure_ascii=False, indent=2), encoding="utf8")


class RealElecAlignmentJob:
    """Thread adapter around the mother AlignmentRun (which is not a Thread)."""
    task = "elec_alignment"

    def __init__(self, client, receiver, can_link, config, folder, emit, temperature_gate=None):
        self.client, self.receiver, self.can_link = client, receiver, can_link
        self.config = dict(config)
        self.temperature_gate = temperature_gate
        self.runner = None
        self.emitted_rows = []
        self.cancel = threading.Event()
        self.folder, self.emit = Path(folder), emit
        self.thread = threading.Thread(target=self.run, name="elec-alignment", daemon=True)
        self.state, self.error, self.result = "idle", "", None

    def start(self):
        self.thread.start()

    def is_alive(self):
        return self.thread.is_alive()

    def request_stop(self):
        self.cancel.set()

    def _emit_point(self, row):
        row = dict(row)
        row['alignment_sequence_index'] = self.config.get('alignment_sequence_index')
        row['alignment_step_direction'] = self.config.get('alignment_step_direction')
        origin = self.config.get('origin_command_angle_deg')
        row['origin_command_angle_deg'] = origin
        row['relative_command_deg'] = None if origin is None else row['target_elec_deg'] - origin
        row['alignment_round_id'] = self.config.get('alignment_round_id')
        self.emitted_rows.append(row)
        self.emit('alignment_point', row)

    def _rewrite_points_with_sequence(self):
        if not self.emitted_rows:
            return
        path = self.folder / 'points.csv'
        fields = list(dict.fromkeys(key for row in self.emitted_rows for key in row))
        with path.open('w', newline='', encoding='utf-8-sig') as stream:
            writer = csv.DictWriter(stream, fieldnames=fields, extrasaction='ignore')
            writer.writeheader()
            writer.writerows(self.emitted_rows)

    def run(self):
        self.measurement_started = time.monotonic()
        power_session_started = False
        self.state = 'running'
        try:
            from bench_elec_alignment import AlignmentRun
            self.can_link.check()
            if self.cancel.is_set():
                raise InterruptedError('电角度标定已停止，未启动励磁')
            self.can_link.attach_pwm_receiver(self.receiver)
            self.emit('alignment_status', '正在读取板端生效霍尔偏置与幅值…')
            params, source = self.can_link.read_hall_parameters()
            if self.cancel.is_set():
                raise InterruptedError('电角度标定已停止，未启动励磁')
            self.config['hall_params'] = tuple(params)
            self.config['hall_params_source'] = 'board Flash' if source else 'board defaults'
            self.can_link.check()
            self.runner = AlignmentRun(
                self.client, self.receiver, self.config, self.folder, self.cancel,
                on_point=self._emit_point,
                on_status=lambda text: self.emit('alignment_status', text),
                can_check=self.can_link.check,
                # The mother CSV schema is HallSample, not TelemetrySample
                # (which contains a nested packet dictionary).
                telemetry_history=self.can_link.hall_history)
            self.runner.temperature_gate = self.temperature_gate
            if self.config.get('temperature_managed'):
                if self.temperature_gate is None:
                    raise RuntimeError('温度保护未初始化，禁止励磁')
                # Parameter readback may take longer than the freshness limit.
                # Refresh via OFF readbacks before authorizing any power session.
                self.runner.confirm_off()
                self.temperature_gate.require_ready(self.runner.latest)
            self.client.begin_power_session(self.cancel)
            power_session_started = True
            self.runner.execute()
            self.state, self.error = self.runner.state, self.runner.error
        except InterruptedError as exc:
            self.state, self.error = 'stopped', str(exc)
        except Exception as exc:
            self.state, self.error = 'failed', str(exc)
        finally:
            try:
                self._rewrite_points_with_sequence()
            except (OSError, csv.Error) as exc:
                self.state = 'failed'
                self.error += '；序列结果保存失败：' + str(exc)
            # Also cover errors before/after AlignmentRun's own try/finally,
            # e.g. writing its initial configuration or final exports.
            try:
                if power_session_started and not self.runner.shutdown_confirmed:
                    self.runner.shutdown()
            except Exception as exc:
                self.state = 'failed'
                self.error += '；关闭励磁未确认：' + str(exc)
            finally:
                if power_session_started:
                    try:
                        self.client.end_power_session()
                    except Exception as exc:
                        self.state = 'failed'
                        self.error = (self.error + '；' if self.error else '') + \
                                     '功率会话释放失败：' + str(exc)
            result_file = self.folder / "result.json"
            result = {}
            if result_file.is_file():
                try:
                    result = json.loads(result_file.read_text(encoding="utf8"))
                except (OSError, ValueError):
                    result = {}
            result.update(state=self.state, error=self.error, folder=str(self.folder),
                          points=len(getattr(self.runner, "rows", [])),
                          shutdown_confirmed=bool(self.runner and self.runner.shutdown_confirmed),
                          excitation_started=any(command.get('command') == 1 and
                              any(command.get('ccr', ())) for command in getattr(self.runner, 'commands', [])),
                          quality_valid=self.state == "completed" and not self.config.get('jog_only'),
                          jog_only=bool(self.config.get('jog_only')),
                          alignment_action=self.config.get('alignment_action'),
                          origin_command_angle_deg=self.config.get('origin_command_angle_deg'),
                          relative_command_deg=self.config.get('relative_command_deg'))
            try:
                self.folder.mkdir(parents=True, exist_ok=True)
                result_file.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf8')
            except OSError as exc:
                self.state = result['state'] = 'failed'
                self.error = result['error'] = self.error + '；结果保存失败：' + str(exc)
                result['quality_valid'] = False
            self.result = result
            try:
                self.can_link.detach_pwm_receiver(self.receiver)
            except Exception:
                pass
            self.measurement_finished = time.monotonic()
            self.emit("alignment_finished", self)
