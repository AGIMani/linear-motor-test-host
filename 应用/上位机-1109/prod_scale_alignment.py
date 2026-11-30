"""Production adapter for the reference bench's magnetic-scale angle calibration.

The legacy Hall analysis remains in prod_elec_alignment for archived results.
New captures use bench_elec_scale, copied from the updated three-device app.
"""
from __future__ import annotations
import json
import math
from pathlib import Path
import threading

from prod_elec_alignment import MOTOR_PITCH_MM, motor_size_code, ANGLE_DEG
from prod_alignment_session import TEMPERATURE_LIMIT_C

SCHEMA = 'scale_electrical_alignment_v1'
# Electrical-angle calibration limits requested for each motor profile.
# These are measured phase-current limits, not Iq commands.
ALIGNMENT_CURRENT_LIMIT_A = {'large': 5.0, 'medium': 4.5, 'small': 4.0}
ALIGNMENT_PWM = 3800


def alignment_defaults(profile, node, directions=('angle_45', 'angle_m45')):
    from bench_elec_scale import make_config
    if profile not in ALIGNMENT_CURRENT_LIMIT_A:
        raise ValueError(f'不支持的电机规格：{profile}')
    return dict(make_config(node, pwm=ALIGNMENT_PWM, temperature_limit_C=TEMPERATURE_LIMIT_C,
                           current_limit_A=ALIGNMENT_CURRENT_LIMIT_A[profile]),
                motor_size=motor_size_code(profile),
                directions=tuple(directions), schema=SCHEMA)


def _save_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf8')


def _point_row(config, repeat, noise=0.):
    target = float(config.get('alignment_target_angle_deg', ANGLE_DEG[config['directions'][0]]))
    origin = config.get('origin_command_angle_deg')
    origin = target if origin is None else float(origin)
    zero = float(config.get('scale_zero_absolute_mm') or 0.)
    # Deliberately nonzero absolute ruler origin; no Hall-derived position.
    position = zero + (target-origin) * MOTOR_PITCH_MM[config['motor_size']] / 360.
    return dict(valid=True, repeat=repeat, command_unwrapped_deg=target,
                theta_i_unwrapped_deg=target+noise,
                theta_i_wrapped_deg=(target+noise+180.) % 360.-180.,
                scale_absolute_mm=position+noise*.001,
                scale_p2p_mm=.001, scale_shift_mm=.0002, scale_std_mm=.0002,
                alpha_A=math.cos(math.radians(target)), beta_A=math.sin(math.radians(target)),
                hall_sin_mean=2200., hall_cos_mean=2300., pwm_samples=15, scale_samples=15,
                angle_source='measured_current_vector', simulated=True)


def _annotate(row, config):
    row = dict(row)
    target = float(row['command_unwrapped_deg'])
    origin = config.get('origin_command_angle_deg')
    zero = config.get('scale_zero_absolute_mm')
    action = config.get('alignment_action', 'capture')
    row.update(schema=SCHEMA, motor_size=config['motor_size'], node=config['node'],
               pwm=config['pwm'], target_elec_deg=target, target_elec_rad=math.radians(target),
               alignment_sequence_index=config.get('alignment_sequence_index', 0),
               alignment_step_direction=action, origin_command_angle_deg=origin,
               relative_command_deg=None if origin is None else target-float(origin),
               alignment_round_id=config.get('alignment_round_id'),
               scale_zero_absolute_mm=zero,
               scale_relative_mm=None if zero is None else row['scale_absolute_mm']-float(zero),
               phase_step_sign=-1 if action.endswith('neg45') else 1 if action.endswith('pos45') else 0)
    return row


def scale_alignment_fit(rows):
    from bench_elec_scale import fit_points
    valid = []
    for source in rows or ():
        if source.get('valid') not in (True, 'True', 'true', '1', 1):
            continue
        # Never reinterpret old Hall captures as ruler truth, or mix both schemes.
        if source.get('schema') != SCHEMA:
            continue
        row = dict(source)
        try:
            for key in ('scale_absolute_mm', 'theta_i_unwrapped_deg', 'scale_zero_absolute_mm'):
                row[key] = float(row[key])
                if not math.isfinite(row[key]):
                    raise ValueError(key)
        except (KeyError, TypeError, ValueError):
            continue
        valid.append(row)
    valid.sort(key=lambda r: int(r.get('alignment_sequence_index', 0)))
    zero = valid[0]['scale_zero_absolute_mm'] if valid else 0.
    if any(abs(r['scale_zero_absolute_mm']-zero) > 1e-9 for r in valid):
        raise ValueError('本轮磁栅零点不一致，禁止混合拟合')
    fit = fit_points(valid, zero_mm=zero)
    points = [(r['scale_absolute_mm']-zero, r['theta_i_unwrapped_deg'], r.get('repeat_count', 2)) for r in valid]
    return dict(schema=SCHEMA, points=points, fit=fit, scale_zero_absolute_mm=zero,
                sequence_points=points,
                sequence_fit=([(x, fit['slope_deg_per_mm']*x+fit['intercept_at_reference_deg']) for x, _, _ in points] if fit else []),
                sequence_residuals=([(p[0], e, p[2]) for p, e in zip(points, fit['residuals_deg'])] if fit else []),
                position_source='磁栅绝对位置减本轮零点；不使用霍尔估算位置')


def export_scale_alignment_plot(rows, path, title='电角度标定：磁栅位置拟合', *, model_only=False):
    data = scale_alignment_fit(rows)
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    plt.rcParams.update({'font.sans-serif': ['Microsoft YaHei', 'SimHei', 'DejaVu Sans'], 'axes.unicode_minus': False})
    fig, (ax, residual_ax) = plt.subplots(2, 1, figsize=(12, 8), sharex=True, layout='constrained')
    if data['points']:
        ax.scatter([p[0] for p in data['points']], [p[1] for p in data['points']], label='两次吸附均值')
    if data['fit']:
        line = sorted(data['sequence_fit'])
        ax.plot([p[0] for p in line], [p[1] for p in line], color='#dc8532', label='位置→电角度拟合')
        residual_ax.scatter([p[0] for p in data['sequence_residuals']], [p[1] for p in data['sequence_residuals']], label='拟合残差')
        fit = data['fit']
        ax.set_title(title + f"\ny = {fit['slope_deg_per_mm']:.6f} x + {fit['intercept_at_reference_deg']:.6f}；RMSE {fit['rmse_deg']:.3f}°")
    else:
        ax.set_title(title+'（至少3个不同位置且跨度≥0.1 mm后拟合）')
    ax.set_ylabel('吸附电角度 / °（实测电流矢量）')
    residual_ax.set(xlabel='磁栅相对位置 / mm（原始值 − 本轮零点）', ylabel='线性拟合残差 / °')
    residual_ax.axhline(0., color='#9aa6b2', linestyle='--')
    for chart in (ax, residual_ax):
        chart.grid(alpha=.25)
        if chart.get_legend_handles_labels()[0]: chart.legend(loc='best')
    try:
        if model_only:
            from prod_report_plot_data import figure_model
            return figure_model(fig)
        path = Path(path)
        fig.savefig(path, dpi=150)
        fig.savefig(path.with_suffix('.svg'))
    finally:
        plt.close(fig)
    return data


class SimElecAlignmentJob:
    task = 'elec_alignment'

    def __init__(self, config, folder, emit):
        self.config, self.folder, self.emit = dict(config), Path(folder), emit
        self.cancel = threading.Event()
        self.state, self.error, self.result = 'idle', '', None
        self.rows, self.point = [], None
        self.thread = threading.Thread(target=self.run, name='scale-elec-alignment', daemon=True)

    def start(self): self.thread.start()
    def is_alive(self): return self.thread.is_alive()
    def request_stop(self): self.cancel.set()

    def _persist(self, shutdown_confirmed, excitation_started):
        from bench_elec_scale import write_csv
        self.folder.mkdir(parents=True, exist_ok=True)
        good = self.state == 'completed' and shutdown_confirmed
        if not good:
            self.point = None
            for row in self.rows: row['valid'] = False
        self.result = dict(schema=SCHEMA, state=self.state, error=self.error,
                           shutdown_confirmed=shutdown_confirmed, excitation_started=excitation_started,
                           jog_only=bool(self.config.get('jog_only')), point=self.point,
                           points=int(self.point is not None), quality_valid=good and self.point is not None,
                           scale_zero_absolute_mm=self.config.get('scale_zero_absolute_mm'),
                           alignment_action=self.config.get('alignment_action'))
        # Publish only after both repeats, confirmed OFF and successful file writes.
        write_csv(self.folder/'repeats.csv', self.rows)
        write_csv(self.folder/'points.csv', [self.point] if self.point is not None else [])
        _save_json(self.folder/'result.json', self.result)
        if self.point is not None:
            self.emit('alignment_point', self.point)

    def _save_failure(self, exc):
        self.state, self.point = 'failed', None
        self.error += '；结果保存失败：'+str(exc)
        self.result = dict(self.result or {}, state=self.state, error=self.error,
                           quality_valid=False, point=None)
        try: _save_json(self.folder/'result.json', self.result)
        except OSError: pass

    def run(self):
        from bench_elec_scale import combine_repeats
        started = False
        self.state = 'running'
        try:
            self.folder.mkdir(parents=True, exist_ok=True)
            _save_json(self.folder/'config.json', self.config)
            for repeat in range(1, 2 if self.config.get('jog_only') else 3):
                if self.cancel.wait(.03): raise InterruptedError('电角度标定已停止')
                started = True
                self.emit('alignment_status', f'模拟磁栅吸附：第{repeat}次')
                self.rows.append(_annotate(_point_row(self.config, repeat, -.02 if repeat == 1 else .02), self.config))
            if not self.config.get('jog_only'):
                self.point = _annotate(combine_repeats(self.rows, self.config), self.config)
            self.state = 'completed'
        except InterruptedError as exc:
            self.state, self.error = 'stopped', str(exc)
        except Exception as exc:
            self.state, self.error = 'failed', str(exc)
        finally:
            try: self._persist(True, started)
            except Exception as exc: self._save_failure(exc)
            self.emit('alignment_finished', self)


def _runner_type():
    from bench_elec_scale import ScaleAngleRun
    from bench_phase_pwm import PwmHallRun

    class ProductionScaleRun(ScaleAngleRun):
        def drain(self):
            # Loss of the ruler must not prevent acknowledging the CAN OFF command.
            if self.stage == 'stop':
                return PwmHallRun.drain(self)
            return super().drain()
    return ProductionScaleRun


class RealElecAlignmentJob(SimElecAlignmentJob):
    def __init__(self, client, receiver, can_link, config, folder, emit, temperature_gate=None, *, bench_link):
        super().__init__(config, folder, emit)
        self.client, self.receiver, self.can_link = client, receiver, can_link
        self.bench_link, self.scale = bench_link, bench_link.service
        self.temperature_gate, self.runner = temperature_gate, None

    def _check_connections(self):
        self.can_link.check()
        if self.can_link.client is not self.client:
            raise RuntimeError('CAN连接已改变，请重新建立参考')
        if self.scale is None or self.bench_link.service is not self.scale or not self.scale.running:
            raise RuntimeError('磁栅台架连接已改变，请重新建立参考')

    def run(self):
        self.state = 'running'
        power_started = False
        try:
            self._check_connections()
            if self.cancel.is_set(): raise InterruptedError('电角度标定已停止，未启动励磁')
            self.can_link.attach_pwm_receiver(self.receiver)
            # Preparation uses one excitation; formal points require two powered
            # repeats, with passive recoil settling while output is OFF.
            self.runner = _runner_type()(self.client, self.receiver, self.scale, self.config,
                self.config['alignment_target_angle_deg'], self.folder, self.cancel,
                prepare=bool(self.config.get('jog_only')),
                on_status=lambda value: self.emit('alignment_status', value),
                can_check=self._check_connections)
            self.runner.read_scale()
            self.runner.confirm_off()
            if self.temperature_gate is None:
                raise RuntimeError('温度遥测检查未初始化，禁止励磁')
            self.temperature_gate.require_ready(self.runner.latest)
            self.client.begin_power_session(self.cancel)
            power_started = True
            self.runner.execute()
            self.state, self.error = self.runner.state, self.runner.error
        except InterruptedError as exc:
            self.state, self.error = 'stopped', str(exc)
        except Exception as exc:
            self.state, self.error = 'failed', str(exc)
        finally:
            try:
                if self.runner is not None and not self.runner.shutdown_confirmed:
                    self.runner.shutdown()
            except Exception as exc:
                self.state = 'failed'; self.error += '；关闭励磁未确认：'+str(exc)
            finally:
                if power_started:
                    try: self.client.end_power_session()
                    except Exception as exc:
                        self.state = 'failed'; self.error += '；功率会话释放失败：'+str(exc)
            off = bool(self.runner and self.runner.shutdown_confirmed)
            started = bool(self.runner and self.runner.excitation_attempted)
            if self.runner is not None:
                self.rows = [_annotate(row, self.config) for row in self.runner.rows]
                if self.state == 'completed' and off and self.runner.point is not None:
                    self.point = _annotate(self.runner.point, self.config)
            try: self._persist(off, started)
            except Exception as exc: self._save_failure(exc)
            finally:
                try: self.can_link.detach_pwm_receiver(self.receiver)
                except Exception: pass
                self.emit('alignment_finished', self)
