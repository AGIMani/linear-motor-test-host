"""A/B phase current versus confirmed PWM readback for the live display and the workpiece report."""
import base64
import csv
from functools import lru_cache
import io
import math
from statistics import fmean

from prod_analysis import _linfit
from prod_phase_checkpoint import recorded_a_driver
from prod_report_plot_data import figure_model, plot_binding


TITLE = 'A、B 相电流随 PWM 的变化'
CHANNELS = {'A': ('ccr_pa0', 'ccr_pa1', 'ia_A'),
            'B': ('ccr_pa22', 'ccr_pa25', 'ib_A')}
LEGACY_CHANNELS = {'A': ('ccr_pa22', 'ccr_pa25', 'ia_A'),
                   'B': ('ccr_pa0', 'ccr_pa1', 'ib_A')}
PWM_PERIOD = 4199


def _whole(value):
    # A resumed CSV may contain an integral readback such as "700.0".
    number = float(value)
    if not number.is_integer():
        raise ValueError('non-integral count')
    return int(number)


def _read_points(rows):
    rows = list(rows)
    driver = recorded_a_driver(rows)
    points = {phase: [] for phase in CHANNELS}
    if driver not in (None, 'DRV1', 'DRV2'):
        return points
    channels = LEGACY_CHANNELS if driver == 'DRV2' else CHANNELS
    for row in rows:
        phase = row.get('phase')
        if phase not in CHANNELS or str(row.get('ccr_confirmed')).strip().lower() not in ('true', '1'):
            continue
        positive, negative, current = channels[phase]
        try:
            high, low = _whole(row[positive]), _whole(row[negative])
            if not (0 <= high <= PWM_PERIOD and 0 <= low <= PWM_PERIOD and _whole(row['sample_count']) > 0):
                continue
            pwm = high - low
            if row.get('target_ccr') not in (None, '') and pwm != _whole(row['target_ccr']):
                continue
            # measured_A is the excited phase's measured channel in older exports.
            amps = float(row.get(current, row.get('measured_A')))
        except (KeyError, TypeError, ValueError, OverflowError):
            continue
        if math.isfinite(amps):
            points[phase].append((pwm, amps))
    return points


def _phase_fit(points):
    levels = {x for x, _ in points}
    fit = dict(points=len(points), pwm_levels=len(levels), slope_A_per_CCR=None,
               intercept_A=None, r_squared=None, rmse_A=None)
    if len(levels) < 2:
        return fit
    xs, ys = zip(*points)
    slope, intercept, r2 = _linfit(xs, ys)
    fit.update(slope_A_per_CCR=slope, intercept_A=intercept,
               r_squared=r2 if min(ys) != max(ys) else None,
               rmse_A=math.sqrt(fmean((y - (slope*x + intercept))**2 for x, y in points)))
    return fit


def analyze_pwm_current(rows):
    """Group confirmed readbacks by excited phase; fit every individual sample row equally."""
    points = _read_points(rows)
    return points, {phase: _phase_fit(samples) for phase, samples in points.items()}


def pwm_level_means(samples):
    by_level = {}
    for x, y in samples:
        by_level.setdefault(x, []).append(y)
    return [(x, fmean(by_level[x])) for x in sorted(by_level)]


def current_equation(fit):
    slope, intercept = fit['slope_A_per_CCR'], fit['intercept_A']
    if slope is None:
        return 'PWM 档数不足'
    return f"{slope:.8f} × ΔCCR {'+' if intercept >= 0 else '−'} {abs(intercept):.4f}"


def _plot(points, fits):
    import matplotlib
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure

    with matplotlib.rc_context({'font.family': ['Microsoft YaHei', 'SimHei', 'DejaVu Sans'],
                                'axes.unicode_minus': False}):
        fig = Figure(figsize=(12, 4.9), dpi=145, facecolor='white')
        canvas = FigureCanvasAgg(fig)
        axes = fig.subplots(1, 2, sharex=True, sharey=True)
        fig.subplots_adjust(left=.075, right=.975, bottom=.235, top=.90, wspace=.12)
        handles = {}
        for ax, (phase, samples) in zip(axes, points.items()):
            ax.set_title(f'{phase} 相', loc='left', fontsize=14, fontweight='bold')
            ax.set_xlabel('PWM 差值 ΔCCR（计数）')
            ax.set_axisbelow(True)
            ax.grid(color='#e3e9ed', linewidth=.7)
            ax.axhline(0, color='#a9b8c0', linewidth=.8)
            ax.spines[['right', 'top']].set_visible(False)
            if not samples:
                ax.text(.5, .5, '无有效测点', ha='center', transform=ax.transAxes)
                continue
            xs, ys = zip(*samples)
            handles['单次实测点'] = ax.scatter(xs, ys, s=23, color='#347b9b', alpha=.35, edgecolors='none', zorder=2, label='单次实测点')
            levels, means = zip(*pwm_level_means(samples))
            handles['各 PWM 档实测均值'], = ax.plot(levels, means,
                color='#0b6684', marker='o', markersize=4.6, markerfacecolor='white', linewidth=1.7, label='各 PWM 档实测均值')
            fit = fits[phase]
            if fit['slope_A_per_CCR'] is not None:
                ends = [levels[0], levels[-1]]
                handles['全部测点的线性拟合'], = ax.plot(ends, [fit['slope_A_per_CCR']*x + fit['intercept_A'] for x in ends],
                    color='#b34b27', linestyle='--', linewidth=1.8, label='全部测点的线性拟合')
        axes[0].set_ylabel('实测相电流（A）')
        all_levels = sorted({x for samples in points.values() for x, _ in samples})
        if 1 < len(all_levels) <= 15:
            stride = math.ceil((len(all_levels) - 1) / 6)
            axes[0].set_xticks(sorted(set(all_levels[::stride] + [all_levels[-1]])))
        fig.legend(handles.values(), handles.keys(), loc='lower center', ncol=len(handles), frameon=False)
        with io.BytesIO() as buffer:
            canvas.print_png(buffer)
            return base64.b64encode(buffer.getvalue()).decode('ascii'), figure_model(fig)


@lru_cache(maxsize=2)
def _from_csv(contents):
    # Workpiece.save regenerates the report between experiments. Reuse only identical point data.
    with io.StringIO(contents.decode('utf-8-sig'), newline='') as stream:
        points, fits = analyze_pwm_current(csv.DictReader(stream))
    if not any(points.values()):
        return {}, ''
    parts = [f'<h3>{TITLE}</h3>',
             '<p class="muted">ΔCCR 取板端 PWM 回读差值（±4199 对应 ±100%）。'
             '电流幅值取实测，正负号按桥臂极性记录。每相合并各位置的往返及零档测点，逐点等权拟合。</p>']
    try:
        png, model = _plot(points, fits)
    except ImportError:
        parts.append('<p>绘图库未安装，拟合参数见下表。</p>')
    else:
        attrs, data = plot_binding(model, 'phase-pwm-current')
        parts.append(f'<img src="data:image/png;base64,{png}" alt="{TITLE}及线性拟合"{attrs}>{data}')
    parts.append('<table><tr><th>相别</th><th>有效测点</th><th>PWM 档数</th>'
                 '<th>拟合电流 I（A）</th><th>R²</th><th>RMSE（A）</th></tr>')
    for phase, fit in fits.items():
        equation = current_equation(fit)
        r2 = '—' if fit['r_squared'] is None else f"{fit['r_squared']:.4f}"
        rmse = '—' if fit['rmse_A'] is None else f"{fit['rmse_A']:.4f}"
        parts.append(f"<tr><td>{phase} 相</td><td>{fit['points']}</td><td>{fit['pwm_levels']}</td>"
                     f"<td>{equation}</td><td>{r2}</td><td>{rmse}</td></tr>")
    parts.append('</table>')
    return fits, ''.join(parts)


@lru_cache(maxsize=3)
def _current_hall_models(points_file, revision, has_all, has_first):
    from bench_phase_hall_plot import _export_all_positions, _export_single
    from prod_phase_checkpoint import read_points

    rows = read_points(points_file)
    folder = points_file.parent
    models = {}
    if rows and has_all:
        models['all'] = _export_all_positions(folder, rows, data_only=True)
    first = [row for row in rows if row.get('position_index', 1) == 1]
    if first and has_first:
        models['first'] = _export_single(folder/'position_001', first, data_only=True)
    return models


def current_hall_plot_models(folder):
    points_file = folder/'points.csv'
    try:
        stat = points_file.stat()
        return _current_hall_models(points_file, (stat.st_mtime_ns, stat.st_size),
                                    (folder/'current_vs_hall_all.png').is_file(),
                                    (folder/'position_001/current_vs_hall.png').is_file())
    except (OSError, ImportError, KeyError, ValueError, TypeError, csv.Error):
        # Historical records can contain just the exported picture.
        return {}


def pwm_current_report(points_file):
    try:
        return _from_csv(points_file.read_bytes())
    except (OSError, UnicodeError, csv.Error):
        return {}, ''
