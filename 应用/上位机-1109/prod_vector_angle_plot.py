"""Present the measured D-axis angle of each force peak and the stored joint fit."""
from __future__ import annotations

from datetime import datetime
import math
from pathlib import Path

from matplotlib import rc_context
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator, MultipleLocator
from matplotlib.text import Text

_LEGS = (('forward', '去程', '#116da5', 'o'), ('reverse', '回程', '#be5716', '^'))
_BIDIRECTIONAL_STYLE = ('bidirectional', '往返均值峰', '#197466', 'D')
_VALID_LEGS = ('forward', 'reverse', 'bidirectional')
_GREEN = '#197466'
_INK = '#1d374a'
_MUTED = '#4a5e6e'


def _finite(value):
    return isinstance(value, (float, int)) and math.isfinite(value)


def _relative_fit(model, config, measured):
    """Express the saved absolute-position model on the plotted relative ruler axis."""
    k, b = model.get('slope_zeroed_deg_per_mm'), model.get('intercept_at_zero_deg')
    if _finite(k) and _finite(b):
        return k, b
    k_abs = model.get('slope_deg_per_mm')
    xref, yref = model.get('x_reference_mm'), model.get('intercept_at_reference_deg')
    if not all(_finite(v) for v in (k_abs, xref, yref)):
        return None
    sign, zero = config.get('scale_coordinate_sign'), config.get('scale_zero_absolute_mm')
    if sign in (-1, 1) and _finite(zero):
        return k_abs*sign, yref + k_abs*(zero-xref)
    # Older diagnostics retain both ruler coordinates at every peak.
    coord = [(r.get('position_mm'), r.get('absolute_position_mm')) for r in measured]
    coord = sorted((x, a) for x, a in coord if _finite(x) and _finite(a))
    if len(coord) >= 2 and coord[-1][0] > coord[0][0]:
        x0, a0 = coord[0]
        factor = (coord[-1][1]-a0) / (coord[-1][0]-x0)
        if math.isclose(abs(factor), 1., abs_tol=1e-6):
            k_rel = k_abs * (1 if factor > 0 else -1)
            return k_rel, yref + k_abs*(a0-xref) - k_rel*x0
    return None


def angle_plot_data(result, config=None):
    """Keep the fitted cycle choice and measured D-axis angle, including rejected-fit diagnostics."""
    config = config or result.get('scan_config') or {}
    fit = result.get('fit') or {}
    valid = fit.get('valid') is True
    model = fit if valid else fit.get('diagnostic_fit') or {}
    detail = fit.get('points_detail') if valid else fit.get('diagnostic_points')
    measured = detail or result.get('peaks') or []
    coefficients = _relative_fit(model, config, measured)
    has_bidirectional = any(r.get('leg') == 'bidirectional' for r in measured)
    combined = list(measured)
    if has_bidirectional:
        # Also include per-leg single-pass sine peaks so round-trip lag stays visible.
        combined.extend(r for r in (result.get('peaks') or []) if r.get('leg') in ('forward', 'reverse'))
    points = []
    for r in combined:
        x, wrapped, leg = r.get('position_mm'), r.get('theta_e_wrapped_deg'), r.get('leg')
        if not (_finite(x) and _finite(wrapped)) or leg not in _VALID_LEGS:
            continue
        # theta_e_wrapped_deg is calculated from measured alpha/beta current by
        # theta_i - 90 * peak_sign * force_q_sign. The command is not a measurement.
        theta = r.get('theta_e_unwrapped_deg') if model else None
        if not _finite(theta):
            if coefficients:
                predicted = coefficients[0]*x + coefficients[1]
                theta = predicted + (wrapped-predicted+180.) % 360. - 180.
            else:
                theta = wrapped % 360.
        # The rounding is display-only. In particular, 359.999... displays as 0°.
        label_angle = round(wrapped % 360., 1) % 360.
        points.append(dict(x=x, y=theta, wrapped_deg=wrapped % 360., label=f'{label_angle:g}°',
                           command_deg=r.get('command_deg'), leg=leg))
    line = []
    if coefficients and len(points) >= 2:
        left = min(p['x'] for p in points)
        right = max(p['x'] for p in points)
        if right > left:
            line = [(x, coefficients[0]*x+coefficients[1]) for x in (left, right)]
    return dict(points=points, line=line, peak_count=len(points), fit_valid=bool(valid and line),
                diagnostic=bool(not valid and line), slope=coefficients[0] if coefficients else None,
                intercept=coefficients[1] if coefficients else None, period=model.get('electrical_period_mm'),
                rmse=model.get('rmse_deg'), message=fit.get('reason') or '',
                unwrapped=bool(line or (detail and model and points and
                               all(_finite(r.get('theta_e_unwrapped_deg')) for r in detail))))


def _capture_time(value):
    if value is None:
        return ''
    try:
        if isinstance(value, datetime):
            stamp = value
        elif _finite(value):
            stamp = datetime.fromtimestamp(value)
        else:
            stamp = datetime.fromisoformat(str(value).replace('Z', '+00:00'))
        if stamp.tzinfo is not None:
            stamp = stamp.astimezone()
        return stamp.strftime('%Y年%m月%d日 %H:%M')
    except (OverflowError, ValueError, OSError):
        return ''


def make_angle_figure(result, *, config=None, workpiece=None, timestamp=None, simulated=False):
    config = config or result.get('scan_config') or {}
    from prod_fixed_angle import KB_SWEEP_SCHEMA, SCHEMA, angle_figure
    if result.get('calibration_schema') in (KB_SWEEP_SCHEMA, SCHEMA):
        return angle_figure(result, simulated)
    context = result.get('angle_plot_context') or {}
    recipe = workpiece if isinstance(workpiece, dict) else {}
    motor = (workpiece if isinstance(workpiece, str) else recipe.get('motor_size')) or context.get('motor_size', '')
    serial = recipe.get('serial') or context.get('serial')
    stamp = _capture_time(timestamp if timestamp is not None else context.get('captured_at'))
    data = angle_plot_data(result, config)
    points = data['points']
    with rc_context({'font.family':['Microsoft YaHei','SimHei','DejaVu Sans'],
                     'axes.unicode_minus': False, 'svg.fonttype':'path'}):
        fig = Figure(figsize=(11.8, 7.3), dpi=100, facecolor='white')
        ax = fig.subplots()
        fig.subplots_adjust(left=.105, right=.963, bottom=.21, top=.765)
        title = ('【模拟】' if simulated else '') + (str(motor)+' ' if motor else '') + 'D 轴电角度与磁栅位置'
        fig.set_label(title)
        fig.text(.066, .971, title, va='top', color=_INK, fontsize=20, weight='bold')
        info = [stamp, '工件 '+str(serial) if serial else '', 'FOC A/α 轴为 0°（DRV1）']
        sign, iq = config.get('peak_sign'), config.get('force_q_sign')
        if sign in (-1, 1) and iq in (-1, 1):
            info.append(('正力峰' if sign > 0 else '负力峰')+'按 '+('+Iq' if sign*iq > 0 else '−Iq')+' 处理')
        state = (result.get('force_compensation') or {}).get('state')
        if state == 'applied':
            info.append('已扣除同向齿槽力与摩擦力')
        elif state == 'pending':
            info.append('原始力暂算，待齿槽力与摩擦力基线')
        fig.text(.066, .899, '    ·    '.join(v for v in info if v), color=_MUTED, fontsize=10.5)
        ax.set_facecolor('#fafcfd')
        ax.grid(color='#dce5e9', linewidth=.72, zorder=0)
        for spine in ax.spines.values():
            spine.set_color('#b7c5cd')
        ax.tick_params(labelcolor=_INK, color='#899eac', labelsize=10)
        ax.set_xlabel('磁栅相对设零位置 x（mm）', color=_INK, labelpad=6)
        ylabel = '按周次展开' if data['unwrapped'] else '按 360° 取模'
        ax.set_ylabel('D 轴电角度 θe（'+ylabel+'，°）', color=_INK, labelpad=7)
        handles = []
        bi_group = [p for p in points if p['leg'] == 'bidirectional']
        has_bi = bool(bi_group)
        for leg, name, color, marker in _LEGS:
            group = [p for p in points if p['leg']==leg]
            if not group and has_bi:
                continue
            ax.scatter([p['x'] for p in group], [p['y'] for p in group], marker=marker,
                       s=34 if has_bi else 46, alpha=.58 if has_bi else 1.,
                       linewidths=1.4 if has_bi else 1.65, facecolors='none', edgecolors=color, zorder=4,
                       label=f'{name}实测峰（{len(group)} 个）')
            handles.append(Line2D([],[], marker=marker, mec=color, mew=1.4 if has_bi else 1.65,
                                  mfc='none', ms=6.5 if has_bi else 7.2, alpha=.72 if has_bi else 1.,
                                  ls='none', label=f'{name}实测峰（{len(group)} 个）'))
            if not has_bi:
                for p in group:
                    # Adjacent forward and return peaks get outward-facing labels.
                    partners = [other for other in points if other['leg']!=leg and
                                other['command_deg']==p['command_deg'] and abs(other['y']-p['y'])<25]
                    near = min(partners, key=lambda q:abs(q['x']-p['x']), default=None)
                    left = p['x']<near['x'] if near and abs(p['x']-near['x'])>1e-6 else leg=='forward'
                    ax.annotate(p['label'], (p['x'],p['y']), xytext=(-8 if left else 8,0),
                                textcoords='offset points', va='center', ha='right' if left else 'left',
                                fontsize=8.8, color=color, zorder=5,
                                bbox=dict(facecolor='white',alpha=.83,edgecolor='none',pad=.2))
        if has_bi:
            _, bi_name, bi_color, bi_marker = _BIDIRECTIONAL_STYLE
            ax.scatter([p['x'] for p in bi_group], [p['y'] for p in bi_group], marker=bi_marker,
                       s=44, linewidths=.9, facecolors=bi_color, edgecolors='white', zorder=5,
                       label=f'{bi_name}（{len(bi_group)} 个）')
            handles.append(Line2D([],[], marker=bi_marker, mec='white', mew=.9, mfc=bi_color, ms=7.2,
                                  ls='none', label=f'{bi_name}（{len(bi_group)} 个）'))
            for idx_p, p in enumerate(bi_group):
                left = (idx_p % 2 == 0)
                ax.annotate(p['label'], (p['x'],p['y']), xytext=(-13 if left else 13, 5 if left else -5),
                            textcoords='offset points', va='center', ha='right' if left else 'left',
                            fontsize=8.8, color=_INK, zorder=6,
                            bbox=dict(facecolor='white',alpha=.86,edgecolor='none',pad=.2))
        if data['line']:
            xs, ys = zip(*data['line'])
            label = '往返联合诊断拟合（未通过）' if data['diagnostic'] else '往返联合拟合'
            line, = ax.plot(xs, ys, c=_GREEN, ls=(0,(5.2,3.1)), lw=1.85, label=label, zorder=2)
            handles.append(line)
        fig.legend(handles=handles, loc='upper center', bbox_to_anchor=(.525,.858), ncol=len(handles),
                   frameon=False, fontsize=10.3, columnspacing=2.2)
        if points:
            xx = [p['x'] for p in points]
            yy = [p['y'] for p in points] + [y for _, y in data['line']]
            pad = max(.25, .075*(max(xx)-min(xx)))
            ax.set_xlim(min(xx)-pad, max(xx)+pad)
            ymin, ymax = min(yy)-30., max(yy)+30.
            ax.set_ylim(ymin, ymax)
            ax.yaxis.set_major_locator(MultipleLocator(45*max(1,math.ceil((ymax-ymin)/900))))
            ax.xaxis.set_major_locator(MaxNLocator(nbins=10))
        else:
            ax.set_xticks([]); ax.set_yticks([])
            ax.text(.5,.5,'暂无可核验的 D 轴力峰数据',transform=ax.transAxes,color=_MUTED,ha='center')
        if data['line']:
            prefix = '诊断拟合' if data['diagnostic'] else '联合拟合'
            k, b = data['slope'], data['intercept']
            equation = f'{prefix}    θe = {k:.3f} x '+('−' if b < 0 else '+')+f' {abs(b):.2f}°'
            fig.text(.105, .108, equation, fontsize=14.5, color=_GREEN)
            status = []
            if _finite(data['period']):
                status.append(f"实测峰拟合周期 {data['period']:.2f} mm/360°")
            if _finite(data['rmse']):
                status.append(f"角度均方根误差 {data['rmse']:.2f}°")
            if data['diagnostic']:
                status.append('标定未通过　'+data['message'])
            fig.text(.105,.053,'    ·    '.join(status),fontsize=9.6,
                     color='#9a4f11' if data['diagnostic'] else _MUTED, wrap=True)
        else:
            fig.text(.105,.095,'联合拟合不可用　'+(data['message'] or '有效峰点或拟合参数不足'),
                     color='#9a4f11', fontsize=10.4, wrap=True)
        # Tk fits the figure to its tab. Scale the physical font sizes with the
        # available canvas so the subtitle and diagnostic footer survive a small window.
        text_sizes = [(artist, artist.get_fontsize()) for artist in fig.findobj(Text)]
        def on_resize(event):
            width, height = fig.get_size_inches()
            scale = max(.56, min(1., width/11.2, height/7.1))
            for artist, original in text_sizes:
                artist.set_fontsize(original*scale)
        fig.canvas.mpl_connect('resize_event', on_resize)
        return fig


def save_angle_plot(folder, result, *, config=None, workpiece=None, timestamp=None, simulated=False):
    fig = make_angle_figure(result, config=config, workpiece=workpiece,
                            timestamp=timestamp, simulated=simulated)
    from prod_fixed_angle import FIGURE, SCHEMA
    name = FIGURE if result.get('calibration_schema') == SCHEMA else '电角度标定_磁栅'
    for extension in ('png','svg'):
        fig.savefig(Path(folder)/(name+'.'+extension), dpi=152, facecolor='white')
    fig.clear()
