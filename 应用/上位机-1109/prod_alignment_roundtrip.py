"""Pair the first outbound/return sweep by unwrapped command phase, then fit means."""
import json
import math
from pathlib import Path

from prod_scale_alignment import SCHEMA

PLOT_NAME = '电角度标定_往返均值拟合.png'
NOTE = ('同一轮、同一PWM；按累计励磁相位配对，不将相差360°的点合并。'
        '使用首次去程及紧随其后的回程；同向同相位重测取最后有效点。'
        '只排除未配对或无效点，不固定剔除角度。')


def roundtrip_fit(rows):
    from bench_elec_scale import fit_points
    valid, excluded = [], []
    for index, row in enumerate(rows or ()):
        if row.get('schema') != SCHEMA:
            continue
        try:
            zero = float(row['scale_zero_absolute_mm'])
            x = float(row['scale_absolute_mm']) - zero
            y = float(row['theta_i_unwrapped_deg'])
            command = float(row['command_unwrapped_deg'])
            sequence = float(row['alignment_sequence_index'])
            pwm = float(row['pwm'])
            if not all(math.isfinite(v) for v in (zero, x, y, command, sequence, pwm)):
                raise ValueError('non-finite point')
        except (KeyError, TypeError, ValueError):
            excluded.append(dict(reason='缺少有效磁栅、实测角度、顺序或PWM字段', source_index=index))
            continue
        point = dict(x_mm=x, theta_deg=y, command_deg=command, sequence=sequence,
                     source_index=index, zero_mm=zero, pwm=pwm, round_id=row.get('alignment_round_id'),
                     node=row.get('node'), motor_size=row.get('motor_size'))
        if row.get('valid') not in (True, 'True', 'true', '1', 1):
            excluded.append(dict(point, reason='测点无效'))
        else:
            valid.append(point)
    valid.sort(key=lambda r: (r['sequence'], r['source_index']))
    result = dict(outbound=[], returning=[], means=[], excluded=excluded, fit=None,
                  scale_zero_absolute_mm=valid[0]['zero_mm'] if valid else None, note=NOTE)
    if not valid:
        result['summary'] = '等待同一轮往返数据；至少3个配对均值且位置跨度≥0.1 mm后拟合。'
        return result
    scope = lambda r: (r['round_id'], r['zero_mm'], r['pwm'], str(r['node']), r['motor_size'])
    if any(scope(r) != scope(valid[0]) for r in valid):
        result['excluded'].extend(dict(r, reason='轮次、PWM、节点或零点不一致') for r in valid)
        result['summary'] = '数据包含不同轮次、PWM、节点或零点，禁止混合往返拟合。'
        return result
    # Direction is the change in the cumulative command, not the wrapped angle
    # or last button: a successful capture retry may follow a failed step.
    direction, leg, previous = 0, 0, valid[0]['command_deg']
    legs = ({}, {})
    for point in valid:
        delta = point['command_deg'] - previous
        if abs(delta) > 1e-6:
            sign = 1 if delta > 0 else -1
            if direction and sign != direction:
                leg += 1
            direction = sign
        previous = point['command_deg']
        if leg > 1:
            result['excluded'].append(dict(point, reason='属于后续往返，未与首次往返混合'))
            continue
        key = round(point['command_deg'], 6)
        if key in legs[leg]:
            result['excluded'].append(dict(legs[leg][key], reason='同向同相位已由后一次有效重测替代'))
        legs[leg][key] = point
    result['outbound'] = list(legs[0].values())
    result['returning'] = list(legs[1].values())
    for key in sorted(legs[0].keys() | legs[1].keys()):
        a, b = legs[0].get(key), legs[1].get(key)
        if a is None or b is None:
            result['excluded'].append(dict(a or b, reason='缺少同相位往返配对'))
            continue
        result['means'].append(dict(command_deg=key, x_mm=(a['x_mm']+b['x_mm'])/2,
            theta_deg=(a['theta_deg']+b['theta_deg'])/2,
            outbound_x_mm=a['x_mm'], outbound_theta_deg=a['theta_deg'],
            return_x_mm=b['x_mm'], return_theta_deg=b['theta_deg'],
            outbound_sequence=a['sequence'], return_sequence=b['sequence']))
    zero = result['scale_zero_absolute_mm']
    result['fit'] = fit_points([dict(valid=True, scale_absolute_mm=p['x_mm']+zero,
                                    theta_i_unwrapped_deg=p['theta_deg']) for p in result['means']], zero_mm=zero)
    fit = result['fit']
    if fit:
        r2 = '—' if fit['r_squared'] is None else f"{fit['r_squared']:.6f}"
        result['summary'] = (f"θ = {fit['slope_deg_per_mm']:.6f} x {fit['intercept_at_reference_deg']:+.6f}（θ：°，x：mm）\n"
            f"{len(result['means'])} 个均值点｜R² = {r2}｜RMSE = {fit['rmse_deg']:.3f}°｜最大绝对残差 = {fit['max_abs_error_deg']:.3f}°")
    else:
        result['summary'] = (f"已配对 {len(result['means'])} 个相位；至少3个配对均值、3个不同位置且跨度≥0.1 mm后拟合。")
    return result


def roundtrip_series(data):
    series = []
    for key, name, color, marker in [('outbound', '去程', '#1878b9', 'o'),
                                   ('returning', '回程', '#df7639', 's'),
                                   ('means', '往返均值', '#117f72', 'o')]:
        series.append(dict(name=name, color=color, marker=marker, hollow=key != 'means',
                           style='scatter', radius=4 if key == 'means' else 3,
                           points=[(p['x_mm'], p['theta_deg']) for p in data[key]]))
    fit = data['fit']
    if fit:
        xs = [p['x_mm'] for p in data['means']]
        series.append(dict(name='拟合直线', color='#117f72', style='line', radius=0,
                           points=[(x, fit['slope_deg_per_mm']*x+fit['intercept_at_reference_deg']) for x in (min(xs), max(xs))]))
    series.append(dict(name='未纳入拟合', color='#ae6178', style='scatter', marker='x', radius=5,
                       points=[(p['x_mm'], p['theta_deg']) for p in data['excluded'] if 'x_mm' in p]))
    return series


def export_roundtrip_plot(rows, path, *, model_only=False):
    from bench_elec_scale import write_csv
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    data = roundtrip_fit(rows)
    plt.rcParams.update({'font.sans-serif': ['Microsoft YaHei', 'SimHei', 'DejaVu Sans'], 'axes.unicode_minus': False})
    fig, ax = plt.subplots(figsize=(10.5, 8), facecolor='#f5f7fb')
    fig.subplots_adjust(left=.11, right=.96, bottom=.23, top=.73)
    fig.text(.11, .94, '同相位往返取平均，再进行直线拟合', fontsize=19, weight='bold', color='#23364d')
    fig.text(.11, .85, data['summary'], fontsize=12, color='#117f72', linespacing=1.8)
    for series in roundtrip_series(data):
        points = series['points']
        if not points:
            continue
        xs, ys = zip(*points)
        if series['style'] == 'line':
            ax.plot(xs, ys, color=series['color'], label=series['name'])
        else:
            options = dict(marker=series['marker'], label=series['name'], s=42 if series['name'] == '往返均值' else 28)
            if series.get('hollow'):
                options.update(facecolors='none', edgecolors=series['color'])
            else:
                options['color'] = series['color']
            ax.scatter(xs, ys, **options)
    if not data['outbound']:
        ax.text(.5, .5, '等待有效往返数据', transform=ax.transAxes, ha='center', color='#63758b')
    ax.set(title='平均位置与平均实测连续角度', xlabel='磁栅相对位置 x（mm）', ylabel='实测电流矢量连续角度 θ（°）')
    ax.grid(alpha=.25)
    if ax.get_legend_handles_labels()[0]:ax.legend(loc='best', fontsize=9)
    zero = data['scale_zero_absolute_mm']
    fig.text(.11, .16, 'x = 磁栅绝对读数 − 本轮零点' + (f' {zero:.6f} mm' if zero is not None else '；等待数据'), fontsize=10)
    fig.text(.11, .12, '同一轮、同一PWM，首次去程与紧随其后的回程按累计励磁相位配对；不固定剔除角度。', fontsize=10)
    fig.text(.11, .08, '未配对点不参与拟合；同向同相位重测取最后有效点；均值使用磁栅位置和实测角度。', fontsize=10)
    fig.text(.11, .04, '残差反映均值点与直线的吻合程度；往返平均不保证消除全部齿槽力或摩擦偏差。', fontsize=9, color='#63758b')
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
    path.with_suffix('.json').write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf8')
    write_csv(path.with_suffix('.csv'), data['means'])
    return data
