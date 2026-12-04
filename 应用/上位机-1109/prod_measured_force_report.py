"""Standalone views of the force channel, including partial and current-only repeat captures."""
import base64
import csv
from collections import defaultdict
from html import escape
from io import BytesIO
import json
import math


def _number(value):
    try:
        value = float(value)
        return value if math.isfinite(value) else None
    except (ValueError, TypeError):
        return None


def sources(folder):
    from prod_vector_resume import ATTEMPTS
    raw = folder/'自动往返原始数据'
    captures = [raw, *sorted(raw.glob('电流补测_*')),
                *sorted(p for p in (folder/ATTEMPTS).glob('*') if p.name.isdecimal())]
    return [d/name for d in captures for name in ('points.csv','raw_force.csv') if (d/name).is_file()]


def measured_force_html(assets, relative, result=None):
    from matplotlib import rc_context
    from matplotlib.figure import Figure
    from prod_report_plot_data import figure_model, plot_binding

    folder = assets.folder/relative
    parts = []
    from prod_vector_resume import ATTEMPTS, RAW
    receipt = folder/RAW/'result.json'
    if (folder/ATTEMPTS).is_dir() and receipt.is_file():
        selections = json.loads(receipt.read_text(encoding='utf-8-sig')).get('angle_sources', [])
        by_capture = defaultdict(list)
        for item in selections:
            by_capture[item['capture_part']].append(f"{item['command_deg']:g}°")
        if by_capture:
            items = ''.join(f'<li>采集段 {escape(part)} 使用 ' + '、'.join(angles) + '</li>'
                            for part, angles in by_capture.items())
            parts.append('<h4>断点续测的取值来源</h4><p>每个电角度使用同一次完整往返。'
                         '中断时已测的半程保存在下方的原始曲线中。</p><ul>'+items+'</ul>')
    peak_plot = bool((result or {}).get('all_measured_forces') and (folder/'去回程平均力与取峰.png').is_file())
    for source in sources(folder):
        path = source.relative_to(assets.folder)
        plot_groups = defaultdict(list)
        origin = None
        main_capture = source.parent == folder/'自动往返原始数据'
        with source.open(encoding='utf-8-sig', newline='') as stream:
            for index, row in enumerate(csv.DictReader(stream), 1):
                y = _number(row.get('force_N', row.get('value')))
                if y is None:
                    continue
                x = _number(row.get('position_mm'))
                if peak_plot and x is not None and main_capture:
                    continue  # The three-curve peak figure already shows these native strokes.
                axis = '磁栅相对位置 / mm'
                if x is None:
                    t = _number(row.get('force_t') or row.get('force_mono_s') or row.get('t'))
                    if t is None:
                        axis, x = '原始记录行号', index
                    else:
                        origin = t if origin is None else origin
                        axis, x = '采样经过时间 / s', t-origin
                direction = row.get('leg') or row.get('direction')
                label = {'forward':'去程力','reverse':'回程力','outbound':'去程力','return':'回程力'}.get(direction,'实测力')
                angle = _number(row.get('command_deg'))
                if angle is not None:
                    label = f'{angle:g}° {label}'
                elif row.get('position_index'):
                    label = f"位置 {row['position_index']} · {label}"
                if row.get('current_attempt') not in (None, '', '0'):
                    label += ' · 补测'+row['current_attempt']
                segment = row.get('capture_segment')
                if segment not in (None, '', '0'):
                    label += ' · 采集段'+segment
                plot_groups[axis, label].append((x,y))
        if not plot_groups:
            continue
        caption = '全部实测力 · '+str(source.relative_to(folder))
        count = sum(len(p) for p in plot_groups.values())
        parts.append(f'<details><summary>{escape(caption)}（{count} 点）</summary>')
        with rc_context({'font.sans-serif':['Microsoft YaHei','SimHei','DejaVu Sans'], 'axes.unicode_minus':False}):
            axes = list(dict.fromkeys(axis for axis, _ in plot_groups))
            fig = Figure(figsize=(9, 3.8*len(axes)), layout='constrained')
            for axis, ax in zip(axes, fig.subplots(len(axes), 1, squeeze=False).flat):
                for (unit, label), points in plot_groups.items():
                    if unit == axis:
                        xs, ys = zip(*points)
                        ax.plot(xs, ys, lw=.9, marker='.' if len(xs) == 1 else None, label=label)
                ax.set(xlabel=axis, ylabel='实测力 / N')
                ax.grid(alpha=.18)
                ax.legend(fontsize=7, ncol=4)
            picture = BytesIO()
            fig.savefig(picture, format='png', dpi=90)
            attr, script = plot_binding(figure_model(fig), path)
            uri = base64.b64encode(picture.getvalue()).decode('ascii')
            parts.append(f'<img src="data:image/png;base64,{uri}" alt="{escape(caption,quote=True)}" data-plot-key="{escape(str(path),quote=True)}"{attr}>'+script)
            fig.clear()
        parts.append('<p>'+assets.link(path, '下载全部测力记录与采样状态')+'</p></details>')
    return ''.join(parts)
