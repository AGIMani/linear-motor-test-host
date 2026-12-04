"""Data accompanying the report's exportable plots, in their original axis units."""
import hashlib
import json
import math
import re


def plot_binding(model, key):
    if not model or not model.get('panels', model.get('traces')):
        return '', ''
    data = json.dumps(model, ensure_ascii=False, allow_nan=False, separators=(',', ':'))
    element = 'report-plot-' + hashlib.sha256((str(key) + '\0' + data).encode()).hexdigest()[:20]
    data = data.replace('&', '\\u0026').replace('<', '\\u003c').replace('>', '\\u003e')
    return f' data-report-plot="{element}"', f'<script id="{element}" type="application/json">{data}</script>'


def _unit(label):
    if ' / ' in label:
        return label.rsplit(' / ', 1)[1].strip('()（） ')
    for unit in ('mm/s', 'N/A', 'counts', 'mm', 'ADC', 'A', 'N', '°'):
        if label.rstrip(' ）)').endswith(unit):
            return unit
    return ''


def _label(artist, fallback):
    gid = artist.get_gid() or ''
    if gid.startswith('zoom:'):
        return gid[5:]
    label = artist.get_label() or ''
    return fallback if label.startswith('_') else label or fallback


def _points(xys, connected):
    points = []
    joined = False
    for x, y in xys:
        if not (math.isfinite(x) and math.isfinite(y)):
            joined = False
            continue
        points.append([float(x), float(y), joined])
        joined = connected
    return points


def _marker(spec):
    if spec in ('None', 'none', '', None, ' '):
        return None
    return {'v': 'triangle-down', '^': 'triangle', 'D': 'diamond', 'd': 'diamond'}.get(spec, 'circle')


def figure_model(fig):
    from matplotlib.collections import LineCollection, PathCollection
    from matplotlib.colors import to_hex
    from matplotlib.container import ErrorbarContainer
    from matplotlib.markers import MarkerStyle
    from matplotlib.text import Annotation
    import numpy as np

    panels = []
    for ax in fig.axes:
        traces = []
        notes = [note for note in ax.texts if isinstance(note, Annotation) and note.xycoords == 'data']
        annotations = {tuple(note.xy): note.get_text() for note in notes}
        # A visible point label belongs to its own trace even when two peaks coincide.
        point_labels = {(note.get_gid().removeprefix('point-label:'), *note.xy): note for note in notes
                        if (note.get_gid() or '').startswith('point-label:')}
        xlim, ylim = tuple(ax.get_xlim()), tuple(ax.get_ylim())

        def add(artist, points, label, color, dashed=False, marker=None):
            if not artist.get_visible() or not points:
                return
            label = _label(artist, label)
            if marker and annotations:
                for point in points:
                    xy = (point[0], point[1])
                    note = point_labels.get((label, *xy))
                    if note is not None:
                        point.extend([note.get_text(), list(note.get_position())])
                    elif xy in annotations:
                        point.append(annotations[xy])
            trace = dict(label=label, color=to_hex(color), points=points,
                         dashed=bool(dashed), marker=marker)
            match = re.match(r'speed_([.\d]+)_', artist.get_gid() or '')
            if match:
                trace['speed'] = float(match.group(1))
            traces.append(trace)

        error_labels, caps = {}, set()
        for container in ax.containers:
            if isinstance(container, ErrorbarContainer):
                line, caplines, bars = container.lines
                name = container.get_label() or ''
                if name.startswith('_') or not name:
                    name = _label(line, '测点') if line is not None else '测点'
                error_labels[line] = name
                caps.update(caplines)
                for bar in bars:
                    error_labels[bar] = name + ' 误差范围'

        for line in ax.lines:
            if line in caps:
                continue
            xy = line.get_xydata()
            label = error_labels.get(line, '曲线')
            if line.get_transform() == ax.get_yaxis_transform():
                xy = [(xlim[0] + x * (xlim[1] - xlim[0]), y) for x, y in xy]
                label = '零基线' if len(xy) and xy[0][1] == 0 else '参考线'
            elif line.get_transform() == ax.get_xaxis_transform():
                xy = [(x, ylim[0] + y * (ylim[1] - ylim[0])) for x, y in xy]
                label = '参考线'
            elif line.get_transform() != ax.transData:
                continue
            marker = _marker(line.get_marker())
            style = line.get_linestyle()
            joined = style not in ('None', 'none', '', ' ')
            add(line, _points(xy, joined), label, line.get_color(), line.is_dashed(), marker)
        for coll in ax.collections:
            if isinstance(coll, PathCollection) and coll.get_offset_transform() == ax.transData:
                offsets = np.ma.filled(coll.get_offsets(), np.nan)
                colors = coll.get_facecolors()
                if not len(colors):
                    colors = coll.get_edgecolors()
                paths = coll.get_paths()
                marker = 'circle'
                for spec in ('^', 'v', 'D', 'd'):
                    sty = MarkerStyle(spec)
                    shape = sty.get_path().transformed(sty.get_transform()).vertices
                    if paths and shape.shape == paths[0].vertices.shape and np.allclose(paths[0].vertices, shape):
                        marker = _marker(spec)
                        break
                add(coll, _points(offsets, False), '测点', colors[0] if len(colors) else '#333333', marker=marker)
            elif isinstance(coll, LineCollection) and coll in error_labels:
                points = [point for segment in coll.get_segments() for point in _points(segment, True)]
                colors = coll.get_colors()
                add(coll, points, error_labels[coll], colors[0] if len(colors) else '#777777')
        if traces:
            xlabel = ax.get_xlabel() or fig.get_supxlabel() or next(
                (a.get_xlabel() for a in ax.get_shared_x_axes().get_siblings(ax) if a.get_xlabel()), '')
            ylabel = ax.get_ylabel() or fig.get_supylabel() or next(
                (a.get_ylabel() for a in ax.get_shared_y_axes().get_siblings(ax) if a.get_ylabel()), '')
            title = (ax.get_title() or ax.get_title(loc='left') or ax.get_title(loc='right')
                     or fig.get_suptitle() or fig.get_label())
            panels.append(dict(title=title, xlabel=xlabel, ylabel=ylabel,
                               xUnit=_unit(xlabel), yUnit=_unit(ylabel), xlim=xlim, ylim=ylim, traces=traces))
    return {'panels': panels} if panels else None
