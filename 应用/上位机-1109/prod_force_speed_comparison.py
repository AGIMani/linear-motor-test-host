"""Read complete dynamic-force captures and compare actual commanded speeds."""
import copy
import csv
import json
import math
from pathlib import Path
from typing import NamedTuple
from prod_dynamic_route import KEY as START_KEY, start_endpoint
from prod_dynamic_sampling import read_analysis_force_rows
from prod_analysis import located_force

MODE = 'continuous_position_trigger'
STEM = '齿槽力与摩擦力_多速度对比'
RELATIVE_PNG = '重要数据汇总/'+STEM+'.png'
ROUNDTRIP_STEM = '去程力与回程力_多速度对比'
ROUNDTRIP_RELATIVE_PNG = '重要数据汇总/'+ROUNDTRIP_STEM+'.png'
ZERO_COLOR = '#d62728'
PLOT_VERSION = 'force-speed-overview-v7-contiguous-pairs'


class CurvePalette(NamedTuple):
    force: str
    sin: str
    cos: str

    @property
    def contrast(self):
        """Second color for desktop panels that overlay two kinds of curves."""
        return self.cos if self.force == self.sin else self.sin


# Palette B in the experiment preview. Keys are operator-requested speeds.
_SPEED_PALETTES = {
    0.5: CurvePalette('#7942AD', '#7942AD', '#A37713'),
    1.0: CurvePalette('#007F97', '#007F97', '#B94C77'),
    3.0: CurvePalette('#A37713', '#374B91', '#A45335'),
}
_CUSTOM_PALETTES = (
    CurvePalette('#374B91', '#196D92', '#9F3025'),
    CurvePalette('#B94C77', '#4849A0', '#C5590B'),
    CurvePalette('#A45335', '#13715A', '#AE406A'),
    CurvePalette('#56784A', '#326649', '#935572'),
    CurvePalette('#506591', '#506591', '#8B6135'),
)


def speed_palettes(speeds):
    """Use a fixed color for each standard speed, even when only one is shown."""
    result = {}
    custom = 0
    for speed in speeds:
        if speed in result:
            continue
        palette = _SPEED_PALETTES.get(_finite(speed))
        if palette is None:
            palette = _CUSTOM_PALETTES[custom % len(_CUSTOM_PALETTES)]
            custom += 1
        result[speed] = palette
    return result


def speed_palette(speed):
    return speed_palettes([speed])[speed]


def hall_result_speed(result, recipe=None, *, default=1.):
    sweep = result.get('speed_sweep') or {}
    settings = (result.get('recipe') or recipe or {}).get('settings') or {}
    return sweep.get('hall_reference_speed_mm_s', settings.get('dynamic_force_speed_mm_s', default))


def _json(path):
    return json.loads(Path(path).read_text(encoding='utf-8-sig'))


def _identity(recipe):
    return tuple(recipe[k] for k in ('serial', 'profile', 'motor_id', 'start_mm', 'end_mm')) + (
        start_endpoint(recipe.get('settings', {})),)


def _origin(value):
    if not isinstance(value, dict):
        return None
    reference, sign = value.get('reference_mm'), value.get('axis_sign')
    if not isinstance(reference, (int, float)) or not math.isfinite(reference) or sign not in (-1, 1):
        return None
    return (reference, sign)


def _finite(value):
    try:
        number = float(value)
        return number if math.isfinite(number) else None
    except (ValueError, TypeError, OverflowError):
        return None


def _index(value):
    number = _finite(value)
    return int(number) if number is not None and number.is_integer() else None


def _raw_force_points(capture, pairs, config):
    """Keep acquired coordinates, validity and continuity; never undo a shift by guessing."""
    source = Path(capture)/'原始数据/force_points.csv'
    reason = ''
    try:
        rows = read_analysis_force_rows(source)
        if rows:
            points = []
            for row in rows:
                direction = row.get('direction')
                if direction not in ('outbound', 'return'):
                    # An unclassified row may separate two otherwise adjacent samples.
                    for leg in ('outbound', 'return'):
                        points.append(dict(direction=leg, valid=False, error='原始方向未知'))
                    continue
                position, force = _finite(row.get('position_mm')), _finite(row.get('force_N'))
                target = _finite(row.get('target_stroke_mm'))
                step = _finite(row.get('step_mm', config.get('step_mm', .3)))
                valid = (located_force(row) and target is not None
                         and step is not None and step > 0)
                points.append(dict(direction=direction, position_mm=position, force_N=force,
                    target_stroke_mm=target, valid=valid, step_mm=step,
                    point_index=_index(row.get('point_index')),
                    capture_segment=str(row.get('capture_segment') or 0), cycle=str(row.get('cycle') or 1),
                    continuity_known=True, error=str(row.get('error_reason') or '')))
            return dict(source='原始数据/force_points.csv', points=points, note='')
        reason = '原始力 CSV 为空'
    except (OSError, UnicodeError, csv.Error) as exc:
        reason = '原始力 CSV 不可读取：'+str(exc)
    points = []
    for pair in pairs:
        for prefix, direction in (('forward', 'outbound'), ('return', 'return')):
            position = _finite(pair.get(prefix+'_raw_position_mm'))
            force = _finite(pair.get(prefix+'_raw_force_N'))
            valid = (pair.get('status') == '已配对' and position is not None and force is not None)
            points.append(dict(direction=direction, position_mm=position, force_N=force,
                target_stroke_mm=_finite(pair.get('target_stroke_mm')), valid=valid,
                point_index=None, capture_segment=None, cycle=str(pair.get('cycle') or 1),
                step_mm=None, continuity_known=False, error='' if valid else '缺少可核验原始字段或该配对无效'))
    if any(point['valid'] for point in points):
        return dict(source='未对齐配对结果的明确 raw 字段', points=points,
                    note=reason+'；仅展示明确保存的原始位置/单次力；缺少采样段与点序号，以散点显示。')
    return dict(source='缺少原始数据', points=[],
                note=reason+'；配对结果也没有可核验的原始位置/单次力，不绘制该速度曲线。')


def collect_runs(folder, recipe, simulated, *, data=None, current=None):
    """Latest complete capture per actual speed, with matching identity and zero.

    ``current`` is the just-exported worker result, before the UI commits the
    workpiece's completed state. Archived files are always read-only.
    """
    root = Path(folder).resolve()
    try:
        data = copy.deepcopy(data if data is not None else _json(root/'工件记录.json'))
        if not isinstance(data, dict):
            return []
        identity = _identity(recipe)
        if data.get('serial') != recipe['serial'] or data.get('simulated') is not simulated:
            return []
        active = data.get('measurements', {}).get('hall', {})
        legacy = data.get('legacy_context', data)
        entries = [dict(item) for item in data.get('measurement_history', [])
                   if isinstance(item, dict) and item.get('task') == 'hall']
        if active:
            entry = dict(folder=active['folder'], record=dict(active),
                         recipe=active.get('recipe') or legacy['recipe'],
                         origin=active.get('origin', legacy.get('origin')), simulated=simulated)
            if current is not None:
                entry['record'].update(state='completed', result=current)
                if current.get('position_node_retests'):
                    from prod_force_sweep import pass_recipe
                    entry['recipe'] = pass_recipe(entry['recipe'], hall_result_speed(current))
                entry['_exporting'] = True
            entries.append(entry)
        # Select the workpiece/route before isolating its latest complete sweep.
        # The other starting endpoint may still be selected for historical viewing.
        scoped = []
        for entry in entries:
            try:
                if _identity(entry['recipe']) == identity and entry.get('simulated') is simulated:
                    scoped.append(entry)
            except (KeyError, TypeError):
                continue
        if not scoped or (origin := _origin(scoped[-1].get('origin'))) is None:
            return []
        last = scoped[-1]['record']
        if last.get('state') == 'completed' and (last.get('result') or {}).get('speed_sweep'):
            scoped = scoped[-1:]  # Never fill today's three speeds with yesterday's data.
        expanded = []
        for entry in scoped:
            sweep = (entry.get('record', {}).get('result') or {}).get('speed_sweep')
            if not sweep or entry['record'].get('state') != 'completed':
                expanded.append(entry)
                continue
            from prod_force_sweep import load_plan, pass_folder, pass_recipe
            base = (root/entry['folder']).resolve()
            if not base.is_relative_to(root) or base == root:
                continue
            try:
                plan = load_plan(base)
                if plan['run_id'] != sweep['run_id'] or plan['completed'] != sweep['runs']:
                    continue
                expanded.extend(dict(entry, folder=str(pass_folder(base, r['requested_mm_s']).relative_to(root)),
                                recipe=pass_recipe(entry['recipe'], r['requested_mm_s']),
                                _sweep_id=plan['run_id']) for r in plan['completed'])
            except (OSError, ValueError, KeyError, TypeError):
                continue
        matches = expanded
    except (OSError, ValueError, TypeError, KeyError):
        return []
    latest = {}
    response_groups = {}
    for entry in matches:
        try:
            if entry['record'].get('state') != 'completed' or _origin(entry.get('origin')) != origin:
                continue
            capture = (root/entry['folder']).resolve()
            if not capture.is_relative_to(root) or capture == root:
                continue
            raw = _json(capture/'原始数据/config.json')
            if not isinstance(raw, dict) or not isinstance(raw.get('config'), dict):
                continue
            config = raw['config']
            if raw.get('simulated') is not simulated or config.get('acquisition_mode') != MODE:
                continue
            if start_endpoint(config) != start_endpoint(entry['recipe'].get('settings', {})):
                continue
            requested, actual = float(config['speed_mm_s']), float(config['actual_speed_mm_s'])
            if (not all(math.isfinite(v) and v > 0 for v in (requested, actual))
                    or requested != float(entry['recipe']['settings']['dynamic_force_speed_mm_s'])):
                continue
            if entry.get('_sweep_id'):
                from prod_force_sweep import PASS
                result = _json(capture/PASS)['result']
            else:
                result = (current if current is not None and entry.get('_exporting')
                          else _json(capture/'结果.json'))
            if not isinstance(result, dict) or not isinstance(result.get('force'), dict):
                continue
            from prod_workflow import spatial_hall_result
            result = spatial_hall_result(result, capture)
            alignment = result['force'].get('alignment') or {}
            if 'recipe' in result and _identity(result['recipe']) != identity:
                continue
            if 'simulated' in result and result['simulated'] is not simulated:
                continue
            pairs = copy.deepcopy(result.get('force', {}).get('pairs', []))
            if not isinstance(pairs, list) or any(not isinstance(p, dict) or
                    not isinstance(p.get('target_stroke_mm'), (int, float)) or
                    not math.isfinite(p['target_stroke_mm']) for p in pairs):
                continue
            good = [p for p in pairs if p.get('status') == '已配对']
            if not good or any(not all(isinstance(p.get(k), (int, float)) and math.isfinite(p[k])
                                      for k in ('target_stroke_mm', 'cogging_force_N', 'friction_force_N')) for p in good):
                continue
            # Compare speeds only within the latest completed response setup.
            # Legacy captures have no filter evidence and form their own group.
            response = config.get('force_response')
            response_key = json.dumps(dict(response=response, alignment_algorithm=alignment.get('algorithm')),
                                      sort_keys=True, ensure_ascii=False)
            latest = response_groups.setdefault(response_key, {})
            latest[actual] = dict(requested_mm_s=requested, actual_mm_s=actual,
                                  dynamic_start_endpoint=start_endpoint(config),
                                  force_response=copy.deepcopy(response),
                                  alignment=copy.deepcopy(alignment),
                                  raw_pairs=copy.deepcopy(result['force'].get('raw_pairs', pairs)),
                                  origin=entry['origin'], pairs=pairs,
                                  raw_force=_raw_force_points(capture, pairs, config),
                                  source=str(capture.relative_to(root)),
                                  **({'sweep_id':entry['_sweep_id']} if entry.get('_sweep_id') else {}),
                                  force_zero=raw.get('bus', {}).get('force_zero'))
        except (OSError, ValueError, TypeError, KeyError):
            continue
    return [latest[key] for key in sorted(latest)]


def speed_label(run):
    requested, actual = run['requested_mm_s'], run['actual_mm_s']
    return (f'{requested:g} mm/s' if abs(requested-actual) < 1e-9
            else f'{requested:g}→{actual:g} mm/s')


def chart_pair_points(segments, field):
    """Flatten measured runs with explicit gaps understood by the Tk chart."""
    points = []
    for segment in segments:
        if points:
            points.append((None, None))
        points.extend((p['target_stroke_mm'], p[field]) for p in segment)
    return points


def line_series(runs):
    """Use one color per speed and solid/dashed lines for cogging/friction."""
    from prod_force_alignment import display_force_segments
    result = []
    runs = list(runs)
    palettes = speed_palettes(run['requested_mm_s'] for run in runs)
    for run in runs:
        color = palettes[run['requested_mm_s']].force
        segments = display_force_segments(run)
        for key, label, dash in (('cogging_force_N', '齿槽力', None),
                                 ('friction_force_N', '摩擦力', (6, 3))):
            for number, segment in enumerate(segments):
                points = [(pair['target_stroke_mm'], pair[key]) for pair in segment]
                suffix = '（原始参考）' if run.get('alignment', {}).get('status') == 'unreliable' else ''
                result.append(dict(name=(speed_label(run)+suffix+' · '+label) if number == 0 else '',
                                   color=color, dash=dash, points=points, radius=2,
                                   actual_speed_mm_s=run['actual_mm_s']))
    return result


def _raw_connected(previous, point):
    """Only adjacent valid samples in one acquired segment may share a line."""
    if not (previous.get('continuity_known') and point.get('continuity_known')):
        return False
    if any(previous.get(key) != point.get(key) for key in ('direction', 'capture_segment', 'cycle')):
        return False
    a, b = previous.get('point_index'), point.get('point_index')
    if a is None or b is None or abs(b-a) != 1:
        return False
    step = point.get('step_mm')
    if step is None or previous.get('step_mm') != step:
        return False
    delta = point['target_stroke_mm']-previous['target_stroke_mm']
    distance = point['position_mm']-previous['position_mm']
    return abs(abs(delta)-step) <= 1e-6 and distance*delta > 0 and abs(distance) <= 2*step+1e-6


def roundtrip_line_series(runs):
    """Actual acquired positions/forces, without interpolation or horizontal shifts."""
    result = []
    runs = list(runs)
    palettes = speed_palettes(run['requested_mm_s'] for run in runs)
    for run in runs:
        color = palettes[run['requested_mm_s']].force
        for direction, label, dash in (('outbound', '去程力', None), ('return', '回程力', (6, 3))):
            segments, points, previous = [], [], None
            for point in run.get('raw_force', {}).get('points', []):
                if point.get('direction') != direction:
                    continue
                if not point.get('valid'):
                    if points:segments.append(points)
                    points, previous = [], None
                    continue
                if previous is not None and not _raw_connected(previous, point):
                    if points:segments.append(points)
                    points = []
                points.append((point['position_mm'], point['force_N']))
                previous = point
            if points:segments.append(points)
            for number, points in enumerate(segments):
                result.append(dict(name=(speed_label(run)+' · '+label) if number == 0 else '',
                    color=color, dash=dash, points=points, radius=2, direction=direction,
                    actual_speed_mm_s=run['actual_mm_s']))
    return result


def _roundtrip_notes(runs):
    notes = []
    for run in runs:
        raw = run.get('raw_force', {})
        directions = {p.get('direction') for p in raw.get('points', []) if p.get('valid')}
        if not directions:
            notes.append(speed_label(run)+'：缺少可核验原始力数据，已省略该速度。')
        elif len(directions) == 1:
            notes.append(speed_label(run)+'：缺少'+('回程' if 'outbound' in directions else '去程')+'有效原始力数据，仅显示已有方向。')
        if raw.get('note'):
            notes.append(speed_label(run)+'：'+raw['note'])
    return notes


def draw_speed_series(ax, series):
    """Render identical measured segments, speed colors and zero lines across reports."""
    from matplotlib.ticker import MaxNLocator, MultipleLocator, StrMethodFormatter

    ax.xaxis.set_major_locator(MultipleLocator(1))
    ax.xaxis.set_major_formatter(StrMethodFormatter('{x:.0f}'))
    if series:
        ax.yaxis.set_major_locator(MaxNLocator(nbins=15, steps=[1, 2, 2.5, 5, 10]))
    # A missing measurement splits the path, but still belongs to the same selectable curve.
    curves = []
    for segment in series:
        if segment['name'] or not curves:
            curves.append((segment, [], []))
        _, positions, forces = curves[-1]
        if positions:
            positions.append(math.nan)
            forces.append(math.nan)
        x, force = zip(*segment['points'])
        positions.extend(x)
        forces.extend(force)
    for line, positions, forces in curves:
        ax.plot(positions, forces, color=line['color'], linestyle='--' if line['dash'] else '-',
                linewidth=1.5, marker='.', markersize=3, label=line['name'] or None)
    ax.axhline(0., color=ZERO_COLOR, linewidth=1.6, label='0 N 基准线')


def _plot_roundtrip(target, recipe, runs, simulated, *, model_only=False):
    series = roundtrip_line_series(runs)
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','DejaVu Sans'], 'axes.unicode_minus':False})
    legend_rows = math.ceil((len(runs)*2+1)/3)
    fig, ax = plt.subplots(figsize=(12, 5.3+legend_rows*.3), layout='constrained')
    try:
        draw_speed_series(ax, series)
        if not series:
            ax.text(.5, .5, '没有可核验的原始去回程力数据；未绘制虚构曲线',
                    transform=ax.transAxes, ha='center', va='center')
        ax.set(xlabel='磁栅实测工件相对位置 / mm', ylabel='原始单次力 / N',
            title=('【模拟数据】' if simulated else '')+f"工件 {recipe['serial']} · 去程力与回程力多速度对比 · "+
                ('端点起测' if start_endpoint(recipe.get('settings', {}))=='end' else '零点起测'))
        ax.grid(alpha=.25)
        ax.legend(loc='upper center', bbox_to_anchor=(.5, -.12), ncol=3, fontsize=9)
        fig.suptitle('同色表示同一速度；实线为去程力，虚线为回程力；箭头表示“设定→指令速度”。\n'
            '使用采集实际位置及各轮已置零单次力，不重复扣零、不作水平对齐；缺点、无效点和采样段边界断线。', fontsize=10)
        if model_only:
            from prod_report_plot_data import figure_model
            return figure_model(fig) if series else None
        temporary = target.with_suffix('.tmp.png')
        fig.savefig(temporary, dpi=150, metadata={'Description': PLOT_VERSION})
        temporary.replace(target)
    finally:
        plt.close(fig)
    return series


def export_roundtrip_comparison(root, recipe, runs, simulated):
    """Separate raw-leg artifacts; component comparison and manual analyses stay intact."""
    from prod_report import csv_rows, save_json
    target = Path(root)/ROUNDTRIP_RELATIVE_PNG
    target.parent.mkdir(parents=True, exist_ok=True)
    series = _plot_roundtrip(target, recipe, runs, simulated)
    notes = _roundtrip_notes(runs)
    drawn_speeds = {line['actual_speed_mm_s'] for line in series}
    drawn_runs = [run for run in runs if run['actual_mm_s'] in drawn_speeds]
    skipped = [dict(requested_mm_s=run['requested_mm_s'], actual_mm_s=run['actual_mm_s'],
                    source=run['source'], force_zero=run.get('force_zero'),
                    reason=run.get('raw_force', {}).get('note') or '没有有效原始力数据')
               for run in runs if run['actual_mm_s'] not in drawn_speeds]
    save_json(target.with_suffix('.json'), dict(recipe=recipe, simulated=simulated,
        origin=runs[0]['origin'] if runs else None, coordinate_mode='measured_no_alignment',
        zero_line_N=0., zero_line_color=ZERO_COLOR, runs=drawn_runs, skipped=skipped, notes=notes,
        selection='沿用齿槽力/摩擦力多速度比较的工件、零点、响应配置和起测端筛选；每个实际指令速度取最新完成记录',
        method='优先原始 force_points.csv 实测位置与各轮已置零单次力，不重复扣零；无 CSV 时仅采用明确 raw 字段并以散点显示；不使用对齐位置，不补点、不平移'))
    data_rows = []
    for run in runs:
        for point in run.get('raw_force', {}).get('points', []):
            data_rows.append(dict(设定速度mm_s=run['requested_mm_s'], 指令速度mm_s=run['actual_mm_s'],
                测量起点=('端点' if run.get(START_KEY)=='end' else '零点'),
                方向={'outbound':'去程', 'return':'回程'}[point['direction']],
                实测位置mm=point.get('position_mm'), 原始力N=point.get('force_N'),
                目标位置mm=point.get('target_stroke_mm'), 有效=bool(point.get('valid')),
                点序号=point.get('point_index'), 采样段=point.get('capture_segment'),
                力零偏N=(run.get('force_zero') or {}).get('offset_N'),
                力置零元数据=json.dumps(run.get('force_zero'), ensure_ascii=False, sort_keys=True),
                原始来源=run.get('raw_force', {}).get('source', ''), 来源=run['source'],
                说明=point.get('error', '')))
    csv_rows(target.with_suffix('.csv'), data_rows, fields=['设定速度mm_s', '指令速度mm_s', '测量起点',
        '方向', '实测位置mm', '原始力N', '目标位置mm', '有效', '点序号', '采样段', '力零偏N', '力置零元数据', '原始来源', '来源', '说明'])


def roundtrip_report_notes(root, recipe, origin, simulated):
    try:
        document = _json((Path(root)/ROUNDTRIP_RELATIVE_PNG).with_suffix('.json'))
        if (_identity(document['recipe']) == _identity(recipe) and _origin(origin) is not None
                and _origin(document.get('origin')) == _origin(origin)
                and document.get('simulated') is simulated
                and document.get('coordinate_mode') == 'measured_no_alignment'):
            return list(document.get('notes') or [])
    except (OSError, ValueError, TypeError, KeyError):
        pass
    return []


def _plot_components(target, recipe, runs, simulated, *, model_only=False):
    series = line_series(runs)
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','DejaVu Sans'], 'axes.unicode_minus':False})
    rows = math.ceil((len(runs)*2+1)/3)
    fig, ax = plt.subplots(figsize=(12, 5.3+rows*.3), layout='constrained')
    try:
        draw_speed_series(ax, series)
        ax.set(xlabel='工件相对位置 / mm', ylabel='力 / N',
               title=('【模拟数据】' if simulated else '')+f"工件 {recipe['serial']} · 齿槽力与摩擦力多速度对比 · "+
                     ('端点起测' if start_endpoint(recipe.get('settings', {}))=='end' else '零点起测'))
        ax.grid(alpha=.25)
        ax.legend(loc='upper center', bbox_to_anchor=(.5, -.12), ncol=3, fontsize=9)
        fig.suptitle('同色表示同一速度；实线为齿槽力，虚线为摩擦力。箭头表示“设定速度→实际指令速度”。', fontsize=10)
        if model_only:
            from prod_report_plot_data import figure_model
            return figure_model(fig) if series else None
        temporary = target.with_suffix('.tmp.png')
        fig.savefig(temporary, dpi=150, metadata={'Description': PLOT_VERSION})
        temporary.replace(target)
    finally:
        plt.close(fig)


def export_comparison(capture, recipe, result, simulated, *, runs=None):
    from prod_report import csv_rows, save_json
    root = Path(capture).parent
    if not (root/'工件记录.json').is_file():
        return
    if runs is None:
        runs = collect_runs(root, recipe, simulated, current=result)
    if not runs:
        return
    target = root/RELATIVE_PNG
    target.parent.mkdir(parents=True, exist_ok=True)
    _plot_components(target, recipe, runs, simulated)
    save_json(target.with_suffix('.json'), dict(recipe=recipe, simulated=simulated,
        origin=runs[0]['origin'], coordinate_mode='symmetric_position_alignment',
        zero_line_N=0., zero_line_color=ZERO_COLOR, runs=runs,
        selection='同一工件、规格、Motor ID、行程、起始端、工件零点、测力滤波/采样档位和模拟/实机模式；每个实际指令速度保留最新完成曲线'))
    rows = []
    for run in runs:
        for pair in run['pairs']:
            if pair.get('status') == '已配对':
                rows.append(dict(设定速度mm_s=run['requested_mm_s'], 指令速度mm_s=run['actual_mm_s'],
                    测量起点=('端点' if run.get(START_KEY)=='end' else '零点'),
                    位置mm=pair['target_stroke_mm'], 齿槽力N=pair['cogging_force_N'],
                    摩擦力N=pair['friction_force_N'], 来源=run['source']))
    csv_rows(target.with_suffix('.csv'), rows)
    export_roundtrip_comparison(root, recipe, runs, simulated)


def saved_plot_model(png):
    """Use the same archived inputs and segment breaks as the downloadable comparison."""
    try:
        document = _json(png.with_suffix('.json'))
        plot = _plot_roundtrip if png.stem == ROUNDTRIP_STEM else _plot_components
        return plot(None, document['recipe'], document['runs'], document['simulated'], model_only=True)
    except (ImportError, OSError, ValueError, TypeError, KeyError, IndexError):
        return None


def report_image_matches(root, recipe, origin, simulated, *, relative_png=RELATIVE_PNG, refresh_plot=False):
    target = Path(root)/relative_png
    try:
        document = _json(target.with_suffix('.json'))
        matches = (target.is_file() and bool(document.get('runs'))
                and (relative_png != ROUNDTRIP_RELATIVE_PNG or document.get('coordinate_mode') == 'measured_no_alignment')
                and _identity(document['recipe']) == _identity(recipe)
                and _origin(origin) is not None
                and _origin(document.get('origin')) == _origin(origin)
                and document.get('simulated') is simulated)
        if matches and refresh_plot:
            from PIL import Image
            with Image.open(target) as image:
                current = image.info.get('Description') == PLOT_VERSION
            if not current:
                plot = _plot_roundtrip if relative_png == ROUNDTRIP_RELATIVE_PNG else _plot_components
                plot(target, document['recipe'], document['runs'], simulated)
        return matches
    except (OSError, ValueError, KeyError, TypeError):
        return False
