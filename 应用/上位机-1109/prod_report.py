"""独立测量记录、工件汇总与可离线打开的图表报告。"""
from __future__ import annotations
import base64
import csv
import copy
from datetime import datetime
from hashlib import sha256
from html import escape
import json
import math
from pathlib import Path
import prod_force_speed_comparison as speed_comparison
from prod_force_acceptance import saved_force_assessment, force_acceptance_html
from prod_phase_pwm_report import current_hall_plot_models, pwm_current_report
from prod_recipes import TASKS, LEGACY_TASKS, THRUST_POSITION_COUNT, safe_name
from prod_analysis import write_csv, PAIR_FIELDS, thrust_force_value, thrust_fit_available, vector_thrust_formula_text


def save_json(file, value):
    file = Path(file)
    file.parent.mkdir(parents=True, exist_ok=True)
    temporary = file.with_suffix(file.suffix + '.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')
    temporary.replace(file)


def csv_rows(file, rows, fields=None):
    rows = list(rows)
    fields = fields or (list(rows[0]) if rows else [])
    with Path(file).open('w', encoding='utf-8-sig', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=fields, extrasaction='ignore')
        writer.writeheader(); writer.writerows(rows)


SUMMARY_DIR = '重要数据汇总'
FORCE_DIR = '齿槽力与摩擦力数据'
FORCE_REPORT_META = '<meta name="experiment-1-force-report" content="1">'
CURVE_VIEWER_META = '<meta name="report-curve-viewer" content="3">'
CATEGORY = {'hall': '位置补偿表数据', 'thrust': '推力系数',
            'phase_hall': '电流影响霍尔', 'elec_alignment': '电角度标定', 'force': FORCE_DIR}
LAYOUT = 2
_ROUNDTRIP_AXIS_ID = 'force-roundtrip-by-speed'
_COMPONENT_AXIS_ID = 'force-components-by-speed'


def category_names(task):
    if task == 'hall':
        return CATEGORY[task], '六参数数据'
    return (CATEGORY[task],) if task in CATEGORY else ()


def _has_dynamic_force(result, folder):
    force = result.get('force')
    if not isinstance(force, dict):
        return False
    mode = result.get('acquisition_mode') or force.get('acquisition_mode')
    if not mode:
        # Some earlier results recorded the motion mode only in the acquisition settings.
        try:
            capture = json.loads((folder/'原始数据/config.json').read_text(encoding='utf-8-sig'))
            mode = capture['config']['acquisition_mode']
        except (OSError, ValueError, TypeError, KeyError):
            return False
    return mode == speed_comparison.MODE


def _overview_plot_version(position_runs):
    version = speed_comparison.PLOT_VERSION
    if position_runs:
        values = json.dumps(position_runs, ensure_ascii=False, sort_keys=True, separators=(',', ':'))
        version += ' hall-position-by-speed-v1-' + sha256(values.encode('utf-8')).hexdigest()
    return version


def _upgrade_hall_speed_plot(folder, result, simulated, comparison_runs, position_runs):
    """Rebuild the combined overview if its position inputs or rendering version change."""
    components = (folder.parent/speed_comparison.RELATIVE_PNG).with_suffix('.json')
    refresh_components = False
    if comparison_runs and components.is_file():
        try:
            previous = json.loads(components.read_text(encoding='utf-8-sig'))
        except (OSError, ValueError):
            previous = {}
        def measured_inputs(runs):
            return {r['source']: (a.get('input_sha256'), a.get('revision')) for r in runs
                    if (a := r.get('alignment') or {}).get('status') == 'measured_position'}
        refresh_components = (previous.get('coordinate_mode') != 'symmetric_position_alignment'
                              or measured_inputs(comparison_runs) != measured_inputs(previous.get('runs', [])))
        if refresh_components:
            speed_comparison.export_comparison(folder, result['recipe'], result, simulated, runs=comparison_runs)
    if not (folder/'测量曲线.png').is_file():
        return
    svg = folder/'测量曲线.svg'
    if svg.is_file() and not refresh_components:
        previous = svg.read_bytes()
        if (_overview_plot_version(position_runs).encode('ascii') in previous
                and (position_runs or b'hall-position-by-speed-' not in previous)):
            return
    if comparison_runs or position_runs:
        plot_result(folder, 'hall', result, simulated,
                    comparison_runs=comparison_runs, position_runs=position_runs)


def hall_report_run_token(record):
    """Identify the completed acquisition displayed by the experiment and its report."""
    if record.get('state') != 'completed':
        return ''
    sweep = (record.get('result') or {}).get('speed_sweep') or {}
    started, sweep_id = record.get('started') or '', sweep.get('run_id') or ''
    if not (started or sweep_id):
        return ''
    return json.dumps([started, record.get('attempts') or 0, sweep_id], separators=(',', ':'))


def _report_force_pairs(pairs):
    points = []
    previous = None
    for pair in sorted(pairs, key=lambda p: p['target_stroke_mm']):
        valid = pair.get('status') == '已配对'
        joined = bool(previous and valid and previous.get('status') == '已配对'
                      and previous.get('cycle') == pair.get('cycle'))
        if joined:
            for leg in ('forward', 'return'):
                a = (previous.get('interpolation_sources') or {}).get(leg, [])
                b = (pair.get('interpolation_sources') or {}).get(leg, [])
                sa = {str(row.get('capture_segment', '')) for row in a}
                sb = {str(row.get('capture_segment', '')) for row in b}
                if not sa or len(sa) != 1 or sa != sb:
                    joined = False
                    break
                ia = [int(row['point_index']) for row in a if row.get('point_index') not in ('', None)]
                ib = [int(row['point_index']) for row in b if row.get('point_index') not in ('', None)]
                if not ia or not ib or min(abs(first-second) for first in ia for second in ib) > 1:
                    joined = False
                    break
        points.append(dict(x=pair['target_stroke_mm'], valid=valid, joined=joined,
                           forward=pair.get('forward_force_N') if valid else None,
                           backward=pair.get('return_force_N') if valid else None,
                           cogging=pair.get('cogging_force_N') if valid else None,
                           friction=pair.get('friction_force_N') if valid else None))
        previous = pair
    return points


def _report_force_alignment(folder, recipe, simulated, data, *, runs=None):
    from prod_timed_compensation import build_timed_compensation

    if runs is None:
        runs = speed_comparison.collect_runs(folder, recipe, simulated, data=data)
    record = data['measurements']['hall']
    sweep = (record.get('result') or {}).get('speed_sweep')
    if sweep:
        # The plans reference independent acquisition folders. A missing pass
        # must be visible, and cannot borrow another speed or an archived run.
        sources = {r['requested_mm_s']: folder/r['source'] for r in runs
                   if r.get('sweep_id') == sweep['run_id']}
        captures = [(sources.get(r['requested_mm_s']), speed_comparison.speed_label(r),
                     r['requested_mm_s'], r['actual_mm_s']) for r in sweep['runs']]
    elif runs:
        captures = [(folder/r['source'], speed_comparison.speed_label(r),
                     r['requested_mm_s'], r['actual_mm_s']) for r in runs]
    else:
        captures = [(folder/record['folder'], '本次测量', None, None)]
    captures_by_path = {folder/r['source']: r for r in runs}
    snapshots = []
    palettes = speed_comparison.speed_palettes(item[2] for item in captures)
    for capture, label, requested, actual in captures:
        if capture is None:
            snapshot = dict(status='unreliable', reason='本轮缺少可核验的该档记录')
        else:
            snapshot = build_timed_compensation(capture)
            run = captures_by_path.get(capture)
            if run is None:
                from prod_workflow import spatial_hall_result
                force = spatial_hall_result(record.get('result') or {}, capture).get('force') or {}
            else:
                force = run
            # Delay replay is retained for the Hall ADC view only. Both force
            # plots and their CSV use the same spatial pairs as the workpiece.
            snapshot = dict(snapshot, force_alignment=force.get('alignment') or {},
                            pairs=_report_force_pairs(force.get('pairs', [])),
                            raw_pairs=(_report_force_pairs(force['raw_pairs'])
                                       if force.get('raw_pairs') else snapshot.get('raw_pairs', [])))
            snapshot['force_coverage'] = {k:sum(p['valid'] for p in snapshot[k]) for k in ('pairs', 'raw_pairs')}
            if run is not None:
                roundtrip = {'outbound': [], 'return': []}
                for segment in speed_comparison.roundtrip_line_series([run]):
                    roundtrip[segment['direction']].extend(
                        dict(x=x, y=y, joined=i > 0) for i, (x, y) in enumerate(segment['points']))
                snapshot['raw_roundtrip'] = roundtrip
        palette = (palettes[requested] if requested is not None else
                   speed_comparison.speed_palette(recipe.get('settings', {}).get('dynamic_force_speed_mm_s', 1.)))
        snapshots.append(dict(snapshot, label=label, requested=requested, actual=actual,
                              color=palette.force, hall_colors=[palette.sin, palette.cos]))
    filename = safe_name(str(recipe['serial']))+'_力位置对齐与霍尔时间补偿.csv'
    payload = json.dumps(dict(runs=snapshots, filename=filename), ensure_ascii=False,
                         separators=(',', ':'), allow_nan=False).replace('<', r'\u003c')
    template = Path(__file__).with_name('prod_report_force_alignment.html').read_text(encoding='utf-8')
    script = Path(__file__).with_name('prod_report_force_alignment.js').read_text(encoding='utf-8')
    return template.replace('/* FORCE_ALIGNMENT_SCRIPT */', script).replace('/* FORCE_DATA */', payload)


class _ReportAssets:
    """Snapshot report images and linked files into a portable HTML document."""
    _MIME = {'.png': 'image/png', '.svg': 'image/svg+xml',
             '.jpg': 'image/jpeg', '.jpeg': 'image/jpeg',
             '.csv': 'text/csv', '.json': 'application/json'}

    def __init__(self, folder):
        self.folder = Path(folder)
        self._uris = {}

    def embed_summary(self, summary):
        content = json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False).encode('utf-8')
        self._uris[self.folder/SUMMARY_DIR/'汇总.json'] = 'data:application/json;base64,' + base64.b64encode(content).decode('ascii')

    def _uri(self, relative):
        file = self.folder/relative
        if file not in self._uris:
            if not file.is_file():
                return ''
            mime = self._MIME.get(file.suffix.lower(), 'application/octet-stream')
            encoded = base64.b64encode(file.read_bytes()).decode('ascii')
            self._uris[file] = f'data:{mime};base64,{encoded}'
        return self._uris[file]

    def link(self, relative, label, model=None):
        from prod_report_plot_data import plot_binding
        uri = self._uri(relative)
        if not uri:
            return ''
        name = escape(Path(relative).name, quote=True)
        # A download link also works for data URLs in browsers that block
        # top-level data-URL navigation. Keep the original Unicode filename.
        plot_key = (f' data-plot-key="{escape(str(Path(relative).with_suffix("")), quote=True)}"'
                    if self._MIME.get(Path(relative).suffix.lower(), '').startswith('image/') else '')
        attr, script = plot_binding(model, 'download:'+str(relative))
        return (f'<a href="{uri}" download="{name}" title="下载 {name}"{plot_key}{attr}>'
                +escape(label)+'</a>'+script)

    def image(self, relative, model=None):
        from prod_report_plot_data import plot_binding
        uri = self._uri(relative)
        if not uri:
            return ''
        attr, script = plot_binding(model, relative)
        path = Path(relative)
        key = escape(str(path.with_suffix('')), quote=True)
        return f'<img src="{uri}" alt="{escape(path.stem, quote=True)}" data-plot-key="{key}"{attr}>'+script


_REPORT_SHARING_NOTE = ('<p class="muted">点击图表后，点「多选曲线」即可勾选要一起看的曲线。'
                        '可以先点「清空选择」再勾选，点「全选」可恢复全部曲线。'
                        '也可在「显示曲线」中快速选看一条。切换曲线会保留当前坐标范围、缩放倍数和平移位置。'
                        '拖框可放大，移动指针可读数，单击可固定读数。'
                        '本报告可单独转发、离线查看，点击下载链接可保存原文件。</p>')


def _save_report(file, parts):
    file = Path(file)
    temporary = file.with_suffix(file.suffix+'.tmp')
    viewer = Path(__file__).with_name('prod_report_zoom.html').read_text(encoding='utf-8')
    temporary.write_text('\n'.join([*parts, viewer, '</html>']), encoding='utf-8')
    temporary.replace(file)


def recipe_caption(recipe):
    return (f"{recipe['motor_size']} · Motor {recipe['motor_id']} · "
            f"行程 {recipe.get('start_mm', 0):g}～{recipe['end_mm']:g} mm")


def _is_vector_result(result):
    return result.get('calibration_schema') == 'force_peak_vector_v1'


def vector_force_caption(result):
    compensation = result.get('force_compensation') or {}
    state = compensation.get('state')
    if state == 'applied':
        return compensation.get('baseline_method') or '已扣除 1 mm/s 齿槽力与同方向摩擦力'
    if state == 'pending':
        return '原始扫描力 · 等待 1 mm/s 齿槽力与摩擦力基线'
    return '历史扫描力 · 未扣除齿槽力与摩擦力'


def _report_tasks(records):
    tasks = {**TASKS, **{k: v for k, v in LEGACY_TASKS.items() if k in records}}
    alignment = records.get('elec_alignment', {})
    result = alignment.get('result') or {}
    old_alignment = alignment.get('latest_round') or result.get('calibration_schema') == 'scale_electrical_alignment_v1'
    if old_alignment:
        tasks['elec_alignment'] = '电角度标定（历史吸附法）'
    if old_alignment or 'thrust' in records or (_is_vector_result(result) and 'force_compensation' not in result):
        order = ('elec_alignment', 'hall', 'thrust', 'phase_hall')
    else:
        order = ('hall', 'elec_alignment', 'phase_hall')
    return [(k, tasks[k]) for k in order if k in tasks] + [(k, v) for k, v in tasks.items() if k not in order]


def _vector_section(assets, folder, result):
    base = str(folder) + '/'
    models = {}
    if any((assets.folder/folder/name).is_file() for name in
           ('电角度标定_磁栅.png', '电角度拟合残差.png', '位置推力系数.png', '扫描力曲线.png')):
        try:
            from prod_vector_analysis import report_plot_models
            models = report_plot_models(assets.folder/folder, result)
        except (ImportError, OSError, TypeError, ValueError, KeyError, IndexError, ArithmeticError):
            # Archived partial measurements can still supply their original figures.
            pass
    def image(name):
        return assets.image(base+name+'.png', models.get(name))
    fit = result.get('fit') or {}
    thrust_fit = result.get('thrust_fit') or {}
    compensation = result.get('force_compensation') or {}
    pending = compensation.get('state') == 'pending'
    parts = ['<h3>电角度标定</h3>', '<p>'+escape(vector_force_caption(result))+'。</p>']
    if compensation.get('state') == 'applied':
        parts.append('<p>在实测位置对基线做线性插值。去程扣除齿槽力与有符号摩擦力之和，'
                     '回程扣除两者之差。使用校正后的去回程力重新取峰。</p>')
        lo, hi = compensation.get('min_position_mm'), compensation.get('max_position_mm')
        if lo is not None and hi is not None:
            parts.append(f'<p>基线覆盖 {_fmt(lo)} 至 {_fmt(hi)} mm，'
                         f'共 {_fmt(compensation.get("baseline_points"))} 个基线位置，'
                         f'{_fmt(compensation.get("valid_samples"))} 个有效匀速样本。</p>')
    elif pending:
        parts.append('<p>电角度为本次原始力的暂算结果。'+escape(str(compensation.get('reason') or ''))+'</p>')
    if fit.get('valid'):
        parts.append('<p>以工件零点为参考，位置 x 的单位为 mm。θ(x) = '
                     + _fmt(fit.get('slope_zeroed_deg_per_mm')) + ' × x + ('
                     + _fmt(fit.get('intercept_at_zero_deg')) + ') °。电周期 '
                     + _fmt(fit.get('electrical_period_mm')) + ' mm，拟合均方根残差 '
                     + _fmt(fit.get('rmse_deg')) + '°。</p>')
    elif fit.get('reason'):
        parts.append('<p>' + escape(str(fit['reason'])) + '</p>')
    parts.extend([image('电角度标定_磁栅'), image('电角度拟合残差'),
                  '<h3>八位置推力系数</h3>'])
    angle_links = (('结果.json', '联合测量结果'), ('fit.json', '电角度拟合参数'), ('电角度峰值.csv', '电角度测点'),
                   ('电角度标定_磁栅.svg', 'D 轴电角度与磁栅位置矢量图') if compensation
                   else ('电角度标定_磁栅.svg', '电角度与磁栅位置矢量图'),
                   ('电角度拟合残差.svg', '电角度拟合残差矢量图'))
    if pending:
        parts.extend(['<p>推力系数等候同工件的有效基线。</p>', image('扫描力曲线'),
                      '<p>'+''.join(assets.link(base+file, title) for file, title in angle_links)+'</p>'])
        return ''.join(parts)
    parts.append('<p>每个矢量在自身力峰位置与相差 180° 的矢量配对。'
                 '两列力分别取该位置去回程的均值，平均电流取两矢量实测电流幅值的均值。'
                 + vector_thrust_formula_text(result.get('thrust_formula_version', 1)) + '。</p>')
    points = result.get('thrust_points') or []
    if points:
        fields = (('command_deg', '矢量 °'), ('opposite_deg', '反相 °'), ('position_mm', '位置 mm'),
                  ('peak_force_N', '本矢量力 N'), ('opposite_force_N', '同位置反相力 N'),
                  ('mean_current_A', 'I / A'), ('kt_N_per_A', 'Kt / (N/A)'))
        parts.append('<table><thead><tr>' + ''.join('<th>'+s+'</th>' for _, s in fields)
                     + '</tr></thead><tbody>')
        for point in points:
            parts.append('<tr>' + ''.join('<td>'+_fmt(point.get(k))+'</td>' for k, _ in fields) + '</tr>')
        parts.append('</tbody></table>')
    if thrust_fit.get('valid'):
        parts.append(f'<p>拟合方法为二次最小二乘，曲线范围限于 {len(points)} 个实测点之间。均方根残差为 '
                     + _fmt(thrust_fit.get('rmse_N_per_A')) + ' N/A。</p>')
    elif thrust_fit.get('reason'):
        parts.append('<p>'+escape(str(thrust_fit['reason']))+'</p>')
    parts.extend([image('位置推力系数'), image('扫描力曲线')])
    links = angle_links + (('八位置推力系数.csv', '八位置峰谷与电流'),
             ('八位置去回程峰谷.csv', '去回程配对明细'), ('八位置推力系数拟合.csv', '拟合曲线数据'),
             ('推力系数拟合.json', '推力系数拟合参数'))
    if compensation.get('state') == 'applied':
        links += (('校正扫描力.csv', '逐点测力与基线扣除明细'),)
    parts.append('<p>' + ''.join(assets.link(base+file, title) for file, title in links) + '</p>')
    return ''.join(parts)


def quality_caption(task, record):
    """Keep a generated current/Hall regression separate from model validation."""
    if record.get('state') != 'completed':
        return '—'
    result = record.get('result') or {}
    if task == 'elec_alignment' and (result.get('force_compensation') or {}).get('state') == 'pending':
        return '等待齿槽力与摩擦力基线'
    if task == 'phase_hall' and result.get('quality_assessment', 'not_assessed') == 'not_assessed':
        # Older phase/Hall files also had no model-quality criteria: their
        # quality_valid flag only meant that regressions could be computed.
        return '质量未判定（请核对曲线与残差）'
    return '检查通过（非产品判定）' if record.get('quality_valid') else '需复核'


def _report_note(task, note):
    if task == 'hall' and note == '未配置产品误差公差；显示测量与验证结果，不判定产品合格':
        return '霍尔位置误差的产品公差尚未配置，此处列示测量与验证数值。'
    return note


def record_layout(folder):
    """2 when the parent has a new-layout 工件记录.json; 1 for old records."""
    folder = Path(folder)
    record = folder.parent/'工件记录.json'
    if record.is_file():
        try:
            data = json.loads(record.read_text(encoding='utf-8-sig'))
            return 2 if data.get('layout') == LAYOUT else 1
        except (OSError, json.JSONDecodeError, AttributeError):
            return 1
    return 1


class Workpiece:
    def __init__(self, root, recipe, simulate=False, *, overwrite=False):
        prefix = '模拟_' if simulate else ''
        self.folder = Path(root)/(prefix+safe_name(recipe['serial']))
        self.simulate = bool(simulate)
        self.layout = LAYOUT
        record_file = self.folder/'工件记录.json'
        if record_file.is_file():
            if not overwrite:
                raise ValueError('该电机编号已有结果数据，请恢复原工件记录，在对应实验页确认单项覆盖后重测')
            # Keep the prior run available for traceability while freeing the
            # serial-named folder for a clean replacement record.  The active
            # result directory therefore always contains only the latest run.
            archive = self.folder.parent/SUMMARY_DIR/'历史工件'
            target = archive/f'{safe_name(recipe["serial"])}_{datetime.now().strftime("%Y%m%d_%H%M%S_%f")}'
            target.parent.mkdir(parents=True, exist_ok=True)
            try:
                self.folder.replace(target)
            except OSError as exc:
                raise ValueError(f'无法覆盖编号“{recipe["serial"]}”的原有记录，请关闭正在打开的结果文件后重试：{exc}') from exc
            record_file = self.folder/'工件记录.json'
        self.folder.mkdir(parents=True, exist_ok=True)
        self.data = dict(version=3, layout=LAYOUT, serial=recipe['serial'], recipe=recipe,
                         simulated=self.simulate,
                         created=datetime.now().isoformat(timespec='seconds'), measurements={})
        self.save()

    @classmethod
    def load(cls,folder, *, refresh=True):
        obj=cls.__new__(cls)
        obj.folder=Path(folder).resolve()
        obj.data=json.loads((obj.folder/'工件记录.json').read_text(encoding='utf-8-sig'))
        if not isinstance(obj.data.get('measurements'),dict) or not isinstance(obj.data.get('recipe'),dict):
            raise ValueError('不是有效的工件记录')
        obj.layout = 2 if obj.data.get('layout') == LAYOUT else 1
        obj.simulate = bool(obj.data.get('simulated'))
        for task,record in obj.data['measurements'].items():
            relative=record['folder']
            task_folder=(obj.folder/relative).resolve()
            if task_folder.parent!=obj.folder:raise ValueError('工件记录包含无效任务路径')
            if obj.layout == 2 and relative not in category_names(task):
                raise ValueError(f'任务 {task} 的目录与当前输出结构不符')
            # Preflight for a single-experiment replacement must be read-only:
            # cancelling the dialog must not migrate results or rewrite reports.
            if not refresh:
                continue
            if record.get('state')=='running':
                record.update(state='stopped',error='上次运行中断；原始数据与断点已保留',quality_valid=False)
                state_file=task_folder/'运行状态.json'
                if state_file.is_file():
                    state=json.loads(state_file.read_text(encoding='utf-8-sig'))
                    record.update(state=state['state'],error=state.get('error',''))
            result_file=task_folder/'结果.json'
            if result_file.is_file() and (record.get('state') == 'completed' or task == 'phase_hall'):
                try:
                    result=json.loads(result_file.read_text(encoding='utf-8-sig'))
                except (OSError, json.JSONDecodeError):
                    result=None
                if isinstance(result, dict):
                    # Migrate older current/Hall records on read so the
                    # important-data page can show the nine-point table even
                    # when the measurement predates this report feature.
                    if task == 'phase_hall' and not result.get('nine_point_fit'):
                        points_file = task_folder/'points.csv'
                        if points_file.is_file():
                            try:
                                from prod_phase_hall import nine_point_fit
                                with points_file.open(encoding='utf-8-sig', newline='') as handle:
                                    rows = list(csv.DictReader(handle))
                                for row in rows:
                                    for key in ('target_ccr', 'measured_A', 'hall_sin', 'hall_cos', 'position_index'):
                                        try:
                                            row[key] = float(row[key])
                                        except (TypeError, ValueError, KeyError):
                                            pass
                                result['nine_point_fit'] = nine_point_fit(rows)
                                save_json(result_file, result)
                            except (OSError, csv.Error, ValueError, TypeError, ImportError):
                                pass
                    if task == 'hall' and result.get('force'):
                        from prod_workflow import spatial_hall_result
                        result = recover_folded_hall(task_folder, result, obj.recipe_for(task), obj.simulate)
                        upgraded = spatial_hall_result(result, task_folder)
                        if upgraded is not result:
                            force = upgraded['force']
                            speed = speed_comparison.hall_result_speed(upgraded, obj.recipe_for(task))
                            write_force_alignment(task_folder, force, obj.simulate, speed_mm_s=speed)
                            if obj.layout == 2:
                                write_force_split(obj.folder/FORCE_DIR, force['pairs'])
                            else:
                                write_csv(task_folder/'齿槽力_摩擦力.csv', force['pairs'], PAIR_FIELDS)
                            save_json(result_file, upgraded)
                            result = upgraded
                    record['result']=result
                    record['quality_valid']=bool(result.get('quality_valid'))
                    # A worker can finish writing its result just after the UI
                    # stops receiving events. Recover the durable state on the
                    # next load instead of leaving the workpiece stuck at running.
                    if task == 'phase_hall' and result.get('state') in ('completed', 'failed', 'stopped'):
                        record['state']=result['state']
                        record['error']=result.get('error', '')
            if task=='thrust' and record.get('state')!='completed' and (task_folder/'推力断点.json').is_file():
                cp=json.loads((task_folder/'推力断点.json').read_text(encoding='utf-8-sig'))
                planned_positions = (THRUST_POSITION_COUNT if cp.get('version', 1) >= 2
                                     else max(1, len(cp.get('positions', []))))
                total=planned_positions*len(cp.get('recipe', obj.recipe_for(task))['iq_levels_A']);done=sum(len(p['levels']) for p in cp['positions'])
                record['result']=dict(positions=cp['positions'],quality_valid=False,notes=['未完成全轮测量'],summary=f'已保存 {done}/{total} 个电流档位，可从断点继续')
        if refresh:
            obj.refresh_vector_compensation()
            obj.save()
        return obj

    def _preserve_legacy_context(self):
        # Older records used one recipe/origin for every task. Freeze that
        # fallback once; selecting a new motor must not relabel retained data.
        if self.data['measurements'] and 'legacy_context' not in self.data:
            self.data['legacy_context'] = copy.deepcopy({
                key: self.data.get(key) for key in ('recipe', 'origin', 'origin_motion', 'position_datum')})

    def recipe_for(self, task):
        record = self.data['measurements'].get(task, {})
        legacy = self.data.get('legacy_context', self.data)
        return copy.deepcopy(record.get('recipe') or legacy['recipe'])

    def origin_for(self, task):
        record = self.data['measurements'].get(task, {})
        legacy = self.data.get('legacy_context', self.data)
        return copy.deepcopy(record.get('origin', legacy.get('origin')))

    def select_recipe(self, recipe):
        if recipe['serial'] != self.data['serial']:
            raise ValueError('电机编号与记录不一致')
        if self.data['recipe'] != recipe:
            self._preserve_legacy_context()
            self.data['recipe'] = copy.deepcopy(recipe)

    def _capture_context(self):
        return copy.deepcopy({key: self.data.get(key)
                              for key in ('recipe', 'origin', 'origin_motion', 'position_datum')})

    def has_measurement(self, task):
        if task in self.data['measurements']:
            return True
        for name in category_names(task):
            folder = self.folder/name
            if folder.is_dir() and any(folder.iterdir()):
                return True
        force = self.folder/FORCE_DIR
        return task == 'hall' and force.is_dir() and any(force.iterdir())

    def resume(self,task):
        record=self.data['measurements'].get(task)
        if record is None or task not in ('thrust','hall','phase_hall','elec_alignment') or record.get('state') not in ('failed','stopped'):
            raise ValueError('本项没有需要继续的断点；已完成或尚未开始的项目不能续测')
        if self.layout == 2 and record.get('folder') not in category_names(task):
            raise ValueError('该记录不是当前输出结构，不能续测')
        folder=(self.folder/record['folder']).resolve()
        if folder.parent!=self.folder:
            raise ValueError('工件记录包含无效任务路径')
        if (task == 'elec_alignment' and not (folder/'自动往返原始数据').is_dir()
                and (record.get('latest_round') or (record.get('result') or {}).get('round_id'))):
            # Historical adsorption measurements have no fixed-vector round trips to reuse.
            return self.start(task)
        if task=='thrust':
            if not (folder/'推力断点.json').is_file():
                raise ValueError('未找到推力断点文件')
        elif task=='phase_hall':
            if not (folder/'电流霍尔断点.json').is_file() and not (folder/'config.json').is_file():
                raise ValueError('未找到电流霍尔断点或原采集配置')
        elif task == 'hall' and (folder/'三档往返.json').is_file():
            from prod_force_sweep import load_plan
            load_plan(folder)  # At a speed boundary the next pass may have no raw file yet.
        elif task == 'hall':
            points=folder/'原始数据'/'hall_step_points.csv'
            if not points.is_file():
                raise ValueError('未找到霍尔联测断点；上次没有完成任何测点，请重新开始测量')
            with points.open(encoding='utf-8-sig',newline='') as handle:
                if not list(csv.DictReader(handle)):
                    raise ValueError('上次没有完成任何测点，不能从断点继续')
        record.update(state='running',error='',attempts=record.get('attempts',1)+1)
        self._save_measurement_change(task if task == 'hall' else None)
        return folder

    def _archive_category(self, folder):
        """Keep the previous fixed-name category before a brand-new run."""
        folder = Path(folder)
        if not folder.is_dir():
            return
        if not any(folder.iterdir()):
            folder.rmdir()
            return
        target = self.folder/SUMMARY_DIR/'历史'/f"{folder.name}_{datetime.now().strftime('%Y%m%d_%H%M%S_%f')}"
        target.parent.mkdir(parents=True, exist_ok=True)
        try:
            folder.replace(target)
        except OSError as exc:
            raise ValueError(f"无法归档上一轮“{folder.name}”（文件可能被 Excel/看图软件占用，请关闭后重试）：{exc}") from exc
        return target

    def set_origin(self,reference_mm,axis_sign,motion_origin=None):
        self._preserve_legacy_context()
        if self.data.get('origin') != dict(reference_mm=reference_mm,axis_sign=axis_sign):
            self.data.pop('origin_motion', None)
        self.data['origin']=dict(reference_mm=reference_mm,axis_sign=axis_sign)
        if motion_origin is not None:self.data['origin_motion']=motion_origin
        self.save()

    def start(self, task):
        if self.layout == 2:
            if task not in CATEGORY:
                raise ValueError('未知测量项目')
            previous = self.data['measurements'].get(task, {})
            history = self.data.get('measurement_history', [])
            if not isinstance(history, list):
                raise ValueError('历史记录索引无效，请先检查工件记录')
            # Keep the old task's own identity, not the newly selected recipe.
            # Store the index in the workpiece record so archived bytes stay intact.
            archived_context = dict(task=task, record=copy.deepcopy(previous),
                recipe=self.recipe_for(task), origin=self.origin_for(task),
                simulated=bool(self.data.get('simulated'))) if previous else None
            folder = self.folder/CATEGORY[task]
            # Fixed names mean a new run replaces the category; keep the previous
            # attempt under 重要数据汇总/历史 instead of deleting it.
            for name in category_names(task):
                archived = self._archive_category(self.folder/name)
                if archived is not None and archived_context is not None and previous.get('folder') == name:
                    archived_context['folder'] = str(archived.relative_to(self.folder))
                    self.data.setdefault('measurement_history', []).append(archived_context)
            if task == 'hall':
                # Force and Hall are one experiment, exported into two folders.
                # Remove the old force tables from the active report immediately.
                self._archive_category(self.folder/FORCE_DIR)
            folder.mkdir(parents=True, exist_ok=True)
            self.data['measurements'][task] = dict(
                state='running', title={**LEGACY_TASKS,**TASKS}[task], folder=CATEGORY[task],
                started=datetime.now().isoformat(timespec='seconds'),
                attempts=int(previous.get('attempts', 0))+1, **self._capture_context())
            self._save_measurement_change(task if task == 'hall' else None)
            return folder
        folder = self.folder/(task+'_'+datetime.now().strftime('%H%M%S_%f'))
        folder.mkdir()
        self.data['measurements'][task] = dict(state='running', title={**LEGACY_TASKS,**TASKS}[task], folder=folder.name,
                                              started=datetime.now().isoformat(timespec='seconds'), **self._capture_context())
        self._save_measurement_change(task if task == 'hall' else None)
        return folder

    def refresh_vector_compensation(self):
        from prod_vector_reprocess import refresh_vector_compensation
        return refresh_vector_compensation(self)

    def _save_measurement_change(self, task):
        try:
            if task in ('hall', 'elec_alignment'):
                self.refresh_vector_compensation()
        finally:
            # A failed/locked derived export must not lose the new acquisition
            # state or the archive identity. A refreshed load retries publication.
            self.save()

    def complete(self, job):
        record = self.data['measurements'][job.task]
        record.update(state=job.state, error=job.error, finished=datetime.now().isoformat(timespec='seconds'),
                      result=job.result, quality_valid=bool(job.result and job.result.get('quality_valid', False)))
        self._save_measurement_change(job.task)
        if job.task == 'elec_alignment':
            job.result = record['result']

    def save(self):
        save_json(self.folder/'工件记录.json', self.data)
        self.write_html()
        pointer='上次模拟工件.json' if self.data.get('simulated') else '上次工件.json'
        save_json(self.folder.parent/pointer,dict(folder=self.folder.name))

    def report_path(self):
        return (self.folder/SUMMARY_DIR/'测试报告.html') if self.layout == 2 else (self.folder/'测试报告.html')

    def write_html(self, output=None):
        """An explicit output exports a standalone HTML from the saved record, read-only."""
        if output is not None:
            output = Path(output)
            output.parent.mkdir(parents=True, exist_ok=True)
        if self.layout == 2:
            return self._write_html_v2(output)
        return self._write_html_v1(output)

    def _phase_pwm_report(self):
        record = self.data['measurements'].get('phase_hall', {})
        if record.get('state') != 'completed' or not record.get('folder'):
            return {}, ''
        fits, section = pwm_current_report(self.folder/record['folder']/'points.csv')
        if not section and is_ccr_scan_result(record.get('result') or {}):
            section = '<p>本轮缺少已确认的 PWM 回读与相电流测点，无法生成 PWM—电流拟合。</p>'
        return fits, section

    def _write_html_v1(self, output=None):
        info = self.data
        hall = info['measurements'].get('hall') or {}
        combined_hall = hall.get('state') == 'completed' and 'force' in (hall.get('result') or {})
        assessment = None
        assets = _ReportAssets(self.folder)
        parts = ['<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>生产测试记录</title>',
                 FORCE_REPORT_META, CURVE_VIEWER_META,
                 '<style>body{font:16px Microsoft YaHei,sans-serif;color:#24344b;background:#f1f5f9;margin:40px auto;max-width:1100px;padding:20px}section{background:white;padding:24px;margin:18px 0;border-radius:10px}table{border-collapse:collapse;width:100%}td,th{text-align:left;border-bottom:1px solid #ddd;padding:10px}img{max-width:100%}.muted{color:#65758b}h1{margin-bottom:4px}</style>',
                 '<h1>'+('【模拟数据】' if info['simulated'] else '')+'工件 '+escape(info['serial'])+'</h1>',
                 '<p class="muted">'+escape(info['recipe']['motor_size'])+' · Motor '+str(info['recipe']['motor_id'])+
                 ' · 行程 0～'+str(info['recipe']['end_mm'])+' mm · '+escape(info.get('created',''))+'</p>',
                 '<p>力与霍尔位置标定共用往返采集。各实验的测量方法与结果见下表。</p>',
                 _REPORT_SHARING_NOTE]
        for task, title in _report_tasks(info['measurements']):
            record = info['measurements'].get(task, {})
            state = record.get('state', 'not_started')
            if task=='hall' and record.get('result') and 'force' not in record['result']:
                title='霍尔六参数（历史单项记录）'
            label = {'not_started':'未测','running':'测量中','completed':'测量完成','failed':'失败','stopped':'已停止'}.get(state,state)
            if state == 'completed' and task == 'elec_alignment' and ((record.get('result') or {}).get('force_compensation') or {}).get('state') == 'pending':
                label = quality_caption(task, record)
            elif state == 'completed' and task == 'phase_hall':
                label = '测量完成 · '+quality_caption(task, record)
            elif state == 'completed' and not record.get('quality_valid'):
                label = '测量完成 · 采集数据需复核' if task == 'hall' else '数据需复核'
            parts.append('<section><h2>'+escape(title)+' · '+escape(label)+'</h2>')
            if record:
                parts.append('<p>本项采集参数：'+escape(recipe_caption(self.recipe_for(task)))+'</p>')
            result = record.get('result') or {}
            if state == 'completed' and ((task == 'force' and not combined_hall) or (task == 'hall' and combined_hall)):
                source = {'force': result} if task == 'force' else result
                assessment = saved_force_assessment(self.folder/record['folder'], self.recipe_for(task), source)
                parts.append(force_acceptance_html(assessment))
            if result.get('summary'):
                parts.append('<p>'+escape(result['summary']).replace('\n','<br>')+'</p>')
            if record.get('error'):
                parts.append('<p>'+escape(record['error'])+'</p>')
            for note in result.get('notes', []):
                parts.append('<p class="muted">'+escape(_report_note(task, note))+'</p>')
            relative = record.get('folder')
            if relative and _is_vector_result(result):
                parts.append(_vector_section(assets, relative, result))
            elif relative:
                parts.append(_overview_image(assets, relative+'/测量曲线.svg', task, result, info['simulated']))
                link = assets.link(relative+'/结果.json', '结果 JSON')
                parts.append('<p>'+((link+' · ') if link else '')+'原始记录：'+escape(relative)+'</p>')
            if task == 'phase_hall':
                parts.append(self._phase_pwm_report()[1])
            if task == 'hall' and result.get('firmware_coefficients'):
                parts.append(hall_parameter_reference_html(result))
                parts.append('<table><tr><th>参数</th><th>数值</th></tr>')
                for key, value in result['firmware_coefficients'].items():
                    parts.append('<tr><td>'+escape(key)+'</td><td>'+format(value,'.12g')+'</td></tr>')
                parts.append('</table>')
            parts.append('</section>')
        _save_report(output or self.report_path(), parts)
        return assessment

    def _write_html_v2(self, output=None):
        info = self.data
        summary_dir = self.folder/SUMMARY_DIR
        if output is None:
            summary_dir.mkdir(parents=True, exist_ok=True)
        hall_record = info['measurements'].get('hall') or {}
        hall_name = hall_record.get('folder') or CATEGORY['hall']
        hall_folder = self.folder/hall_name
        hall_result = hall_record.get('result') or {}
        hall_completed = hall_record.get('state') == 'completed'
        dynamic_hall = hall_completed and _has_dynamic_force(hall_result, hall_folder)
        comparison_runs = []
        force_assessment = None
        if hall_completed:
            hall_recipe = self.recipe_for('hall')
            if dynamic_hall:
                comparison_runs = speed_comparison.collect_runs(self.folder, hall_recipe, info['simulated'], data=info)
            force_assessment = saved_force_assessment(self.folder/hall_record['folder'], hall_recipe, hall_result)
        measurements = {}
        for task in CATEGORY:
            if task == 'thrust' and task not in info['measurements']:
                continue
            record = info['measurements'].get(task, {})
            result = record.get('result') or {}
            capture_recipe = self.recipe_for(task) if record else None
            measurements[task] = dict(state=record.get('state', 'not_started'), error=record.get('error', ''),
                                      quality_valid=bool(record.get('quality_valid')),
                                      summary=result.get('summary', ''),
                                      folder=record.get('folder', ''),
                                      recipe=capture_recipe,
                                      origin=self.origin_for(task) if record else None,
                                      parameters=important_parameters(task, result, capture_recipe))
        if force_assessment is not None:
            measurements['hall']['parameters']['force_acceptance'] = force_assessment
        pwm_fits, pwm_section = self._phase_pwm_report()
        if pwm_fits:
            measurements['phase_hall']['parameters']['pwm_current_fits'] = pwm_fits
        summary = dict(serial=info.get('serial'), recipe=info.get('recipe'), simulated=info.get('simulated'),
                       origin=info.get('origin'), created=info.get('created'),
                       updated=datetime.now().isoformat(timespec='seconds'), measurements=measurements)
        assets = _ReportAssets(self.folder)
        if output is None:
            save_json(summary_dir/'汇总.json', summary)
        else:
            assets.embed_summary(summary)
        link = assets.link
        image = assets.image

        run_token = hall_report_run_token(hall_record) if dynamic_hall else ''
        parts = ['<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>电机测试记录</title>',
                 FORCE_REPORT_META, CURVE_VIEWER_META,
                 '<meta name="hall-time-compensation-run" content="'+escape(run_token, quote=True)+'">',
                 '<style>body{font:16px Microsoft YaHei,sans-serif;color:#24344b;background:#f1f5f9;margin:40px auto;max-width:1100px;padding:20px}section{background:white;padding:24px;margin:18px 0;border-radius:10px}table{border-collapse:collapse;width:100%}td,th{text-align:left;border-bottom:1px solid #ddd;padding:8px}img{max-width:100%}.muted{color:#65758b}h1{margin-bottom:4px}a{color:#126bb0;margin-right:14px}</style>',
                 '<h1>'+('【模拟数据】' if info.get('simulated') else '')+'电机编号 '+escape(str(info.get('serial')))+'</h1>',
                 '<p class="muted">当前工件设置：'+escape(info['recipe']['motor_size'])+' · Motor '+str(info['recipe']['motor_id'])+
                 ' · 行程 0～'+str(info['recipe']['end_mm'])+' mm · 最近更新 '+escape(summary['updated'])+'</p>',
                 '<p>本报告列示最近一次测量。上一次测量保存在“'+SUMMARY_DIR+'/历史”。'
                 '实验 1 的力学判定使用采集时的电机规格和对应行程区间。</p>',
                  _REPORT_SHARING_NOTE,
                  '<p>'+link(SUMMARY_DIR+'/汇总.json','汇总 JSON')+link(f'{hall_name}/结果.json','齿槽力、摩擦力与霍尔位置标定结果')+
                  link('电角度标定/结果.json','电角度与推力系数结果')+
                  (link('推力系数/结果.json','历史独立推力实验') if 'thrust' in info['measurements'] else '')+
                  link('电流影响霍尔/结果.json','电流—霍尔原始结果')+'</p>']

        labels = {'not_started':'未测','running':'测量中','completed':'测量完成','failed':'失败','stopped':'已停止'}
        for task, title in _report_tasks(info['measurements']):
            if task == 'force':
                continue  # Force is already displayed with Hall in this record layout.
            record = info['measurements'].get(task, {})
            state = record.get('state', 'not_started')
            label = labels.get(state, state)
            if state == 'completed' and task == 'elec_alignment' and ((record.get('result') or {}).get('force_compensation') or {}).get('state') == 'pending':
                label = quality_caption(task, record)
            elif state == 'completed' and task == 'phase_hall':
                label = '测量完成 · '+quality_caption(task, record)
            elif state == 'completed' and not record.get('quality_valid'):
                label = '测量完成 · 采集数据需复核' if task == 'hall' else '数据需复核'
            result = record.get('result') or {}
            completed_dynamic = task == 'hall' and dynamic_hall
            if completed_dynamic and not result.get('recipe'):
                result = dict(result, recipe=self.recipe_for(task))
            parts.append('<section><h2>'+escape(title)+' · '+escape(label)+'</h2>')
            if record:
                parts.append('<p>本项采集参数：'+escape(recipe_caption(self.recipe_for(task)))+'</p>')
            if task == 'hall' and force_assessment is not None:
                parts.append(force_acceptance_html(force_assessment))
            if completed_dynamic:
                parts.append(_report_force_alignment(self.folder, hall_recipe, info['simulated'], info, runs=comparison_runs))
            if result.get('summary'):
                text = escape(result['summary']).replace('\n','<br>')
                parts.append(('<p data-force-original>原始测量汇总：<br>' if completed_dynamic else '<p>')+text+'</p>')
            if record.get('error'):
                parts.append('<p>'+escape(record['error'])+'</p>')
            for note in result.get('notes', []):
                raw_note = ' data-force-original' if completed_dynamic and note.startswith('力测量：') else ''
                parts.append('<p class="muted"'+raw_note+'>'+escape(_report_note(task, note))+'</p>')
            if task == 'hall':
                hall_recipe = self.recipe_for(task)
                hall_origin = self.origin_for(task)
                position_runs = None
                if completed_dynamic:
                    from prod_hall_speed_errors import position_error_runs
                    position_runs = position_error_runs(hall_folder, result, comparison_runs) or None
                    if output is None:
                        try:
                            _upgrade_hall_speed_plot(hall_folder, result, info['simulated'], comparison_runs, position_runs)
                        except (OSError, ValueError, KeyError, TypeError, ImportError, RuntimeError) as exc:
                            parts.append('<p class="muted">多速度测量曲线更新失败：'+escape(str(exc))+'</p>')
                from prod_calibration import hall_table_filename
                table_name = hall_table_filename(result)
                table_label = ('上位机双通道霍尔位置表' if result.get('host_adc_path') else
                               '0.1 mm 位置补偿表' if result.get('position_lut') else '六参数表')
                parts.append('<p>'+link(f'{hall_name}/{table_name}', table_label)+
                             link(f'{hall_name}/位置误差.csv','标定档位置误差表' if position_runs else '位置误差表')+
                             link(f'{hall_name}/霍尔ADC重要参数.csv','ADC重要参数')+
                             ('' if completed_dynamic else link(f'{hall_name}/测量曲线.png','霍尔位置误差曲线'))+
                             link(f'{hall_name}/结果.json','结果 JSON')+'</p>')
                if completed_dynamic:
                    parts.append('<div data-force-original>')
                    overview = f'{hall_name}/测量曲线.png'
                    model = _overview_model(assets, overview, task, result, info.get('simulated'),
                                            comparison_runs=comparison_runs or None, position_runs=position_runs)
                    parts.append(link(overview, '下载采集时的测量总图', model))
                parts.append('<p>'+link(FORCE_DIR+'/摩擦力数据.csv','摩擦力数据')+
                             link(FORCE_DIR+'/齿槽力数据.csv','齿槽力数据')+
                             link(FORCE_DIR+'/齿槽力_摩擦力.csv','合力汇总')+'</p>')
                if completed_dynamic and result.get('speed_sweep'):
                    sweep = result['speed_sweep']
                    parts.append('<h3>三档往返测力结果（采集时）</h3><table><tr><th>设定 / 指令速度（mm/s）</th>'
                                 '<th>去程 / 回程有效力点</th><th>有效配对</th><th>齿槽力峰峰值（N）</th>'
                                 '<th>平均动摩擦力幅值（N）</th></tr>')
                    for r in sweep['runs']:
                        parts.append(f"<tr><td>{r['requested_mm_s']:g} / {r['actual_mm_s']:g}</td>"
                                     f"<td>{r['outbound']} / {r['return_points']}</td><td>{r['valid_pairs']}</td>"
                                     f"<td>{r['cogging_peak_to_peak_N']:.4f}</td><td>{r['friction_mean_abs_N']:.4f}</td></tr>")
                    parts.append('</table>')
                if not completed_dynamic:
                    parts.append(_overview_image(assets, f'{hall_name}/测量曲线.png', task, result, info.get('simulated')))
                if (result.get('force') or {}).get('alignment'):
                    parts.append('<h3>去回程力水平对齐</h3><p>'+escape(force_alignment_caption(result['force']))+'</p>')
                    parts.append('<p>'+link(f'{hall_name}/力曲线水平对齐.json','水平对齐记录')+
                                 link(f'{hall_name}/齿槽力_摩擦力_未对齐.csv','未对齐计算结果')+
                                 link(f'{hall_name}/齿槽力_摩擦力_对齐后.csv','对齐后计算结果')+'</p>')
                    comparison = f'{hall_name}/去回程力_水平对齐对比.png'
                    if (self.folder/comparison).is_file():
                        try:
                            model = write_force_alignment(None, result['force'], info.get('simulated'),
                                                          speed_mm_s=speed_comparison.hall_result_speed(result), model_only=True)
                        except (ImportError, TypeError, ValueError, KeyError):
                            model = None
                        parts.append(image(comparison, model))
                if completed_dynamic:
                    parts.append('<p class="muted">同色表示同一速度，红线为 0 N。去程和齿槽力用实线，回程和动摩擦力用虚线。'
                                 '去回程曲线使用原始磁栅位置和本轮置零后的单次力值。</p>')
                    for path, title, table in (
                        (speed_comparison.ROUNDTRIP_RELATIVE_PNG, '不同速度的去程力与回程力对比图', '去回程力速度对比数据'),
                        (speed_comparison.RELATIVE_PNG, '不同速度的齿槽力与摩擦力对比图', '齿槽力与摩擦力速度对比数据'),
                    ):
                        if speed_comparison.report_image_matches(self.folder, hall_recipe, hall_origin,
                                                                 info['simulated'], relative_png=path, refresh_plot=output is None):
                            model = speed_comparison.saved_plot_model(self.folder/path)
                            parts.append('<p>'+link(path, title, model)+link(str(Path(path).with_suffix('.csv')), table)+'</p>')
                    for note in speed_comparison.roundtrip_report_notes(self.folder, hall_recipe, hall_origin, info['simulated']):
                        parts.append('<p class="muted">'+escape(str(note))+'</p>')
                    parts.append('</div>')
                    if result.get('speed_sweep'):
                        parts.append(f"<p>霍尔位置补偿来源：设定 1 mm/s（实际指令 {sweep['hall_actual_speed_mm_s']:g} mm/s）。</p>")
                    else:
                        current_run = next((run for run in comparison_runs if run.get('source') == hall_name), None)
                        if current_run:
                            parts.append(f"<p>本轮测力速度：设定 {current_run['requested_mm_s']:g} mm/s，"
                                         f"实际指令 {current_run['actual_mm_s']:g} mm/s。</p>")
                    if position_runs or result.get('series'):
                        parts.append(_hall_position_image(result, position_runs=position_runs))
                parts.append(hall_adc_parameter_html(result, raw_force_details=completed_dynamic))
                if result.get('host_adc_path'):
                    parts.append('<p>本件用去程建立双通道 Sin/Cos 位置表，回程独立验证。该表供上位机使用。</p>')
                if result.get('position_lut'):
                    table = result['position_lut']
                    parts.append(f"<p>板端零角 {table['zero_rad']:.8g} rad，0.1 mm 间距，共 {len(table['offset_um'])} 个位置节点。去程按磁栅减原始霍尔位置制表，回程独立验证。</p>")
                if result.get('firmware_coefficients'):
                    parts.append(hall_parameter_reference_html(result))
                    parts.append('<table><tr><th>参数</th><th>数值</th></tr>')
                    for key, value in result['firmware_coefficients'].items():
                        parts.append('<tr><td>'+escape(key)+'</td><td>'+format(value,'.12g')+'</td></tr>')
                    parts.append('</table>')
            elif task == 'thrust':
                thrust_summary_file = ('推力系数/八位置推力系数.csv'
                                       if (self.folder/'推力系数/八位置推力系数.csv').is_file()
                                       else '推力系数/三位置推力系数.csv')
                thrust_levels_file = ('推力系数/八位置电流档位.csv'
                                      if (self.folder/'推力系数/八位置电流档位.csv').is_file()
                                      else '推力系数/三位置电流档位.csv')
                thrust_label = '八位置' if '八位置' in thrust_summary_file else '历史三位置'
                parts.append('<p>'+link(thrust_summary_file,thrust_label+'推力系数')+
                             link(thrust_levels_file,thrust_label+'电流档位')+
                             link('推力系数/结果.json','结果 JSON')+'</p>')
                result_positions = result.get('positions') if isinstance(result.get('positions'), list) else []
                position_count = len(result_positions) or THRUST_POSITION_COUNT
                for index in range(1, position_count + 1):
                    base = f'推力系数/位置{index}'
                    curve = base+'/曲线.png'
                    model = None
                    if (self.folder/curve).is_file():
                        try:
                            record_file = self.folder/base/'结果.json'
                            position = (json.loads(record_file.read_text(encoding='utf-8-sig')) if record_file.is_file()
                                        else result_positions[index-1])
                            model = _plot_thrust_position(position, index)
                        except (ImportError, IndexError, KeyError, OSError, TypeError, ValueError):
                            pass  # Older captures may only have the picture.
                    parts.append('<p><b>位置'+str(index)+'</b>　'+
                                 link(base+'/推力系数.csv','推力系数')+
                                 link(base+'/电流档位.csv','电流档位')+
                                 link(curve, '曲线', model)+'</p>')
                parts.append(_overview_image(assets, '推力系数/测量曲线.png', task, result, info.get('simulated')))
            elif task == 'phase_hall':
                parts.append('<p>'+link('电流影响霍尔/points.csv','逐点数据')+
                             link('电流影响霍尔/linear_fits.csv','线性拟合')+
                             (link('电流影响霍尔/linear_fits.json','全测点拟合参数') if is_ccr_scan_result(result)
                              else link('电流影响霍尔/九点法拟合.csv','九点法拟合'))+
                             link('电流影响霍尔/结果.json','结果 JSON')+
                             link('电流影响霍尔/current_vs_hall_all.png','主耦合/交叉项四图')+
                             link('电流影响霍尔/position_001/current_vs_hall.png','位置1电流—霍尔曲线')+'</p>')
                parts.append(pwm_section)
                parts.append('<p>主耦合：A相→Hall Sin、B相→Hall Cos；交叉项：A相→Hall Cos、B相→Hall Sin。</p>')
                phase_models = current_hall_plot_models(self.folder/'电流影响霍尔')
                parts.append(image('电流影响霍尔/current_vs_hall_all.png', phase_models.get('all')))
                parts.append(image('电流影响霍尔/position_001/current_vs_hall.png', phase_models.get('first')))
                # CCR scan parameters remain in exported files; omit the long inline table.
                if not is_ccr_scan_result(result):
                    parts.append(nine_point_html(result))
            elif _is_vector_result(result):
                parts.append(_vector_section(assets, record['folder'], result))
            elif result or record.get('latest_round'):
                latest = record.get('latest_round', '')
                base = '电角度标定'
                if latest and Path(latest).name == latest and latest.startswith('轮次_'):
                    base += '/' + latest
                is_scale = result.get('calibration_schema') == 'scale_electrical_alignment_v1'
                plot_name = '电角度标定_磁栅.png' if is_scale else '电角度标定_修正前.png'
                parts.append('<p>'+link(base+'/结果.json','本轮结果 JSON')+
                             link(base+'/points.csv','本轮有效测点')+
                             link(base+'/'+plot_name,'本轮拟合图')+'</p>')
                if is_scale:
                    parts.append('<p>磁栅相对位置 x = 原始读数 − 本轮零点（mm）；y 为两次吸附的实测电流矢量角均值（°）。'
                                 '拟合结果和弧度换算公式见 '+link(base+'/fit.json','磁栅电角度拟合参数')+'。'
                                 '霍尔 ADC 仅作原始记录；残差不等于绝对电角度精度，实际全行程未经独立验证。</p>')
                else:
                    parts.append('<p>每轮独立保存；准备点动和失败尝试不参与本轮拟合。'
                             '横轴为累计励磁指令角，相对起点角另存于 CSV；起点不要求是电角度0°。'
                             '霍尔角按采集顺序展开，残差相对于线性拟合；不代表独立位置精度或实际全行程验证。</p>')
                from prod_elec_alignment import export_raw_alignment_plot
                from prod_scale_alignment import export_scale_alignment_plot
                if (self.folder/base/plot_name).is_file():
                    plotter = export_scale_alignment_plot if is_scale else export_raw_alignment_plot
                    parts.append(image(base+'/'+plot_name, _alignment_plot_model(self.folder/base, plotter)))
                if is_scale:
                    paired_base=base+'/电角度标定_往返均值拟合'
                    if (self.folder/(paired_base+'.png')).is_file():
                        parts.append('<h3>同相位往返均值拟合</h3><p>同一轮、同一PWM下，首次去程与回程按累计励磁相位配对；'
                                     '磁栅位置和实测连续角度分别取往返均值。未配对或无效点不参与拟合，不固定剔除角度。</p>')
                        from prod_alignment_roundtrip import export_roundtrip_plot
                        parts.append(image(paired_base+'.png', _alignment_plot_model(self.folder/base, export_roundtrip_plot)))
                        parts.append('<p>'+link(paired_base+'.csv','配对均值数据')+
                                     link(paired_base+'.json','往返拟合参数及排除原因')+
                                     link(paired_base+'.svg','矢量图 SVG')+'</p>')
            parts.append('</section>')
        _save_report(output or self.report_path(), parts)
        return force_assessment


def hall_parameter_reference_html(result):
    reference=result.get('parameter_reference',{})
    if reference.get('input')=='workpiece_relative_raw':
        return ('<p><b>工件坐标六参数</b>；输入为原始板端位置减去 '+
                format(reference['raw_offset_mm'],'.12g')+' mm；φ 为原始未取负霍尔角。'
                '板端旧零位参数另存，不可混用。</p>')
    return '<p><b>历史板端零位六参数</b>；需保持采集时的原始零位。</p>'


def _finite_values(values):
    result = []
    for value in values or ():
        try:
            value = float(value)
        except (TypeError, ValueError):
            continue
        if math.isfinite(value):
            result.append(value)
    return result


def hall_adc_parameter_summary(result):
    """Parameters represented by the raw-ADC figure in the Hall report."""
    adc = result.get('hall_adc') or {}
    profile = result.get('profile') or {}
    values = {}
    for channel, key in (('sin', 'sin_raw'), ('cos', 'cos_raw')):
        samples = _finite_values(adc.get(key))
        if samples:
            minimum, maximum = min(samples), max(samples)
            values[f'{channel}_dc_counts'] = (minimum + maximum) / 2.0
            values[f'{channel}_amplitude_counts'] = (maximum - minimum) / 2.0
        else:
            values[f'{channel}_dc_counts'] = None
            values[f'{channel}_amplitude_counts'] = None
        values[f'{channel}_parameter_dc_counts'] = profile.get(f'{channel}_offset')
        values[f'{channel}_parameter_amplitude_counts'] = profile.get(f'{channel}_amplitude')
    source = '图1连续采集单帧原始ADC' if result.get('acquisition_mode') == 'continuous_position_trigger' else '图1停稳窗口原始ADC'
    values['definition'] = source+'：直流分量=(最大+最小)/2，幅值=(最大−最小)/2；同时记录板端标定输入值'
    return values


def important_parameters(task, result, recipe=None):
    """Small, JSON-safe set displayed in 重要数据汇总."""
    result = result or {}
    if task == 'elec_alignment' and _is_vector_result(result):
        parameters = {key: result.get(key) for key in ('calibration_schema', 'fit', 'thrust_points', 'thrust_fit')}
        parameters['thrust_formula_version'] = result.get('thrust_formula_version', 1)
        if 'force_compensation' in result:
            parameters['force_compensation'] = result['force_compensation']
        return parameters
    if task == 'hall':
        values = dict(hall_adc=hall_adc_parameter_summary(result))
        if result.get('position_lut'): values['position_lut'] = result['position_lut']
        if result.get('host_adc_path'): values['host_adc_path'] = result['host_adc_path']
        if result.get('firmware_coefficients') is not None:
            values['firmware_coefficients'] = result['firmware_coefficients']
        if result.get('speed_sweep'):
            values['speed_sweep'] = result['speed_sweep']
        speed = speed_comparison.hall_result_speed(result, recipe, default=None) if result else None
        if speed is not None:
            values['requested_speed_mm_s'] = speed
        force = result.get('force') or {}
        for key in ('cogging_peak_to_peak_N', 'friction_mean_abs_N'):
            if key in force:
                values[key] = force[key]
        if force.get('alignment'):
            values['force_alignment'] = force['alignment']
        return values
    if task == 'phase_hall':
        if is_ccr_scan_result(result):
            return dict(measurement_mode='ccr_scan',
                        ccr_scan=(result.get('config') or {}).get('ccr_scan') or {},
                        fits=result.get('fits') or [])
        return dict(nine_point_fit=result.get('nine_point_fit') or {})
    return {}


def _fmt(value):
    try:
        value = float(value)
    except (TypeError, ValueError):
        return '—'
    return format(value, '.12g') if math.isfinite(value) else '—'


def hall_adc_parameter_html(result, *, raw_force_details=False):
    values = hall_adc_parameter_summary(result)
    rows = [
        ('Sin', values.get('sin_dc_counts'), values.get('sin_amplitude_counts'),
         values.get('sin_parameter_dc_counts'), values.get('sin_parameter_amplitude_counts')),
        ('Cos', values.get('cos_dc_counts'), values.get('cos_amplitude_counts'),
         values.get('cos_parameter_dc_counts'), values.get('cos_parameter_amplitude_counts')),
    ]
    html = ['<h3>图1原始 ADC 重要参数（counts）</h3>',
            '<table><tr><th>通道</th><th>图1直流分量</th><th>图1幅值（半峰峰值）</th>'
            '<th>标定输入直流分量</th><th>标定输入幅值</th></tr>']
    for channel, dc, amplitude, parameter_dc, parameter_amplitude in rows:
        html.append('<tr><td>'+channel+'</td><td>'+_fmt(dc)+'</td><td>'+_fmt(amplitude)+
                    '</td><td>'+_fmt(parameter_dc)+'</td><td>'+_fmt(parameter_amplitude)+'</td></tr>')
    html.append('</table><p class="muted">'+escape(values['definition'])+'</p>')
    force = result.get('force') or {}
    if force:
        if raw_force_details:
            html.append('<div data-force-original>')
        html.append('<p><b>力学重要参数：</b>齿槽力峰峰值 '+_fmt(force.get('cogging_peak_to_peak_N'))+
                    ' N；平均摩擦力幅值 '+_fmt(force.get('friction_mean_abs_N'))+' N</p>')
        if force.get('alignment'):
            html.append('<p>'+escape(force_alignment_caption(force))+'</p>')
        if raw_force_details:
            html.append('</div>')
    return ''.join(html)


def is_ccr_scan_result(result):
    return (result.get('measurement_mode') == 'ccr_scan'
            or bool((result.get('config') or {}).get('ccr_scan'))
            or (result.get('nine_point_fit') or {}).get('mode') == 'all_sampled_points')


def all_sampled_points_html(result):
    scan = (result.get('config') or {}).get('ccr_scan') or {}
    endpoint = ('扫至CCR差值±4199后回扫，电流边界以端点实测值为准'
                if scan.get('endpoint_mode') == 'pwm_limit'
                else '达到电流扫描边界或 PWM 上限后回扫')
    html = ['<h3>电流—霍尔全测点拟合（重要参数）</h3>',
            '<p class="muted">每 '+_fmt(scan.get('step_ccr', 500))+
            ' CCR 停稳采点；'+endpoint+'。按实测电流拟合全部正式扫描点，'
            '基线和末尾归零检查点不参与拟合；正扫、反扫分别拟合并提供合并结果。</p>',
            '<table><tr><th>位置</th><th>相别 / 霍尔</th><th>扫描方向</th><th>点数</th>'
            '<th>k / counts/A</th><th>截距 / counts</th><th>R²</th><th>残差 RMSE / counts</th></tr>']
    for fit in result.get('fits') or []:
        direction = {'combined':'合并', 'increase':'正扫', 'decrease':'反扫'}.get(fit.get('leg'), fit.get('leg', ''))
        channel = {'hall_sin':'Sin', 'hall_cos':'Cos'}.get(fit.get('channel'), fit.get('channel', ''))
        cells = (fit.get('position_index', ''), str(fit.get('phase', ''))+'相 / '+channel,
                 direction, fit.get('points', ''), _fmt(fit.get('k_counts_per_A')),
                 _fmt(fit.get('intercept_counts')), _fmt(fit.get('r_squared')),
                 _fmt(fit.get('rmse_counts')))
        html.append('<tr>'+''.join('<td>'+escape(str(value))+'</td>' for value in cells)+'</tr>')
    html.append('</table><p class="muted">拟合已生成不等于模型有效，须核对原始曲线与拟合残差。</p>')
    return ''.join(html)


def nine_point_html(result):
    if is_ccr_scan_result(result):
        return all_sampled_points_html(result)
    nine = result.get('nine_point_fit') or {}
    tables = nine.get('tables') or {}
    if not tables:
        return ''
    html = ['<h3>电流—霍尔九点法拟合（重要参数）</h3>',
            '<p class="muted">'+escape(str(nine.get('method', '')))+ '</p>']
    for phase, title in (('A', 'A相 → Hall Sin'), ('B', 'B相 → Hall Cos')):
        points = tables.get(phase) or []
        if not points:
            continue
        fit = (nine.get('fits') or {}).get(phase) or {}
        ccr_title='实际 CCR 均值参考' if nine.get('current_feedback') else '目标 CCR'
        target_header='<th>目标电流 / A</th>' if nine.get('current_feedback') else ''
        html.append('<h4>'+title+'</h4><table><tr><th>点号</th>'+target_header+'<th>'+ccr_title+'</th>'
                    '<th>拟合电流 / A</th><th>Hall 差值 / counts</th><th>来源</th></tr>')
        for point in points:
            target_cell='<td>'+_fmt(point.get('target_A'))+'</td>' if nine.get('current_feedback') else ''
            html.append('<tr><td>'+str(point.get('point', ''))+'</td>'+target_cell+'<td>'+_fmt(point.get('target_ccr'))+
                        '</td><td>'+_fmt(point.get('current_A'))+'</td><td>'+_fmt(point.get('delta_counts'))+
                        '</td><td>'+('实测' if point.get('measured') else '中点拟合')+'</td></tr>')
        html.append('</table><p>线性拟合：k='+_fmt(fit.get('k_counts_per_A'))+
                    ' counts/A；截距='+_fmt(fit.get('intercept_counts'))+
                    ' counts；R²='+_fmt(fit.get('r_squared'))+'</p>')
    return ''.join(html)


def recover_folded_hall(folder, result, recipe, simulated):
    """Reprocess an older completed scalar-fold failure from this workpiece's immutable samples."""
    if (result.get('hall_fitted') is not False or result.get('speed_sweep')
            or not any('回折' in note for note in result.get('notes', []))
            or result.get('recipe') != recipe or result.get('simulated') is not simulated):
        return result
    from prod_workflow import combined_result, _with_hall_force
    from prod_dynamic_sampling import read_analysis_force_rows
    from prod_sequence import result_ready
    from prod_hall_adc_path import TABLE_FILE
    from tempfile import TemporaryDirectory
    raw = Path(folder)/'原始数据'
    try:
        setup = json.loads((folder/'测试配置.json').read_text(encoding='utf-8-sig'))
        meta = json.loads((raw/'config.json').read_text(encoding='utf-8-sig'))
        cfg = meta['config']
        if (setup['recipe'] != recipe or setup['simulated'] is not simulated
                or meta['simulated'] is not simulated or cfg['can_motor_id'] != recipe['motor_id']
                or cfg['start_mm'] != recipe['start_mm'] or cfg['end_mm'] != recipe['end_mm']):
            return result
        rows = read_analysis_force_rows(raw/'force_points.csv')
        fresh = combined_result(raw, recipe['settings'], rows, cfg['planned_points']//2, cfg['arrival_mm'])
    except (OSError, ValueError, KeyError, TypeError, csv.Error):
        return result
    if not fresh.get('host_adc_path') or not fresh['sampling_coverage']['sufficient']:
        return result
    previous_force = result.get('force') or {}
    source_hash = (fresh['force'].get('alignment') or {}).get('input_sha256')
    if source_hash and (previous_force.get('alignment') or {}).get('input_sha256') == source_hash:
        # Preserve the original numeric rows and operator alignment when the capture matches.
        fresh = _with_hall_force(fresh, fresh['force'], previous_force, cfg['planned_points']//2, rows)
    fresh.update(force_zero=setup.get('force_zero'), recipe=recipe, simulated=simulated, task='hall')
    # Publish the result JSON last. An interrupted recovery is retried from the original raw files.
    with TemporaryDirectory(dir=folder) as temporary:
        stage = Path(temporary)
        export_measurement(stage, 'hall', fresh, recipe, simulated)
        ready, _ = result_ready('hall', fresh, stage)
        if not ready:
            return result
        for name in (TABLE_FILE, '位置误差.csv', '霍尔两路原始ADC.csv', '霍尔ADC重要参数.json',
                     '霍尔ADC重要参数.csv', '测量曲线.svg', '测量曲线.png', '结果.json'):
            (stage/name).replace(folder/name)
    return fresh


def export_measurement(folder, task, result, recipe, simulated):
    folder = Path(folder)
    if task=='hall' and result.get('firmware_coefficients'):
        from prod_calibration import reference_hall_result
        result=reference_hall_result(result)
    if task == 'hall' and result.get('hall_adc'):
        result['hall_adc_parameters'] = hall_adc_parameter_summary(result)
    layout = record_layout(folder)
    payload = dict(result, recipe=recipe, simulated=simulated, task=task)
    save_json(folder/'结果.json', payload)
    if task == 'hall' and result.get('hall_missing_points'):
        csv_rows(folder/'霍尔缺失测点.csv', result['hall_missing_points'])
    if task == 'hall' and result.get('position_lut'):
        table = result['position_lut']
        csv_rows(folder/'位置补偿表.csv', [dict(节点=i, 霍尔原始位置mm=(table['first_index']+i)/10,
            补偿量um=q, 对应磁栅位置mm=(table['first_index']+i)/10+q/1000, 去程实测帧数=n)
            for i,(q,n) in enumerate(zip(table['offset_um'], table['outbound_counts']))])
    if task == 'hall' and result.get('host_adc_path'):
        from prod_hall_adc_path import TABLE_FILE
        path = result['host_adc_path']
        csv_rows(folder/TABLE_FILE, [dict(磁栅位置mm=x, Sin原始counts=adc[0], Cos原始counts=adc[1], 去程实测帧数=n)
                for x, adc, n in zip(path['position_mm'], path['adc'], path['outbound_counts'])])
    if task == 'hall' and (result.get('position_lut') or result.get('host_adc_path')):
        s = result['series']
        csv_rows(folder/'位置误差.csv', [dict(方向=d, 霍尔帧序号=seq, 霍尔时标s=t, 原始霍尔mm=x,
            磁栅真值mm=y, 磁栅减霍尔mm=y-x, 修正后mm=z, 修正前误差mm=x-y, 修正后误差mm=z-y)
            for d,seq,t,x,y,z in zip(s['direction'],s['hall_seq'],s['hall_mono_s'],s['raw_mm'],s['position_mm'],s['corrected_mm'])])
    if task == 'hall' and result.get('firmware_coefficients'):
        offset=result['parameter_reference']['raw_offset_mm']
        csv_rows(folder/'六参数.csv', [dict(参数=k, 数值=v,输入坐标='工件相对原始位置',板端原始位置减去mm=offset,
                 相位='原始未取负霍尔角') for k,v in result['firmware_coefficients'].items()])
        if result.get('board_firmware_coefficients'):
            csv_rows(folder/'六参数_板端旧零位.csv',[dict(参数=k,数值=v,输入坐标='本次采集的板端原始位置',
                说明='仅对应本次采集板端零位，不能代入工件相对位置或其他回零状态') for k,v in result['board_firmware_coefficients'].items()])
        save_json(folder/'六参数输入定义.json',dict(parameter_reference=result['parameter_reference'],
            model=result['model'],firmware_input=result['firmware_input'],
            coefficients=result.get('coefficients'),firmware_coefficients=result['firmware_coefficients'],
            board_coefficients=result.get('board_coefficients'),board_firmware_coefficients=result.get('board_firmware_coefficients'),
            board_replay_max_difference_mm=result.get('board_replay_max_difference_mm')))
        s = result['series']
        absolute=s.get('raw_absolute_mm',s['raw_mm'])
        fitted=s.get('fit_mask',[True]*len(s['direction']))
        csv_rows(folder/'位置误差.csv', [dict(方向=d, 磁栅真值mm=x, 原始霍尔mm=r, 原始霍尔板端mm=a, 修正后mm=c,
                                            修正前误差mm=r-x, 修正后误差mm=c-x, 拟合采用=bool(use))
                 for d,x,r,a,c,use in zip(s['direction'],s['position_mm'],s['raw_mm'],absolute,s['corrected_mm'],fitted)])
        if result.get('coordinate_reference'):
            save_json(folder/'霍尔坐标基准.json',dict(result['coordinate_reference'],firmware_input=result.get('firmware_input','')))
    if task=='hall' and result.get('hall_adc'):
        adc=result['hall_adc']
        sin_key,cos_key=(('Sin原始counts','Cos原始counts') if result.get('acquisition_mode') == 'continuous_position_trigger'
                         else ('Sin原始均值counts','Cos原始均值counts'))
        csv_rows(folder/'霍尔两路原始ADC.csv',[{'方向':d,'工件位置mm':x,sin_key:s,cos_key:c}
                 for d,x,s,c in zip(adc['direction'],adc['position_mm'],adc['sin_raw'],adc['cos_raw'])])
        params = hall_adc_parameter_summary(result)
        save_json(folder/'霍尔ADC重要参数.json', params)
        csv_rows(folder/'霍尔ADC重要参数.csv', [
            dict(通道='Sin', 图1直流分量counts=params.get('sin_dc_counts'),
                 图1幅值counts=params.get('sin_amplitude_counts'),
                 标定输入直流分量counts=params.get('sin_parameter_dc_counts'),
                 标定输入幅值counts=params.get('sin_parameter_amplitude_counts')),
            dict(通道='Cos', 图1直流分量counts=params.get('cos_dc_counts'),
                 图1幅值counts=params.get('cos_amplitude_counts'),
                 标定输入直流分量counts=params.get('cos_parameter_dc_counts'),
                 标定输入幅值counts=params.get('cos_parameter_amplitude_counts'))])
    if task=='hall' and result.get('force'):
        pairs=result['force']['pairs']
        if result['force'].get('alignment'):
            write_force_alignment(folder, result['force'], simulated, speed_mm_s=speed_comparison.hall_result_speed(result, recipe))
        if layout == 2:
            write_force_split(folder.parent/FORCE_DIR, pairs)
        else:
            write_csv(folder/'齿槽力_摩擦力.csv',pairs,PAIR_FIELDS)
    if task == 'thrust':
        csv_rows(folder/'八位置推力系数.csv', [dict(位置=p['name'], 目标mm=p['target_mm'], 实测mm=p['position_mm'],
                 Kt_N每A=p['kt']['kt_N_per_A'], 截距N=p['kt']['intercept_N'], R2=p['kt']['r2'],
                 有效=p['kt']['valid'], 原因=p['kt']['reason']) for p in result['positions']])
        csv_rows(folder/'八位置电流档位.csv', [dict(位置=p['name'],目标mm=p['target_mm'],
                 设定电流A=row['iq_set_A'],实测电流A=row['iq_A'],力N=row['force_N'],
                  本档F0_N=row.get('baseline_force_N',''),本档推力差N=row.get('delta_force_N',''),
                  基线方式=row.get('baseline_method','历史共用基线'),
                 磁栅位置mm=row.get('position_mm',p['position_mm']),有效=row['valid'],
                 已跳过=row.get('skipped',False),原因=row.get('note',''),
                 偏差mm=row.get('deviation_mm',''),容差mm=row.get('tolerance_mm',''),
                 关闭确认=row.get('off_state',''))
                 for p in result['positions'] for row in p['levels']])
        if layout == 2:
            write_thrust_positions(folder, result['positions'])
    if task == 'phase_hall' and is_ccr_scan_result(result):
        save_json(folder/'全测点拟合.json', important_parameters(task, result))
    elif task == 'phase_hall' and result.get('nine_point_fit'):
        nine = result['nine_point_fit']
        save_json(folder/'九点法拟合.json', nine)
        rows = []
        for phase, points in (nine.get('tables') or {}).items():
            for point in points:
                row=dict(相别=phase, 点号=point.get('point'),
                                 拟合电流A=point.get('current_A'), Hall差值counts=point.get('delta_counts'),
                                 来源='实测' if point.get('measured') else '中点拟合')
                row['实际CCR均值参考' if nine.get('current_feedback') else '目标CCR']=point.get('target_ccr')
                if nine.get('current_feedback'):row['目标电流A']=point.get('target_A')
                rows.append(row)
        if rows:
            csv_rows(folder/'九点法拟合.csv', rows)
    try:
        comparison_runs = None
        position_runs = None
        if task == 'hall' and _has_dynamic_force(result, folder) and (folder.parent/'工件记录.json').is_file():
            from prod_hall_speed_errors import position_error_runs
            comparison_runs = speed_comparison.collect_runs(folder.parent, recipe, simulated, current=result)
            position_runs = position_error_runs(folder, result, comparison_runs) or None
        if result.get('speed_sweep'):
            from prod_force_sweep import SPEEDS
            if [r['requested_mm_s'] for r in comparison_runs or ()] != list(SPEEDS):
                raise ValueError('本轮三档的原始曲线或配对档案不全')
        plot_result(folder, task, dict(result, recipe=result.get('recipe') or recipe), simulated,
                    comparison_runs=comparison_runs, position_runs=position_runs)
        if comparison_runs:
            speed_comparison.export_comparison(folder, recipe, result, simulated, runs=comparison_runs)
    except Exception as exc:
        if result.get('speed_sweep'):
            raise RuntimeError('三档曲线未完整导出，继续时将重试导出：'+str(exc)) from exc
        result.setdefault('notes', []).append('数据已保存，图表生成失败：'+str(exc))
        save_json(folder/'结果.json', dict(result, recipe=recipe, simulated=simulated, task=task))


def force_alignment_caption(force):
    """Human-readable audit of horizontal shifts; force amplitudes stay measured."""
    alignment = force.get('alignment') or {}
    status = alignment.get('status')
    if status == 'applied':
        shift = float(alignment.get('shift_mm', 0.))
        forward = float(alignment.get('outbound_shift_mm', shift/2))
        backward = float(alignment.get('return_shift_mm', -shift/2))
        return f'力曲线已自动水平对齐：去程 {forward:+.3f} mm，回程 {backward:+.3f} mm；齿槽力与摩擦力按对齐后的共同位置计算'
    if status == 'measured_position':
        return '去回程按磁栅实测位置配对，水平平移量为 0 mm'
    if status == 'no_shift':
        return '力曲线水平对齐检查通过，无需平移；按共同位置计算齿槽力与摩擦力'
    if status == 'unreliable':
        return '力曲线自动水平对齐未通过：'+str(alignment.get('reason') or '未得到可靠位移')
    return ''


def write_force_alignment(folder, force, simulated=False, *, speed_mm_s=1., model_only=False):
    """Export raw and aligned derived tables separately; never edit acquisition CSVs."""
    alignment = force.get('alignment') or {}
    if not model_only:
        folder = Path(folder)
        folder.mkdir(parents=True, exist_ok=True)
        save_json(folder/'力曲线水平对齐.json', alignment)
        write_csv(folder/'齿槽力_摩擦力_未对齐.csv', force.get('raw_pairs', []), PAIR_FIELDS)
        aligned_pairs = [] if alignment.get('status') == 'unreliable' else force.get('pairs', [])
        write_csv(folder/'齿槽力_摩擦力_对齐后.csv', aligned_pairs, PAIR_FIELDS)
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','DejaVu Sans'], 'axes.unicode_minus':False})
    fig, axes = plt.subplots(2, 1, figsize=(10, 7), layout='constrained')
    color = speed_comparison.speed_palette(speed_mm_s).force
    try:
        for axis, key, title in ((axes[0], 'raw_pairs', '水平对齐前（原始去回程位置配对）'),
                                 (axes[1], 'pairs', '水平对齐后（用于计算齿槽力与摩擦力）')):
            rows = sorted((p for p in force.get(key, []) if p.get('status') == '已配对'),
                          key=lambda p:p['target_stroke_mm'])
            if key == 'pairs' and alignment.get('status') == 'measured_position':
                title = '按磁栅实测位置配对（用于计算齿槽力与摩擦力）'
            if key == 'pairs' and alignment.get('status') == 'unreliable':
                rows = []
                title = '未得到可靠对齐结果，保留原始记录'
            for field, label, style in (('forward_force_N','去程力','.-'),
                                        ('return_force_N','回程力','.--')):
                axis.plot([p['target_stroke_mm'] for p in rows], [p[field] for p in rows],
                          style, label=label, color=color, markersize=3)
            if not rows:
                axis.text(.5, .5, '没有可用的共同位置配对', transform=axis.transAxes, ha='center')
            axis.axhline(0., color='#d62728', linewidth=1.5, label='0 N 基准线')
            axis.set(title=title, xlabel='工件相对位置 / mm', ylabel='力 / N')
            axis.grid(True, alpha=.2)
            axis.legend()
        fig.suptitle(('【模拟数据】' if simulated else '')+'去回程力水平对齐对比\n'+force_alignment_caption(force), fontsize=10)
        if model_only:
            from prod_report_plot_data import figure_model
            return figure_model(fig)
        fig.canvas.draw()
        fig.savefig(folder/'去回程力_水平对齐对比.png', dpi=140)
        fig.savefig(folder/'去回程力_水平对齐对比.svg')
    finally:
        plt.close(fig)


def write_force_split(folder, pairs):
    """Human-facing split of the combined force table; fixed filenames, latest run."""
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    write_csv(folder/'齿槽力_摩擦力.csv', pairs, PAIR_FIELDS)
    fields = ('次数', '目标位置mm', '去程位置mm', '回程位置mm', '去程力N', '回程力N', '状态', '说明')
    rows = []
    for pair in pairs:
        rows.append(dict(zip(fields, (
            pair.get('cycle', ''), pair.get('target_stroke_mm', ''),
            pair.get('forward_position_mm', ''), pair.get('return_position_mm', ''),
            pair.get('forward_force_N', ''), pair.get('return_force_N', ''),
            pair.get('status', ''), pair.get('note', '')))))
    csv_rows(folder/'摩擦力数据.csv', [dict(row, 摩擦力N=pair.get('friction_force_N', ''))
                                      for row, pair in zip(rows, pairs)], list(fields)+['摩擦力N'])
    csv_rows(folder/'齿槽力数据.csv', [dict(row, 齿槽力N=pair.get('cogging_force_N', ''))
                                      for row, pair in zip(rows, pairs)], list(fields)+['齿槽力N'])


def write_thrust_positions(folder, positions):
    """One subfolder per thrust position, with fixed-name CSV/chart/JSON."""
    folder = Path(folder)
    for index, position in enumerate(positions, 1):
        target = folder/f'位置{index}'
        target.mkdir(parents=True, exist_ok=True)
        csv_rows(target/'推力系数.csv', [dict(位置=position['name'], 目标mm=position['target_mm'],
                 实测mm=position['position_mm'], Kt_N每A=position['kt']['kt_N_per_A'],
                 截距N=position['kt']['intercept_N'], R2=position['kt']['r2'],
                 有效=position['kt']['valid'], 原因=position['kt']['reason'])])
        csv_rows(target/'电流档位.csv', [dict(设定电流A=row['iq_set_A'], 实测电流A=row['iq_A'],
                 力N=row['force_N'], 本档F0_N=row.get('baseline_force_N',''),
                 本档推力差N=row.get('delta_force_N',''),基线方式=row.get('baseline_method','历史共用基线'),
                 磁栅位置mm=row.get('position_mm', position['position_mm']),
                 有效=row['valid'],已跳过=row.get('skipped',False),原因=row.get('note',''),
                 偏差mm=row.get('deviation_mm',''),容差mm=row.get('tolerance_mm',''),
                 关闭确认=row.get('off_state','')) for row in position['levels']])
        save_json(target/'结果.json', position)
        _plot_thrust_position(position, index, target/'曲线.png')


def _plot_thrust_position(position, index, target=None):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','DejaVu Sans'], 'axes.unicode_minus':False})
    levels = position['levels']
    measured = []
    for row in levels:
        if not row.get('valid'):
            continue
        try:
            iq,force = float(row.get('iq_A')),thrust_force_value(row)
        except (TypeError,ValueError):
            continue
        if math.isfinite(iq) and math.isfinite(force):
            measured.append((iq,force))
    x = [point[0] for point in measured]
    y = [point[1] for point in measured]
    fig, ax = plt.subplots(figsize=(7, 4), layout='constrained')
    try:
        if measured:
            ax.plot(x, y, 'o-', label=position['name']+'实测')
        else:
            ax.text(.5,.5,'尚无有效力—Iq 测量点',ha='center',va='center',transform=ax.transAxes)
        kt = position['kt']
        if thrust_fit_available(kt):
            label=position['name']+('拟合' if kt['valid'] else '拟合（需复核）')
            ax.plot(x, [kt['kt_N_per_A']*i+kt['intercept_N'] for i in x], '--', label=label)
        ax.set(xlabel='实测 Iq / A', ylabel=('推力差 F−F0 / N' if any(r.get('baseline_method')=='per_current' for r in levels) else '力 / N'), title='位置'+str(index)+' · '+position['name'])
        if thrust_fit_available(kt):
            ax.set_title(f"{position['name']} · Kt={kt['kt_N_per_A']:.4f} N/A · R²={kt['r2']:.4f}"+
                         (' · 需复核' if not kt['valid'] else ''))
        ax.grid(alpha=.25)
        if measured:ax.legend()
        if target is None:
            from prod_report_plot_data import figure_model
            return figure_model(fig)
        fig.savefig(target, dpi=140)
    finally:
        plt.close(fig)


def _draw_force_speed_axes(axes, runs):
    from matplotlib.transforms import offset_copy

    panels = (
        (_ROUNDTRIP_AXIS_ID, '不同速度的去程力与回程力对比（原始实测）', '磁栅实测工件相对位置 / mm',
         speed_comparison.roundtrip_line_series(runs), '缺少有效的去回程实测力数据'),
        (_COMPONENT_AXIS_ID, '不同速度的齿槽力与摩擦力对比（位置对齐）', '工件相对位置 / mm',
         speed_comparison.line_series(runs), '缺少有效的去回程配对数据'),
    )
    for ax, (axis_id, title, xlabel, series, empty) in zip(axes, panels):
        ax.set_gid(axis_id)
        ax.set(title=title, xlabel=xlabel, ylabel='力 / N')
        speed_comparison.draw_speed_series(ax, series)
        if not series:
            ax.text(.5, .65, empty, transform=ax.transAxes, ha='center')
        below_xlabel = offset_copy(ax.transAxes, fig=ax.figure, y=-34, units='points')
        ax.legend(loc='upper center', bbox_to_anchor=(.5, 0), bbox_transform=below_xlabel,
                  ncol=3, fontsize=8, borderaxespad=0)


def _hall_marker_indices(errors, stride, phase):
    """Stagger speed markers on actual samples, with a marker even on isolated segments."""
    indices, start = [], 0
    for stop in range(len(errors)+1):
        if stop < len(errors) and math.isfinite(errors[stop]):
            continue
        if start < stop:
            first = start+(phase-start) % stride
            if first >= stop:
                first = (start+stop-1)//2
            indices.extend(range(first, stop, stride))
        start = stop+1
    return indices


def _draw_hall_speed_errors(axes, runs, *, tag_speeds=False):
    from matplotlib.ticker import MultipleLocator
    from matplotlib.transforms import offset_copy

    for view, (direction, key, title) in zip(axes, (
            ('outbound', 'outbound', '去程位置误差（共用 1 mm/s 去程位置标定）'),
            ('return', 'return_validation', '回程独立验证（共用 1 mm/s 去程位置标定）'))):
        view.set_gid('hall-position-'+direction+'-by-speed')
        missing = []
        markers = ('o', 's', '^', 'D', 'v', 'P')
        stride = max(9, 3*len(runs))
        for index, run in enumerate(runs):
            series = run.get('series') or {}
            metrics = (run.get('metrics') or {}).get(key) or {}
            positions, before, after = [], [], []
            for d, x, raw, corrected, fitted, joined in zip(
                    series.get('direction', []), series.get('position_mm', []), series.get('raw_mm', []),
                    series.get('corrected_mm', []), series.get('fit_mask', []), series.get('joined', [])):
                if d != direction:
                    continue
                if positions and not joined:
                    positions.append(math.nan)
                    before.append(math.nan)
                    after.append(math.nan)
                positions.append(x)
                before.append(raw-x)
                after.append(corrected-x if fitted and corrected is not None else math.nan)
            if not positions:
                missing.append(run['label'])
                continue
            for errors, stage, name, style in ((before, 'before', '修正前', '--'), (after, 'after', '修正后', '-')):
                if not any(math.isfinite(value) for value in errors):
                    continue
                label = run['label']+' · '+name
                rmse = (metrics.get(stage) or {}).get('rmse_mm')
                if rmse is not None:
                    label += f'  {rmse:.4f}'
                line, = view.plot(positions, errors, color=run['color'], linestyle=style, linewidth=1.5,
                                  marker=markers[index % len(markers)], markersize=4.5, markeredgewidth=1.,
                                  markerfacecolor='white', markevery=_hall_marker_indices(errors, stride, 3*index), label=label)
                if tag_speeds:
                    line.set_gid(f"speed_{run['requested_mm_s']}_{direction}_{stage}")
        view.set(title=title, xlabel='磁栅真值 / mm', ylabel='位置误差 / mm')
        if missing and not tag_speeds:
            view.set_title(title+'\n缺少可用测点：'+'、'.join(missing), fontsize=10)
        handles, labels = view.get_legend_handles_labels()
        if handles:
            view.xaxis.set_major_locator(MultipleLocator(1))
            below = offset_copy(view.transAxes, fig=view.figure, y=-38, units='points')
            legend = view.legend(handles, labels, loc='upper center', bbox_to_anchor=(.5, 0), bbox_transform=below,
                                 ncol=3, fontsize=8, title='均方根误差 RMSE / mm', title_fontsize=8, borderaxespad=0)
            if tag_speeds:
                for line, symbol, text in zip(handles, legend.legend_handles, legend.get_texts()):
                    symbol.set_gid(line.get_gid()+'_key')
                    text.set_gid(line.get_gid()+'_label')
        else:
            view.text(.5, .55, '本程没有可绘制的位置误差数据', transform=view.transAxes, ha='center')
        view.axhline(0., color='#718091', linewidth=.75, zorder=0)
    limits = [view.get_ylim() for view in axes if view.get_legend() is not None]
    if limits:
        for view in axes:
            view.set_ylim(min(low for low, _ in limits), max(high for _, high in limits))


def _draw_hall_position_axes(axes, result, position_runs=None):
    if position_runs is not None:
        _draw_hall_speed_errors(axes, position_runs)
        return
    s = result.get('series') or {}
    directions = s.get('direction', [])
    fitted = s.get('fit_mask', [True] * len(directions))
    color = speed_comparison.speed_palette(speed_comparison.hall_result_speed(result)).force
    corrected_label = '修正后（局部拟合）' if result.get('hall_partial_fit') else '修正后'
    for view, (direction, label) in zip(axes, [('outbound', '去程制表' if result.get('position_lut') else '去程拟合'), ('return', '回程独立验证')]):
        rows = [(x, raw-x, corrected-x, use) for d, x, raw, corrected, use in zip(
            directions, s.get('position_mm', []), s.get('raw_mm', []), s.get('corrected_mm', []), fitted)
                if d == direction]
        view.plot([r[0] for r in rows], [r[1] for r in rows], '--', color=color, label='修正前')
        selected = [r for r in rows if r[3]]
        view.plot([r[0] for r in selected], [r[2] for r in selected], '-', color=color, label=corrected_label)
        view.set(title=label, xlabel='磁栅真值 / mm', ylabel='位置误差 / mm')
    if not s:
        axes[0].text(.5, .5, '霍尔未完成有效拟合，见原始数据及说明', ha='center', transform=axes[0].transAxes)


def _hall_position_image(result, position_runs=None):
    """Tag the measured curves and their RMSE labels for offline speed selection."""
    from io import BytesIO
    from matplotlib import rc_context
    from matplotlib.figure import Figure
    with rc_context({'font.sans-serif': ['Microsoft YaHei', 'SimHei', 'DejaVu Sans'],
                     'axes.unicode_minus': False, 'svg.fonttype': 'none'}):
        fig = Figure(figsize=(10, 6.8 if position_runs is not None else 4.8), layout='constrained')
        axes = fig.subplots(2, 1)
        if position_runs is None:
            _draw_hall_position_axes(axes, result)
        else:
            _draw_hall_speed_errors(axes, position_runs, tag_speeds=True)
        for view, key in zip(axes, ('outbound', 'return_validation')):
            view.grid(alpha=.25)
            if position_runs is not None:
                continue
            metrics = (result.get('metrics') or {}).get(key) or {}
            before = (metrics.get('before') or {}).get('rmse_mm')
            after = (metrics.get('after') or {}).get('rmse_mm')
            rmse = _finite_values((before, after))
            if len(rmse) == 2:
                view.set_title(f"{view.get_title()} · RMSE {rmse[0]:.4f} → {rmse[1]:.4f} mm")
            view.legend()
        buffer = BytesIO()
        fig.savefig(buffer, format='svg' if position_runs is not None else 'png', dpi=112)
        from prod_report_plot_data import figure_model, plot_binding
        attr, script = plot_binding(figure_model(fig), 'hall-position-plot')
    uri = base64.b64encode(buffer.getvalue()).decode('ascii')
    empty = '<p id="hall-position-empty" class="muted" hidden>所选速度没有可显示的霍尔位置误差数据。</p>'
    if position_runs is not None:
        notes = []
        for run in position_runs:
            messages = [run.get('reason'), run.get('note')]
            if not run.get('reason'):
                directions = set((run.get('series') or {}).get('direction', []))
                messages += [label+'缺少可用测点' for key, label in (('outbound','去程'),('return','回程')) if key not in directions]
            for note in filter(None, messages):
                notes.append(f'<p class="muted" data-position-note="{float(run["requested_mm_s"])}">'
                             +escape(run['label']+'：'+note)+'</p>')
        return ('<h3 id="hall-position-errors">不同速度的霍尔位置误差</h3><img id="hall-position-plot" '
                'alt="不同速度的霍尔位置误差（去程与回程）" style="width:100%;height:auto" '
                'src="data:image/svg+xml;base64,'+uri+'"'+attr+'>'+script+empty+''.join(notes))
    recorded_speed = speed_comparison.hall_result_speed(result, default=None)
    speed = escape(str(recorded_speed), quote=True) if recorded_speed is not None else 'unknown'
    return ('<h3 id="hall-position-errors">霍尔位置误差</h3><img id="hall-position-plot" data-position-speed="'+speed
            +'" alt="霍尔位置误差（去程拟合与回程独立验证）" src="data:image/png;base64,'+uri+'"'+attr+'>'+script+empty)


def _alignment_plot_model(base, plotter):
    from prod_calibration import read_csv
    file = base/'points.csv'
    if not file.is_file():
        return None
    try:
        rows = read_csv(file)
        for row in rows:
            for field in ('step', 'repeat', 'alignment_sequence_index'):
                if row.get(field):
                    row[field] = int(float(row[field]))
        return plotter(rows, None, model_only=True)
    except (ImportError, ValueError, TypeError, KeyError, OSError):
        # Some historical exports have a chart but no usable measurement rows.
        return None


def _overview_model(assets, relative, task, result, simulated, **series):
    if task in ('hall', 'thrust', 'force') and result and (assets.folder/relative).is_file():
        try:
            return plot_result(None, task, result, simulated, model_only=True, **series)
        except (ImportError, TypeError, KeyError, ValueError, IndexError):
            # Some historical records contain only the exported image and summary.
            pass
    return None


def _overview_image(assets, relative, task, result, simulated):
    return assets.image(relative, _overview_model(assets, relative, task, result, simulated))


def plot_result(folder, task, result, simulated=False, *, comparison_runs=None, position_runs=None, model_only=False):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    from tempfile import TemporaryDirectory
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','DejaVu Sans'], 'axes.unicode_minus':False})
    combined=task=='hall' and 'force' in result
    has_adc=task=='hall' and bool(result.get('hall_adc'))
    count=(2 if task=='thrust' else 4 if combined else 2 if task in ('force','hall') else 1)+int(has_adc)
    height = (12 if combined and has_adc else 10 if combined else
              10 if task == 'thrust' else 8 if has_adc else 6)
    speed_panels = combined and comparison_runs is not None
    width, ratios = 10, None
    if speed_panels:
        legend_rows = math.ceil((2*len(comparison_runs)+1)/3)
        width, height = 11, height + 1.8 + .45*legend_rows
        ratios = [1, 1, 1.45, 1.45] + ([1] if has_adc else [])
    if position_runs is not None and task == 'hall':
        height += 1.6
    fig, axes = plt.subplots(count, 1, figsize=(width, height), squeeze=False,
                            gridspec_kw={'height_ratios': ratios}, layout='constrained')
    ax = axes[0,0]
    if task == 'hall':
        palette = speed_comparison.speed_palette(speed_comparison.hall_result_speed(result))
        _draw_hall_position_axes(axes[:2, 0], result, position_runs)
        if speed_panels:
            _draw_force_speed_axes(axes[2:4, 0], comparison_runs)
        elif combined:
            pairs=[p for p in result['force']['pairs'] if p['status']=='已配对']
            x=[p['target_stroke_mm'] for p in pairs]
            alignment = result['force'].get('alignment') or {}
            if alignment:
                raw = [p for p in result['force'].get('raw_pairs', []) if p['status']=='已配对']
                axes[2,0].plot([p['target_stroke_mm'] for p in raw], [p['forward_force_N'] for p in raw],
                               '-', color=palette.force, label='原始去程力', alpha=.35)
                axes[2,0].plot([p['target_stroke_mm'] for p in raw], [p['return_force_N'] for p in raw],
                               '--', color=palette.force, label='原始回程力', alpha=.35)
                axes[2,0].set_title(force_alignment_caption(result['force']), fontsize=9, wrap=True)
            suffix = {'applied': '（对齐后）', 'no_shift': '（对齐后）',
                      'measured_position': '（磁栅位置配对）'}.get(alignment.get('status'), '')
            axes[2,0].plot(x,[p['forward_force_N'] for p in pairs], color=palette.force, label='去程力'+suffix)
            axes[2,0].plot(x,[p['return_force_N'] for p in pairs], '--', color=palette.force, label='回程力'+suffix)
            axes[3,0].plot(x,[p['cogging_force_N'] for p in pairs], color=palette.force, label='齿槽力')
            axes[3,0].plot(x,[p['friction_force_N'] for p in pairs], '--', color=palette.force,
                           label=('动摩擦力（有符号）' if result.get('acquisition_mode') == 'continuous_position_trigger' else '摩擦力（有符号）'))
            for view in axes[2:4,0]:
                view.set(xlabel='相对行程 / mm',ylabel='力 / N')
                view.axhline(0., color='#d62728', linewidth=1.5, label='0 N 基准线')
        if has_adc:
            adc=result['hall_adc'];view=axes[-1,0]
            for direction,label,style in [('outbound','去程','.-'),('return','回程', '.--')]:
                for key,channel,color in [('sin_raw','Sin',palette.sin),('cos_raw','Cos',palette.cos)]:
                    rows=[(x,y) for d,x,y in zip(adc['direction'],adc['position_mm'],adc[key]) if d==direction]
                    view.plot([p[0] for p in rows],[p[1] for p in rows],style,color=color,label=label+' '+channel)
            adc_title = ('两路霍尔原始 ADC（连续采集单帧）' if result.get('acquisition_mode') == 'continuous_position_trigger'
                         else '两路霍尔原始 ADC（停稳窗口均值）')
            view.set(title=adc_title,xlabel='工件相对位置 / mm',ylabel='原始 ADC / counts')
    elif task == 'force':
        color = speed_comparison.speed_palette(speed_comparison.hall_result_speed(result)).force
        pairs=[p for p in result['pairs'] if p['status']=='已配对']
        x=[p['target_stroke_mm'] for p in pairs]
        ax.plot(x,[p['forward_force_N'] for p in pairs], color=color, label='去程')
        ax.plot(x,[p['return_force_N'] for p in pairs], '--', color=color, label='回程')
        axes[1,0].plot(x,[p['cogging_force_N'] for p in pairs], color=color, label='齿槽力')
        axes[1,0].plot(x,[p['friction_force_N'] for p in pairs], '--', color=color, label='摩擦力（有符号）')
        for view in axes[:,0]:
            view.set(xlabel='相对行程 / mm',ylabel='力 / N')
            view.axhline(0., color='#d62728', linewidth=1.5, label='0 N 基准线')
    elif task == 'thrust':
        positions = []
        for p in result['positions']:
            kt = p.get('kt', {})
            try:
                position = float(p.get('position_mm', p.get('target_mm')))
                coefficient = float(kt.get('kt_N_per_A'))
            except (TypeError, ValueError):
                continue
            if math.isfinite(position) and math.isfinite(coefficient):
                positions.append((position, coefficient, p['name'], bool(kt.get('valid'))))
        positions.sort(key=lambda row: row[0])
        if positions:
            x = [row[0] for row in positions]
            y = [row[1] for row in positions]
            ax.plot(x, y, 'o-', label='推力系数 Kt')
            for px,py,name,_valid in positions:
                ax.annotate(name,(px,py),xytext=(0,7),textcoords='offset points',ha='center',fontsize=8)
            invalid = [(px, py) for px, py, _name, valid in positions if not valid]
            if invalid:
                ax.plot([row[0] for row in invalid], [row[1] for row in invalid],
                        'o', color='#dc8532', label='数据需复核')
        else:
            ax.text(.5, .5, '尚无有效推力系数拟合点', ha='center', va='center',
                    transform=ax.transAxes)
        ax.set(xlabel='位置 / mm', ylabel='推力系数 Kt / N/A',
               title='八位置推力系数曲线')
        force_ax = axes[1, 0]
        colors = ['#126bb0', '#dc8532', '#219478', '#9455aa',
                  '#c05a8f', '#8a6d3b', '#007f7f', '#6b5b95']
        has_force = False
        for index, p in enumerate(result['positions']):
            levels = p.get('levels', [])
            measured = []
            for row in levels:
                if not row.get('valid'):
                    continue
                try:
                    iq = float(row.get('iq_A'))
                    force = thrust_force_value(row)
                except (TypeError, ValueError):
                    continue
                if math.isfinite(iq) and math.isfinite(force):
                    measured.append((iq, force))
            if not measured:
                continue
            has_force = True
            color = colors[index % len(colors)]
            name = str(p.get('name') or f'位置{index + 1}')
            force_ax.plot([point[0] for point in measured],
                          [point[1] for point in measured], 'o-',
                          color=color, label=name + '实测')
            kt = p.get('kt', {})
            if thrust_fit_available(kt) and len(measured) >= 2:
                x_values = sorted({point[0] for point in measured})
                if len(x_values) >= 2:
                    force_ax.plot(
                        x_values,
                        [kt['kt_N_per_A'] * x + kt['intercept_N'] for x in x_values],
                        '--', color=color, linewidth=1,
                        label=name + ('拟合' if kt.get('valid') else '拟合（需复核）'))
        if not has_force:
            force_ax.text(.5, .5, '尚无有效力—Iq 测量点', ha='center', va='center',
                          transform=force_ax.transAxes)
        force_ax.set(xlabel='实测 Iq / A', ylabel=('推力差 F−F0 / N' if any(r.get('baseline_method')=='per_current' for p in result['positions'] for r in p.get('levels',[])) else '力 / N'),
                     title='各位置力—Iq 实测曲线')
    for view in axes[:,0]:
        view.grid(alpha=.25)
        if view.get_legend() is None and view.get_legend_handles_labels()[0]:
            view.legend()
    if task == 'thrust' and has_force:
        force_ax.legend(loc='upper center', bbox_to_anchor=(.5, -.16), ncol=4, fontsize=8)
    issue = ''
    if task == 'hall':
        from prod_dynamic_route import KEY, start_endpoint
        route_note = (' · 端点起测' if start_endpoint(result)=='end' else ' · 零点起测') if KEY in result else ''
        if result.get('sampling_coverage', {}).get('sufficient') is False:
            issue = ' · 采样数据不足，请重测'
        elif result.get('host_adc_path'):
            issue = ' · 上位机双通道位置标定'
        elif result.get('hall_missing_count'):
            issue = f" · 霍尔缺 {result['hall_missing_count']} 点，仅按真实有效点拟合"
        issue = route_note+issue
    fig.suptitle(('【模拟数据】' if simulated else '')+{**LEGACY_TASKS,**TASKS}[task]+issue)
    try:
        if model_only:
            from prod_report_plot_data import figure_model
            return figure_model(fig)
        fig.canvas.draw()
        folder = Path(folder)
        with TemporaryDirectory(dir=folder) as stage:
            svg, png = Path(stage)/'测量曲线.svg', Path(stage)/'测量曲线.png'
            fig.savefig(svg, metadata={'Description': _overview_plot_version(position_runs)} if speed_panels else None)
            fig.savefig(png, dpi=140)
            png.replace(folder/png.name)
            svg.replace(folder/svg.name)
    finally:
        plt.close(fig)
