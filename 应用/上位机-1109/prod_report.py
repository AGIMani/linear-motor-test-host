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
import prod_board_position as board
import prod_cos_lut as cos
from prod_motion_origin import within_zero_tolerance
from prod_force_acceptance import saved_force_assessment, force_acceptance_html
from prod_phase_pwm_report import current_hall_plot_models, pwm_current_report
from prod_fixed_angle import (FIGURE, FIXED_K_REFERENCE, KB_B_SWEEP_SCHEMA, KB_SWEEP_SCHEMA,
                              SCHEMA as FIXED, TRIALS, VECTOR_SCHEMAS)
from prod_position_lut import MISSING_PREFIX_NOTE, is_delta_table, is_direct_table, knot_raw_mm
from prod_recipes import TASKS, LEGACY_TASKS, THRUST_POSITION_COUNT, safe_name
from prod_analysis import write_csv, PAIR_FIELDS, thrust_force_value, thrust_fit_available, vector_thrust_formula_text


def save_json(file, value):
    file = Path(file)
    file.parent.mkdir(parents=True, exist_ok=True)
    temporary = file.with_suffix(file.suffix + '.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')
    temporary.replace(file)


def archive_category(folder):
    """Keep a full measurement attempt before creating its replacement."""
    folder = Path(folder)
    if not folder.is_dir():
        return
    if not any(folder.iterdir()):
        folder.rmdir()
        return
    target = folder.parent/SUMMARY_DIR/'历史'/f"{folder.name}_{datetime.now().strftime('%Y%m%d_%H%M%S_%f')}"
    target.parent.mkdir(parents=True, exist_ok=True)
    try:
        folder.rename(target)
    except OSError as exc:
        raise ValueError(f"无法归档上一轮“{folder.name}”（文件可能被 Excel/看图软件占用，请关闭后重试）：{exc}") from exc
    return target


def csv_rows(file, rows, fields=None):
    rows = list(rows)
    fields = fields or (list(rows[0]) if rows else [])
    with Path(file).open('w', encoding='utf-8-sig', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=fields, extrasaction='ignore')
        writer.writeheader(); writer.writerows(rows)


SUMMARY_DIR = '重要数据汇总'
FORCE_DIR = '齿槽力与摩擦力数据'
FORCE_REPORT_META = '<meta name="experiment-1-force-report" content="2">'
CURVE_VIEWER_META = '<meta name="report-curve-viewer" content="3">'
REPORT_LAYOUT_META = '<meta name="workpiece-report-layout" content="3">'

_COMPACT_REPORT_STYLE = """<style>
.cal-metrics{display:grid;grid-template-columns:repeat(auto-fit,minmax(13em,1fr));gap:8px 18px;margin:.6em 0}
.cal-metrics div{border-top:1px solid #dce3eb;padding:.35em 0}
.cal-metrics dt,.cal-conditions{color:#536579;font-size:.9em}
.cal-metrics dd{margin:.15em 0 0;font-weight:600;font-variant-numeric:tabular-nums}
.best-b{color:#b42318;font-weight:700}
.compact-data{overflow-x:auto;margin:.4em 0}
.compact-data table{font-size:.92em;font-variant-numeric:tabular-nums;width:100%;border-collapse:collapse}
.compact-data th,.compact-data td{padding:.25em .55em;white-space:nowrap}
.compact-data thead th{background:#f1f5f9}
.compact-data .phase-start{border-left:1px solid #cbd5df}
.report-detail{margin:.45em 0}
.report-detail>summary{cursor:pointer;color:#245470}
.cal-conditions,.flash-proof{margin:.45em 0}
.flash-proof{color:#157438;font-weight:600}
</style>"""

CATEGORY = {'hall': '位置补偿表数据', 'thrust_scan': '推力系数测量', 'thrust': '推力系数',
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
    force = result.get('force') or {}
    alignment_plot = folder/'去回程力_水平对齐对比.png'
    if force.get('alignment') and alignment_plot.is_file():
        svg = alignment_plot.with_suffix('.svg')
        if not svg.is_file() or speed_comparison.PLOT_VERSION.encode('ascii') not in svg.read_bytes():
            write_force_alignment(folder, force, simulated, speed_mm_s=speed_comparison.hall_result_speed(result),
                                  save_tables=False)
    components = (folder.parent/speed_comparison.RELATIVE_PNG).with_suffix('.json')
    refresh_components = False
    if comparison_runs and components.is_file():
        try:
            previous = json.loads(components.read_text(encoding='utf-8-sig'))
        except (OSError, ValueError):
            previous = {}
        def measured_inputs(runs):
            return {r['source']: (r.get('alignment'), r.get('pairs'), r.get('raw_force')) for r in runs}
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


def _report_force_pairs(force, key='pairs'):
    from prod_force_alignment import display_force_segments
    pairs = force.get(key, [])
    display = force if key == 'pairs' else dict(force, pairs=pairs)
    joined_positions = {(p.get('cycle'), p['target_stroke_mm'])
                        for segment in display_force_segments(display) for p in segment[1:]}
    points = []
    for pair in sorted(pairs, key=lambda p: p['target_stroke_mm']):
        valid = pair.get('status') == '已配对'
        joined = valid and (pair.get('cycle'), pair['target_stroke_mm']) in joined_positions
        points.append(dict(x=pair['target_stroke_mm'], valid=valid, joined=joined,
                           forward=pair.get('forward_force_N') if valid else None,
                           backward=pair.get('return_force_N') if valid else None,
                           cogging=pair.get('cogging_force_N') if valid else None,
                           friction=pair.get('friction_force_N') if valid else None))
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
                            pairs=_report_force_pairs(force),
                            raw_pairs=(_report_force_pairs(force, 'raw_pairs')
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

    def embed_figure(self, relative, figure, *, dpi=120):
        from io import BytesIO
        from prod_report_plot_data import figure_model
        buffer = BytesIO()
        figure.savefig(buffer, format='png', dpi=dpi)
        self._uris[self.folder/relative] = 'data:image/png;base64,' + base64.b64encode(buffer.getvalue()).decode('ascii')
        return figure_model(figure)

    def figure_image(self, relative, figure):
        return self.image(relative, self.embed_figure(relative, figure))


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
    return result.get('calibration_schema') in VECTOR_SCHEMAS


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
    historic = old_alignment or 'thrust' in records or result.get('calibration_schema') in (FIXED, 'force_peak_vector_v1')
    if historic and 'thrust_scan' not in records:
        tasks.pop('thrust_scan', None)
    if 'thrust_scan' in records:
        order = tuple(TASKS)
    elif old_alignment or 'thrust' in records or (_is_vector_result(result) and 'force_compensation' not in result):
        order = ('elec_alignment', 'hall', 'thrust', 'phase_hall')
    elif result.get('calibration_schema') in (FIXED, 'force_peak_vector_v1'):
        order = ('hall', 'elec_alignment', 'phase_hall')
    else:
        order = tuple(TASKS)
    return [(k, tasks[k]) for k in order if k in tasks] + [(k, v) for k, v in tasks.items() if k not in order]


def workpiece_flash_rows(folder, info):
    """Resolve readbacks for the currently selected workpiece and source measurements."""
    rows = []
    hall_rec = info.get('measurements', {}).get('hall') or {}
    hall_res = hall_rec.get('result') or {}
    elec_rec = info.get('measurements', {}).get('elec_alignment') or {}
    elec_res = elec_rec.get('result') or {}

    preflight = {}
    receipt_path = Path(folder) / SUMMARY_DIR / '参数下发Flash校验.json'
    if receipt_path.is_file():
        try:
            saved = json.loads(receipt_path.read_text(encoding='utf-8-sig'))
            if isinstance(saved, dict):
                preflight = saved
        except (OSError, ValueError):
            pass
    embedded = elec_res.get('preflight_flash') or elec_res.get('preflight_flash_download') or {}
    if not isinstance(preflight, dict):
        preflight = {}

    def same_workpiece(receipt):
        identity = {'serial': info.get('serial'), 'node': (info.get('recipe') or {}).get('motor_id'),
                    'simulated': info.get('simulated')}
        return isinstance(receipt, dict) and all(receipt.get(key) in (None, expected)
            for key, expected in identity.items() if expected is not None)

    if not same_workpiece(preflight):
        preflight = {}
    if not same_workpiece(embedded):
        embedded = {}

    def verified_group(entry, source_task, envelope):
        source = info.get('measurements', {}).get(source_task) or {}
        if source.get('state') != 'completed' or not same_workpiece(entry):
            return {}
        if not entry.get('verified', entry.get('from_flash') or envelope.get('verified')):
            return {}
        stamp = entry.get('timestamp') or envelope.get('timestamp')
        captured_recipe = source.get('recipe')
        if captured_recipe and info.get('recipe'):
            from prod_continue import _core
            try:
                if _core(captured_recipe) != _core(info['recipe']):
                    return {}
            except ValueError:
                return {}
        if not entry.get('source_started') and not stamp:
            return {}
        if entry.get('source_started') and source.get('started') != entry['source_started']:
            return {}
        if source.get('started') and stamp:
            try:
                if datetime.fromisoformat(stamp) < datetime.fromisoformat(source['started']):
                    return {}
            except (ValueError, TypeError):
                return {}
        return dict(entry, timestamp=stamp or source.get('finished') or '—',
                    simulated=entry.get('simulated', envelope.get('simulated')))

    def stage_group(key, source_task):
        evidence = preflight if key in preflight else embedded
        group = verified_group(evidence.get(key), source_task, evidence)
        if not group or group.get('source_started'):
            return group
        # Older combined receipts have one timestamp and no source-run ID. Also compare
        # their payload when the original calibration is available in this capture.
        result = (info['measurements'].get(source_task) or {}).get('result') or {}
        try:
            if key == 'position_lut_group10' and result.get('position_lut'):
                from prod_stage_flash import board_hall_table
                table = board_hall_table(result)
                if any(group.get(k) != table.get(k) for k in ('enable', 'count', 'crc32', 'datum')):
                    return {}
            if key == 'current_comp_groups2_5' and (result.get('fits') or result.get('nine_point_fit')):
                from prod_position_protocol import extract_current_comp_groups
                expected, _ = extract_current_comp_groups(result)
                actual = group.get('groups') or {}
                if any(actual.get(str(k), actual.get(k)) != list(v) for k, v in expected.items()):
                    return {}
        except (KeyError, ValueError, TypeError):
            return {}
        return group

    zero_rec = (info.get('zero_unification') or info.get('position_datum')
                or preflight.get('zero_unification') or embedded.get('zero_unification'))
    if not same_workpiece(zero_rec):
        zero_rec = None
    datum = info.get('position_datum')
    rebase_offset = datum.get('adc_rebase_at_mm') if isinstance(datum, dict) else None
    if rebase_offset is not None and not within_zero_tolerance(float(rebase_offset)):
        rows.append((
            '零点统一（0x20E 组 7）', '○ 待回工件零点同步',
            f'霍尔 ADC 参数在工件相对位置 {float(rebase_offset):+.4f} mm 更新，回到工件零点后重算并回读板端零角。',
            str(datum.get('timestamp') or '—'),
        ))
    elif isinstance(zero_rec, dict) and zero_rec.get('zero_rad') is not None:
        z_rad = float(zero_rec['zero_rad'])
        ref_mm = zero_rec.get('reference_mm')
        ref_note = f'，磁栅绝对 {float(ref_mm):.4f} mm → 0.0000 mm' if ref_mm is not None else ''
        rows.append((
            '零点统一（0x20E 组 7）',
            '✓ 自动设零时已写入 Flash 并回读确认',
            f'hallZeroAngleRad = {z_rad:+.6f} rad{ref_note}',
            str(zero_rec.get('timestamp') or '—'),
        ))
    else:
        rows.append(('零点统一（0x20E 组 7）', '○ 尚未记录', '点击“自动设置零点”后统一板端与磁栅零点', '—'))

    hall_profile = hall_res.get('profile') or {}
    if hall_rec.get('state') == 'completed' and hall_profile:
        from prod_calibration import WeakHallSignalError, check_medium_hall_amplitudes, hall_result_profile
        status = '✓ 已写入 Flash 并校验'
        amplitudes = [hall_profile.get(k) for k in ('sin_amplitude', 'cos_amplitude')]
        if all(isinstance(a, (int, float)) for a in amplitudes):
            try:
                check_medium_hall_amplitudes(amplitudes, hall_result_profile(hall_res, info.get('recipe')))
            except WeakHallSignalError as exc:
                status = '✗ ' + exc.summary
        rows.append((
            '基础霍尔四参数（0x20E 组 6）',
            status,
            f"SIN 零偏/幅值={_fmt(hall_profile.get('sin_offset'))}/{_fmt(hall_profile.get('sin_amplitude'))}，"
            f"COS 零偏/幅值={_fmt(hall_profile.get('cos_offset'))}/{_fmt(hall_profile.get('cos_amplitude'))} counts",
            str(hall_rec.get('finished') or '—'),
        ))

    else:
        rows.append(('基础霍尔四参数（0x20E 组 6）', '○ 待核对', '等待本工件基础霍尔四参数写入并回读', '—'))

    lut = stage_group('position_lut_group10', 'hall')
    comp = stage_group('current_comp_groups2_5', 'phase_hall')
    if lut and lut.get('count') and lut.get('crc32') is not None:
        sim_tag = '【模拟】' if lut.get('simulated') else ''
        first_check = lut.get('before_stage2_at')
        stage_note = f'实验 1 后已于 {first_check} 回读。' if first_check else ''
        limited = lut.get('alignment_range') or {}
        if limited.get('stroke_mm'):
            start, end = limited['stroke_mm']
            stage_note += f'实验 3 局部板表有效范围 {start:g} 至 {end:g} mm。'
        rows.append((
            '霍尔位置查表（0x20E 组 10 · 0x0A）',
            f'✓ {sim_tag}Flash 分段回读一致',
            f"{stage_note}使能={lut.get('enable')}，点数={lut['count']}（载荷 {lut.get('wire_bytes')} B，0.1 mm/码 int8），CRC32=0x{int(lut['crc32']):08X}",
            lut['timestamp'],
        ))
    else:
        rows.append(('霍尔位置查表（0x20E 组 10 · 0x0A）', '○ 待实验 1 后下发', '一键流程在实验 1 制表完成后下发并回读组 10，相同内容复用', '—'))
    groups = comp.get('groups') or {}
    if isinstance(groups, dict) and all(isinstance(groups.get(str(g), groups.get(g)), (tuple, list))
            and len(groups.get(str(g), groups.get(g))) == 9 for g in (2, 3, 4, 5)):
        sim_tag = '【模拟】' if comp.get('simulated') else ''
        det = comp.get('details') or {}
        ka = (det.get('A') or {}).get('slope_counts_per_A')
        kb = (det.get('B') or {}).get('slope_counts_per_A')
        rows.append((
            '电流补偿九点表（0x20E 组 2～5）', f'✓ {sim_tag}Flash 回读一致',
            f"过零主耦合中间直线 9 点：A→SIN K={_fmt(ka)} counts/A，B→COS K={_fmt(kb)} counts/A",
            comp['timestamp'],
        ))
    elif (info.get('measurements', {}).get('phase_hall') or {}).get('standalone'):
        rows.append(('电流补偿九点表（0x20E 组 2～5）', '○ 本轮回读尚未确认', '实验 2 单独测量后自动下发并核对四组九点表', '—'))
    else:
        rows.append(('电流补偿九点表（0x20E 组 2～5）', '○ 待实验 3 开始前下发', '一键流程中，电角度标定开始前写入电流补偿并回读核对', '—'))

    before_thrust = stage_group('elec_kb_group9', 'elec_alignment')
    kb_rcpt = before_thrust or verified_group(elec_res.get('kb_flash_receipt'), 'elec_alignment', {})
    if kb_rcpt.get('from_flash') and all(math.isfinite(_finite_value(kb_rcpt.get(k))) for k in ('k_rad_per_mm', 'b_rad')):
        sim_tag = '【模拟】' if kb_rcpt.get('simulated') else ''
        status = '实验 4 前 Flash 回读一致' if before_thrust else '标定完成时已写入 Flash 并回读，待实验 4 前复核'
        candidate = kb_rcpt.get('candidate_b_deg')
        angle = f'候选角 {float(candidate):g}°，' if math.isfinite(_finite_value(candidate)) else ''
        rows.append((
            '电角度标定 KX+B（0x20E 组 9）', f'✓ {sim_tag}{status}',
            f"{angle}K = {float(kb_rcpt['k_rad_per_mm']):.6f} rad/mm，B = {float(kb_rcpt['b_rad']):+.6f} rad",
            str(kb_rcpt.get('timestamp') or elec_rec.get('finished') or '—'),
        ))
    else:
        rows.append(('电角度标定 KX+B（0x20E 组 9）', '○ 待标定完成写入，实验 4 前复核', '电角度标定完成时写入 K、B，推力系数测量开始前复核', '—'))

    resolved = dict(zip(('zero', 'hall', 'lut', 'comp', 'kb'), rows))
    if (info.get('recipe') or {}).get('profile') == 'medium':
        status, detail, stamp = '○ 待实验 1 后下发', '组 10 核对后下发组 13，逐字节回读核对 31 点', '—'
        saved = stage_group(cos.KEY, 'hall')
        if hall_res.get('cos_error'):
            status, detail = '✗ 制表失败', hall_res['cos_error']
        elif saved:
            stamp = saved['timestamp']
            target = hall_res.get('position_cos_lut') or {}
            if (target and cos.matches(target, saved) and saved.get('group10_crc32') == lut.get('crc32')
                    and saved.get('source_started') == hall_rec.get('started')):
                status = '✓ ' + ('【模拟】' if saved.get('simulated') else '') + 'COS 逐字节回读一致'
                detail = f"31 点，124 字节，CRC32=0x{saved['crc32']:08X}"
            else:
                status, detail = '✗ 表不一致', '组 13 与本轮组 10 或制表记录不符'
        resolved['cos'] = ('位置 COS 补偿表（组 13 · 0x0D）', status, detail, stamp)
    if hall_rec.get('standalone'):
        for key in ('lut', 'cos'):
            if key in resolved and resolved[key][1] == '○ 待实验 1 后下发':
                resolved[key] = (resolved[key][0], '○ 本轮尚未确认', '本次实验 1 暂无匹配的板端回读记录', '—')
    from prod_stage_flash import load_flash_observations, source_readback_matches
    for key, obs in load_flash_observations(folder).items():
        task = {'lut': 'hall', 'cos': 'hall', 'comp': 'phase_hall', 'kb': 'elec_alignment'}.get(key)
        if not task or not source_readback_matches(info, task, obs):
            continue
        if key not in resolved:
            continue
        name, status, detail, stamp = resolved[key]
        try:
            checked = datetime.fromisoformat(obs['timestamp'])
            if stamp != '—' and checked < datetime.fromisoformat(stamp):
                continue
        except (KeyError, TypeError, ValueError):
            continue
        resolved[key] = (name, obs['status'], obs['detail'], obs['timestamp'])
    return resolved


def flash_report_section(folder, info, *, live_path=None):
    rows = workpiece_flash_rows(folder, info)
    section = _flash_verification_html(folder, info, rows=rows)
    if live_path is not None:
        from prod_flash_live import live_script
        section = section[:-len('</section>')] + live_script(Path(live_path), info, rows) + '</section>'
    return section


def refresh_local_flash_report(report, folder, info):
    """Upgrade just this table in an existing local report, preserving the recorded measurement and plots."""
    from prod_flash_live import atomic_bytes
    import os
    report = Path(report)
    if not report.exists():
        return False
    stamp = report.stat()
    data = report.read_bytes()
    title = '<h2>板端 Flash 参数下发与回读校验汇总</h2>'.encode()
    heading = data.find(title)
    if heading < 0:
        return False
    start, end = data.rfind(b'<section', 0, heading), data.find(b'</section>', heading)
    if start < 0 or end < 0:
        return False
    end += len(b'</section>')
    fresh = flash_report_section(folder, info, live_path=report).encode()
    if data[start:end] != fresh:
        now = report.stat()
        if (now.st_mtime_ns, now.st_size) != (stamp.st_mtime_ns, stamp.st_size):
            return False
        atomic_bytes(report, data[:start] + fresh + data[end:])
        os.utime(report, ns=(stamp.st_atime_ns, stamp.st_mtime_ns))
    return True


def _flash_verification_html(folder, info, *, rows=None):
    rows = workpiece_flash_rows(folder, info) if rows is None else rows
    single = bool(((info.get('measurements') or {}).get('hall') or {}).get('standalone'))
    mode = '单独测量' if single else '一键流程'
    step = board.position_step_text('cos' in rows, info.get('simulated'), single=single)
    parts = [
        '<section id="board-flash"><h2>板端 Flash 参数下发与回读校验汇总</h2>',
        f'<p>当前 V1.3.2（1228）{mode} · <strong>实验 1 后</strong>　{step}。</p>',
        '<table><thead><tr><th>参数项 / 0x20E 组号</th><th>下发与回读状态</th><th>写入与回读确认摘要</th><th>校验时间</th></tr></thead><tbody>',
    ]
    for name, status, detail, stamp in rows.values():
        badge_style = ('color:#15803d;font-weight:bold' if status.startswith('✓') else
                       'color:#dc2626' if status.startswith('✗') else 'color:#64748b')
        parts.append(
            f'<tr><td>{escape(name)}</td><td style="{badge_style}">{escape(status)}</td>'
            f'<td>{escape(detail)}</td><td>{escape(stamp)}</td></tr>'
        )
    parts.append('</tbody></table></section>')
    return ''.join(parts)


def _current_comp_nine_point_html(result):
    """Render the exact 9-point collinear-through-0 compensation table extracted for Groups 2..5."""
    try:
        from prod_position_protocol import extract_current_comp_groups
        _, details = extract_current_comp_groups(result)
    except Exception:
        return ''
    phases = [details[name] for name in ('A', 'B')]
    parts = ['<h3>Flash 组 2～5 · 过零主耦合中间直线九点补偿表</h3>',
             '<div class="compact-data"><table><thead><tr><th rowspan="2">节点</th>']
    for phase, label in zip(phases, ('A 相 → Hall Sin（组 2/3）', 'B 相 → Hall Cos（组 4/5）')):
        parts.append(f'<th colspan="2" class="phase-start">{label} · K = '
                     f'{_fmt(phase["slope_counts_per_A"])} counts/A</th>')
    parts.append('</tr><tr>' + ('<th class="phase-start">电流 I (A)</th><th>ΔHall (counts)</th>' * 2)
                 + '</tr></thead><tbody>')
    for index, (ia, da, ib, db) in enumerate(zip(phases[0]['currents_A'], phases[0]['deltas_counts'],
                                                  phases[1]['currents_A'], phases[1]['deltas_counts']), 1):
        parts.append(f'<tr><td>{index}</td><td class="phase-start">{ia:+.5f}</td><td>{da:+.3f}</td>'
                     f'<td class="phase-start">{ib:+.5f}</td><td>{db:+.3f}</td></tr>')
    parts.append('</tbody></table></div><details class="report-detail"><summary>补偿斜率与扫描范围</summary>'
                 '<p>ΔHall = K × I。K 取有效扫描斜率的均值，九个节点关于零点对称。</p>')
    for label, phase in zip(('A 相 IA/DRV1', 'B 相 IB/DRV2'), phases):
        if phase.get('slope_min_counts_per_A') is not None:
            parts.append(f'<p>{label} · 有效扫描 {_fmt(phase.get("sweep_count"))} 条 · '
                         f'{_fmt(phase["slope_min_counts_per_A"])} ～ '
                         f'{_fmt(phase.get("slope_max_counts_per_A"))} counts/A</p>')
    parts.append('</details>')
    return ''.join(parts)


def _vector_section(assets, folder, result):
    base = str(folder) + '/'
    if result.get('calibration_schema') == KB_B_SWEEP_SCHEMA:
        scan = result.get('scan') or []
        cfg = result.get('scan_config') or {}
        kb_rcpt = result.get('kb_flash_receipt') or {}
        force_dir = '正向 (+N)' if int(cfg.get('force_sign', 1)) > 0 else '负向 (-N)'
        speed = result.get('actual_speed_mm_s') or cfg.get('speed_mm_s')
        fixed_k = cfg.get('k_reference') == FIXED_K_REFERENCE
        metrics = [
            ('最佳偏置角 B / B_board', f"{_fmt(result.get('best_b_deg'))}°（{_fmt(result.get('best_b_board'))} rad）"),
            ('板端斜率 K_board', f"{_fmt(result.get('best_k_board'))} rad/mm"),
            ('固定电周期 P', f"{_fmt(cfg.get('period_mm'))} mm"),
            ('板端位置比例 slope（仅供核对）' if fixed_k else '板端位置比例 slope',
             _fmt(result.get('board_mm_per_ruler_mm'))),
            ('最佳平均净推力', f"{_fmt(result.get('best_net_force_N'))} N"),
            ('去程 / 回程平均净推力', f"{_fmt(result.get('best_forward_mean_N'))} / {_fmt(result.get('best_reverse_mean_N'))} N"),
        ]
        if result.get('best_kt_N_per_A') is not None:
            metrics.append(('等效推力系数 Kt', f"{_fmt(result['best_kt_N_per_A'])} N/A"))
        if cfg.get('sweep_mode') == 'three_stage_360':
            steps = ' → '.join(_fmt(cfg.get(k)) + '°' for k in ('coarse_step_deg', 'medium_step_deg', 'fine_step_deg'))
            peaks = ' → '.join(_fmt(result.get(k)) + '°' for k in ('coarse_best_b_deg', 'medium_best_b_deg', 'best_b_deg'))
            metrics.extend([('360° 三级扫参步进（粗、中、精）', steps), ('各阶段最佳 B', peaks)])
        parts = [f'<p class="cal-conditions">电角度标定（Kx+B 往返扫参 · {force_dir}） · '
                 f'{_fmt(speed)} mm/s · Iq = {_fmt(cfg.get("iq_A", 1.0))} A · 0 A 基线 · 中间 80% 匀速段</p>',
                 '<dl class="cal-metrics">']
        for i, (label, value) in enumerate(metrics):
            emphasis = ' class="best-b"' if i == 0 else ''
            parts.append(f'<div><dt>{label}</dt><dd{emphasis}>{value}</dd></div>')
        parts.append('</dl>')
        if kb_rcpt.get('from_flash'):
            sim_tag = '【模拟】' if kb_rcpt.get('simulated') else ''
            parts.append(
                f"<p class='flash-proof'>✓ {sim_tag}Flash 组 9 写入并回读验证通过："
                f"K = {float(kb_rcpt['k_rad_per_mm']):.6f} rad/mm，B = {float(kb_rcpt['b_rad']):+.6f} rad"
                f"（校验时间：{escape(str(kb_rcpt.get('timestamp') or '本次完成'))}）</p>"
            )
        if result.get('thermal_pauses'):
            parts.append(f"<p class='muted'>扫参期间触发板端温度保护并自动冷却续扫 {len(result['thermal_pauses'])} 次。</p>")
        if scan:
            k_formula = ('板端斜率 K = 2π/P，P 取机型固定电周期。' if fixed_k
                         else '历史标定采用板端斜率 K = (2π/P)/slope。')
            if cfg.get('b_reference') == 'ruler_zero':
                b_formula = '板端 B = rad(候选 B) − K_board × 磁栅零点处的板端位置，折算至 −π 至 π。'
            elif cfg.get('b_reference') == 'candidate_deg' or cfg.get('b_from_candidate_deg'):
                b_formula = 'B 由候选角度直接转为弧度，板端按 −π 至 π 表示。'
            else:
                b_formula = ''
            parts.append(f'<details class="report-detail"><summary>B 扫参明细（{len(scan)} 个候选角度）</summary>'
                         f'<p class="cal-conditions">{k_formula}{b_formula}各角度扣除同方向、同位置的 0 A 基线，'
                         '按指定推力方向选择平均净推力最大的偏置角。组 9 两项依次为 K_board 和 B_board。</p>'
                         '<div class="compact-data">')
            headers = ['候选 B (°)', '去程平均净推力 (N)', '回程平均净推力 (N)', '去回程平均净推力 (N)']
            keys = ['b_deg', 'forward_mean_N', 'reverse_mean_N', 'net_force_N']
            if any(row.get('kt_N_per_A') is not None for row in scan):
                headers.append('等效 Kt (N/A)')
                keys.append('kt_N_per_A')
            headers.extend(('实测 Iq (A)', 'K_board (rad/mm)', 'B_board (rad)'))
            keys.extend(('iq_A', 'k_board_rad_per_mm', 'b_board_rad'))
            parts.append('<table><thead><tr>' + ''.join('<th>' + h + '</th>' for h in headers) + '</tr></thead><tbody>')
            for row in scan:
                winner = row.get('b_deg') == result.get('best_b_deg')
                cells = [('<td class="best-b">' if winner and k in ('b_deg', 'b_board_rad') else '<td>')
                         + _fmt(row.get(k)) + '</td>' for k in keys]
                parts.append('<tr>' + ''.join(cells) + '</tr>')
            parts.append('</tbody></table></div></details>')
        # Older PNGs include a second position plot. Build the inline image,
        # interactive view and download from the same sweep without changing the archive.
        sweep_file = 'B扫参曲线.png'
        sweep_model = None
        try:
            from prod_kb_sweep import kb_sweep_figure
            rows = scan
            summary_csv = assets.folder / folder / 'B扫参汇总.csv'
            if not rows and summary_csv.is_file():
                keys = ('b_deg', 'forward_mean_N', 'reverse_mean_N', 'net_force_N')
                with summary_csv.open(encoding='utf-8-sig', newline='') as handle:
                    rows = [{k: float(r[k]) for k in keys} for r in csv.DictReader(handle)]
            if rows:
                best = next((row for row in rows if row.get('b_deg') == result.get('best_b_deg')), None)
                figure = kb_sweep_figure(rows, best, speed if speed is not None else 1.,
                    (result.get('recipe') or {}).get('serial', ''),
                    sim_lut_info={'table': result['elec_angle_lut']} if result.get('elec_angle_lut') else None,
                    iq_A=cfg.get('iq_A', 1.))
                sweep_model = assets.embed_figure(base + sweep_file, figure, dpi=160)
        except (ImportError, OSError, csv.Error, KeyError, TypeError, ValueError, IndexError):
            pass  # Do not fall back to the legacy two-panel picture.
        if sweep_model is not None:
            parts.append(assets.image(base + sweep_file, sweep_model))
        links = (
            ('结果.json', '结果 JSON'),
            ('B扫参汇总.csv', 'B 扫参汇总 CSV'),
            (sweep_file, 'B 扫参曲线图'),
            ('推力曲线.csv', '逐点往返推力明细 CSV'),
            ('电角度KB写板回读.json', 'Flash 组 9 写板回读记录'),
        )
        downloads = []
        for filename, label in links:
            if filename == sweep_file and sweep_model is None:
                continue
            downloads.append(assets.link(base + filename, label, sweep_model if filename == sweep_file else None))
        parts.append('<p>' + ''.join(downloads) + '</p>')
        return ''.join(parts)
    if result.get('calibration_schema') == KB_SWEEP_SCHEMA:
        from prod_kb_sweep import SWEEP_ANGLE_FIG, SWEEP_TRIALS_CSV, station_report_models
        try:
            models = station_report_models(assets.folder / folder, result)
        except (ImportError, OSError, KeyError, TypeError, ValueError):
            models = {}  # Some archived experiments retained only their pictures.
        fit = result.get('fit') or {}
        thrust_fit = result.get('thrust_fit') or {}
        positions = result.get('positions') or []
        kb_rcpt = result.get('kb_flash_receipt') or {}
        parts = [
            '<h3>电角度标定（扫参法 KX+B · 正向推力最大）</h3>',
            '<p>零点已在“自动设置零点”时完成统一；进入本项前在统一测试固件确认后，已将 0.1 mm/码 霍尔位置查表（组 10 <code>0x0A</code>）'
            '与过零主耦合中间直线九点电流补偿（组 2～5）下发至电机 Flash 并回读校验；随后按电机固定电周期通过 <code>0x207</code> 闭环 Iq '
            '在多位置粗扫（30°）+ 中扫（5°）+ 精扫（1°）寻找<strong>正向出力最大</strong>的偏置角 B_i，取圆周均值作为全局偏置 B 并写入 Flash 组 9。</p>',
        ]
        if fit.get('valid'):
            parts.append(
                '<table><thead><tr><th>核心参数</th><th>标定数值</th><th>物理与公式含义</th></tr></thead><tbody>'
                f"<tr><td>固定电周期 P</td><td>{_fmt(fit.get('electrical_period_mm'))} mm</td><td>电机固有磁极周期（大 13.2 / 中 14.0 / 小 12.4 mm）</td></tr>"
                f"<tr><td>固定斜率 K</td><td>{_fmt(fit.get('slope_zeroed_deg_per_mm'))} °/mm（{_fmt(fit.get('slope_zeroed_rad_per_mm'))} rad/mm）</td><td>固定为 360°/P（弧度制 2π/P），写入 Flash 组 9 第 1 项</td></tr>"
                f"<tr><td>全局标定偏置 B</td><td>{_fmt(fit.get('intercept_at_zero_deg'))} °（{_fmt(fit.get('intercept_at_zero_rad'))} rad）</td><td>各扫参位置实测正向力最大偏置 B_i 的圆周均值，写入 Flash 组 9 第 2 项</td></tr>"
                f"<tr><td>多位置偏置残差 RMSE / 最大偏差</td><td>{_fmt(fit.get('rmse_deg'))} ° / {_fmt(fit.get('max_abs_error_deg'))} °</td><td>各测点实测最优偏置 B_i 相对全局 B 的偏差统计（越小一致性越好）</td></tr>"
                '</tbody></table>'
            )
        elif fit.get('reason'):
            parts.append('<p>' + escape(str(fit['reason'])) + '</p>')
        if kb_rcpt.get('from_flash'):
            sim_tag = '【模拟】' if kb_rcpt.get('simulated') else ''
            parts.append(
                f"<p style='color:#15803d;font-weight:bold'>✓ {sim_tag}Flash 组 9 写入并回读验证通过："
                f"K = {float(kb_rcpt['k_rad_per_mm']):.6f} rad/mm，B = {float(kb_rcpt['b_rad']):+.6f} rad"
                f"（校验时间：{escape(str(kb_rcpt.get('timestamp') or '本次完成'))}）</p>"
            )
        if fit.get('points_detail'):
            headers = (
                '目标磁栅位置 (mm)',
                '查表后霍尔位置 X (mm)',
                '断电基线力 F_off (N)',
                '最大正向通电力 F_on (N)',
                '净正向推力 F_on−F_off (N)',
                '本点实测最优偏置 B_i (°)',
                '本点实测电角度 θe_实测=K·X+B_i (°)',
                'KX+B公式计算电角度 θe_公式=K·X+B (°)',
                '偏置残差 B_i−B (°)',
            )
            parts.append('<table><thead><tr>' + ''.join('<th>' + h + '</th>' for h in headers) + '</tr></thead><tbody>')
            for pt in fit['points_detail']:
                meas_e = pt.get('measured_elec_angle_deg', pt.get('theta_e_unwrapped_deg'))
                form_e = pt.get('formula_elec_angle_deg', pt.get('predicted_deg'))
                vals = (
                    pt.get('target_mm'), pt.get('position_mm'), pt.get('force_off_N'),
                    pt.get('force_on_N'), pt.get('net_force_N'), pt.get('optimal_b_deg'),
                    meas_e, form_e, pt.get('residual_deg'),
                )
                parts.append('<tr>' + ''.join('<td>' + _fmt(v) + '</td>' for v in vals) + '</tr>')
            parts.append('</tbody></table>')
            parts.append(
                '<p class="muted">列含义说明：“本点实测电角度 θe_实测”为该测点扫参得到正向力最大时的实际电角度（K·X + B_i）；'
                '“KX+B公式计算电角度 θe_公式”为代入最终写入 Flash 的全局 K、B 公式计算值（K·X + B）；二者之差即为偏置残差 B_i − B。</p>'
            )
        parts.extend([
            assets.image(base + SWEEP_ANGLE_FIG + '.png', models.get(SWEEP_ANGLE_FIG)),
            assets.image(base + '电角度拟合残差' + '.png', models.get('电角度拟合残差')),
            assets.image(base + '扫描力曲线' + '.png', models.get('扫描力曲线')),
            '<h3>八位置推力系数（Flash 参数实时闭环实测）</h3>',
        ])
        if positions:
            parts.append('<table><thead><tr><th>位置</th><th>目标 mm</th><th>实测 mm</th>'
                         '<th>Kt / (N/A)</th><th>截距 / N</th><th>R²</th></tr></thead><tbody>')
            for pos in positions:
                kt = pos.get('kt') or {}
                parts.append(
                    f"<tr><td>{escape(str(pos.get('name', '')))}</td><td>{_fmt(pos.get('target_mm'))}</td>"
                    f"<td>{_fmt(pos.get('position_mm'))}</td><td>{_fmt(kt.get('kt_N_per_A'))}</td>"
                    f"<td>{_fmt(kt.get('intercept_N'))}</td><td>{_fmt(kt.get('r2'))}</td></tr>"
                )
            parts.append('</tbody></table>')
        if thrust_fit.get('valid'):
            parts.append(
                f"<p>八位置平均 |Kt| = {_fmt(thrust_fit.get('mean_abs_kt_N_per_A'))} N/A"
                f"（有符号均值 {_fmt(thrust_fit.get('signed_mean_kt_N_per_A'))} N/A），"
                f"二次拟合 RMSE {_fmt(thrust_fit.get('rmse_N_per_A'))} N/A。</p>"
            )
        parts.append(assets.image(base + '位置推力系数' + '.png', models.get('位置推力系数')))
        links = (
            ('结果.json', '结果 JSON'),
            ('fit.json', '电角度 K/B 参数'),
            ('各位置电角度标定明细.csv', '各位置电角度标定明细（中文列名）'),
            (SWEEP_TRIALS_CSV, '扫参逐角明细'),
            ('电角度峰值.csv', '各位置最优偏置原始字段'),
            ('八位置推力系数.csv', '八位置推力系数'),
            ('八位置电流档位.csv', '八位置电流档位明细'),
            ('推力系数拟合.json', '推力系数拟合参数'),
        )
        parts.append('<p>' + ''.join(assets.link(base + f, t) for f, t in links) + '</p>')
        return ''.join(parts)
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
    fixed = result.get('calibration_schema') == FIXED
    angle_name = FIGURE if fixed else '电角度标定_磁栅'
    parts = ['<h3>电角度标定</h3>']
    if fixed:
        parts.append('<p>对拖逐点停稳，每个候选偏置先测断电基线，再在相同矢量电流幅值下测力。'
                     '按通电减断电的最负净推力选角，横轴为同点断电时查表补偿后的霍尔位置。</p>')
    else:
        parts.append('<p>'+escape(vector_force_caption(result))+'。</p>')
    if not fixed and compensation.get('state') == 'applied':
        parts.append('<p>在实测位置对基线做线性插值。去程扣除齿槽力与有符号摩擦力之和，'
                     '回程扣除两者之差。使用校正后的去回程力重新取峰。</p>')
        lo, hi = compensation.get('min_position_mm'), compensation.get('max_position_mm')
        if lo is not None and hi is not None:
            parts.append(f'<p>基线覆盖 {_fmt(lo)} 至 {_fmt(hi)} mm，'
                         f'共 {_fmt(compensation.get("baseline_points"))} 个基线位置，'
                         f'{_fmt(compensation.get("valid_samples"))} 个有效匀速样本。</p>')
    elif pending and not fixed:
        parts.append('<p>电角度为本次原始力的暂算结果。'+escape(str(compensation.get('reason') or ''))+'</p>')
    if fit.get('valid'):
        parts.append('<p>以工件零点为参考，位置 x 的单位为 mm。θ(x) = '
                     + _fmt(fit.get('slope_zeroed_deg_per_mm')) + ' × x + ('
                     + _fmt(fit.get('intercept_at_zero_deg')) + ') °。电周期 '
                     + _fmt(fit.get('electrical_period_mm')) + ' mm，拟合均方根残差 '
                     + _fmt(fit.get('rmse_deg')) + '°。</p>')
    elif fit.get('reason'):
        parts.append('<p>' + escape(str(fit['reason'])) + '</p>')
    if fixed and fit.get('points_detail'):
        headers = ('补偿后位置 mm', '最负净推力 N', '最优电角度 °（展开）', '固定斜率预测 °', '残差 °')
        fields = ('position_mm', 'net_force_N', 'theta_e_unwrapped_deg', 'predicted_deg', 'residual_deg')
        parts.append('<table><thead><tr>'+''.join('<th>'+s+'</th>' for s in headers)+'</tr></thead><tbody>')
        for point in fit['points_detail']:
            parts.append('<tr>'+''.join('<td>'+_fmt(point[key])+'</td>' for key in fields)+'</tr>')
        parts.append('</tbody></table>')
    parts.extend([image(angle_name), image('电角度拟合残差'),
                  '<h3>八位置推力系数</h3>'])
    angle_links = (('结果.json', '联合测量结果'), ('fit.json', '电角度拟合参数'), ('电角度峰值.csv', '电角度测点'),
                   (angle_name+'.svg', '定点电角度与负向净推力') if fixed
                   else ('电角度标定_磁栅.svg', 'D 轴电角度与磁栅位置矢量图') if compensation
                   else ('电角度标定_磁栅.svg', '电角度与磁栅位置矢量图'),
                   ('电角度拟合残差.svg', '电角度拟合残差矢量图'))
    if fixed:
        from prod_angle_resume import capture_dir
        raw_rel = capture_dir(assets.folder/folder).resolve().relative_to((assets.folder/folder).resolve()).as_posix()
        angle_links += ((raw_rel+'/'+TRIALS, '每点全部偏置、基线、电流与净推力'),)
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


def current_retest_html(result, folder=None):
    audit = result.get('current_retest')
    if not audit:
        return ''
    parts = [f"<p>原始缺电流 {audit['original_missing']} 点，已补测 {audit['recovered']} 点，待补测 {audit['pending']} 点。"
             f"补测按同一电角度和行程方向匹配，磁栅位置允许偏差 ±{audit['tolerance_mm']:g} mm。</p>"]
    gap = (result.get('scan_config') or {}).get('pair_gap_s')
    if gap and audit['points']:
        parts.append(f'<p>同一力点两侧的电流回读允许间隔为 {1000*gap:g} ms。缺测原因和实际间隔见下表。</p>')
        if folder is not None:
            from bench_current_retest import renewal_gap_evidence
            from prod_vector_resume import acquisition_groups
            evidence = [item for raw, points in acquisition_groups(folder/'自动往返原始数据', audit['points'])
                        for item in renewal_gap_evidence(raw, points, gap)]
            for angle, direction, ms, count in evidence:
                leg = '去程' if direction == 'forward' else '回程'
                parts.append(f'<p>{angle:g}° {leg}有 {count} 个缺电流点落在同一个 {ms:.1f} ms 回读间隔内。'
                             '命令日志显示，两次同一矢量的励磁续期之间未发送独立电流查询。</p>')
    if audit['points']:
        parts.append('<details><summary>查看缺测原因和补测取值</summary><table><tr><th>角度 / 方向</th><th>原测位置 mm</th>'
                     '<th>缺测原因</th><th>回读间隔 ms</th><th>状态</th><th>补测位置 mm</th><th>补测电流 A</th><th>原测 / 补测序号</th></tr>')
        for p in audit['points']:
            leg = '去程' if p['leg'] == 'forward' else '回程'
            values = [f"{p['command_deg']:g}° {leg}", _fmt(p.get('position_mm')), p['reason'], _fmt(p.get('pwm_gap_ms')), p['status'],
                      _fmt(p.get('source_position_mm')), _fmt(p.get('current_A')),
                      f"{p['point_index']} / {p.get('source_run') or ''} {p.get('source_index','—')}"]
            parts.append('<tr>'+''.join('<td>'+escape(str(v))+'</td>' for v in values)+'</tr>')
        parts.append('</table></details>')
    if audit['pending']:
        if result.get('measurement_schema') == 'roundtrip_peak_thrust_v1':
            parts.append('<p>本项会自动补测。仍有缺项时，恢复本工件零点后可点击本项“继续”。</p>')
        else:
            parts.append('<p>恢复本工件零点后，可在对应实验页点击“补测缺失电流”。</p>')
    return ''.join(parts)


def _label_force_peaks(ax, labels):
    """Place angle labels beside their actual peaks, including coincident peaks."""
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.font_manager import FontProperties
    from matplotlib.transforms import Bbox

    canvas = FigureCanvasAgg(ax.figure)
    canvas.draw()
    renderer = canvas.get_renderer()
    scale = ax.figure.dpi / 72
    bounds = ax.bbox.padded(-2)
    font = FontProperties(size=9)
    anchors = [(ax.transData.transform(xy), xy, angle, series, color) for xy, angle, series, color in labels]
    occupied = [Bbox.from_bounds(x-4*scale, y-4*scale, 8*scale, 8*scale) for (x,y), *_ in anchors]
    row_offsets = [0] + [sign * 13 * row for row in range(1, len(labels)) for sign in (1, -1)]
    for (x, y), xy, angle, series, color in anchors:
        width = renderer.get_text_width_height_descent(angle, font, ismath=False)[0]
        options = []
        for dy in row_offsets:
            for dx in (8, -8):
                left = x + dx*scale - (width if dx < 0 else 0)
                box = Bbox.from_bounds(left, y+(dy-6)*scale, width, 12*scale).padded(scale)
                inside = bounds.contains(*box.min) and bounds.contains(*box.max)
                options.append(((not inside, box.count_overlaps(occupied)), dx, dy, box))
        _, dx, dy, box = min(options, key=lambda item: item[0])
        occupied.append(box)
        note = ax.annotate(angle, xy, xytext=(dx,dy), textcoords='offset points', va='center',
                           ha='left' if dx > 0 else 'right', fontproperties=font, color=color,
                           arrowprops=dict(arrowstyle='-', color=color, lw=.65, shrinkA=1, shrinkB=4),
                           gid='point-label:'+series)
        note.set_in_layout(False)


def _peak_position_chart(assets, folder, result):
    from matplotlib import rc_context
    from matplotlib.figure import Figure

    peaks = [p for p in result.get('angle_peaks', ())
             if all(isinstance(p.get(k), (float, int)) and math.isfinite(p[k]) for k in ('position_mm', 'mean_force_N'))]
    skipped = sorted(p['command_deg'] for p in result.get('skipped_angles', ()))
    if not peaks and not skipped:
        return ''
    from prod_thrust_scan import draw_angle_peak_panels
    from prod_thrust_alignment import has_applied_shift
    angles = (result.get('scan_config') or {}).get('angles_deg') or sorted({p['command_deg'] for p in peaks} | set(skipped))
    title = '取峰区间内的力峰分布'
    image_path = Path(folder)/'各角度峰值、推力系数与峰位置.png'
    selected_angle = (result.get('selected_peak') or {}).get('command_deg')
    bounds = result.get('peak_window_mm')
    if peaks:
        positions = [p['position_mm'] for p in peaks]
        lo, hi = min(positions), max(positions)
        margin = max(.001, (hi-lo)*.10) if hi > lo else .05
        bounds = (lo-margin, hi+margin)
    elif not bounds:
        cfg = result.get('scan_config') or {}
        positions = [cfg.get('start_mm'), cfg.get('end_mm')]
        positions.extend(p.get('position_mm') for p in result.get('force_preview') or ())
        positions = [x for x in positions if x is not None and math.isfinite(x)]
        if positions:
            bounds = (min(positions), max(positions))
    with rc_context({'font.sans-serif': ['Microsoft YaHei', 'SimHei', 'DejaVu Sans'], 'axes.unicode_minus': False}):
        fig = Figure(figsize=(11.1, 3.25), layout='constrained')
        force_ax, kt_ax, ax = fig.subplots(1, 3)
        draw_angle_peak_panels((force_ax, kt_ax), angles, result, compact=True)
        ax.set_gid('peak-positions')
        ax.set_title(('【模拟数据】' if result.get('simulated') else '')+title, loc='left', pad=12)
        shifted = has_applied_shift(result.get('force_alignment') or {})
        ax.set(xlabel='峰位置（对齐后） / mm' if shifted else '峰位置（磁栅相对位置） / mm', ylabel='去回程平均力 / N')
        if bounds and bounds[0] < bounds[1]:
            ax.set_xlim(*bounds)
        ax.grid(alpha=.20)
        if peaks:
            labels = []
            for point in peaks:
                position, force = point['position_mm'], point['mean_force_N']
                angle = f"{point['command_deg']:g}°"
                final = point['command_deg'] == selected_angle
                series = angle+'（最终取值）' if final else angle
                color = '#aa2539' if final else '#176a65'
                ax.plot(position, force, linestyle='none', marker='D' if final else 'o', color=color,
                        markersize=7 if final else 5, zorder=4 if final else 3, clip_on=False, label=series)
                labels.append(((position, force), angle, series, color))
            ax.margins(y=.18)
            ax.ticklabel_format(axis='both', style='plain', useOffset=False)
            _label_force_peaks(ax, labels)
        else:
            ax.set_yticks([])
            ax.text(.5, .5, '取值区间内无峰', ha='center', va='center', transform=ax.transAxes)
        image = assets.figure_image(image_path, fig)
        fig.clear()
    caption = '红色菱形为最终取值点。' if selected_angle is not None else ''
    if skipped:
        caption += '无峰角度为 '+'、'.join(f'{a:g}°' for a in skipped)+'。'
    return image+'<p>'+caption+assets.link(image_path, '下载三联图（PNG）')+'</p>'


def _thrust_scan_section(assets, folder, result):
    from prod_thrust_scan import FORCE_PLOT, KT_PLOT, PEAK_FILE, PAIR_FILE, angle_decisions, read_pairs, thrust_plots
    path = assets.folder/folder
    decisions = angle_decisions(result)
    window = result.get('peak_window_mm')
    parts = []
    chosen = result.get('selected_peak')
    alignment = result.get('force_alignment')
    if alignment:
        from prod_thrust_alignment import PER_ANGLE_ALGORITHM, alignment_caption, shift_label
        if alignment.get('algorithm') == PER_ANGLE_ALGORITHM:
            parts.append('<p><b>分角度水平对齐</b>　每个角度单独计算去回程的相对错位。'
                         '仅平移力曲线，按对齐后的位置取平均力。电流在原磁栅坐标上按峰位插值，磁栅零点不变。</p>'
                         '<div style="overflow-x:auto"><table><thead><tr><th>电角度</th><th>估计错位 mm</th>'
                         '<th>实际相对位移 mm</th><th>去程平移 mm</th><th>回程平移 mm</th>'
                         '<th>对齐状态</th></tr></thead><tbody>')
            for row in alignment['angles']:
                estimate = row['estimated_shift_mm']
                value = f'{estimate:+.3f}' if estimate is not None else '—'
                state = '已对齐' if row['status'] == 'applied' else shift_label(row)+'（'+row['reason']+'）'
                parts.append(f"<tr><td>{row['command_deg']:g}°</td><td>{value}</td>"
                             f"<td>{row['shift_mm']:+.3f}</td><td>{row['forward_shift_mm']:+.4f}</td>"
                             f"<td>{row['reverse_shift_mm']:+.4f}</td><td>{escape(state)}</td></tr>")
            parts.append('</tbody></table></div>')
        else:
            parts.append('<p><b>水平对齐</b>　'+escape(alignment_caption(alignment))+'</p>')
        if alignment.get('algorithm') != PER_ANGLE_ALGORITHM and alignment.get('status') == 'applied':
            estimates = '，'.join(f"{item['command_deg']:g}° {item['estimated_shift_mm']:+.3f} mm"
                                 for item in alignment['angles'])
            parts.append(f"<p>各角度相对错位为 {estimates}。采用中位数 {alignment['shift_mm']:+.4f} mm。"
                         "仅平移力曲线，按对齐后的位置取平均力。电流在原磁栅坐标上按峰位插值，磁栅零点不变。</p>")
    if decisions:
        fields = (('command_deg','给定角 °'), ('position_mm','峰位置 mm'), ('pair_count','区间内配对点数' if window else '配对点数'),
                  ('forward_force_N','去程力 N'), ('reverse_force_N','回程力 N'), ('mean_force_N','平均力 N'),
                  ('forward_current_A','去程电流 A'), ('reverse_current_A','回程电流 A'),
                  ('mean_current_A','平均电流 A'), ('kt_N_per_A','Kt (N/A)'))
        parts.append('<div style="overflow-x:auto"><table><thead><tr>'+''.join('<th>'+label+'</th>' for _,label in fields)
                     +'<th>取值</th></tr></thead><tbody>')
        for p in decisions:
            final = p == chosen
            cells = ''.join('<td>'+(format(p[key], '.7g') if p.get(key) is not None else '—')+'</td>' for key, _ in fields)
            verdict = ('无峰：'+escape(p['skip_reason']) if 'skip_reason' in p else
                       '最终力峰（待补测电流）' if final and p.get('kt_N_per_A') is None else
                       '<b>最终采用</b>' if final else '本角度峰值')
            parts.append(('<tr style="background:#e2f3e9">' if final else '<tr>') + cells
                         + '<td>'+verdict+'</td></tr>')
        parts.append('</tbody></table></div>')
    if chosen and chosen.get('kt_N_per_A') is not None:
        p = chosen
        parts.append(f"<p><b>最终计算</b>　{p['command_deg']:g}°，x = {p['position_mm']:.7g} mm。"
                     f"F平均 = ({p['forward_force_N']:.7g} + {p['reverse_force_N']:.7g}) / 2 = {p['mean_force_N']:.7g} N。"
                     f"I平均 = ({p['forward_current_A']:.7g} + {p['reverse_current_A']:.7g}) / 2 = {p['mean_current_A']:.7g} A。"
                     f"Kt = {p['mean_force_N']:.7g} / {p['mean_current_A']:.7g} = <b>{p['kt_N_per_A']:.7g} N/A</b>。</p>")
    if result.get('force_pairing'):
        intervals = result.get('force_intervals') or []
        if intervals:
            parts.append('<details class="report-detail"><summary>去回程力缺口与补测区间</summary><table><thead><tr><th>电角度</th>'
                         '<th>方向</th><th>初测缺口 / mm</th><th>缺口原因</th><th>补测取力</th></tr></thead><tbody>')
            for event in intervals:
                direction = '去程' if event['leg'] == 'forward' else '回程'
                status = '待补测，缺口保留'
                if event['attempt'] is not None:
                    status = f"第 {event['attempt']} 次补测，区间内 {event['sample_count']} 个实测位置"
                    if event.get('current_pending'):
                        status += '，补点电流待补测'
                parts.append(f"<tr><td>{event['command_deg']:g}°</td><td>{direction}</td>"
                             f"<td>{event['lo_mm']:.4f} 至 {event['hi_mm']:.4f}</td>"
                             f"<td>{escape(event.get('reason',''))}</td><td>{status}</td></tr>")
            parts.append('</tbody></table></details>')
        if result.get('force_retest_angles'):
            parts.append('<p>本项按缺失角度自动补测。仍有缺项时可恢复本工件零点，点击本项“继续”。</p>')
    audit = result.get('current_retest') or {}
    if audit.get('original_missing') or audit.get('pending') or audit.get('points'):
        parts.append('<details class="report-detail"><summary>电流补测记录'
                     f'（待补测 {int(audit.get("pending") or 0)} 点）</summary>'
                     + current_retest_html(result, path) + '</details>')
    models = {}
    if (path/PAIR_FILE).is_file():
        try:
            models = thrust_plots(path, result, read_pairs(path), models_only=True, force_only=True)
        except (OSError, ValueError, TypeError, KeyError, IndexError):
            pass  # The saved chart remains available when the point table is incomplete.
    parts.append(assets.image(Path(folder)/(FORCE_PLOT+'.png'), models.get(FORCE_PLOT)))
    overview = _peak_position_chart(assets, folder, result)
    parts.append(overview or assets.image(Path(folder)/(KT_PLOT+'.png')))
    if not decisions and (result.get('scan_config') or {}).get('angles_deg'):
        recorded = '、'.join(f'{a:g}°' for a in result['scan_config']['angles_deg'])
        parts.append(f'<p class="muted">记录角度 {recorded} · 暂无峰值数据</p>')
    parts.append('<p>'+''.join(assets.link(Path(folder)/name, label) for name, label in
                 (('自动往返原始数据/points.csv', '下载全部原始力点与采样状态'), (PAIR_FILE, '下载全部位置的去回程力与平均值'), (PEAK_FILE, '下载各角度取峰明细'), ('结果.json', '推力系数结果 JSON')))+'</p>')
    return ''.join(parts)


def _show_result_summary(task, result):
    if not result.get('summary') or result.get('calibration_schema') == KB_B_SWEEP_SCHEMA:
        return False
    return task != 'thrust_scan' or not (result.get('angle_peaks') or result.get('skipped_angles'))


def _report_note(task, note):
    if task == 'hall' and note == '未配置产品误差公差；显示测量与验证结果，不判定产品合格':
        return '霍尔位置误差的产品公差尚未配置，此处列示测量与验证数值。'
    return note


def quality_caption(task, record):
    """Keep a generated current/Hall regression separate from model validation."""
    if record.get('state') != 'completed':
        return '—'
    result = record.get('result') or {}
    if task == 'thrust_scan' and (result.get('current_retest') or {}).get('pending'):
        return '电流待补测'
    if task == 'elec_alignment' and (result.get('force_compensation') or {}).get('state') == 'pending':
        return '等待齿槽力与摩擦力基线'
    if task == 'phase_hall' and result.get('quality_assessment', 'not_assessed') == 'not_assessed':
        # Older phase/Hall files also had no model-quality criteria: their
        # quality_valid flag only meant that regressions could be computed.
        return '质量未判定（请核对曲线与残差）'
    return '检查通过（非产品判定）' if record.get('quality_valid') else '需复核'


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
                if task == 'hall' and record.get('state') == 'completed' and record.get('result'):
                    from prod_workflow import spatial_hall_result
                    checked = spatial_hall_result(record['result'], task_folder, only_if_coverage_stale=True)
                    if checked is not record['result']:
                        record.update(result=checked, quality_valid=checked['quality_valid'])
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
                    if task == 'thrust_scan':
                        from prod_thrust_scan import refresh_force_samples
                        result = refresh_force_samples(task_folder, result, obj.recipe_for(task).get('profile'))
                        if result.get('peak_window_mm') and result.get('error'):
                            record.update(state='failed', error=result['error'])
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
                    if task == 'hall' and board.CHECK in result:
                        if (not isinstance(result[board.CHECK], dict) or result[board.CHECK].get('source_started') != record.get('started')
                                or obj.simulate or not board.measurement(result)):
                            result.pop(board.CHECK, None)
                            result['board_check_error'] = '复测来源与当前标定不匹配'
                    if task == 'hall' and result.get('position_cos_lut'):
                        cos.restore_proof(task_folder, result, record, obj.recipe_for(task), obj.simulate)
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
        if record is None or task not in (*TASKS, 'thrust') or record.get('state') not in ('failed','stopped'):
            raise ValueError('本项没有需要继续的断点；已完成或尚未开始的项目不能续测')
        if self.layout == 2 and record.get('folder') not in category_names(task):
            raise ValueError('该记录不是当前输出结构，不能续测')
        folder=(self.folder/record['folder']).resolve()
        if folder.parent!=self.folder:
            raise ValueError('工件记录包含无效任务路径')
        if task=='thrust':
            if not (folder/'推力断点.json').is_file():
                raise ValueError('未找到推力断点文件')
        elif task=='phase_hall':
            if not (folder/'电流霍尔断点.json').is_file() and not (folder/'config.json').is_file():
                raise ValueError('未找到电流霍尔断点或原采集配置')
        elif task=='hall' and (folder/'三档往返.json').is_file():
            from prod_force_sweep import load_plan
            load_plan(folder)  # At a speed boundary the next pass may have no raw file yet.
        elif task=='hall':
            from prod_workflow import pending_hall_node_retry
            if not pending_hall_node_retry(folder):
                points=folder/'原始数据'/'hall_step_points.csv'
                if not points.is_file():
                    raise ValueError('未找到霍尔联测断点；上次没有完成任何测点，请重新开始测量')
                with points.open(encoding='utf-8-sig',newline='') as handle:
                    if not list(csv.DictReader(handle)):
                        raise ValueError('上次没有完成任何测点，不能从断点继续')
        from prod_timing import prepare_timed_resume
        prepare_timed_resume(record)
        record.update(state='running',error='',attempts=record.get('attempts',1)+1)
        self._save_measurement_change(task if task == 'hall' else None)
        return folder

    def set_origin(self,reference_mm,axis_sign,motion_origin=None):
        self._preserve_legacy_context()
        if self.data.get('origin') != dict(reference_mm=reference_mm,axis_sign=axis_sign):
            self.data.pop('origin_motion', None)
        self.data['origin']=dict(reference_mm=reference_mm,axis_sign=axis_sign)
        if motion_origin is not None:self.data['origin_motion']=motion_origin
        self.save()

    def start(self, task, *, standalone=False):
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
                archived = archive_category(self.folder/name)
                if archived is not None and archived_context is not None and previous.get('folder') == name:
                    archived_context['folder'] = str(archived.relative_to(self.folder))
                    self.data.setdefault('measurement_history', []).append(archived_context)
            if task == 'hall':
                # Force and Hall are one experiment, exported into two folders.
                # Remove the old force tables from the active report immediately.
                archive_category(self.folder/FORCE_DIR)
            folder.mkdir(parents=True, exist_ok=True)
            self.data['measurements'][task] = dict(
                state='running', standalone=standalone, title={**LEGACY_TASKS,**TASKS}[task], folder=CATEGORY[task],
                started=datetime.now().isoformat(timespec='microseconds'),
                attempts=int(previous.get('attempts', 0))+1, **self._capture_context())
            if task == 'phase_hall' and not standalone and self.data['measurements'].get('hall'):
                from prod_phase_resume import hall_source
                self.data['measurements'][task]['hall_source'] = hall_source(self.data['measurements']['hall'])
            self._save_measurement_change(task if task == 'hall' else None)
            return folder
        folder = self.folder/(task+'_'+datetime.now().strftime('%H%M%S_%f'))
        folder.mkdir()
        self.data['measurements'][task] = dict(state='running', standalone=standalone, title={**LEGACY_TASKS,**TASKS}[task], folder=folder.name,
                                              started=datetime.now().isoformat(timespec='microseconds'), **self._capture_context())
        self._save_measurement_change(task if task == 'hall' else None)
        return folder

    def refresh_vector_compensation(self):
        from prod_vector_reprocess import refresh_vector_compensation
        return refresh_vector_compensation(self)

    def _save_measurement_change(self, task):
        try:
            # A standalone first experiment must not regenerate another
            # measurement's derived results from the new force baseline.
            if task == 'elec_alignment' or (task == 'hall' and not self.data['measurements']['hall'].get('standalone')):
                self.refresh_vector_compensation()
        finally:
            # A failed/locked derived export must not lose the new acquisition
            # state or the archive identity. A refreshed load retries publication.
            self.save()

    def complete(self, job):
        from prod_timing import save_elapsed
        record = self.data['measurements'][job.task]
        save_elapsed(record, job)
        if job.task == 'thrust_scan' and job.state == 'completed':
            record.pop('current_retest_active', None)
        record.update(state=job.state, error=job.error, finished=datetime.now().isoformat(timespec='seconds'),
                      result=job.result, quality_valid=bool(job.result and job.result.get('quality_valid', False)))
        if job.task == 'hall' and job.state == 'completed' and (job.result or {}).get('position_node_retests'):
            record['recipe'] = copy.deepcopy(job.result['recipe'])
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
                 FORCE_REPORT_META, CURVE_VIEWER_META, REPORT_LAYOUT_META,
                 '<style>body{font:16px Microsoft YaHei,sans-serif;color:#24344b;background:#f1f5f9;margin:40px auto;max-width:1100px;padding:20px}section{background:white;padding:24px;margin:18px 0;border-radius:10px}table{border-collapse:collapse;width:100%}td,th{text-align:left;border-bottom:1px solid #ddd;padding:10px}img{max-width:100%}.muted{color:#65758b}h1{margin-bottom:4px}</style>',
                 _COMPACT_REPORT_STYLE,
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
            if task == 'thrust_scan' and ((record.get('result') or {}).get('current_retest') or {}).get('pending'):
                label += ' · 电流待补测'
            elif state == 'completed' and task == 'elec_alignment' and ((record.get('result') or {}).get('force_compensation') or {}).get('state') == 'pending':
                label = quality_caption(task, record)
            elif state == 'completed' and task == 'phase_hall':
                label = '测量完成 · '+quality_caption(task, record)
            elif state == 'completed' and not record.get('quality_valid'):
                label = '测量完成 · 采集数据需复核' if task == 'hall' else '数据需复核'
            parts.append('<section><h2>'+escape(title)+' · '+escape(label)+'</h2>')
            if record and task != 'thrust_scan':
                parts.append('<p>本项采集参数：'+escape(recipe_caption(self.recipe_for(task)))+'</p>')
            result = record.get('result') or {}
            if task == 'hall' and result:
                result = dict(result, recipe=result.get('recipe') or self.recipe_for(task),
                              simulated=bool(info.get('simulated') or result.get('simulated')))
            board_record = task == 'hall' and board.applicable(result)
            if board_record:
                parts.append(board.html(result,record['folder'],assets.link))
                if result.get('series'):
                    parts.append(_hall_position_image(result))
            if state == 'completed' and ((task == 'force' and not combined_hall) or (task == 'hall' and combined_hall)):
                source = {'force': result} if task == 'force' else result
                assessment = saved_force_assessment(self.folder/record['folder'], self.recipe_for(task), source)
                parts.append(force_acceptance_html(assessment))
            if _show_result_summary(task, result) and not board_record:
                parts.append('<p>'+escape(result['summary']).replace('\n','<br>')+'</p>')
            if record.get('error'):
                parts.append('<p>'+escape(record['error'])+'</p>')
            for note in result.get('notes', []):
                parts.append('<p class="muted">'+escape(_report_note(task, note))+'</p>')
            relative = record.get('folder')
            if relative and _is_vector_result(result):
                parts.append(_vector_section(assets, relative, result))
            elif relative and task == 'thrust_scan' and result:
                parts.append(_thrust_scan_section(assets, relative, result))
            elif relative:
                if not board_record:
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
            if task == 'thrust_scan' and relative:
                from prod_measured_force_report import measured_force_html
                parts.append(measured_force_html(assets, relative, result))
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
                 FORCE_REPORT_META, CURVE_VIEWER_META, REPORT_LAYOUT_META,
                 '<meta name="hall-time-compensation-run" content="'+escape(run_token, quote=True)+'">',
                 '<style>body{font:16px Microsoft YaHei,sans-serif;color:#24344b;background:#f1f5f9;margin:40px auto;max-width:1100px;padding:20px}section{background:white;padding:24px;margin:18px 0;border-radius:10px}table{border-collapse:collapse;width:100%}td,th{text-align:left;border-bottom:1px solid #ddd;padding:8px}img{max-width:100%}.muted{color:#65758b}h1{margin-bottom:4px}a{color:#126bb0;margin-right:14px}</style>',
                 _COMPACT_REPORT_STYLE,
                 '<h1>'+('【模拟数据】' if info.get('simulated') else '')+'电机编号 '+escape(str(info.get('serial')))+'</h1>',
                 '<p class="muted">当前工件设置：'+escape(info['recipe']['motor_size'])+' · Motor '+str(info['recipe']['motor_id'])+
                 ' · 行程 0～'+str(info['recipe']['end_mm'])+' mm · 最近更新 '+escape(summary['updated'])+'</p>',
                 '<p>本报告列示最近一次测量。上一次测量保存在“'+SUMMARY_DIR+'/历史”。'
                 '实验 1 的力学判定使用采集时的电机规格和对应行程区间。</p>',
                  _REPORT_SHARING_NOTE,
                  '<p>'+link(SUMMARY_DIR+'/汇总.json','汇总 JSON')+link(f'{hall_name}/结果.json','齿槽力、摩擦力与霍尔位置标定结果')+
                  link('电流影响霍尔/结果.json','电流—霍尔原始结果')+
                  link('电角度标定/结果.json','电角度标定结果')+
                  link('推力系数测量/结果.json','推力系数测量结果')+
                  (link('推力系数/结果.json','历史独立推力实验') if 'thrust' in info['measurements'] else '')+'</p>',
                  flash_report_section(self.folder, info, live_path=self.report_path() if output is None else None)]

        labels = {'not_started':'未测','running':'测量中','completed':'测量完成','failed':'失败','stopped':'已停止'}
        for task, title in _report_tasks(info['measurements']):
            if task == 'force':
                continue  # Force is already displayed with Hall in this record layout.
            record = info['measurements'].get(task, {})
            state = record.get('state', 'not_started')
            label = labels.get(state, state)
            if task == 'thrust_scan' and ((record.get('result') or {}).get('current_retest') or {}).get('pending'):
                label += ' · 电流待补测'
            elif state == 'completed' and task == 'elec_alignment' and ((record.get('result') or {}).get('force_compensation') or {}).get('state') == 'pending':
                label = quality_caption(task, record)
            elif state == 'completed' and task == 'phase_hall':
                label = '测量完成 · '+quality_caption(task, record)
            elif state == 'completed' and not record.get('quality_valid'):
                label = '测量完成 · 采集数据需复核' if task == 'hall' else '数据需复核'
            result = record.get('result') or {}
            completed_dynamic = task == 'hall' and dynamic_hall
            if task == 'hall' and result:
                result = dict(result, recipe=result.get('recipe') or self.recipe_for(task),
                              simulated=bool(info.get('simulated') or result.get('simulated')))
            parts.append('<section><h2>'+escape(title)+' · '+escape(label)+'</h2>')
            if record and task != 'thrust_scan':
                parts.append('<p>本项采集参数：'+escape(recipe_caption(self.recipe_for(task)))+'</p>')
            if task == 'hall' and board.applicable(result):
                parts.append(board.html(result, hall_name, link))
                if result.get('series'):
                    parts.append(_hall_position_image(result))
            if task == 'hall' and force_assessment is not None:
                parts.append(force_acceptance_html(force_assessment))
                cover = result.get('sampling_coverage') or {}
                legs = cover.get('force_valid_per_leg') or {}
                if all(k in cover for k in ('planned_per_leg', 'valid_pairs', 'pair_denominator', 'hall_recorded', 'hall_planned')):
                    counts = (('去程有效力', legs.get('outbound', '—'), cover['planned_per_leg']),
                              ('回程有效力', legs.get('return', '—'), cover['planned_per_leg']),
                              ('共同范围配对', cover['valid_pairs'], cover['pair_denominator']),
                              ('霍尔触发点', cover['hall_recorded'], cover['hall_planned']))
                    detail = '，'.join(f'{label} {escape(str(value))}/{escape(str(total))}' for label, value, total in counts)
                    parts.append('<p>采集覆盖率（每项须达到 90%）　'+detail+'。</p>')
            if completed_dynamic:
                parts.append(_report_force_alignment(self.folder, hall_recipe, info['simulated'], info, runs=comparison_runs))
            if _show_result_summary(task, result):
                text = escape(result['summary']).replace('\n','<br>')
                if task == 'hall' and board.applicable(result):
                    text = escape((result.get('force') or {}).get('summary','')).replace('\n','<br>')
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
                    position_runs = None if board.applicable(result) else (position_error_runs(hall_folder, result, comparison_runs) or None)
                    if output is None:
                        try:
                            _upgrade_hall_speed_plot(hall_folder, result, info['simulated'], comparison_runs, position_runs)
                        except (OSError, ValueError, KeyError, TypeError, ImportError, RuntimeError) as exc:
                            parts.append('<p class="muted">多速度测量曲线更新失败：'+escape(str(exc))+'</p>')
                from prod_calibration import hall_table_filename
                table_name = hall_table_filename(result)
                table_label = '组 10 位置补偿表' if result.get('position_lut') else '历史标定数据'
                parts.append('<p>'+link(f'{hall_name}/{table_name}', table_label)+
                             ('' if board.applicable(result) else
                              link(f'{hall_name}/位置误差.csv','标定档位置误差表' if position_runs else '位置误差表'))+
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
                                 '<th>全行程平均动摩擦力幅值（N）</th></tr>')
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
                    if not board.applicable(result) and (position_runs or result.get('series')):
                        parts.append(_hall_position_image(result, position_runs=position_runs))
                parts.append(hall_adc_parameter_html(result, raw_force_details=completed_dynamic))
                limited_table = result.get('alignment_position_lut') or result.get('position_lut') or {}
                if bounds := limited_table.get('alignment_range'):
                    start, end = bounds['stroke_mm']
                    parts.append(f'<p>板端组 10 使用回折前的 {limited_table["count"]} 点一维表。'
                                 f'实验三有效行程 {start:g} 至 {end:g} mm。'+
                                 link(f'{hall_name}/位置补偿表.csv', '下载局部位置表')+
                                 link(f'{hall_name}/位置补偿表_0x0A下发预览.json', '组 10 下发预览')+'</p>')
                if result.get('position_lut'):
                    table = result['position_lut']
                    if is_direct_table(table):
                        local = result.get('full_position_lut') or table
                        parts.append(
                            f"<p>本地位置表共 {local['count']} 点，间距 0.1 mm，板端零角 {table['zero_rad']:.8g} rad。"
                            f"板端 Flash 组 10（<code>0x0A</code>）"
                            f"从零点下发 {table['count']} 点，每码 0.1 mm，载荷 {table['count']} B，"
                            f"CRC32=<code>0x{int(table['crc32']):08X}</code>。</p>"
                        )
                    else:
                        parts.append(f"<p>板端零角 {table['zero_rad']:.8g} rad，0.1 mm 间距，共 {len(table['offset_um'])} 个位置节点。去程按磁栅减原始霍尔位置制表，回程独立验证。</p>")
                if result.get('firmware_coefficients'):
                    parts.append(hall_parameter_reference_html(result))
                    parts.append('<table><tr><th>参数</th><th>数值</th></tr>')
                    for key, value in result['firmware_coefficients'].items():
                        parts.append('<tr><td>'+escape(key)+'</td><td>'+format(value,'.12g')+'</td></tr>')
                    parts.append('</table>')
            elif task == 'thrust_scan':
                if result:
                    parts.append(_thrust_scan_section(assets, record['folder'], result))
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
                parts.append(_current_comp_nine_point_html(result))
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
            if task == 'thrust_scan' and record.get('folder'):
                from prod_measured_force_report import measured_force_html
                parts.append(measured_force_html(assets, record.get('folder'), result))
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


def _finite_value(value):
    try:
        value = float(value)
    except (TypeError, ValueError):
        return math.nan
    return value if math.isfinite(value) else math.nan


def _finite_values(values):
    return list(filter(math.isfinite, map(_finite_value, values or ())))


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
    if task == 'thrust_scan':
        values = {key: result[key] for key in ('measurement_schema', 'peak_window_mm', 'angle_peaks',
                                                'skipped_angles', 'selected_peak', 'force_alignment') if key in result}
        if (result.get('scan_config') or {}).get('angles_deg'):
            values['angles_deg'] = result['scan_config']['angles_deg']
        return values
    if task == 'elec_alignment' and result.get('calibration_schema') == KB_B_SWEEP_SCHEMA:
        return {key: result.get(key) for key in (
            'calibration_schema', 'sweep_mode', 'coarse_best_b_deg', 'medium_best_b_deg',
            'actual_speed_mm_s', 'best_b_deg', 'best_k_board', 'best_b_board',
            'best_net_force_N', 'best_forward_mean_N', 'best_reverse_mean_N',
            'best_kt_N_per_A', 'k_board_rad_per_mm', 'position_datum',
            'position_lut_crc', 'thermal_pauses', 'kb_flash_receipt',
        ) if key in result}
    if task == 'elec_alignment' and _is_vector_result(result):
        parameters = {key: result.get(key) for key in ('calibration_schema', 'fit', 'thrust_points', 'thrust_fit')}
        parameters['thrust_formula_version'] = result.get('thrust_formula_version', 1)
        if 'force_compensation' in result:
            parameters['force_compensation'] = result['force_compensation']
        return parameters
    if task == 'hall':
        values = dict(hall_adc=hall_adc_parameter_summary(result))
        if result.get('sampling_coverage'):
            values['sampling_coverage'] = result['sampling_coverage']
        if board.is_medium(result) and result.get('position_cos_lut'):
            values['position_cos_lut'] = result['position_cos_lut']
        if board.applicable(result):
            values['position_status'] = board.caption(result)
            if v := board.measurement(result):
                values['board_validation'] = {k:x for k,x in v.items() if k != 'series'}
        if result.get('position_lut'): values['position_lut'] = result['position_lut']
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
                    ' N，全行程平均摩擦力幅值 '+_fmt(force.get('friction_mean_abs_N'))+' N</p>')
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
    """Recover a single-speed folded capture from its own unmodified measurements."""
    trimmed = bool((result.get('rail_end_truncation') or {}).get('applied'))
    error = result.get('hall_fit_error') or ''
    failed_fold = result.get('hall_fitted') is False and '回折' in error
    if (not (trimmed or failed_fold or result.get('host_adc_path')) or result.get('speed_sweep')
            or result.get('recipe') != recipe or result.get('simulated') is not simulated):
        return result
    from prod_workflow import combined_result, _with_hall_force
    from prod_dynamic_sampling import read_analysis_force_rows
    from prod_sequence import result_ready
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
    if (not fresh.get('position_lut')
            or not fresh['sampling_coverage']['sufficient']):
        return result
    previous_force = result.get('force') or {}
    source_hash = (fresh['force'].get('alignment') or {}).get('input_sha256')
    previous_alignment = previous_force.get('alignment') or {}
    if (source_hash and previous_alignment.get('input_sha256') == source_hash
            and previous_alignment.get('revision') == fresh['force']['alignment'].get('revision')):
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
        tables = ('位置补偿表.csv', '位置补偿表_0x0A下发预览.json')
        if fresh.get('position_cos_lut'):
            tables += ('位置COS补偿表.json', '位置COS补偿表.csv', '位置COS补偿表.svg')
        outputs = (*tables, '位置误差.csv', '霍尔两路原始ADC.csv', '霍尔ADC重要参数.json',
                   '霍尔ADC重要参数.csv', '测量曲线.svg', '测量曲线.png', '结果.json')
        if trimmed:
            # Retain the original partial-stroke model and plots as a set before publishing the full-stroke model.
            from shutil import copy2
            legacy = folder/'历史_末端截断板表'
            old_files = ('位置补偿表.csv', '位置补偿表_0x0A下发预览.json', '位置补偿表_差分下发预览.json')
            if not legacy.exists():
                snapshot = stage/legacy.name
                snapshot.mkdir()
                for name in (*old_files, *outputs):
                    if (folder/name).is_file():
                        copy2(folder/name, snapshot/name)
                snapshot.rename(legacy)
            for name in old_files:
                if (folder/name).is_file():
                    (folder/name).replace(legacy/name)
        for name in outputs:
            (stage/name).replace(folder/name)
    return fresh


def write_direct_position_table(folder, table, full_table=None):
    local = full_table or table
    fine_list = local.get('fine_offset_um') or [c * 100 for c in local['codes']]
    csv_rows(folder/'位置补偿表.csv', [
        dict(节点=i, 霍尔原始位置mm=knot_raw_mm(local, i),
             实测精细补偿mm=round(f_um * 0.001, 4), 实测精细补偿um=f_um,
             精细对应磁栅位置mm=round(knot_raw_mm(local, i) + f_um * 0.001, 4),
             偏移码_0p1mm每码=c, 下发补偿量mm=round(c * 0.1, 1) if i < table['count'] else '',
             对应磁栅位置mm=round(knot_raw_mm(local, i) + c * 0.1, 4),
             去程实测帧数=n, 补偿来源='去程实测' if n else '沿用末档', 列入组10='是' if i < table['count'] else '否')
        for i, (c, f_um, n) in enumerate(zip(local['codes'], fine_list, local['outbound_counts'], strict=True))
    ])
    preview = dict(schema=table.get('schema'), enable=table['enable'], count=table['count'],
                   wire_bytes=table['count'], unit_mm_per_code=0.1, codes=table['codes'],
                   code_initializer=table.get('code_initializer'), crc32=table['crc32'], zero_rad=table['zero_rad'])
    if table.get('alignment_range'):
        preview.update(alignment_range=table['alignment_range'], datum=table['datum'])
    save_json(folder/'位置补偿表_0x0A下发预览.json', preview)


def export_measurement(folder, task, result, recipe, simulated):
    folder = Path(folder)
    if task == 'hall' and recipe.get('profile') != 'medium':
        for key in ('position_cos_lut', 'cos_error', 'cos_readback'):
            result.pop(key, None)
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
    if task == 'hall' and (result.get('position_lut') or result.get('alignment_position_lut')):
        table = result.get('position_lut') or result['alignment_position_lut']
        if is_direct_table(table):
            write_direct_position_table(folder, table, result.get('full_position_lut'))
        elif is_delta_table(table):
            steps_um = [table['base_um'], *table['delta_um']]
            csv_rows(folder/'位置补偿表.csv', [
                dict(节点=i, 霍尔原始位置mm=knot_raw_mm(table, i),
                     相邻差分um=steps_um[i], 相邻差分mm=round(steps_um[i] * 0.001, 3),
                     补偿量um=q, 对应磁栅位置mm=round(knot_raw_mm(table, i) + q / 1000.0, 4),
                     去程实测帧数=n)
                for i, (q, n) in enumerate(zip(table['offset_um'], table['outbound_counts']))
            ])
            save_json(folder/'位置补偿表_差分下发预览.json', dict(
                schema=table.get('schema'),
                enable=table['enable'],
                count=table['count'],
                wire_bytes=table['count'] + 1,
                base_um=table['base_um'],
                delta_um=table['delta_um'],
                delta_mm=table.get('delta_mm'),
                delta_mm_initializer=table.get('delta_mm_initializer'),
                crc32=table['crc32'],
                zero_rad=table['zero_rad'],
            ))
        else:
            csv_rows(folder/'位置补偿表.csv', [dict(节点=i, 霍尔原始位置mm=(table['first_index']+i)/10,
                补偿量um=q, 对应磁栅位置mm=(table['first_index']+i)/10+q/1000, 去程实测帧数=n)
                for i,(q,n) in enumerate(zip(table['offset_um'], table['outbound_counts']))])
    if task == 'hall' and result.get('position_lut'):
        board.write_errors(folder, result)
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
        if result.get('position_lut') and recipe.get('profile') == 'medium':
            result.pop('cos_error', None)
            result.pop('position_cos_lut', None)
            try:
                result['position_cos_lut'] = cos.generate(folder, result, recipe, simulated)
            except (ValueError, TypeError, KeyError, OSError, csv.Error) as exc:
                result['cos_error'] = str(exc)
            save_json(folder/'结果.json', dict(result, recipe=recipe, simulated=simulated, task=task))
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
            position_runs = None if board.applicable(result) else (position_error_runs(folder, result, comparison_runs) or None)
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


def _plot_pair_line(axis, segments, field, style, *, label, color, alpha=1.0):
    xs, ys = [], []
    for segment in segments:
        if xs:
            xs.append(math.nan)
            ys.append(math.nan)
        xs.extend(p['target_stroke_mm'] for p in segment)
        # Some historical pairs contain only the derived cogging and friction forces.
        ys.extend(_finite_value(p.get(field)) for p in segment)
    if any(map(math.isfinite, ys)):
        axis.plot(xs, ys, style, label=label, color=color, alpha=alpha, markersize=3)


def write_force_alignment(folder, force, simulated=False, *, speed_mm_s=1., model_only=False, save_tables=True):
    """Export raw and aligned derived tables separately; never edit acquisition CSVs."""
    alignment = force.get('alignment') or {}
    if not model_only:
        folder = Path(folder)
        folder.mkdir(parents=True, exist_ok=True)
    if not model_only and save_tables:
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
    from prod_force_alignment import display_force_segments
    try:
        for axis, key, title in ((axes[0], 'raw_pairs', '水平对齐前（原始去回程位置配对）'),
                                 (axes[1], 'pairs', '水平对齐后（用于计算齿槽力与摩擦力）')):
            segments = display_force_segments(force if key == 'pairs' else dict(force, pairs=force.get(key, [])))
            if key == 'pairs' and alignment.get('status') == 'measured_position':
                title = '按磁栅实测位置配对（用于计算齿槽力与摩擦力）'
            if key == 'pairs' and alignment.get('status') == 'unreliable':
                segments = []
                title = '未得到可靠对齐结果，保留原始记录'
            for field, label, style in (('forward_force_N','去程力','.-'),
                                        ('return_force_N','回程力','.--')):
                _plot_pair_line(axis, segments, field, style, label=label, color=color)
            if not axis.lines:
                reason = '未记录去程或回程力值' if segments else '没有可用的共同位置配对'
                axis.text(.5, .5, reason, transform=axis.transAxes, ha='center')
            axis.axhline(0., color='#d62728', linewidth=1.5, label='0 N 基准线')
            axis.set(title=title, xlabel='工件相对位置 / mm', ylabel='力 / N')
            axis.grid(True, alpha=.2)
            axis.legend()
        fig.suptitle(('【模拟数据】' if simulated else '')+'去回程力水平对齐对比\n'+force_alignment_caption(force), fontsize=10)
        if model_only:
            from prod_report_plot_data import figure_model
            return figure_model(fig)
        fig.canvas.draw()
        from tempfile import TemporaryDirectory
        with TemporaryDirectory(dir=folder) as stage:
            png = Path(stage)/'去回程力_水平对齐对比.png'
            svg = png.with_suffix('.svg')
            fig.savefig(png, dpi=140)
            fig.savefig(svg, metadata={'Description': speed_comparison.PLOT_VERSION})
            png.replace(folder/png.name)
            svg.replace(folder/svg.name)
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


def _hall_segmented_curves(series, direction, fitted):
    """Build NaN-broken (x, before_err, after_err) arrays for one leg so start/end or segments never connect."""
    directions = series.get('direction', [])
    xs_all = series.get('position_mm', [])
    raw_all = series.get('raw_mm', [])
    corr_all = series.get('corrected_mm', [])
    joined_all = series.get('joined')
    seq_all = series.get('hall_seq')
    n = min(len(directions), len(xs_all), len(raw_all), len(corr_all), len(fitted))

    leg_rows = []
    for i in range(n):
        if directions[i] != direction:
            continue
        x, raw, corr = float(xs_all[i]), float(raw_all[i]), float(corr_all[i])
        if not (math.isfinite(x) and math.isfinite(raw) and math.isfinite(corr)):
            continue
        use = bool(fitted[i])
        joined = bool(joined_all[i]) if joined_all and i < len(joined_all) else True
        seq = int(seq_all[i]) if seq_all and i < len(seq_all) else None
        leg_rows.append((x, raw - x, corr - x, use, joined, seq))

    if not leg_rows:
        return [], [], []

    # Determine dominant travel direction for this leg to break on turnarounds / wrap-arounds.
    dx_total = leg_rows[-1][0] - leg_rows[0][0]
    travel_sign = 1.0 if dx_total > 0.2 else (-1.0 if dx_total < -0.2 else 0.0)
    pos, before, after = [], [], []
    prev_x = None
    prev_seq = None
    for idx, (x, err_b, err_a, use, joined, seq) in enumerate(leg_rows):
        disconnected = False
        if idx > 0 and prev_x is not None:
            dx = x - prev_x
            if not joined:
                disconnected = True
            elif seq is not None and prev_seq is not None and seq != prev_seq + 1:
                disconnected = True
            elif abs(dx) > 0.5:
                disconnected = True
            elif travel_sign != 0.0 and dx * travel_sign < -0.15:
                disconnected = True
        if disconnected:
            pos.append(math.nan)
            before.append(math.nan)
            after.append(math.nan)
        pos.append(x)
        before.append(err_b)
        after.append(err_a if use else math.nan)
        prev_x = x
        prev_seq = seq
    return pos, before, after


def _board_position_curves(s, leg):
    """Return measured errors in one coordinate system with identical gaps."""
    fitted = [True] * len(s['direction'])
    xs, raw, blended = _hall_segmented_curves(s, leg, fitted)
    _, _, group10 = _hall_segmented_curves(dict(s, corrected_mm=s['group10_mm']), leg, fitted)
    return (('原始霍尔', '#64748b', xs, raw),
            ('仅组 10', '#d97706', xs, group10),
            ('组 10 + 13 融合', '#1461ba', xs, blended))


def _draw_hall_position_axes(axes, result, position_runs=None, *, show_rmse=False):
    if board.applicable(result):
        s, metrics, measured = board.presentation(result)
        for view, (leg, title, color) in zip(axes, [('outbound','去程','#0369a1'),('return','回程','#087962')]):
            triple = measured and 'group10_mm' in s
            view.axhline(0.,color='#94a3b8', lw=.8)
            if board.is_medium(result):
                view.axvspan(-15.,-14.2,color='#bae6fd',alpha=.35, zorder=0)
            view.set_gid('board-position-'+leg)
            if triple:
                for (name, c, xs, ys), style, width in zip(
                        _board_position_curves(s, leg), ('--', '-.', '-'), (1., 1.65, 1.3)):
                    view.plot(xs, ys, style, color=c, lw=width, label=name+' − 磁栅')
                m = metrics[leg]
                title += (f" · 仅组 10 RMSE {m['group10']['rmse_mm']:.4f} mm"
                          f" · 融合 RMSE {m['after']['rmse_mm']:.4f} mm · ΔRMSE {m['cos_rmse_gain_mm']:+.4f} mm")
            else:
                xs, raw, feedback = _hall_segmented_curves(s, leg, s.get('fit_mask', [True]*len(s.get('direction',[]))))
                if xs:
                    label = '补偿前 · 原始霍尔 − 磁栅' if measured else '板端原始位置 − 磁栅'
                    view.plot(xs, raw, '--', color='#b7791f', lw=1., alpha=.85, label=label)
                if measured:
                    view.plot(xs, feedback, color=color, lw=1.55, label='补偿后 · 板端实际反馈 − 磁栅')
                    a, b = metrics[leg]['before'], metrics[leg]['after']
                    title += (f" · 补偿前 → 补偿后 · RMSE {a['rmse_mm']:.4f} → {b['rmse_mm']:.4f} mm"
                              f" · 最大绝对误差 {a['max_abs_mm']:.4f} → {b['max_abs_mm']:.4f} mm")
                else:
                    title += ' · 制表采集，尚无板端复测'
            view.set(title=title,xlabel='磁栅位置 / mm',ylabel='位置误差 / mm')
            view.grid(alpha=.2)
        return
    if position_runs is not None:
        _draw_hall_speed_errors(axes, position_runs)
        return
    from prod_position_lut import hall_error_plot_data
    s, metrics = hall_error_plot_data(result)
    scope = (result.get('alignment_position_lut') or result.get('position_lut') or {}).get('alignment_range')
    directions = s.get('direction', [])
    fitted = s.get('fit_mask', [True] * len(directions))
    corrected_label = '修正后（局部拟合）' if result.get('hall_partial_fit') else '修正后'
    panels = (
        ('outbound', '去程制表' if (result.get('position_lut')) else '去程拟合', '#d97706', '#1d4ed8'),
        ('return', '回程独立验证', '#d97706', '#0f766e'),
    )
    for view, (direction, label, before_color, after_color) in zip(axes, panels):
        xs, before_err, after_err = _hall_segmented_curves(s, direction, fitted)
        view.set_facecolor('#f8fafc')
        for spine in view.spines.values():
            spine.set_color('#cbd5e1')
        view.axhline(0.0, color='#94a3b8', linestyle=':', linewidth=1.0, zorder=1, label='0 mm 基准')
        if xs:
            view.plot(xs, before_err, '--', color=before_color, linewidth=1.25, alpha=0.9, zorder=2, label='修正前')
            if any(math.isfinite(v) for v in after_err):
                view.plot(xs, after_err, '-', color=after_color, linewidth=1.6, zorder=3, label=corrected_label)
            view.margins(x=0.015, y=0.14)
        if scope:
            start, end = scope['stroke_mm']
            view.set_xlim(*sorted((start, end)))
            label += f'（{start:g} 至 {end:g} mm）'
        if scope or show_rmse:
            values = metrics.get('outbound' if direction == 'outbound' else 'return_validation') or {}
            rmse = _finite_values([(values.get(stage) or {}).get('rmse_mm') for stage in ('before', 'after')])
            if len(rmse) == 2:
                label += f' · RMSE {rmse[0]:.4f} → {rmse[1]:.4f} mm'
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
            _draw_hall_position_axes(axes, result, show_rmse=True)
        else:
            _draw_hall_speed_errors(axes, position_runs, tag_speeds=True)
        for view in axes:
            view.grid(color='#dce5ee', alpha=.55, linewidth=0.75)
            if position_runs is not None:
                continue
            view.legend(loc='best', frameon=True, framealpha=0.92, edgecolor='#cbd5e1', fontsize=9)
        buffer = BytesIO()
        fig.savefig(buffer, format='svg' if position_runs is not None else 'png', dpi=112)
        from prod_report_plot_data import figure_model, plot_binding
        attr, script = plot_binding(figure_model(fig), 'board-position-plot' if board.applicable(result) else 'hall-position-plot')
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
    if board.applicable(result):
        return ('<img id="board-position-plot" alt="全行程同步位置误差" style="width:100%;height:auto" '
                'src="data:image/png;base64,'+uri+'"'+attr+'>'+script)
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
    if task == 'hall':
        samples = ((result.get('series') or {}).get('position_mm') or
                   (result.get('hall_adc') or {}).get('position_mm') or
                   (result.get('force') or {}).get('pairs') or series.get('comparison_runs') or series.get('position_runs'))
    elif task == 'force':
        samples = result.get('pairs')
    else:
        samples = task == 'thrust' and result.get('positions')
    if samples and (assets.folder/relative).is_file():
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
            from prod_force_alignment import display_force_segments
            segments = display_force_segments(result['force'])
            alignment = result['force'].get('alignment') or {}
            if alignment:
                raw = display_force_segments(dict(result['force'], pairs=result['force'].get('raw_pairs', [])))
                _plot_pair_line(axes[2,0], raw, 'forward_force_N', '.-', color=palette.force, label='原始去程力', alpha=.35)
                _plot_pair_line(axes[2,0], raw, 'return_force_N', '.--', color=palette.force, label='原始回程力', alpha=.35)
                axes[2,0].set_title(force_alignment_caption(result['force']), fontsize=9, wrap=True)
            suffix = {'applied': '（对齐后）', 'no_shift': '（对齐后）',
                      'measured_position': '（磁栅位置配对）'}.get(alignment.get('status'), '')
            _plot_pair_line(axes[2,0], segments, 'forward_force_N', '.-', color=palette.force, label='去程力'+suffix)
            _plot_pair_line(axes[2,0], segments, 'return_force_N', '.--', color=palette.force, label='回程力'+suffix)
            _plot_pair_line(axes[3,0], segments, 'cogging_force_N', '.-', color=palette.force, label='齿槽力')
            _plot_pair_line(axes[3,0], segments, 'friction_force_N', '.--', color=palette.force,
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
        from prod_force_alignment import display_force_segments
        color = speed_comparison.speed_palette(speed_comparison.hall_result_speed(result)).force
        segments = display_force_segments(result)
        _plot_pair_line(ax, segments, 'forward_force_N', '.-', color=color, label='去程')
        _plot_pair_line(ax, segments, 'return_force_N', '.--', color=color, label='回程')
        _plot_pair_line(axes[1,0], segments, 'cogging_force_N', '.-', color=color, label='齿槽力')
        _plot_pair_line(axes[1,0], segments, 'friction_force_N', '.--', color=color, label='摩擦力（有符号）')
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
        if result.get('hall_fitted') is False:
            issue = ' · 霍尔位置表未生成'
        elif result.get('sampling_coverage', {}).get('sufficient') is False:
            issue = ' · 采样数据不足，请重测'
        elif board.applicable(result):
            issue = ' · '+('板端全行程复测' if board.measurement(result) else '待板端复测')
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
