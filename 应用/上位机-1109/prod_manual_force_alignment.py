"""Explicit, offline force alignment; captured data and official results stay intact."""
from __future__ import annotations

import copy
import hashlib
import json
import math
import time
import webbrowser
from functools import lru_cache
from html.parser import HTMLParser
from pathlib import Path
import tkinter as tk
from tkinter import ttk

from prod_dynamic_sampling import read_analysis_force_rows
from prod_analysis import located_force
from prod_force_alignment import ALGORITHM, ALIGNMENT_REVISION, display_force_segments
from prod_dynamic_speed import resolve_speed
from prod_force_speed_comparison import chart_pair_points, hall_result_speed, speed_label, speed_palette
from prod_recipes import production_config
from prod_report import save_json, write_force_alignment, force_alignment_caption
from prod_workflow import force_result, spatial_hall_result, unaligned_hall_result


class _CompensationReportHeader(HTMLParser):
    token = ''

    def handle_starttag(self, tag, attrs):
        if tag == 'meta':
            fields = dict(attrs)
            if fields.get('name') == 'hall-time-compensation-run':
                self.token = fields.get('content', '')


@lru_cache(maxsize=8)
def _report_token(path, mtime_ns, size):
    # The run token precedes embedded images. Cache per file revision for Tk's polling loop.
    parser = _CompensationReportHeader()
    with path.open('rb') as stream:
        parser.feed(stream.read(8192).decode('utf-8-sig', errors='ignore'))
    return parser.token


def calculate_manual_alignment(folder, recipe, result, simulated=False):
    """Always restart from immutable acquired samples, including on repeated clicks."""
    folder = Path(folder)
    raw_path = folder/'原始数据/force_points.csv'
    raw_bytes = raw_path.read_bytes()
    rows = read_analysis_force_rows(raw_path)
    if not rows or not any(r.get('acquisition_mode') == 'continuous_position_trigger' for r in rows):
        raise ValueError('当前记录没有连续往返原始力数据，不能执行水平对齐')
    base = unaligned_hall_result(result, folder)
    old_force = base.get('force') or {}
    expected = old_force.get('counts', {}).get('total')
    force = force_result(rows, expected, float(recipe.get('settings', {}).get('hall_arrival_mm', .05)), align=True)
    derived = copy.deepcopy(base)
    derived['force'] = force
    old_summary = old_force.get('summary', '')
    summary = derived.get('summary', '')
    derived['summary'] = (summary.replace(old_summary, force['summary'], 1)
                          if old_summary and old_summary in summary else force['summary'])
    derived['notes'] = [n for n in derived.get('notes', []) if not n.startswith('力测量：')]
    derived['notes'] += ['力测量：'+n for n in force.get('notes', [])]
    derived['quality_valid'] = bool(derived.get('hall_quality_valid', derived.get('quality_valid', False))
                                    and force['quality_valid'])
    output = folder/'手动对齐结果'
    output.mkdir(parents=True, exist_ok=True)
    # This child directory is deliberately outside the original result/export paths.
    save_json(output/'结果.json', dict(derived, task='hall', recipe=recipe, simulated=simulated,
              analysis='manual_force_alignment_v1', source_folder=str(folder.resolve()),
              source_force_sha256=hashlib.sha256(raw_bytes).hexdigest(), created_host_s=time.time()))
    write_force_alignment(output, force, simulated, speed_mm_s=hall_result_speed(derived, recipe))
    return dict(result=derived, output=output)


class ManualForceAlignmentPanel:
    def _init_manual_force_alignment(self):
        self._manual_force_result = None
        self._manual_force_key = None
        self._manual_force_generation = 0
        self._displayed_time_report = None

    def _build_manual_force_alignment(self, parent):
        row = ttk.Frame(parent)
        row.pack(fill='x', pady=(4, 2))
        self.manual_force_align_button = self._editable(ttk.Button(row, text='重新对齐去回程力',
            command=self.align_force_manually, state='disabled'))
        self.manual_force_align_button.pack(side='left', padx=(0, 8))
        self.manual_force_restore_button = self._editable(ttk.Button(row, text='查看原始计算',
            command=self.restore_original_force, state='disabled'))
        self.manual_force_restore_button.pack(side='left')
        self.time_compensation_report_button = ttk.Button(row, text='查看力对齐与霍尔报告',
            command=self.open_time_compensation_report, state='disabled')
        self.time_compensation_report_button.pack(side='left', padx=(8, 0))
        self.force_acceptance_report_button = ttk.Button(row, text='查看力学判定报告',
            command=self.open_force_acceptance_report, state='disabled')
        self.force_acceptance_report_button.pack(side='left', padx=(8, 0))
        self.manual_force_status = tk.StringVar(value='去回程力按共同磁栅位置配对。若确认有错位，两程各平移相对错位的 50%。')
        ttk.Label(parent, textvariable=self.manual_force_status, style='Sub.TLabel',
                  wraplength=1000).pack(anchor='w', pady=(2, 5))

    def _manual_force_source(self):
        entry = self.saved_result_views.get('hall')
        if entry is not None:
            if entry.get('state') != 'completed' and not entry.get('completed'):
                return None
            folder, recipe, result = entry.get('folder'), entry.get('recipe'), entry.get('result')
        elif self.session is not None:
            record = self.session.data.get('measurements', {}).get('hall', {})
            if record.get('state') != 'completed' or not record.get('folder'):
                return None
            folder = self.session.folder/record['folder']
            recipe, result = self.session.recipe_for('hall'), record.get('result')
        else:
            return None
        if not folder or not recipe or not isinstance(result, dict) or not result.get('force'):
            return None
        return dict(folder=Path(folder), recipe=recipe, result=result)

    def _manual_force_identity(self, source):
        if source is None:
            return None
        try:
            raw = (source['folder']/'原始数据/force_points.csv').stat()
            raw_key = (raw.st_mtime_ns, raw.st_size)
        except OSError:
            raw_key = None
        try:
            recipe_key = json.dumps(self.recipe(), sort_keys=True, ensure_ascii=False)
        except (ValueError, TypeError, AttributeError):
            return None
        return (str(source['folder'].resolve()), recipe_key,
                self._measurement_view_generation, raw_key)

    def _manual_force_locked(self):
        return (self.busy or self.closing or self.destroyed or self.sequence.active
                or self._auto_zero_preparing())

    def _matching_time_report(self):
        from prod_continue import _core
        from prod_report import hall_report_run_token
        session = self.session
        if session is None or self.closing or self.destroyed or getattr(session, 'layout', None) != 2:
            return None
        try:
            record = session.data['measurements']['hall']
            token = hall_report_run_token(record)
            if not token or session.data.get('simulated') is not self.simulate:
                return None
            core = _core(session.recipe_for('hall'))
            if _core(self.recipe()) != core or session.data['serial'] != core[0]:
                return None
            active = (session.folder/record['folder']).resolve()
            if active.parent != session.folder.resolve():
                return None
            view = self.saved_result_views.get('hall')
            if view is not None and (not view.get('completed') or view.get('archived')
                    or Path(view['folder']).resolve() != active or _core(view['recipe']) != core
                    or hall_report_run_token(view.get('record') or {}) != token):
                return None
            report = session.report_path().resolve()
            stat = report.stat()
            if _report_token(report, stat.st_mtime_ns, stat.st_size) == token:
                return (report, token, self._measurement_view_generation)
        except (KeyError, ValueError, TypeError, AttributeError, OSError):
            pass
        return None

    def open_time_compensation_report(self):
        target = self._matching_time_report()
        if not target or target != self._displayed_time_report:
            self._sync_manual_force_controls()
            return
        try:
            if not webbrowser.open(target[0].as_uri()+'#time-compensation'):
                self.notify('无法打开力对齐与霍尔报告，请检查默认浏览器。')
        except OSError as exc:
            self.notify(str(exc))

    def _clear_manual_force_alignment(self):
        self._manual_force_result = None
        self._manual_force_key = None
        self._manual_force_generation += 1
        if hasattr(self, 'manual_force_status'):
            self.manual_force_status.set('去回程力按共同磁栅位置配对。若确认有错位，两程各平移相对错位的 50%。')

    def _reset_manual_force_on_context_change(self, redraw=False):
        if self._manual_force_result is None:
            return
        source = self._manual_force_source()
        if self._manual_force_key != self._manual_force_identity(source):
            self._clear_manual_force_alignment()
            if redraw and source and not self._manual_force_locked():
                self._show_manual_force_result(source['result'])

    def _sync_manual_force_controls(self):
        if not hasattr(self, 'manual_force_align_button'):
            return
        self._reset_manual_force_on_context_change(redraw=True)
        source = self._manual_force_source()
        available = bool(source and (source['folder']/'原始数据/force_points.csv').is_file())
        enabled = available and not self._manual_force_locked()
        self.manual_force_align_button.configure(state='normal' if enabled else 'disabled')
        self.manual_force_restore_button.configure(
            state='normal' if enabled and not (self._manual_force_result is not None and
                                         not self._manual_force_result['force'].get('alignment')) else 'disabled')
        self._displayed_time_report = self._matching_time_report()
        self.time_compensation_report_button.configure(
            state='normal' if self._displayed_time_report else 'disabled')
        self.force_acceptance_report_button.configure(state='normal' if self._force_report_record() else 'disabled')

    def _hall_result_for_display(self, result):
        """Show the official spatial pairs unless the operator selects another view."""
        source = self._manual_force_source()
        if (self._manual_force_result is not None
                and self._manual_force_key == self._manual_force_identity(source)):
            return copy.deepcopy(self._manual_force_result)
        force = result.get('force') or {}
        aligned = force.get('alignment') or {}
        if (source and force.get('pairs') and aligned.get('algorithm') == ALGORITHM and aligned.get('revision') == ALIGNMENT_REVISION
                and not aligned.get('input_sha256')
                and aligned.get('status') in ('applied', 'no_shift', 'measured_position')
                and not (source['folder']/'力测点速度复核.json').is_file()):
            # A saved official fit without a fingerprint still owns the displayed pairs.
            return result
        return spatial_hall_result(result, source['folder']) if source else result

    def _show_manual_force_result(self, result):
        self.views['hall']['result'].set(self.result_text('hall', result))
        self.draw_result('hall', result)
        self._sync_manual_force_controls()

    def align_force_manually(self):
        if self._manual_force_locked():
            return
        source = self._manual_force_source()
        if source is None or not (source['folder']/'原始数据/force_points.csv').is_file():
            self.notify('请先完成或载入具有原始力数据的齿槽力/摩擦力记录。')
            return
        identity = self._manual_force_identity(source)
        generation = self._manual_force_generation
        folder, recipe, result = source['folder'], copy.deepcopy(source['recipe']), copy.deepcopy(source['result'])
        self.manual_force_status.set('正在从原始测点计算水平对齐…')

        def done(value, error):
            if (generation != self._manual_force_generation
                    or identity != self._manual_force_identity(self._manual_force_source())):
                return  # A different workpiece, record or new run owns the current view.
            if error:
                self._clear_manual_force_alignment()
                self._show_manual_force_result(result)
                self.manual_force_status.set('对齐失败，原始计算保留：'+error)
                self.notify('力曲线对齐失败：'+error)
                return
            aligned = value['result']
            alignment = aligned['force'].get('alignment') or {}
            if alignment.get('status') == 'unreliable':
                self._clear_manual_force_alignment()
                self._show_manual_force_result(result)
                self.manual_force_status.set(force_alignment_caption(aligned['force'])+'；仍显示原始计算。')
                return
            self._manual_force_result, self._manual_force_key = aligned, identity
            self._show_manual_force_result(result)
            self.manual_force_status.set(force_alignment_caption(aligned['force'])+
                '；单独保存至本项记录/手动对齐结果。')

        self._background(lambda: calculate_manual_alignment(folder, recipe, result, self.simulate), done)

    def restore_original_force(self):
        if self._manual_force_locked():
            return
        source = self._manual_force_source()
        if source:
            try:
                raw = unaligned_hall_result(source['result'], source['folder'])
            except (OSError, ValueError) as exc:
                self.notify(str(exc))
                return
            self._clear_manual_force_alignment()
            self._manual_force_result = raw
            self._manual_force_key = self._manual_force_identity(source)
            self._show_manual_force_result(source['result'])
            self.manual_force_status.set('当前显示未平移的原始位置配对结果。')

    def _draw_hall_force_result(self, result):
        force = result.get('force') or {}
        segments = display_force_segments(force)
        status = (force.get('alignment') or {}).get('status')
        aligned = status in ('applied', 'no_shift', 'measured_position')
        curve_label = {'applied': '（对齐后）', 'no_shift': '（对齐后）',
                       'measured_position': '（磁栅位置配对）'}.get(status, '（原始）')
        raw_rows = []
        source = self._manual_force_source()
        # Rendering a result must not run the measurement/workpiece input gate.
        selected_settings = source['recipe'].get('settings', {}) if source else production_config(self.config_data)
        speed = resolve_speed(selected_settings.get('dynamic_force_speed_mm_s', 1.),
                              self.config_data['bench']['mechanics'])
        if source:
            try:
                captured = json.loads((source['folder']/'原始数据/config.json').read_text(encoding='utf-8-sig'))['config']
                requested, actual = float(captured['speed_mm_s']), float(captured['actual_speed_mm_s'])
                if math.isfinite(requested) and math.isfinite(actual) and requested > 0 and actual > 0:
                    speed = dict(requested_mm_s=requested, actual_mm_s=actual)
            except (OSError, ValueError, TypeError, KeyError):
                pass
        speed_text = speed_label(speed)
        palette = speed_palette(speed['requested_mm_s'])
        if not aligned and source:
            try:
                raw_rows = read_analysis_force_rows(source['folder']/'原始数据/force_points.csv')
            except (OSError, ValueError):
                pass
        curves = []
        for prefix, label, dash in (('forward', '去程力', None), ('return', '回程力', (6, 3))):
            points = []
            for p in (() if aligned or raw_rows else force.get('pairs', [])):
                try:
                    x = float(p.get(prefix+'_raw_position_mm', p.get(prefix+'_position_mm', p['target_stroke_mm'])))
                    y = float(p.get(prefix+'_raw_force_N', p[prefix+'_force_N']))
                    if math.isfinite(x) and math.isfinite(y):
                        points.append((x, y))
                except (KeyError, ValueError, TypeError):
                    continue
            if raw_rows:
                points = []
                direction = 'outbound' if prefix == 'forward' else 'return'
                for row in raw_rows:
                    if row.get('direction') != direction or not located_force(row):
                        continue
                    try:
                        x, y = float(row['position_mm']), float(row['force_N'])
                        if math.isfinite(x) and math.isfinite(y):
                            points.append((x, y))
                    except (KeyError, ValueError, TypeError):
                        continue
            curves.append(dict(name=label+curve_label+' · '+speed_text,
                               color=palette.contrast, dash=dash,
                               points=chart_pair_points(segments, prefix+'_force_N') if aligned else sorted(points),
                               width=1, radius=2, actual_speed_mm_s=speed['actual_mm_s']))
        comparison = self._force_speed_result_series() if aligned and self._manual_force_result is None else []
        curves += comparison or [dict(name=label+' · '+speed_text, color=palette.force, dash=dash, actual_speed_mm_s=speed['actual_mm_s'],
            points=chart_pair_points(segments, key))
            for key, label, dash in (('cogging_force_N', '齿槽力', None),
                                     ('friction_force_N', '摩擦力', (6, 3)))]
        title = '齿槽力与摩擦力 · '+('去回程各平移 50% 后的位置配对' if aligned else '原始位置计算')
        if status == 'measured_position':
            title = '齿槽力与摩擦力 · 按磁栅实测位置配对'
        if comparison:
            title += ' / 不同速度对比'
        self.views['hall']['force_chart'].set_series(curves, xlabel='相对行程 / mm', ylabel='力 / N',
            title=title, empty_text='没有有效的往返力配对')
        self._sync_manual_force_controls()
