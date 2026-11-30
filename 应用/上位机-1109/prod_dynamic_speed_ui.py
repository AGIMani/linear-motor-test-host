"""Editable speed for the continuous cogging/friction experiment only."""
import copy
import tkinter as tk
from tkinter import ttk

from prod_config import save_config
from prod_force_sweep import REFERENCE, SPEEDS
from prod_dynamic_speed import speed_limits, resolve_speed, force_transport_limits
from prod_recipes import production_config
from prod_force_speed_comparison import collect_runs, line_series, speed_label, speed_palettes
from prod_dynamic_sampling import load_report, available_speed, require_speed
from prod_dynamic_route import KEY as START_KEY, LABELS as START_LABELS, start_endpoint, route_label


class DynamicSpeedPanel:
    def _force_sampling_maximum(self):
        endpoints = self.config_data['bench']['devices']
        return available_speed(self.config_data['bench']['mechanics'], endpoints, load_report(endpoints))

    def _force_speed_endpoint(self):
        return next((item for item in self.config_data['bench'].get('devices', [])
                     if item.get('role') == 'force'), None)

    def _force_speed_runs(self, *, refresh=False):
        """Cache archived curves during live updates; reload after each attempt."""
        try:
            recipe = self.recipe()
        except (ValueError, TypeError):
            return []
        session = self.session
        if session is not None and session.data.get('serial') == recipe['serial']:
            folder, data = session.folder, session.data
            record = data.get('measurements', {}).get('hall', {})
            revision = (id(session), len(data.get('measurement_history', [])),
                        *(record.get(k) for k in ('state', 'attempts', 'started', 'finished')),
                        repr(record.get('origin')))
        else:
            folder, data = self._existing_serial_folder(recipe['serial']), None
            if folder is None:
                return []
            try:
                revision = (folder.joinpath('工件记录.json').stat().st_mtime_ns,)
            except OSError:
                return []
        key = (str(folder), self.simulate,
               *(recipe.get(k) for k in ('serial', 'profile', 'motor_id', 'start_mm', 'end_mm')),
               start_endpoint(recipe['settings']), revision)
        if refresh or getattr(self, '_force_comparison_key', None) != key:
            self._force_comparison_runs = collect_runs(folder, recipe, self.simulate, data=data)
            self._force_comparison_key = key
        return self._force_comparison_runs

    def _force_speed_result_series(self):
        return line_series(self._force_speed_runs(refresh=True))

    def _force_speed_live_series(self, preview):
        runs = self._force_speed_runs()
        job = self.job
        if job is None:
            return line_series(runs) + preview
        selected = resolve_speed(getattr(self, '_live_force_speed', None) or job.recipe['settings']['dynamic_force_speed_mm_s'],
                                 self.config_data['bench']['mechanics'])
        current = dict(requested_mm_s=selected['requested_mm_s'], actual_mm_s=selected['actual_mm_s'])
        # Keep the previous completed curve until the new pass has paired data.
        has_pairs = any(item.get('points') for item in preview[2:])
        retained = [r for r in runs if not has_pairs or abs(r['actual_mm_s']-current['actual_mm_s']) > 1e-9]
        all_runs = [*runs, current]
        palettes = speed_palettes(r['requested_mm_s'] for r in all_runs)
        colors = {r['actual_mm_s']: palettes[r['requested_mm_s']].force for r in all_runs}
        series = line_series(retained)
        for item in series:
            item['color'] = colors[item['actual_speed_mm_s']]
        for index, item in enumerate(preview):
            if not item.get('points'):
                continue
            item = dict(item, name=speed_label(current)+' · 本轮'+item['name'])
            if index >= 2:
                item.update(color=colors[current['actual_mm_s']], dash=(6, 3) if index == 3 else None)
            else:
                item.update(color=palettes[current['requested_mm_s']].contrast, width=1, radius=1,
                            dash=(6, 3) if index == 1 else None)
            series.append(item)
        return series

    def _build_dynamic_speed(self, parent):
        box = ttk.Frame(parent)
        box.pack(fill='x', pady=(0, 4))
        route_row = ttk.Frame(box)
        route_row.pack(fill='x', pady=(0, 4))
        ttk.Label(route_row, text='测量起点').pack(side='left')
        self.dynamic_start_var = tk.StringVar(value=route_label(production_config(self.config_data)))
        self.dynamic_start_choice = self._editable(ttk.Combobox(route_row,
            textvariable=self.dynamic_start_var, values=list(START_LABELS.values()),
            state='readonly', width=42), mode='readonly')
        self.dynamic_start_choice.pack(side='left', padx=8)
        self.dynamic_start_choice.bind('<<ComboboxSelected>>', lambda _:self.apply_dynamic_start())
        ttk.Label(route_row, text='一键全部测量固定 1 mm/s，往返一次。',
                  style='Sub.TLabel').pack(side='left', padx=8)
        # Each application session starts with the vector experiment's reference speed.
        self.config_data.setdefault('production', {})['dynamic_force_speed_mm_s'] = REFERENCE
        row = self.dynamic_speed_row = ttk.Frame(box)
        row.pack(fill='x')
        ttk.Label(row, text='单独测量速度 / mm/s').pack(side='left')
        self.dynamic_speed_var = tk.StringVar(value=f'{REFERENCE:g}')
        self.dynamic_speed_entry = self._editable(ttk.Combobox(
            row, textvariable=self.dynamic_speed_var, values=[f'{v:g}' for v in SPEEDS], width=9))
        self.dynamic_speed_entry.pack(side='left', padx=8)
        self.dynamic_speed_entry.bind('<<ComboboxSelected>>', lambda _: self.apply_dynamic_speed())
        self.dynamic_speed_entry.bind('<Return>', lambda _: self.apply_dynamic_speed())
        self.dynamic_speed_apply = self._editable(ttk.Button(
            row, text='应用速度', command=self.apply_dynamic_speed, padding=(10, 3)))
        self.dynamic_speed_apply.pack(side='left')
        self.dynamic_speed_reference = ttk.Label(row, style='Sub.TLabel', justify='left', wraplength=540)
        self.dynamic_speed_reference.pack(side='left', padx=10)
        self.dynamic_speed_preview = tk.StringVar()
        self.dynamic_speed_preview_label = ttk.Label(box, textvariable=self.dynamic_speed_preview,
                                                     style='Sub.TLabel', wraplength=720)
        self.dynamic_speed_preview_label.pack(fill='x', pady=(2, 0))
        def resize(event):
            self.dynamic_speed_reference.configure(wraplength=max(160, event.width-340))
            self.dynamic_speed_preview_label.configure(wraplength=max(180, event.width-12))
        box.bind('<Configure>', resize)
        self.dynamic_speed_var.trace_add('write', lambda *_: self._refresh_dynamic_speed_preview())
        self._refresh_dynamic_speed_preview()

    def _refresh_dynamic_speed_preview(self):
        applied = float(production_config(self.config_data)['dynamic_force_speed_mm_s'])
        mechanics = self.config_data['bench']['mechanics']
        try:
            bounds = speed_limits(mechanics)
            minimum = bounds['minimum_mm_s']
            transport = None
            if self.simulate:
                maximum = bounds['maximum_mm_s']
                reference = f'模拟可调范围 {minimum:g}～{maximum:g} mm/s'
                transport = force_transport_limits(self._force_speed_endpoint())
                if transport:
                    reference += f" · 实机串口纯通信理论上限 {transport['theoretical_speed_mm_s']:.2f} mm/s"
            else:
                maximum = self._force_sampling_maximum()
                reference = (f'可调范围 {minimum:g}～{maximum:g} mm/s' if maximum >= minimum
                             else '当前采样能力不足以测量')
            self.dynamic_speed_reference.configure(text=reference)

            selected = resolve_speed(self.dynamic_speed_var.get(), mechanics)
            actual = selected['actual_mm_s']
            state = '已应用' if selected['requested_mm_s'] == applied else f'待应用（当前 {applied:g} mm/s）'
            warning = ''
            if transport and actual > transport['theoretical_speed_mm_s']:
                warning = f" · 超过串口理论上限 {transport['theoretical_speed_mm_s']:.2f} mm/s，无法每 0.3 mm 完整采样"
            elif not self.simulate and max(actual, selected['requested_mm_s']) > maximum+1e-9:
                warning = f' · 超出当前采样上限 {maximum:g} mm/s，请降低速度'
            self.dynamic_speed_preview_label.configure(foreground='#b3261e' if warning else '#63758b')
            self.dynamic_speed_preview.set(f'单独测量{state} · 指令 {actual:g} mm/s，往返一次。'+warning)
        except (ValueError, TypeError) as exc:
            self.dynamic_speed_preview_label.configure(foreground='#b3261e')
            self.dynamic_speed_preview.set(f'{exc}（当前 {applied:g} mm/s）')

    def _sync_dynamic_speed_controls(self):
        if not hasattr(self, 'dynamic_speed_entry'):
            return
        locked = self.busy or self.closing or self.sequence.active or self._auto_zero_preparing()
        if self.sequence.active and self.sequence.single_task is None:
            self.dynamic_speed_row.pack_forget()
            self.dynamic_speed_preview_label.pack_forget()
        else:
            self.dynamic_speed_row.pack(fill='x')
            self.dynamic_speed_preview_label.pack(fill='x', pady=(2, 0))
        for widget in (self.dynamic_speed_entry, self.dynamic_speed_apply):
            widget.configure(state='disabled' if locked else 'normal')
        self.dynamic_start_choice.configure(state='disabled' if locked else 'readonly')

    def apply_dynamic_start(self):
        previous = production_config(self.config_data)
        try:
            if self.busy or self.closing or self.sequence.active or self._auto_zero_preparing():
                raise ValueError('请先停止当前流程并等待任务结束，再修改测量起点')
            chosen = next((key for key, label in START_LABELS.items()
                           if label == self.dynamic_start_var.get()), None)
            if chosen is None:
                raise ValueError('请选择零点起测或端点起测')
            candidate = copy.deepcopy(self.config_data)
            candidate.setdefault('production', {})[START_KEY] = chosen
            if not self.simulate:
                save_config(candidate)
            self.config_data['production'] = candidate['production']
            self._force_comparison_key = None
            self.refresh_recipe_text()
            chart = self.views['hall'].get('force_chart')
            if chart:
                chart.set_series(self._force_speed_result_series(), xlabel='相对行程 / mm', ylabel='力 / N',
                    title='齿槽力与摩擦力 · '+('端点起测' if chosen=='end' else '零点起测')+' / 不同速度对比',
                    empty_text='所选起始端尚无测量结果，请重新测量本项')
            self.notify(route_label(candidate['production'])+'；断点续测须保持原起始端，切换起点请重新测量。'
                        + ('模拟设置未写入实机配置。' if self.simulate else '已保存。'))
            return True
        except Exception as exc:
            self.dynamic_start_var.set(route_label(previous))
            self.notify('起点未修改：'+str(exc))
            return False

    def commit_dynamic_speed(self):
        """Validate the visible selection before the Hall job captures its recipe."""
        if self.busy or self.closing or self.sequence.active or self._auto_zero_preparing():
            raise ValueError('请先停止当前流程并等待任务结束，再修改动摩擦速度')
        selected = resolve_speed(self.dynamic_speed_var.get(), self.config_data['bench']['mechanics'])
        speed = selected['requested_mm_s']
        previous = production_config(self.config_data)['dynamic_force_speed_mm_s']
        # The worker measures current sensor capacity before moving. A past low
        # estimate must not prevent rechecking an already selected speed.
        if not self.simulate and speed != previous:
            require_speed(selected, self._force_sampling_maximum())
        self.config_data.setdefault('production', {})['dynamic_force_speed_mm_s'] = speed
        display = str(speed).removesuffix('.0')
        if self.dynamic_speed_var.get() != display:
            self.dynamic_speed_var.set(display)
        if speed != previous:
            self.refresh_recipe_text()
        self._refresh_dynamic_speed_preview()
        return selected

    def apply_dynamic_speed(self):
        try:
            selected = self.commit_dynamic_speed()
        except (ValueError, TypeError) as exc:
            self.notify('速度未应用：'+str(exc))
            self._refresh_dynamic_speed_preview()
            return False
        self.notify(f"单独测量速度已应用：设定 {selected['requested_mm_s']:g} mm/s，"
                    f"实际指令 {selected['actual_mm_s']:g} mm/s。")
        return True
