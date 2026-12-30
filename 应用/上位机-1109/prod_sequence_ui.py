"""Tk integration for production sequencing and the manual OTA handoff."""
import copy
import json
import math
import os
import subprocess
import sys
import threading
import time
from pathlib import Path
import tkinter as tk
from tkinter import ttk, messagebox

from prod_recipes import TASKS, production_config
from prod_report import Workpiece, save_json, workpiece_flash_rows
from prod_sequence import AUTO_TASKS, ORDER, SequenceController, result_ready
from prod_auto_zero import AutoZeroPreparation
from prod_kb_sweep import kb_sweep_config

COLORS = {'pending': '#8b97a5', 'active': '#c28a00', 'done': '#198754'}
FIRMWARE_READBACK_MAX_AGE_S = 5.
FIRMWARE_READBACK_MAX_FAILURES = 3
NAMES = {'hall': '齿槽力·摩擦力\n与霍尔位置查表', 'thrust': '八位置推力系数', 'thrust_scan': '推力系数测量',
         'phase_hall': '电流对霍尔影响', 'elec_alignment': '电角度标定'}


from prod_stage_flash import (POSITION_BLOCKED, STAGE_SOURCES, board_hall_table, save_manual_readback, save_observations,
                             save_stage_receipt, uses_scoped_alignment, verify_stage)


def full_flow_recipe(recipe):
    """Use the baseline speed for the whole run without changing the standalone selection."""
    from prod_force_sweep import REFERENCE, pass_recipe
    return pass_recipe(recipe, REFERENCE)


class SequencePanel(AutoZeroPreparation):
    def _init_sequence(self):
        self.sequence = SequenceController()
        self.auto_zero_preparation = None
        self.sequence_recipe = None
        self.sequence_session = None
        self.sequence_authorized = set()
        self.sequence_resume = False
        self.sequence_follow_saved = False
        self.sequence_resume_hall_parameters = None
        self.sequence_restore_task = None
        self.sequence_remeasure_pending = None
        self.sequence_due = 0.
        self.sequence_flash = None
        self.sequence_flash_query = False
        self.sequence_flash_due = 0.
        self.sequence_flash_error = ''
        self.sequence_flash_read_failed = False
        self.sequence_flash_notice_scope = None
        self.sequence_flash_notice_open = False
        self.sequence_generation = 0
        self.sequence_starting = False
        self.sequence_popup = None
        self.sequence_gate_reported = ''
        self.sequence_stop_check = None
        self.sequence_manual_folder = None
        self.sequence_sim_firmware = 'unified'
        self.sequence_ota_request = None
        self.sequence_version = None
        self.sequence_version_query = False
        self.sequence_version_due = 0.
        self.sequence_version_error = ''
        self.sequence_firmware_cycle = 0
        self.sequence_version_scope = None
        self.sequence_version_checked_at = 0.
        self.sequence_firmware_read_scope = None
        self.sequence_version_failures = 0
        self.sequence_firmware_permit = None
        self.sequence_firmware_refreshing = False
        self.sequence_receipt = None
        self.sequence_connect_due = 0.
        self.sequence_firmware_proofs = {}
        self.sequence_manual_ready = False
        self.sequence_alignment_popup = None
        self.sequence_alignment_prompt_seen = False
        self.sequence_alignment_acknowledged = False
        self.sequence_alignment_prepared = False
        self.sequence_alignment_preparation_scope = None
        self.sequence_alignment_confirmation = None
        self.sequence_alignment_resume_confirmation = None
        self.sequence_channel = None
        self.sequence_ota_process = None
        self.sequence_ota_log = None
        self.sequence_ota_attempt_id = None
        self.sequence_ota_quiet_id = None
        self.sequence_post_ota_safe = None
        self.sequence_ota_handoff = False
        self.sequence_hall_handoff = None
        self.sequence_pre_ota_evidence = None
        self.sequence_post_ota_evidence = None
        self.sequence_elec_flash = None
        self.sequence_elec_flash_started = False
        self.sequence_elec_flash_error = ''
        self.zero_flash_receipt = None
        self.flash_verify_state = {}
        self.flash_verify_labels = {}

    def _build_flash_sidebar(self, nav):
        box = ttk.LabelFrame(nav, text='板端 Flash 下发与回读', padding=(4, 2))
        box.pack(fill='both', expand=True, pady=(8, 2))
        self.flash_verify_panel = box
        top = ttk.Frame(box)
        top.pack(fill='x')
        self.flash_verify_summary = tk.StringVar(value='已回读 0/5 项')
        ttk.Label(top, textvariable=self.flash_verify_summary, font=('Microsoft YaHei UI', 9)).pack(side='left')
        self.flash_verify_button = ttk.Button(top, text='回读核对', width=7, padding=(2, 2),
                                               command=self.verify_board_flash)
        self.flash_verify_button.pack(side='right')
        body = ttk.Frame(box)
        body.pack(fill='both', expand=True, pady=(4, 0))
        body.columnconfigure(0, weight=1)
        body.rowconfigure(0, weight=1)
        canvas = self.flash_sidebar_canvas = tk.Canvas(body, width=1, height=1, highlightthickness=0,
                                                       bg='#eef3f8')
        canvas.grid(row=0, column=0, sticky='nsew')
        bar = ttk.Scrollbar(body, orient='vertical', command=canvas.yview)
        def scroll_bounds(first, last):
            bar.set(first, last)
            if float(first) <= 0 and float(last) >= 1:
                bar.grid_remove()
            else:
                bar.grid(row=0, column=1, sticky='ns')
        canvas.configure(yscrollcommand=scroll_bounds)
        rows = ttk.Frame(canvas)
        window = canvas.create_window(0, 0, anchor='nw', window=rows)
        canvas.bind('<Configure>', lambda event: canvas.itemconfigure(window, width=event.width))
        rows.bind('<Configure>', lambda event: canvas.configure(scrollregion=canvas.bbox('all')))
        groups = (('zero', '零点统一（组7）'), ('hall', '基础霍尔（组6）'),
                  ('lut', '位置查表（组10）'), ('cos','位置 COS（组13）'), ('comp', '电流补偿（组2～5）'), ('kb', '电角度 Kx+B（组9）'))
        self.flash_verify_labels = {}
        rows.columnconfigure(0, weight=1)
        for index, (key, title) in enumerate(groups):
            section = ttk.Frame(rows)
            section.grid(row=index, column=0, sticky='ew')
            if key == 'cos':
                self.cos_flash_section = section
            ttk.Separator(section).pack(fill='x', pady=(3, 2))
            group = ttk.Frame(section)
            group.pack(fill='x')
            group.columnconfigure(0, weight=1)
            ttk.Label(group, text=title, font=('Microsoft YaHei UI', 9, 'bold')).grid(row=0, column=0, sticky='w')
            if key == 'hall':
                self._build_hall_setup(group)
            label = tk.Label(group, anchor='w', justify='left', bg='#eef3f8', fg='#64748b',
                             text='○ 待下发', font=('Microsoft YaHei UI', 8), padx=1, pady=0)
            label.grid(row=2, column=0, columnspan=2, sticky='ew')
            label.bind('<Configure>', lambda event, w=label: w.configure(wraplength=max(70, event.width-4)))
            self.flash_verify_labels[key] = (label, title)

    def _build_sequence(self):
        page = self.pages['sequence']
        header = ttk.Frame(page); header.pack(fill='x')
        ttk.Label(header, text='一键实验流程', style='Title.TLabel').pack(side='left')
        self.sequence_start_button = ttk.Button(header, text='一键全部测量', style='Accent.TButton',
                                                command=self.start_sequence)
        self.sequence_start_button.pack(side='right')
        self.sequence_status = tk.StringVar(value='准备台架和工件后，点击“一键全部测量”将依次完成四项实验，结束后自动保存。')
        ttk.Label(page, textvariable=self.sequence_status, wraplength=1080).pack(fill='x', pady=5)
        cards = ttk.Frame(page); cards.pack(fill='x', pady=4)
        self.sequence_nodes = {}; self.sequence_checks = {}; self.sequence_continue_buttons = {}
        self.sequence_remeasure_buttons = {}; self.sequence_cards = {}
        labels = {'hall': ('统一测试固件已确认', '霍尔直流分量与幅值已保存到 Flash', '工件零点已就绪',
                            '实验 1 后 · 下发并回读位置表'),
                  'thrust': ('上一项全部拟合结果图已生成', '统一测试固件已确认'),
                  'thrust_scan': ('统一测试固件已确认', '工件零点就绪，电角度 K/B（组9）Flash 已回读', '四个角度取峰结果已保存'),
                  'phase_hall': ('本工件霍尔位置查表已生成', '统一测试固件已确认', '工件零点已就绪'),
                  'elec_alignment': ('统一测试固件已确认', '组10查表已核对，组2～5电流补偿已写入并回读', '电角度 K、B 已计算')}
        self.sequence_timers = {}
        for i, task in enumerate(ORDER):
            cards.columnconfigure(i, weight=1, uniform='sequence')
            card = tk.Frame(cards, bg='white', highlightthickness=2, highlightbackground='#d6dde5')
            card.grid(row=0, column=i, sticky='nsew', padx=(0, 6))
            self.sequence_cards[task] = card
            heading = tk.Frame(card, bg='white')
            heading.pack(fill='x', padx=8, pady=(8, 5))
            timer = tk.StringVar(value='00:00:00')
            self.sequence_timers[task] = timer
            tk.Label(heading, textvariable=timer, font=('Consolas', 10, 'bold'), fg='#334155',
                     bg='white', anchor='ne').pack(side='right', anchor='n', padx=(4, 0))
            title = tk.Label(heading, text=f'● {i+1}  {NAMES[task]}', bg='white',
                             fg=COLORS['pending'], font=('Microsoft YaHei UI', 11, 'bold'),
                             anchor='w', justify='left', cursor='hand2', wraplength=220)
            title.pack(side='left', fill='x', expand=True)
            title.bind('<Configure>', lambda e: e.widget.configure(wraplength=max(35, e.width - 4)))
            self.sequence_nodes[task] = title
            self.sequence_checks[task] = []
            for index, label in enumerate(labels[task]):
                row = tk.Frame(card, bg='white')
                row.pack(fill='x', padx=9, pady=(0, 5))
                check = tk.Label(row, text='○ '+label, bg='white', fg=COLORS['pending'],
                                 anchor='w', justify='left', wraplength=220, font=('Microsoft YaHei UI', 9))
                check.pack(side='left', fill='x', expand=True)
                self.sequence_checks[task].append((check, label))
            controls = tk.Frame(card, bg='white')
            controls.pack(side='bottom', fill='x', padx=9, pady=(3, 7))
            button = ttk.Button(controls, text='继续', width=6,
                                command=lambda key=task: self.continue_experiment(key))
            button.pack(side='right')
            self.sequence_continue_buttons[task] = button
            button = ttk.Button(controls, text='单独测量', width=8,
                                 command=lambda key=task: self.remeasure_experiment(key))
            button.pack(side='left', padx=(0, 4))
            self.sequence_remeasure_buttons[task] = button
            self._bind_sequence_card(card, task)
        self.sequence_power = tk.BooleanVar(value=False)
        ttk.Label(page, text='开始测量前请确认供电、装夹及运动范围。点击测量即允许运行和必要的固件、霍尔 Flash 写入。',
                  style='Sub.TLabel').pack(anchor='w', pady=3)
        self.sequence_firmware_note = tk.StringVar(value='统一固件读取“应用/统一测试固件”；覆盖对应 A/B 文件后，下次准备自动更新；文件未变时复用已校验固件。')
        ttk.Label(page, textvariable=self.sequence_firmware_note, style='Sub.TLabel',
                  wraplength=1080).pack(fill='x', pady=2)
        if self.simulate:
            row = ttk.Frame(page); row.pack(fill='x')
            self.sequence_sim_auto = tk.BooleanVar(value=True)
            self.sequence_sim_auto_widget = ttk.Checkbutton(row, text='自动准备测试固件',
                variable=self.sequence_sim_auto, command=self._sequence_render)
            self.sequence_sim_auto_widget.pack(side='left', padx=(0, 8))
            ttk.Label(row, text='当前模拟固件：', style='Sub.TLabel').pack(side='left')
            self.sequence_sim_choice = tk.StringVar(value='统一测试固件')
            chooser = ttk.Combobox(row, textvariable=self.sequence_sim_choice, state='disabled', width=18,
                                  values=('统一测试固件', '原版固件'))
            self.sequence_sim_chooser = chooser
            chooser.pack(side='left')
            chooser.bind('<<ComboboxSelected>>', self._sequence_sim_changed)
        # Keep the experiment plots reachable on a 1100x740 display.
        host = ttk.Frame(page); host.pack(fill='both', expand=True, pady=(5, 0))
        canvas = tk.Canvas(host, bg='#eef3f8', highlightthickness=0)
        scroll = ttk.Scrollbar(host, orient='vertical', command=canvas.yview)
        scroll.pack(side='right', fill='y'); canvas.pack(side='left', fill='both', expand=True)
        canvas.configure(yscrollcommand=scroll.set)
        self.sequence_canvas = canvas
        self.sequence_details = ttk.Frame(canvas)
        self.sequence_details.columnconfigure(0, weight=1)
        self.sequence_details.rowconfigure(0, weight=1)
        window = canvas.create_window((0, 0), window=self.sequence_details, anchor='nw')
        canvas.bind('<Configure>', lambda event: canvas.itemconfigure(window, width=event.width))
        self.sequence_details.bind('<Configure>', lambda _event: canvas.configure(scrollregion=canvas.bbox('all')))
        self.after(250, self._sequence_tick)

    def _bind_sequence_card(self, widget, task):
        """Browse from a card's passive areas; action buttons keep their commands."""
        if not isinstance(widget, (tk.Frame, tk.Label)):
            return
        widget.configure(cursor='hand2')
        widget.bind('<Button-1>', lambda _event: self.show_page(task), add='+')
        for child in widget.winfo_children():
            self._bind_sequence_card(child, task)

    def _show_sequence_detail(self, task):
        for key in ORDER:
            if key in self.pages: self.pages[key].grid_remove()
        self.pages[task].grid(); self.pages[task].tkraise()
        self.sequence_detail_task = task
        for key, card in self.sequence_cards.items():
            color = '#1269ae' if key == task else '#d6dde5'
            card.configure(highlightbackground=color, highlightcolor=color)
        self.sequence_canvas.yview_moveto(0)

    def _sequence_sim_changed(self, _event=None):
        self.sequence_sim_firmware = {'统一测试固件': 'unified', '原版固件': 'original'}[self.sequence_sim_choice.get()]
        self._sequence_connection_changed()

    def _sequence_connection_changed(self, *, ota_handoff=False):
        self.sequence_stop_check = None
        if not ota_handoff:
            self._cancel_auto_zero_preparation('电机连接已改变')
        self._sequence_invalidate_firmware_check()
        self._sequence_reset_alignment_preparation()
        # Only the explicit internal release/reconnect may carry ADC provenance.
        # The general handoff flag alone also spans time when manual UI is usable.
        if not (ota_handoff and self.sequence_ota_handoff and self.sequence.active):
            self.sequence_hall_handoff = None
        self.sequence_generation += 1
        self.sequence_flash = None
        self.sequence_flash_error = ''
        self.sequence_flash_due = 0.
        self.sequence_elec_flash = None
        self.sequence_elec_flash_started = False
        self.sequence_elec_flash_error = ''
        if not ota_handoff:
            self.zero_flash_receipt = None
            for vkey in ('zero', 'hall', 'lut', 'cos', 'comp', 'kb'):
                self._set_flash_verify(vkey, 'pending', '待下发')
        if not ota_handoff:
            self._sync_workpiece_flash()
        self.sequence_version = None
        self.sequence_version_due = 0.
        self.sequence_post_ota_safe = None
        self.sequence_manual_ready = False
        if hasattr(self, 'sequence_power') and not self.sequence_ota_handoff: self.sequence_power.set(False)

    def _sequence_recipe_changed(self):
        """Forget the old UI run without replacing live query/process handles."""
        self._sequence_cancel('工件参数改变，流程已暂停')
        self._sequence_revoke_ota()
        self._sequence_connection_changed()
        # Keep the controller's monotonic attempt counter so a late worker
        # completion cannot match a new run after changing the recipe.
        self.sequence.reset()
        self.sequence_recipe = None; self.sequence_session = None; self.sequence_channel = None
        self.sequence_authorized = set()
        self.sequence_resume = False; self.sequence_follow_saved = False
        self.sequence_resume_hall_parameters = None
        self.sequence_restore_task = None; self.sequence_remeasure_pending = None
        self.sequence_starting = False; self.sequence_due = 0.
        self.sequence_gate_reported = ''; self.sequence_manual_folder = None
        self.sequence_firmware_proofs = {}
        self.sequence_ota_attempt_id = None
        self.sequence_pre_ota_evidence = None; self.sequence_post_ota_evidence = None
        self.sequence_version_error = ''; self.sequence_connect_due = 0.
        if self.sequence_popup is not None:
            self.sequence_popup.destroy(); self.sequence_popup = None
        self.sequence_power.set(False)
        for task, checks in self.sequence_checks.items():
            for index in range(len(checks)): self._sequence_check(task, index, False)
        for vkey in ('zero', 'hall', 'lut', 'cos', 'comp', 'kb'):
            self._set_flash_verify(vkey, 'pending', '待下发')
        self.sequence_status.set('工件参数已改变；请核对装夹与零点，再选择单独测量或一键全部测量。旧记录已保留。')
        self.sequence_firmware_note.set('当前参数尚未核验固件及 Flash；开始所选实验后重新检查。')
        self._sequence_render()

    def _sequence_hold_hall_capture(self, request):
        """Remember a currently valid capture before our own OTA releases CAN."""
        self.sequence_hall_handoff = None
        pending = self.hall_setup_pending
        if (self.simulate or not self.sequence.active or self.sequence.current != 'hall'
                or self.sequence_ota_request is not request or request['kind'] != 'unified'
                or not pending or not pending.get('completed') or pending.get('simulated') is not False):
            return
        scope = self._hall_setup_scope()
        if (pending.get('scope') != scope or self.can.client is None
                or self.can.motor_id != request['node'] or str(self.can.channel) != request['channel']
                or self.channel.get().strip() != request['channel']
                or scope[0] != request['serial'] or scope[2] != request['node']
                or (scope[1] == 'small') != request['small']):
            return
        from prod_hall_setup import validate_params
        try: values = tuple(validate_params(pending['values'], scope[1]))
        except (ValueError, TypeError, KeyError): return
        self.sequence_hall_handoff = dict(request=request, pending=pending, scope=scope,
            values=values, channel=str(self.can.channel), client=self.can.client)

    def _sequence_restore_hall_capture(self, request, connection):
        """Rebind one captured scope after verified OTA; Flash still needs readback."""
        held = self.sequence_hall_handoff
        if held is None: return False
        self.sequence_hall_handoff = None  # Single use, including a rejected handoff.
        pending = self.hall_setup_pending
        scope = self._hall_setup_scope()
        if (self.simulate or self.closing or not self.sequence.active or self.sequence.current != 'hall'
                or not self.sequence_ota_handoff or self.sequence_ota_request is not request
                or held['request'] is not request or request['kind'] != 'unified'
                or self.sequence_ota_quiet_id != request['request_id']
                or self.sequence_ota_attempt_id != request['request_id']
                or self.sequence_post_ota_safe != (connection, request['request_id'])
                or connection != (id(self.can.client), self.can.motor_id, self.can.channel)
                or held['channel'] != str(self.can.channel) or str(self.can.channel) != request['channel']
                or self.channel.get().strip() != request['channel']
                or self.can.motor_id != request['node'] or scope[:5] != held['scope'][:5]
                or pending is not held['pending'] or pending.get('scope') != held['scope']
                or not pending.get('completed') or pending.get('simulated') is not False
                or tuple(pending['values']) != held['values']):
            return False
        # Keep the original on-disk ADC record intact and retain its scope in the
        # in-memory provenance. A different/manual reconnect still invalidates it.
        self.hall_setup_pending = dict(pending, scope=scope, ota_handoff=dict(
            request_id=request['request_id'], capture_scope=held['scope'],
            reconnected_scope=scope, channel=held['channel']))
        self.sequence_flash = None; self.sequence_flash_due = 0.
        self.sequence_flash_error = ''
        self.log('自动烧录重连校验通过，保留同一工件的全行程 ADC 采集；正在重新核对 Flash 四参数。')
        return True

    def _sequence_check(self, task, index, ok, detail=''):
        widget, label = self.sequence_checks[task][index]
        if task == 'hall' and index == 3:
            # A completed capture alone does not prove readback or a new board measurement.
            if self.sequence.single_task not in (None, 'hall'):
                widget.configure(text='位置表按实验 1 的下发与回读记录核对', fg=COLORS['pending'])
                return
            entry = getattr(self, 'sequence_elec_flash', None)
            if ok and not (entry and entry[1].get('stage') == 'phase_hall'):
                ok, detail = False, ''
            label = '实验 1 后 · 下发并回读组 10'
            if self._profile_key() == 'medium':
                label += '、13'
            if self.simulate:
                label += '（模拟）'
            else:
                label += '，已复用通过的复测' if entry and entry[1].get('board_reused') else '，自动全行程复测'
                ok = ok and bool(entry[1].get('board_checked'))
        elif self.sequence.single_task == task:
            label = {
                ('phase_hall', 0): '单独测量电流对霍尔影响',
                ('phase_hall', 2): '测量后下发并回读组 2～5',
                ('elec_alignment', 1): ('核对组 10、13 和组 2～5' if self._profile_key() == 'medium' else '核对组 10 和组 2～5'),
                ('thrust_scan', 1): '核对电角度 K/B（组 9）',
                ('thrust', 0): '独立测量',
            }.get((task, index), label)
        if task == self.sequence.single_task == 'phase_hall' and index == 2:
            ok = ok and self._sequence_stage_params_ready('phase_comp')
        if task == 'elec_alignment' and index == 1 and uses_scoped_alignment(task, getattr(self, 'session', None)):
            label = ('组 10、13 和组 2～5 已回读' if self._profile_key()=='medium'
                     else '回折前区间的组 10 位置表与组 2～5 电流补偿已回读')
        widget.configure(text=('✓ ' if ok else '○ ')+label+(f'\n{detail}' if detail else ''),
                         fg=COLORS['done'] if ok else COLORS['pending'])

    def _set_flash_verify(self, key, state, detail=''):
        """Update one explicit Flash download/readback verification badge on the sequence page."""
        if key == 'cos' and self._profile_key() != 'medium':
            self.flash_verify_state.pop('cos', None)
            return
        self.flash_verify_state[key] = (state, detail)
        if key == 'hall' and state == 'pending' and not self.hall_setup_pending:
            for variable in self.hall_setup_values:
                variable.set('—')
        palette = {
            'pending': ('○', '#64748b'),
            'active': ('●', '#b45309'),
            'done': ('✓', '#15803d'),
            'failed': ('✗', '#dc2626'),
        }
        icon, fg = palette.get(state, ('○', '#64748b'))
        entry = self.flash_verify_labels.get(key)
        if entry is not None:
            widget, title = entry
            text = f'{icon} ' + (detail if detail else ('已写入 Flash 并回读通过' if state == 'done' else '待下发'))
            try:
                widget.configure(text=text, fg=fg)
            except tk.TclError:
                pass
        if hasattr(self, 'flash_verify_summary'):
            keys = ['zero','hall','lut','comp','kb']
            if self._profile_key() == 'medium':
                keys.append('cos')
            done_cnt = sum(self.flash_verify_state.get(k,('pending',))[0]=='done' for k in keys)
            fail_cnt = sum(self.flash_verify_state.get(k,('pending',))[0]=='failed' for k in keys)
            summary = f'已回读 {done_cnt}/{len(keys)} 项'
            if fail_cnt:
                summary = f'{done_cnt}/{len(keys)} 已读 · {fail_cnt} 项失败'
            self.flash_verify_summary.set(summary)

    def _sync_workpiece_flash(self, *, restore_base=False):
        session = self.session
        if session is None or not hasattr(self, 'flash_verify_labels'):
            return
        # These are the selected workpiece's last verified values; preflight always rechecks the board.
        try:
            from prod_continue import _core
            if _core(session.data['recipe']) != _core(self.recipe()) or session.simulate != self.simulate:
                return
        except (ValueError, KeyError):
            return
        rows = workpiece_flash_rows(session.folder, session.data)
        for key in ('zero', 'hall', 'lut', 'cos', 'comp', 'kb'):
            if key in ('zero', 'hall') and not restore_base:
                continue
            if key not in rows:
                self._set_flash_verify(key,'pending','当前规格不适用')
                continue
            _, status, detail, stamp = rows[key]
            state = 'done' if status.startswith('✓') else 'failed' if status.startswith('✗') else 'pending'
            text = status[1:].strip()
            if state == 'done' and stamp != '—':
                text += ' · ' + stamp[11:19]
            if self.flash_verify_state.get(key) != (state, text):
                self._set_flash_verify(key, state, text)

    def verify_board_flash(self):
        """Actively read back Groups 6, 7, 10, 2..5, 9 from live Flash and present explicit verification proof."""
        if self.busy or self.closing:
            self.notify('当前正在执行操作，请等待结束后再读取核对 Flash')
            return
        if not self.motor_connected():
            messagebox.showwarning('读取核对板端 Flash', '请先连接被测电机 CAN 后再执行板端 Flash 回读核对。', parent=self)
            return

        session, recipe = self.session, self.recipe()

        def action():
            if self.simulate:
                node = recipe['motor_id']
                sim_flash = getattr(self.engine, 'simulated_flash', {})
                hall_vals = (getattr(self.engine, 'hall_parameters', {}) or {}).get((recipe['profile'], node))
                lut = sim_flash.get(('group10_lut', node))
                comp = sim_flash.get(('groups2_5_comp', node))
                kb = sim_flash.get(('group9_kb', node))
                zero = self.zero_flash_receipt or dict(zero_rad=0.0, from_flash=1 if self.zero_ready else 0)
                det = (comp or {}).get('details') or {}
                return dict(
                    node=node,
                    simulated=True,
                    cos_group13=sim_flash.get(('group13_cos',node)) if recipe['profile']=='medium' else None,
                    timestamp=time.strftime('%Y-%m-%d %H:%M:%S'),
                    hall_group6=dict(values=list(hall_vals) if hall_vals else [], from_flash=1 if hall_vals else 0),
                    zero_group7=dict(zero_rad=float(zero.get('zero_rad', 0.0)), datum=zero.get('datum'), from_flash=int(zero.get('from_flash', 0))),
                    lut_group10=dict(enable=(lut or {}).get('enable', 0), count=(lut or {}).get('count', 0),
                                     crc32=(lut or {}).get('crc32', 0), wire_bytes=(lut or {}).get('wire_bytes', 0), codes=(lut or {}).get('codes', [])),
                    comp_groups2_5=dict(
                        groups=(comp or {}).get('groups') or {},
                        from_flash=1 if comp else 0,
                        slope_a_counts_per_A=(det.get('A') or {}).get('slope_counts_per_A', 0.0),
                        slope_b_counts_per_A=(det.get('B') or {}).get('slope_counts_per_A', 0.0),
                    ),
                    kb_group9=dict(
                        k_rad_per_mm=(kb or {}).get('k_rad_per_mm', 0.0),
                        b_rad=(kb or {}).get('b_rad', 0.0),
                        from_flash=1 if kb else 0,
                    ),
                )
            return self.can.read_all_flash_verification(include_cos=recipe['profile']=='medium')

        def done(snap, error):
            if error:
                messagebox.showerror('板端 Flash 回读失败', str(error), parent=self)
                return
            if self.session is not session or self.recipe() != recipe:
                return
            sim_tag = '【模拟】' if snap.get('simulated') else ''
            z = snap['zero_group7']
            h = snap['hall_group6']
            lut = snap['lut_group10']
            c = snap['comp_groups2_5']
            kb = snap['kb_group9']

            if z.get('from_flash'):
                self._set_flash_verify('zero', 'done', f"{sim_tag}组7={z['zero_rad']:+.5f} rad（Flash回读）")
            else:
                self._set_flash_verify('zero', 'pending', 'Flash 未保存零点')

            if h.get('from_flash') and len(h.get('values', [])) == 4:
                v = h['values']
                self._show_hall_flash_readback(v)
            else:
                self._set_flash_verify('hall', 'pending', 'Flash 未写入四参数')

            if session is not None:
                try:
                    from prod_continue import _core
                    if _core(session.data['recipe']) == _core(recipe):
                        save_manual_readback(session, snap)
                        self._sync_workpiece_flash()
                        from prod_report import refresh_local_flash_report
                        refresh_local_flash_report(session.report_path(), session.folder, session.data)
                except (OSError, TypeError, ValueError, KeyError) as exc:
                    self.notify('保存本工件 Flash 回读结果失败。'+str(exc))
                    messagebox.showerror('保存回读结果失败', str(exc), parent=self)
                    return

            lines = [
                f"{sim_tag}节点 Motor {snap['node']} 板端 Flash 实时回读结果（{snap['timestamp']}）",
                '─' * 56,
                f"1. 组 7 霍尔位置零点：{'✓ Flash已保存' if z.get('from_flash') else '○ 未保存/默认'} | {z['zero_rad']:+.6f} rad",
                f"2. 组 6 基础霍尔四参数：{'✓ Flash已保存' if h.get('from_flash') else '○ 宏默认'} | {h.get('values') or '—'}",
                f"3. 组 10 (0x0A) 位置查表：{'✓ 已启用并CRC校验通过' if lut.get('count', 0) >= 2 else '○ 未启用'} | "
                f"enable={lut.get('enable')}，点数={lut.get('count')} ({lut.get('wire_bytes')} B)，CRC32=0x{lut.get('crc32', 0):08X}",
                f"4. 组 2～5 电流补偿九点表：{'✓ Flash已保存' if c.get('from_flash') else '○ 默认'} | "
                f"A→SIN 等效斜率 K={c.get('slope_a_counts_per_A', 0.0):.3f}，B→COS 等效斜率 K={c.get('slope_b_counts_per_A', 0.0):.3f} counts/A",
                f"5. 组 9 电角度 KX+B：{'✓ Flash已保存' if kb.get('from_flash') else '○ 默认'} | "
                f"K={kb.get('k_rad_per_mm', 0.0):.6f} rad/mm，B={kb.get('b_rad', 0.0):+.6f} rad",
            ]
            if recipe['profile']=='medium':
                import prod_cos_lut as cos
                read=snap.get('cos_group13') or {}
                target=(((session.data['measurements'].get('hall') or {}).get('result') or {}).get('position_cos_lut')
                        if session else None)
                matched=bool(target and cos.matches(target,read))
                if target:
                    self._show_cos(target,read)
                status='与本工件逐字节一致' if matched else ('未与本工件匹配' if read.get('present') else '板端无有效表')
                lines.append(f"6. 组 13 位置 COS · {status} · {read.get('count',0)} 点，CRC32=0x{read.get('crc32',0):08X}")
            text = '\n'.join(lines)
            self.log(text.replace('\n', ' | '))
            messagebox.showinfo('板端 Flash 参数回读验证明细', text, parent=self)

        self._background(action, done)

    def _sequence_render(self):
        # Keep the position handoff on experiment 1 until current measurement starts.
        states = self.sequence.states
        if (self.sequence.current == 'phase_hall' and not self.sequence.single_task
                and self.sequence.phase == 'waiting' and not self.sequence_resume):
            states = dict(states, hall='active', phase_hall='pending')
        for task, widget in self.sequence_nodes.items():
            widget.configure(fg=COLORS[states[task]])
        active = self.sequence.phase in ('waiting', 'running', 'retry', 'manual', 'dialog') or self._auto_zero_preparing()
        self.sequence_start_button.configure(state='disabled' if self.busy or active or self.closing else 'normal',
            text='一键全部测量')
        if hasattr(self, 'flash_verify_button'):
            self.flash_verify_button.configure(state='disabled' if self.busy or active or self.closing else 'normal')
        for button in (*self.sequence_continue_buttons.values(), *self.sequence_remeasure_buttons.values()):
            button.configure(state='disabled' if self.busy or active or self.closing else 'normal')
        if hasattr(self, 'sequence_sim_chooser'):
            locked = self.busy or self.closing or self.sequence.phase == 'running' or self._auto_zero_preparing()
            self.sequence_sim_auto_widget.configure(state='disabled' if locked else 'normal')
            self.sequence_sim_chooser.configure(
                state='disabled' if locked or self.sequence_sim_auto.get() else 'readonly')
        if hasattr(self, 'dynamic_speed_entry'):
            self._sync_dynamic_speed_controls()

    def _sequence_alignment_scope(self):
        """Preparation belongs to this flow/recipe and these device connections."""
        return (self.sequence_generation, self.recipe(), self.channel.get().strip(),
                self.sim_can_connected if self.simulate else id(self.can.client),
                self.bench_connected() if self.simulate else id(self.bench.service))

    def _sequence_reset_alignment_preparation(self):
        popup = self.sequence_alignment_popup
        self.sequence_alignment_popup = None
        if popup is not None: popup.destroy()
        self.sequence_alignment_prompt_seen = False
        self.sequence_alignment_acknowledged = False
        self.sequence_alignment_prepared = False
        self.sequence_alignment_preparation_scope = None
        self.sequence_alignment_confirmation = None
        self.sequence_alignment_resume_confirmation = None
        self._sequence_render_alignment_preparation()

    def _sequence_alignment_resume_ready(self):
        """An explicit mechanical confirmation may resume only this manual stage."""
        if (self.sequence.current != 'elec_alignment'
                or self.sequence.phase not in ('cancelled', 'error')
                or self.busy or self.closing or self.destroyed or self.fault_latched
                or not self.workpiece_ready.get()):
            return False
        try:
            if (self.sequence_recipe != self.recipe()
                    or self.sequence_channel != self.channel.get().strip()
                    or not self.motor_connected() or not self.bench_connected()):
                return False
            node = int(self.motor.get())
            return (self.sim_motor_id == node if self.simulate else
                    self.can.motor_id == node and str(self.can.channel) == self.channel.get().strip())
        except (ValueError, TypeError):
            return False

    def _sequence_render_alignment_preparation(self):
        if not hasattr(self, 'sequence_alignment_confirm_button'): return
        current = self.sequence.current == 'elec_alignment'
        paused = current and self.sequence.phase in ('cancelled', 'error')
        eligible = (self.sequence.phase == 'manual' and self.sequence.current == 'elec_alignment'
                    and self.sequence_manual_ready and not self.busy and not self.closing
                    and not self.fault_latched and self.sequence_alignment_popup is None)
        if paused:
            eligible = self._sequence_alignment_resume_ready()
            text = '确认完成'
            # The old green check cannot certify the reconnected board. Clicking
            # Confirm explicitly resumes verification, never excitation.
            self._sequence_check('elec_alignment', 0, False, '确认完成后重新检查')
            self._sequence_check('elec_alignment', 2, False)
            self.sequence_firmware_note.set(
                '电角度流程已暂停；完成机械脱开和步进回零、恢复供电并手动连接电机后，'
                '直接点击检查点旁的“确认完成”。程序重新核验固件，通过后恢复人工标定，不自动励磁。')
        elif self.sequence_alignment_resume_confirmation is not None:
            eligible = False
            text = '核验中'
        elif self.sequence_alignment_prepared:
            text = '已确认'
        elif current and self.sequence.phase == 'manual' and not self.sequence_manual_ready:
            text = '等待固件'
        elif self.sequence_alignment_popup is not None:
            text = '先关提示'
        else:
            text = '确认完成' if self.sequence_alignment_acknowledged else '查看提示'
        self.sequence_alignment_confirm_button.configure(
            state='normal' if eligible and not self.sequence_alignment_prepared else 'disabled',
            text=text)
        self._sequence_check('elec_alignment', 1,
                             self.sequence.states['elec_alignment'] == 'done' or (current and (
                                 self._sequence_stage_params_ready('elec_alignment'))))

    def _sequence_alignment_controls_ready(self):
        # Retain standalone operation only in simulation. Every real action must
        # enter a node and pass its firmware/manual-preparation gates first.
        if self.sequence.current is None:
            return self.simulate and not bool(getattr(self, 'saved_result_views', {}))
        return (self.sequence.phase == 'manual' and self.sequence.current == 'elec_alignment'
                and self.sequence_manual_ready and self.sequence_alignment_prepared
                and (self.simulate or self._sequence_firmware_permit_valid('elec_alignment'))
                and self.sequence_alignment_preparation_scope == self._sequence_alignment_scope())

    def _sequence_alignment_prompt(self):
        if (self.sequence.phase != 'manual' or self.sequence.current != 'elec_alignment'
                or not self.sequence_manual_ready or self.busy or self.closing or self.fault_latched): return
        scope = self._sequence_alignment_scope()
        if self.sequence_alignment_preparation_scope != scope:
            self._sequence_reset_alignment_preparation()
            self.sequence_alignment_preparation_scope = scope
        if self.sequence_alignment_prompt_seen: return
        self.sequence_alignment_prompt_seen = True
        popup = tk.Toplevel(self); self.sequence_alignment_popup = popup
        popup.title('电角度标定前的人工准备'); popup.transient(self)
        popup.resizable(False, False)
        ttk.Label(popup, text='统一测试固件已确认。\n\n'
            '机械脱开前：点击“好的”，到设备页点击“断开电机”暂停流程；\n'
            '再按设备规程人工切断相关电源、确认无电并防止误送电，\n'
            '之后解除步进电机与磁栅之间的机械连接。\n'
            '注意：“断开电机”只断开 CAN 通信，不切断电源；零电流也不表示无电。\n\n'
            '机械脱开完成后：确认人员离开运动区域，再恢复供电、手动连接电机；\n'
            '人工操作步进电机回零，完成后直接点击节点旁的“确认完成”。\n'
            '无需再点“继续”；程序重新核验固件，通过后检查点亮绿。\n'
            '机械脱开后，勿用依赖磁栅反馈的“自动设置零点”代替步进回零。\n'
            '标定时磁栅通信与实时位置读数须保持连接。\n'
            '若已完成机械脱开，无需重复；全部完成后点击节点旁的“确认完成”。\n\n'
            '“好的”仅关闭提示，不确认完成；主窗口可继续操作。',
            wraplength=640, justify='left').pack(fill='x', padx=20, pady=(15, 10))
        ttk.Button(popup, text='好的', command=lambda: self._sequence_alignment_acknowledge(popup)).pack(pady=(0, 12))
        popup.update_idletasks()
        width, height = max(700, popup.winfo_reqwidth()), popup.winfo_reqheight()
        x = max(0, min(self.winfo_rootx()+(self.winfo_width()-width)//2, self.winfo_screenwidth()-width))
        y = max(0, min(self.winfo_rooty()+(self.winfo_height()-height)//2, self.winfo_screenheight()-height))
        popup.geometry(f'{width}x{height}+{x}+{y}')
        popup.protocol('WM_DELETE_WINDOW', lambda: self._sequence_dismiss_alignment_prompt(popup))
        # No modal grab or wait: setup, stepper controls and Stop stay accessible.
        self._sequence_render_alignment_preparation()

    def _sequence_dismiss_alignment_prompt(self, popup):
        if popup is not self.sequence_alignment_popup: return
        self.sequence_alignment_popup = None
        popup.destroy()
        self._sequence_render_alignment_preparation()

    def _sequence_alignment_acknowledge(self, popup):
        if popup is not self.sequence_alignment_popup: return
        valid = (self.sequence.phase == 'manual' and self.sequence.current == 'elec_alignment'
                 and self.sequence_manual_ready and not self.closing and not self.fault_latched
                 and self.sequence_alignment_preparation_scope == self._sequence_alignment_scope())
        self._sequence_dismiss_alignment_prompt(popup)
        if valid:
            self.sequence_alignment_acknowledged = True
            self.sequence_status.set('机械脱开前请先断开 CAN 暂停流程，并人工断电；脱开后恢复供电连接，回零后直接点击节点旁的“确认完成”。')
        self._sequence_render_alignment_preparation()

    def _sequence_confirm_alignment_preparation(self):
        if (self.sequence.current == 'elec_alignment'
                and self.sequence.phase in ('cancelled', 'error')):
            if not self._sequence_alignment_resume_ready(): return
            # This click is the operator's explicit resume/physical confirmation.
            # Connection alone never resumes. A fresh APP check must still pass
            # before the pending confirmation can turn green or enable controls.
            scope = copy.deepcopy(self._sequence_alignment_scope())
            self._resume_paused_sequence()
            if (self.sequence.phase != 'manual' or self.sequence.current != 'elec_alignment'
                    or scope != self._sequence_alignment_scope()): return
            self.sequence_manual_ready = False
            self.sequence_alignment_resume_confirmation = dict(scope=scope)
            self.sequence_status.set('已确认机械脱开和步进回零；正在重新核验固件，通过后恢复人工标定，不自动励磁。')
            self.sequence_firmware_note.set('正在重新核验统一测试固件；核验成功前，机械准备检查点保持待确认。')
            self._sequence_render_alignment_preparation()
            return
        if (self.busy or self.closing or self.fault_latched or not self.sequence_manual_ready
                or self.sequence.phase != 'manual' or self.sequence.current != 'elec_alignment'): return
        if (self.sequence_alignment_preparation_scope != self._sequence_alignment_scope()
                or not self.sequence_alignment_acknowledged):
            self._sequence_reset_alignment_preparation()
            self._sequence_alignment_prompt()
            return
        if self.sequence_alignment_popup is not None: return
        self.sequence_alignment_prepared = True
        self.sequence_alignment_confirmation = dict(confirmed=True, host_s=time.time(),
            recipe=copy.deepcopy(self.recipe()), simulated=self.simulate,
            note='人工确认机械连接已解除、步进电机已回零；磁栅通信保持连接')
        self._sequence_save_state()
        if self.fault_latched or self.sequence.phase != 'manual':
            self._sequence_reset_alignment_preparation()
            return
        self.sequence_status.set('人工准备已确认；请按下方步骤人工进行电角度标定。')
        self._sequence_render_alignment_preparation()
        self._sync_alignment_controls()

    def _sequence_firmware_ready(self, task):
        self.sequence_firmware_refreshing = False
        kind = 'unified'
        directory = '统一测试固件'
        variant = '带 _S' if self._profile_key() == 'small' else '不带 _S'
        if self.simulate:
            return self._sequence_simulated_firmware_ready(task, kind, directory)
        if getattr(self, 'sequence_ota_process', None) is not None:
            return False, '正在烧录并校验本轮固件，请等待完成。'
        reuse_manual_check = (self._sequence_manual_firmware_session(task)
                              and self._sequence_firmware_permit_valid(task))
        self.sequence_firmware_permit = None
        from prod_firmware import create_ota_request, assess_ota_receipt
        expected_kind = kind
        request = self.sequence_ota_request
        if request is not None and any(request.get(key) != value for key, value in {
                'small': self._profile_key() == 'small', 'node': int(self.motor.get()),
                'channel': self.channel.get().strip(), 'serial': self.serial.get().strip()}.items()):
            self._sequence_cancel('工件、节点或 CAN 通道改变，请重新启动流程')
            self._sequence_revoke_ota()
            return False, '烧录请求与当前工件/节点/通道不一致，旧凭据已失效'
        if request is None or request['kind'] != expected_kind:
            self._sequence_invalidate_firmware_check()
            request = create_ota_request(expected_kind, small=self._profile_key() == 'small',
                node=int(self.motor.get()), channel=self.channel.get().strip(), serial=self.serial.get().strip(),
                request_path=self._sequence_ota_path().parent/'production_bridge'/'request.json')
            self.sequence_ota_request = request
            self.sequence_receipt = None; self.sequence_version = None
            self.sequence_ota_attempt_id = None
            self.sequence_ota_quiet_id = None; self.sequence_post_ota_safe = None
            self.sequence_hall_handoff = None
            self.log(f'已准备{directory}烧录请求：Motor {self.motor.get()}；{variant}固件；A/B由OTA握手选择')
            return False, f'已准备{directory}（{variant}）；确认装夹与供电后，程序关闭驱动并自动烧录。'
        assessment = assess_ota_receipt(request)
        if not assessment.can_start:
            if assessment.status == 'files_changed':
                # Refresh at an existing firmware-preparation checkpoint only;
                # never interrupt an active acquisition or an OTA process.
                self._sequence_revoke_ota(preserve_auto_zero=self._auto_zero_preparing())
                self.sequence_firmware_proofs = {}
                self.log('检测到统一固件 A/B 文件更新，已撤销旧烧录凭据；将自动读取新文件并重新烧录。')
                return False, '检测到统一固件更新，正在自动重新准备烧录…'
            if (assessment.status == 'pending' and self._firmware_operation_authorized()
                    and self.sequence_ota_attempt_id != request['request_id']):
                if self.sequence_ota_quiet_id != request['request_id']:
                    self._sequence_prepare_ota_safe(request)
                else: self._sequence_start_ota(request)
            return False, f'{directory}（{variant}）：{assessment.reason}'
        receipt = assessment.receipt
        if self.sequence_receipt != receipt:
            self.sequence_receipt = receipt
            self.sequence_version = None; self.sequence_version_due = 0.
        if not self.motor_connected():
            # During an interrupted experiment, a rejected connection preflight
            # consumes one of the three resume attempts instead of reconnecting
            # forever before the retry counter can run.
            if self.sequence.phase == 'retry' and not self._auto_zero_preparing():
                return False, 'CAN 未连接，本次断点续测预检不能通过'
            if not self.busy and time.monotonic() >= self.sequence_connect_due:
                self.sequence_connect_due = time.monotonic()+3.
                self.sequence_ota_handoff = True
                self.connect_motor(ota_handoff=True)
            return False, 'OTA 已完成校验并释放通道；生产上位机正在重新连接电机…'
        connection = (id(self.can.client), self.can.motor_id, self.can.channel)
        if str(self.can.channel) != request['channel'] or self.can.motor_id != request['node']:
            return False, '当前生产 CAN 的实际通道/节点与本轮烧录请求不一致'
        scope = self._sequence_firmware_scope(task)
        if (self.sequence_version is None or self.sequence_version[0] != connection
                or self.sequence_version_scope != scope
                or (not reuse_manual_check and not
                    0 <= time.monotonic()-self.sequence_version_checked_at <= FIRMWARE_READBACK_MAX_AGE_S)):
            self.sequence_firmware_refreshing = True
            self.sequence_firmware_read_scope = copy.deepcopy(scope)
            self._sequence_read_version(connection)
            return False, '正在查询板端 APP 与活动分区…'+self.sequence_version_error
        actual = self.sequence_version[1]
        expected = receipt['app']
        # The receipt binds the directory's exact bytes to CRC/Boot OK and an
        # APP readback. Accept its version, then recheck the live node/slot/APP
        # and required telemetry/shutdown capabilities below.
        if (actual['in_bootloader'] or actual['node_id'] != request['node']
                or actual['active_slot'] != expected['active_slot'] or actual['version'] != expected['version']):
            if self._auto_zero_preparing() and self._auto_zero_replace_stale_firmware(request, actual):
                return False, '当前板端固件已改变，正在重新准备统一测试固件。'
            reason = '当前板端 APP、节点或活动分区与本轮烧录结果不一致'
            self._sequence_reject_version(reason)
            return False, reason+'；已禁止开始实验，正在重新核验。'
        sample = self.can.latest_sample()
        if (sample is None or not 0 <= time.monotonic()-sample.t < .5
                or sample.packet.get('telemetry_format') != 'TLM3'):
            return False, '等待统一测试版的新鲜 64B TLM3 遥测'
        proof_scope = (connection, request['request_id'])
        if self.sequence_post_ota_safe != proof_scope:
            def verified(value, error):
                if (self.sequence_ota_request is not request or not self._firmware_operation_active()
                        or self.closing or scope != self._sequence_firmware_scope(task)): return
                if error:
                    self._sequence_fail('实验开始前关闭驱动/零电流检查失败：'+error); return
                self.sequence_post_ota_safe = proof_scope
                self.sequence_post_ota_evidence = value
            self._background(lambda: self.can.verify_preflight_shutdown(connection, actual), verified)
            return False, 'APP 已核对，正在再次关闭驱动并检查两相电流…'
        self._sequence_restore_hall_capture(request, connection)
        self.sequence_ota_handoff = False
        self.sequence_firmware_proofs[expected_kind] = dict(request=request, receipt=receipt, app_readback=actual,
            before_ota=self.sequence_pre_ota_evidence, after_ota=self.sequence_post_ota_evidence)
        self.sequence_version_failures = 0
        self.sequence_firmware_permit = dict(scope=copy.deepcopy(scope),
                                            checked_at=self.sequence_version_checked_at)
        return True, f'{directory}已通过本轮OTA校验，APP分区及节点复核一致（{variant}）。'

    def _sequence_firmware_scope(self, task):
        request = self.sequence_ota_request or {}
        return (self.sequence_generation, self.sequence_firmware_cycle, task, self.recipe(),
                self.channel.get().strip(),
                (id(self.can.client), self.can.motor_id, self.can.channel), request.get('request_id'))

    def _sequence_invalidate_firmware_check(self):
        """Recheck before a new task/action; never clear an in-flight reader flag."""
        self.sequence_firmware_cycle += 1
        self.sequence_firmware_permit = None
        self.sequence_post_ota_safe = None
        self.sequence_version = None; self.sequence_version_scope = None
        self.sequence_version_checked_at = 0.; self.sequence_version_due = 0.
        self.sequence_firmware_read_scope = None
        self.sequence_version_failures = 0; self.sequence_version_error = ''
        self.sequence_firmware_refreshing = False

    def _sequence_manual_firmware_session(self, task):
        flow = getattr(self, 'sequence', None)
        return (task == 'elec_alignment' and flow is not None
                and flow.current == task and flow.phase == 'manual')

    def _sequence_firmware_permit_valid(self, task):
        if self.simulate:return True
        permit = self.sequence_firmware_permit
        request = self.sequence_ota_request
        expected_kind = 'unified'
        if (not permit or not request or request.get('kind') != expected_kind
                or not self.sequence_receipt or not self.motor_connected()):return False
        from prod_firmware import ota_request_images_match
        if not ota_request_images_match(request):return False
        scope = self._sequence_firmware_scope(task)
        connection = scope[5]
        return (permit['scope'] == scope and self.sequence_version_scope == scope
                and self.sequence_post_ota_safe == (connection, request['request_id'])
                and request.get('node') == int(self.motor.get()) == self.can.motor_id
                and str(self.can.channel) == self.channel.get().strip() == request.get('channel')
                and request.get('small') == (self._profile_key() == 'small')
                and request.get('serial') == self.serial.get().strip()
                and (self._sequence_manual_firmware_session(task) or
                     0 <= time.monotonic()-permit['checked_at'] <= FIRMWARE_READBACK_MAX_AGE_S))

    def _sequence_require_start_firmware(self, task, *, manual=False):
        """Final guard before files are replaced or a real worker is constructed."""
        if self.simulate:return
        if (self.busy or self.closing or self.destroyed or self.fault_latched
                or self.sequence.current != task or self.sequence_recipe != self.recipe()
                or self.sequence_channel != self.channel.get().strip()):
            raise ValueError('当前实验没有有效的流程许可，请从对应节点“单独测量”或“继续”进入')
        if manual:
            allowed = self.sequence.phase == 'manual' and self._sequence_alignment_controls_ready()
        else:
            allowed = (self.sequence.phase == 'running' and self.sequence_starting
                       and self.sequence_power.get())
        if not allowed or not self._sequence_firmware_permit_valid(task):
            raise ValueError('本次启动尚未通过对应固件的最新 APP 回读校验；禁止开始测量。'
                             '请等待回读完成；人工操作可再次点击，已确认的本轮覆盖许可保留。')

    def _sequence_reject_version(self, reason):
        self.sequence_firmware_permit = None
        self.sequence_version = None; self.sequence_version_scope = None
        self.sequence_version_checked_at = 0.
        self.sequence_version_failures += 1
        self.sequence_version_error = reason
        self.sequence_version_due = time.monotonic()+1.
        self.sequence_post_ota_safe = None
        self.sequence_post_ota_evidence = None
        self.sequence_firmware_proofs = {}
        self._sequence_reset_alignment_preparation()
        if self.sequence_version_failures >= FIRMWARE_READBACK_MAX_FAILURES:
            self._sequence_fail(f'板端固件核验连续失败 {FIRMWARE_READBACK_MAX_FAILURES} 次：{reason}；已停止，不会自动重复烧录。')

    def _sequence_simulated_firmware_ready(self, task, kind, directory):
        """Simulate the firmware handoff, with no OTA or physical device calls."""
        if not self.motor_connected():
            return False, '【模拟】请先连接电机；未确认固件'
        if self.sim_motor_id != int(self.motor.get()):
            return False, '【模拟】已连接的 Motor ID 与当前工件不同，请重新连接电机'
        if self.sequence_sim_firmware == kind:
            return True, f'【模拟】{directory}已确认；不代表实机已烧录'
        if not self.sequence_sim_auto.get() and not self._auto_zero_preparing():
            return False, f'【模拟】请在下拉框选择{directory}，或开启“自动准备测试固件”'
        if (self.busy or self.closing or self.destroyed or self.fault_latched
                or (not self._auto_zero_preparing() and (self.sequence.phase not in ('waiting', 'retry', 'manual')
                    or self.sequence.current != task))):
            return False, '【模拟】当前流程未允许切换固件，请先处理暂停或故障'
        if not self._auto_zero_preparing() and (self.sequence_recipe != self.recipe() or self.sequence_channel != self.channel.get().strip()):
            return False, '【模拟】工件或 CAN 通道与本轮流程不同，请重新选择实验'
        if not self._firmware_operation_authorized():
            return False, f'【模拟】请勾选供电、装夹及运动范围许可，将自动切换为{directory}'
        if not self.workpiece_ready.get() or not self.bench_connected():
            return False, '【模拟】请先连接台架并确认当前工件装夹'
        # Changing firmware invalidates earlier identity/readback evidence, but
        # does not grant a new physical confirmation or erase Hall capture data.
        # Keep in-flight flags until their generation-checked callbacks return.
        self.sequence_generation += 1
        self._sequence_reset_alignment_preparation()
        self.sequence_manual_ready = False
        self.sequence_version = None; self.sequence_version_due = 0.; self.sequence_version_error = ''
        self.sequence_flash = None; self.sequence_flash_due = 0.; self.sequence_flash_error = ''
        self.sequence_firmware_proofs = {}
        self.sequence_sim_firmware = kind
        self.sequence_sim_choice.set(directory)
        self.log(f'【模拟】已自动切换为{directory}；未调用实机烧录或 CAN 接口。')
        return True, f'【模拟】已自动切换为{directory}并确认；不代表实机已烧录'

    def _sequence_ota_path(self):
        from prod_firmware import DEFAULT_OTA_APP
        return DEFAULT_OTA_APP

    def _sequence_start_ota(self, request):
        if (self.simulate or self.busy or self.closing or not self._firmware_operation_active()
                or self.sequence_ota_process is not None): return
        if self.motor_connected(): return
        if (self.fault_latched or not self._firmware_operation_authorized()
                or self.sequence_ota_quiet_id != request['request_id']): return
        path = self._sequence_ota_path()
        if not path.is_file(): raise ValueError('找不到自动烧录工具：'+str(path))
        log_path = Path(request['request_path']).parent / ('自动烧录_'+request['request_id']+'.log')
        log_stream = log_path.open('w', encoding='utf-8')
        self.sequence_ota_attempt_id = request['request_id']
        try:
            self.sequence_ota_process = subprocess.Popen(
                [sys.executable, str(path), '--production-auto', '--production-request', request['request_path']],
                cwd=str(path.parent), stdout=log_stream, stderr=subprocess.STDOUT,
                creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0) if os.name == 'nt' else 0)
            self.sequence_ota_log = log_stream
            self.lock(True)
            self.sequence_status.set('正在自动烧录并校验固件，请保持现有电源与 CAN 接通，勿移动工件。')
            self.log('自动烧录已启动，记录：'+str(log_path))
        except Exception:
            log_stream.close()
            self.sequence_ota_process = None
            raise

    def _sequence_prepare_ota_safe(self, request):
        if self.busy or self.closing or self.simulate or not self._firmware_operation_active(): return
        self.sequence_ota_handoff = True
        if not self.motor_connected():
            if time.monotonic() >= self.sequence_connect_due:
                self.sequence_connect_due = time.monotonic()+3.
                self.connect_motor(ota_handoff=True)
            return
        if self.can.motor_id != request['node'] or str(self.can.channel) != request['channel']:
            self._sequence_fail('关闭驱动前发现 CAN 节点或通道与烧录请求不一致'); return
        self._sequence_hold_hall_capture(request)
        connection = (id(self.can.client), self.can.motor_id, self.can.channel)
        def quiet():
            self.positioning.stop()
            # This is the only legacy-telemetry handoff. Runtime checks and the
            # post-OTA gate still require the unified APP and phase readback.
            evidence = self.can.verify_pre_ota_shutdown(connection)
            if (self.sequence_ota_request is not request or not self._firmware_operation_active() or self.closing
                    or connection != (id(self.can.client), self.can.motor_id, self.can.channel)):
                raise RuntimeError('烧录请求或 CAN 连接已改变，本次关断凭据已失效')
            self.can.disconnect()
            return evidence
        def done(value, error):
            if self.sequence_ota_request is not request or not self._firmware_operation_active() or self.closing: return
            if error:
                self._sequence_fail('烧录前关闭驱动/零电流检查失败：'+error); return
            self._sequence_connection_changed(ota_handoff=True)
            self.sequence_ota_quiet_id = request['request_id']
            self.sequence_pre_ota_evidence = value
            if value.get('legacy_pre_ota'):
                feedback = '给定/实测 Iq' if not value['phase_currents_verified'] else 'Iq 与两相电流'
                formats = '/'.join(sorted({row['telemetry_format'] for row in value['tlm']}))
                message = f'旧固件（{formats}）关断后{feedback}归零检查已通过，准备烧录统一固件；烧录后重新核验。'
            else:
                message = '驱动关闭和零电流检查已通过，准备自动烧录。'
            self.sequence_status.set(message)
            self.log(message)
        self._background(quiet, done)

    def _sequence_poll_ota(self):
        process = self.sequence_ota_process
        if process is None or process.poll() is None: return
        exit_code = process.returncode
        self.sequence_ota_process = None
        if self.sequence_ota_log:
            self.sequence_ota_log.close(); self.sequence_ota_log = None
        self.lock(False)
        if self.closing or (self.sequence.phase == 'cancelled' and not self._auto_zero_preparing()):
            self.sequence_status.set('自动烧录已结束，流程保持停止；请核对烧录结果后再操作。'); return
        if not self._firmware_operation_active() or self.sequence_ota_request is None:
            return  # A recipe change revoked this run while the process exited.
        from prod_firmware import assess_ota_receipt
        assessment = assess_ota_receipt(self.sequence_ota_request)
        if exit_code != 0 or not assessment.can_start:
            self._sequence_fail('自动烧录未完成：'+assessment.reason+'；已停止，不会自动重复烧录。')
            return
        self.sequence_status.set('自动烧录校验完成，正在重连并再次检查驱动关闭和两相电流。')

    def _sequence_request_ota_stop(self):
        if self.sequence_ota_process is None: return
        from prod_firmware import cancel_ota_request
        try: cancel_ota_request(self.sequence_ota_request, reason='操作者停止自动烧录')
        except Exception as exc: self.log('自动烧录取消请求未确认：'+str(exc))

    def _sequence_prepare_test_firmware(self):
        """Reuse this workpiece's verified test image; reread APP before any run."""
        request = self.sequence_ota_request
        expected = dict(kind='unified', small=self._profile_key() == 'small',
                        node=int(self.motor.get()), channel=self.channel.get().strip(),
                        serial=self.serial.get().strip())
        if request and all(request.get(key) == value for key, value in expected.items()):
            from prod_firmware import assess_ota_receipt
            if not self.simulate and assess_ota_receipt(request).can_start:
                self._sequence_invalidate_firmware_check()
                self._sequence_reset_alignment_preparation()
                self.sequence_post_ota_safe = None
                self.sequence_manual_ready = False
                return
        self._sequence_revoke_ota()

    def _sequence_revoke_ota(self, *, preserve_auto_zero=False):
        if not preserve_auto_zero:
            self._cancel_auto_zero_preparation('烧录请求已撤销')
        self._sequence_invalidate_firmware_check()
        self._sequence_reset_alignment_preparation()
        request = self.sequence_ota_request
        if request and not self.simulate:
            from prod_firmware import cancel_ota_request
            try: cancel_ota_request(request, reason='工件、流程或烧录请求已改变')
            except Exception as exc:
                self.log('烧录请求撤销未确认：'+str(exc))
        self.sequence_ota_request = None
        self.sequence_receipt = None; self.sequence_version = None
        self.sequence_ota_quiet_id = None; self.sequence_post_ota_safe = None
        self.sequence_ota_handoff = False
        self.sequence_hall_handoff = None
        self.sequence_manual_ready = False

    def _sequence_read_version(self, connection):
        if self.sequence_version_query or self.busy or time.monotonic() < self.sequence_version_due: return
        generation = self.sequence_generation
        scope = copy.deepcopy(self.sequence_firmware_read_scope)
        self.sequence_version_query = True; self.sequence_version_due = time.monotonic()+2.
        def done(value, error):
            self.sequence_version_query = False
            if (generation != self.sequence_generation
                    or connection != (id(self.can.client), self.can.motor_id, self.can.channel)
                    or scope is None or scope != self._sequence_firmware_scope(scope[2])): return
            if error:
                self._sequence_reject_version('APP 回读失败：'+str(error))
                return
            self.sequence_version_error = error or ''
            self.sequence_version = (connection, value) if not error else None
            self.sequence_version_scope = scope
            self.sequence_version_checked_at = time.monotonic()
        def worker():
            try: value, error = self.can.read_firmware_version(timeout=1.), None
            except Exception as exc: value, error = None, str(exc)
            self.events.put(('sequence_read', (done, value, error)))
        threading.Thread(target=worker, daemon=True, name='sequence-app-version').start()

    def _sequence_refresh_flash(self):
        if self.sequence_flash_query or self.busy or time.monotonic() < self.sequence_flash_due:
            return
        if not self.motor_connected():
            self.sequence_flash = None
            return
        scope = self._hall_setup_scope()
        generation = self.sequence_generation
        self.sequence_flash_query = True
        self.sequence_flash_due = time.monotonic()+2.
        def read():
            if self.simulate:
                values = getattr(self.engine, 'hall_parameters', {}).get((scope[1], scope[2]))
                return values, int(values is not None)
            return self.can.read_hall_parameters(timeout=1.)
        def done(value, error):
            self.sequence_flash_query = False
            if generation != self.sequence_generation or scope != self._hall_setup_scope(): return
            self.sequence_flash = None; self.sequence_flash_error = error or ''
            self.sequence_flash_read_failed = bool(error)
            if not error:
                values, source = value
                if source == 1:
                    from prod_hall_setup import validate_params
                    try:
                        values = validate_params(values, scope[1])
                        pending = self.hall_setup_pending
                        if self.sequence_resume and self.sequence_resume_hall_parameters is not None:
                            # A resumed capture must retain its own saved ADC calibration,
                            # not require a new stroke or silently use new calibration.
                            origin = dict(reference_mm=scope[4], axis_sign=(self.positioning.axis_sign
                                if self.simulate else self.bench.axis_sign))
                            if (not self.session or self.sequence_recipe != self.recipe()
                                    or self.session.origin_for('hall') != origin):
                                raise ValueError('请恢复霍尔断点记录的原工件零点，不能重新设零后混合续测')
                            expected = self.sequence_resume_hall_parameters
                        else:
                            if not pending or pending.get('scope') != scope or pending.get('simulated') != self.simulate:
                                raise ValueError('请在当前工件与连接下采集完整行程 ADC，不能沿用其他工件的 Flash 参数')
                            expected = pending['values']
                        if any(abs(float(a)-float(b)) > .001 for a,b in zip(values, expected)):
                            raise ValueError('Flash 参数与霍尔断点记录不一致，请恢复原参数后续测'
                                if self.sequence_resume else 'Flash 参数与当前全行程采集值不一致，请重新下发')
                        self.sequence_flash = (scope, values, time.monotonic())
                        self.sequence_flash_notice_scope = None
                    except Exception as exc: self.sequence_flash_error = str(exc)
                else: self.sequence_flash_error = '板端仍使用默认值，尚未确认保存到 Flash'
        # A read-only query has its own event type: it must not unlock the
        # application while another operation has subsequently started.
        def worker():
            try: value, error = read(), None
            except Exception as exc: value, error = None, str(exc)
            self.events.put(('sequence_read', (done, value, error)))
        threading.Thread(target=worker, daemon=True, name='sequence-flash-read').start()

    def _sequence_flash_ready(self):
        return bool(self.sequence_flash and self.sequence_flash[0] == self._hall_setup_scope()
                    and time.monotonic()-self.sequence_flash[2] < 5.)

    def _sequence_notice_missing_flash(self):
        """Explain one failed Flash gate without bypassing it or repeating every poll."""
        if (self.destroyed or self.closing or self.busy or self.sequence_flash_notice_open
                or self.sequence.current != 'hall' or self.sequence.phase not in ('waiting', 'retry')
                or self.sequence_flash_query or not self.sequence_flash_error or self._sequence_flash_ready()):
            return
        scope = self._hall_setup_scope()
        notice_scope = (self.sequence_generation, scope)
        if self.sequence_flash_notice_scope == notice_scope:
            return
        pending = self.hall_setup_pending
        if self.sequence_resume and self.sequence_resume_hall_parameters is not None:
            action = ('本次为断点续测，请恢复原记录的霍尔四参数及工件零点后重新校验。\n'
                      '如需重新采集或更换参数，请先停止流程，再选择“单独测量”重新测本项。')
        elif pending and pending.get('scope') == scope and pending.get('simulated') == self.simulate:
            action = ('当前工件的全行程 ADC 已采集。请确认电机连接正常，\n'
                      '点击左侧“下发并校验”，完成保存与回读校验。')
        else:
            action = ('请先到“设备与工件”完成当前工件的“走一个完整行程”ADC 采集，\n'
                      '再点击左侧“下发并校验”。')
        message = ('尚未检测到当前工件的霍尔参数已保存到 Flash 并通过校验。\n\n'
                   '原因：'+self.sequence_flash_error+'\n\n'+action+
                   '\n\n左侧显示了四个数值，并不代表已经保存成功。\n'
                   '关闭此提示后可继续操作；保存并校验通过后，流程自动继续。')
        if self.simulate:
            message += '\n\n【模拟模式】仅检查模拟保存状态，不会写入实际 Flash。'
        # Mark before showing: messagebox runs a nested Tk loop. The same
        # generation must not open another prompt or launch while this is open.
        self.sequence_flash_notice_scope = notice_scope
        self.sequence_flash_notice_open = True
        self.log('Flash 检查未通过：'+self.sequence_flash_error)
        try:
            messagebox.showwarning('霍尔参数尚未通过 Flash 校验', message, parent=self)
        finally:
            self.sequence_flash_notice_open = False

    def _sequence_saved_run(self, session, recipe, task):
        if session is None: return None
        try:
            saved = json.loads((session.folder/'流程状态.json').read_text(encoding='utf-8-sig'))
            from prod_continue import same_recipe
            expected = saved.get('recipe')
            # The Hall speed selector does not determine the saved run's scope.
            # prepare_continue checks the actual Hall capture speed before motion.
            if (saved.get('current') == task
                    and saved.get('phase') in ('waiting', 'running', 'retry', 'dialog', 'manual', 'cancelled', 'error')
                    and saved.get('simulated') is self.simulate
                    and same_recipe(expected, recipe, include_force_speed=False)):
                return saved
        except (OSError, ValueError, AttributeError, TypeError): pass
        return None

    def _sequence_saved_single(self, session, recipe, task):
        saved = self._sequence_saved_run(session, recipe, task)
        return saved if saved and saved.get('single_task') == task else None

    def _sequence_inline_notice(self, message):
        self.sequence_status.set(message)
        self.notify(message)

    def _sequence_verify_previous_stop(self, restart):
        """Verify a previous hardware stop on the live links for this explicit button click."""
        if self.simulate or self._fault_latched:
            self._sequence_inline_notice(getattr(self, '_fault_reason', '') or '上次操作尚未完成，请查看本项的停止或保存记录。')
            return
        if self._pending_stop_worker is not None and self._pending_stop_worker.is_alive():
            self._sequence_inline_notice('上次停止操作仍在执行，请在结束后再测。')
            return
        target = self.unconfirmed_pwm_target
        stepper_pending = self.unconfirmed_stepper_stop
        recipe = self.recipe()
        channel = self.channel.get().strip()
        if target is not None and target != (channel, recipe['motor_id']):
            self._sequence_inline_notice(f'上次励磁使用 CAN 通道 {target[0]}、Motor {target[1]}，请选择原电机后再测。')
            return
        service, client = self.bench.service, self.can.client
        ticket = self.sequence_stop_check = object()
        self.sequence_power.set(False)
        self._sequence_inline_notice('正在通过当前连接核验上次停止状态…')

        def verify():
            if target is not None:
                self._verify_motor_off(target)
            self.bench.verify_standstill()
            if target is not None:
                self.can.check()

        def done(_value, error):
            if ticket is not self.sequence_stop_check or self.closing or self.destroyed:
                return
            self.sequence_stop_check = None
            if (recipe != self.recipe() or channel != self.channel.get().strip()
                    or self.bench.service is not service or (target is not None and self.can.client is not client)
                    or self.unconfirmed_pwm_target != target or self.unconfirmed_stepper_stop != stepper_pending):
                self._sequence_inline_notice('核验期间设备或工件已改变，请按当前设置重新选择实验。')
                return
            if error:
                self._sequence_inline_notice('本次停止状态复核未通过：' + error)
                return
            self.unconfirmed_pwm_target = None
            self.unconfirmed_stepper_stop = False
            self._pending_stop_worker = None
            if self.fault_latched:
                self._sequence_inline_notice(self._fault_reason or '仍有未完成的操作，请查看本项记录。')
                return
            if self.workpiece_ready.get():
                restart()
            else:
                self._sequence_inline_notice('已确认停稳，请先确认当前工件装夹、行程和方向。')

        self._background(verify, done)

    def continue_experiment(self, task):
        """Enter a saved stage without authorizing replacement of any data."""
        if self.busy or self.closing: return
        if self.sequence.active:
            self.notify('流程正在进行；如需切换实验，请先点击“停止 / 关闭输出”'); return
        try:
            if task not in ORDER: raise ValueError('未知实验')
            recipe = self.recipe()
            if self.sequence.current == task and self.sequence.phase in ('cancelled', 'error'):
                if self.sequence.single_task == 'hall':
                    self.commit_dynamic_speed()
                    recipe = self.recipe()
                resumed_recipe = recipe if self.sequence.single_task else full_flow_recipe(recipe)
                if (self.sequence_recipe == resumed_recipe and self.sequence_channel == self.channel.get().strip()
                        and (self.session is not None or self._existing_serial_folder(recipe['serial']) is None)):
                    self._resume_paused_sequence()
                    return
            if task == 'thrust_scan':
                from prod_continue import _core
                existing = self.session
                if existing is None:
                    folder = self._existing_serial_folder(recipe['serial'])
                    existing = Workpiece.load(folder, refresh=False) if folder else None
                record = existing.data['measurements'].get(task, {}) if existing else {}
                result = record.get('result') or {}
                if (record.get('state') == 'completed' and existing.simulate == self.simulate
                        and _core(existing.recipe_for(task)) == _core(recipe)
                        and (result.get('force_retest_angles') or (result.get('current_retest') or {}).get('pending'))):
                    self.remeasure_experiment(task, current_only=True)
                    return
            folder = self.session.folder if self.session is not None else self._existing_serial_folder(recipe['serial'])
            session = Workpiece.load(folder, refresh=False) if folder else None
            saved_run = self._sequence_saved_run(session, recipe, task)
            pending_hall = bool(task == 'hall' and saved_run and saved_run.get('single_task') == 'hall'
                                and saved_run.get('single_hall_pending'))
            pending_comp = bool(task == 'phase_hall' and saved_run and saved_run.get('single_task') == task
                                and saved_run.get('single_phase_pending'))
            saved = getattr(self, 'saved_result_views', {}).get(task)
            # A completed view may still show the preceding workpiece run
            # while experiment 2 of this run is waiting for validation.
            if saved and saved.get('completed') and task != 'phase_hall' and not pending_hall:
                # A historical view must never redirect the active record or
                # resume a different-specification capture in its category.
                from prod_continue import _core
                if _core(saved['recipe']) == _core(recipe):
                    self.show_page(task)
                    self.sequence_status.set(TASKS[task]+'已完成，正在显示匹配的原结果；如需重测，请点击“单独测量”。')
                    return
            single = bool(saved_run and saved_run.get('single_task') == task)
            if saved_run is None and session is not None:
                # Another experiment can replace the shared flow file while this single run is paused.
                record = session.data['measurements'].get(task, {})
                single = record.get('standalone') is True and record.get('state') in ('failed', 'stopped', 'running')
            if single and task == 'hall':
                self.commit_dynamic_speed()
                recipe = self.recipe()
            elif not single:
                recipe = full_flow_recipe(recipe)
            pending_phase = False
            if (saved_run and saved_run.get('single_task') is None
                    and saved_run.get('remeasure_pending') == task):
                if task != 'phase_hall':
                    raise ValueError('上一轮完整流程尚未开始本项的新采集；现有断点属于更早的实验，不能混入新一轮。'
                                     '请点击“一键全部测量”从第一项重新开始，或点击本项“单独测量”。')
                from prod_phase_resume import pending_handoff
                pending_phase = pending_handoff(session, saved_run)
            if single and saved_run and saved_run.get('current_retest_only') and task == 'thrust_scan':
                self.remeasure_experiment(task, current_only=True)
                return
            if single and saved_run and saved_run.get('remeasure_pending') == task:
                # No new capture was created before closing. Do not resume an
                # older failed/completed category as if it belonged to this run.
                self.remeasure_experiment(task)
                return
            from prod_continue import prepare_continue
            if session is not None and task == 'elec_alignment':
                prior = session.data['measurements'].get('elec_alignment', {})
                old = prior.get('result')
                if prior.get('state') == 'completed':
                    updated = session.refresh_vector_compensation()
                    if updated is not None and updated is not old:
                        session.save()
            selected_complete = (session is not None and task in AUTO_TASKS
                                 and session.data['measurements'].get(task, {}).get('state') == 'completed')
            plan = prepare_continue(session, recipe, task, self.simulate,
                                    single=not pending_phase and (single or selected_complete),
                                    pending_phase=pending_phase)
            self.sequence_restore_task = 'hall' if pending_phase else (task if task in AUTO_TASKS else None)
            completed = set(plan['completed'])
            if session is not None:
                # Use the durable result just validated by prepare_continue;
                # the summary cached in 工件记录.json can lag a completed worker.
                for key in completed.intersection(AUTO_TASKS):
                    if not pending_phase and (single or selected_complete) and key != task: continue
                    record = session.data['measurements'][key]
                    result_file = session.folder/record['folder']/'结果.json'
                    record['result'] = json.loads(result_file.read_text(encoding='utf-8-sig'))
            if pending_hall:
                from prod_phase_resume import hall_source
                rec = session.data['measurements'].get('hall') or {}
                if ('hall' not in completed or not rec.get('standalone') or not rec.get('started')
                        or hall_source(rec) != saved_run.get('hall_source')):
                    raise ValueError('待复测的位置表与本轮实验 1 记录不符，已暂停')
                completed.remove('hall')
            if pending_comp:
                from prod_phase_resume import phase_comp_source
                rec = session.data['measurements'].get(task) or {}
                if (task not in completed or not rec.get('standalone') or not rec.get('started')
                        or phase_comp_source(rec) != saved_run.get('phase_comp_source')):
                    raise ValueError('待核对的电流补偿与本轮实验 2 记录不符，已暂停')
                completed.remove(task)
                plan['resume'] = False
            self.session = session
            if session is not None: self._show_saved_measurements()
            if task in completed:
                for key in completed: self.sequence.states[key] = 'done'
                self.show_page(task)
                self.sequence_status.set(TASKS[task]+'已完成，正在显示原结果；未重新测量或覆盖数据。')
                self._sequence_render()
                return
            if self.fault_latched:
                return self._sequence_verify_previous_stop(lambda: self.continue_experiment(task))
            if not self.workpiece_ready.get(): raise ValueError('请先在设备与工件页确认当前工件装夹、行程和方向')
            if not self.bench_connected():
                return self._sequence_inline_notice('台架三设备当前未连接，请在“设备与工件”连接后继续。')
            if task != 'hall' or plan['resume'] or pending_hall:
                if not self.zero_ready: raise ValueError('请先恢复原工件零点，再继续测量；不要重新设零后混合数据')
                if plan['resume'] or pending_hall or pending_comp:
                    reference = self.positioning.reference_mm if self.simulate else self.bench.reference_mm
                    axis = self.positioning.axis_sign if self.simulate else self.bench.axis_sign
                    if session.origin_for(task) != dict(reference_mm=reference, axis_sign=axis):
                        raise ValueError('零点与本项断点记录不一致，请先恢复记录零点')
            self._sequence_prepare_test_firmware()
            self._authorize_measurement()
            self.sequence_generation += 1
            if self.sequence_popup is not None:
                self.sequence_popup.destroy(); self.sequence_popup = None
            self.session = session
            if session is not None:
                for key in plan.get('stopped_tasks', ()):
                    session.data['measurements'][key]['state'] = 'stopped'
            self.sequence_recipe = copy.deepcopy(recipe)
            self.sequence_channel = self.channel.get().strip()
            self.sequence_session = session
            self.sequence_authorized = set()  # Continue never authorizes overwriting a category.
            # Keep the pending marker through further power cuts until
            # the first experiment 2 record is actually created.
            self.sequence_remeasure_pending = task if pending_phase else None
            self.sequence_follow_saved = not pending_phase and not plan.get('fresh_following', False)
            self.sequence_resume = plan['resume']
            self.sequence_resume_hall_parameters = plan.get('hall_parameters')
            self.sequence_firmware_proofs = {}
            self.sequence_flash = None; self.sequence_flash_due = 0.
            self.sequence_flash_error = ''
            self.sequence_elec_flash = None; self.sequence_elec_flash_error = ''
            self.sequence_gate_reported = ''; self.sequence_manual_folder = None
            if single:
                self.sequence.start_single(task, completed=completed)
                self.sequence.pending_single_check = task if pending_hall or pending_comp else None
            else:
                self.sequence.continue_at(task, completed=completed)
            for key, checks in self.sequence_checks.items():
                for index in range(len(checks)):
                    self._sequence_check(key, index, key in completed, '原记录已完成' if key in completed else '')
            self.sequence_due = time.monotonic()
            self.sequence_status.set(('仅继续本项，完成后停止：' if single else '已保留完成记录，准备继续')+
                                     TASKS[task]+'；确认供电与装夹后检查本项固件。')
            if pending_hall:
                self.sequence_status.set('实验 1 制表已完成，继续位置表核验和全行程复测')
            if pending_comp:
                self.sequence_status.set('实验 2 已采完，继续核对组 2～5')
            if task == 'phase_hall' and plan['resume']:
                step, total = plan['next_position'], plan['positions']
                detail = (f'已保留 {step-1} 个完整位置，核对通过后从第 {step}/{total} 个位置继续'
                          if step <= total else '全部位置已采完，核对通过后恢复结果')
                self.sequence_status.set('实验 2 · '+detail)
            self.show_page('hall' if task == 'phase_hall' and not single and not plan['resume'] else task)
            self._sequence_save_state()
            self._sequence_render()
        except Exception as exc:
            self.notify(str(exc)); self.sequence_status.set('无法继续：'+str(exc))
            messagebox.showwarning('无法继续本项实验', str(exc), parent=self)

    def remeasure_experiment(self, task, *, current_only=False):
        """Run one chosen experiment; archive its old capture only at startup."""
        if self.busy or self.closing: return
        if self.sequence.active:
            self.notify('流程正在进行；如需单独测量，请先点击“停止 / 关闭输出”'); return
        try:
            if task not in ORDER: raise ValueError('未知实验')
            if self.alignment_flow.round_folder is not None:
                raise ValueError('电角度仍有未结束轮次，请先在电角度页面“结束本轮”，再选择重新测量')
            if task == 'hall':
                self.commit_dynamic_speed()
            recipe, channel = self.recipe(), self.channel.get().strip()
            folder = self.session.folder if self.session else self._existing_serial_folder(recipe['serial'])
            session = Workpiece.load(folder, refresh=False) if folder else None
            from prod_continue import prepare_remeasure
            plan = prepare_remeasure(session, recipe, task, self.simulate)
            if current_only:
                if task != 'thrust_scan':
                    raise ValueError('本项不支持推力峰值补测')
                from prod_vector_compensation import pending_current_record
                pending_current_record(session, task)
            if task == 'thrust_scan':
                from prod_vector_scan import vector_scan_config
                vector_scan_config(recipe, self.config_data['bench'], task=task)
            self.sequence_restore_task = task if task in AUTO_TASKS else None
            if not self.workpiece_ready.get(): raise ValueError('请先确认当前工件装夹、行程和运动方向')
            if task == 'elec_alignment':
                kb_sweep_config(recipe, self.config_data['bench'])
            if task != 'hall' and not self.bench_connected():
                return self._sequence_inline_notice('台架三设备当前未连接，请在“设备与工件”连接后测量。')
            if self.fault_latched:
                return self._sequence_verify_previous_stop(lambda: self.remeasure_experiment(task, current_only=current_only))
            if task != 'hall' and not self.zero_ready:
                if session is not None: self.session = session
                raise ValueError('请先设置当前工件零点，或点击“恢复记录零点”使用本项原零点')
            existing = session is not None and session.has_measurement(task)
            detail = ('本项旧数据会在实际开始测量时归档到“重要数据汇总/历史”。\n' if existing else
                      '电角度标定完成后将自动写入并回读 K、B。\n' if task == 'elec_alignment' else
                      '本项尚未测量，将按当前参数单独开始。\n')
            if task == 'hall':
                from prod_board_position import position_step_text
                detail += position_step_text(recipe['profile'] == 'medium', self.simulate, single=True) + '。\n'
            elif task == 'phase_hall':
                detail += '采集完成后将自动下发并回读组 2～5。\n'
            elif task == 'elec_alignment':
                detail += ('开始前核对组 10、13 和组 2～5，必要时自动全行程复测。\n'
                           if recipe['profile'] == 'medium' else '开始前核对组 10 和组 2～5。\n')
                detail += '标定完成后会写入并回读组 9。\n'
            elif task == 'thrust_scan':
                detail += '开始前按实验 3 结果核对组 9 电角度 K/B。\n'
            changes = plan.get('recipe_changes', ())
            if changes:
                detail += ('\n本次参数与原记录不同：\n'+'\n'.join(changes)+
                           '\n仅本项使用当前参数，其他实验保留各自原参数。\n'
                           '如果实际换了另一台电机，请取消并使用新的工件编号。\n\n')
            if existing and not current_only and not messagebox.askyesno('单独测量本项',
                    f'工件：{recipe["serial"]}\n仅测量：{TASKS[task]}\n\n'+detail+
                    '其他实验的原始数据及采集参数保留。\n'
                    '本项完成后停止，不自动启动后面的实验。\n\n'
                    '是否按当前参数'+('重新测量' if existing else '开始')+'本项？', parent=self, default=messagebox.NO):
                self.notify('已取消单独测量，原有实验数据保留'); return
            if recipe != self.recipe() or channel != self.channel.get().strip():
                raise ValueError('确认期间工件参数或 CAN 通道改变，请重新选择')
            self._sequence_prepare_test_firmware()
            self._authorize_measurement()
            self.sequence_generation += 1
            if self.sequence_popup is not None:
                self.sequence_popup.destroy(); self.sequence_popup = None
            self.session = session
            if session is not None: self._show_saved_measurements()
            completed = set(plan['completed'])
            completed.update(key for key, entry in self.saved_result_views.items() if entry['completed'])
            self.sequence_recipe = copy.deepcopy(recipe)
            self.sequence_channel, self.sequence_session = channel, session
            self.sequence_authorized = {task}
            self.sequence_remeasure_pending = task
            self.sequence_follow_saved = False
            self.sequence_resume = False; self.sequence_resume_hall_parameters = None
            self.sequence_firmware_proofs = {}
            self.sequence_flash = None; self.sequence_flash_due = 0.; self.sequence_flash_error = ''
            self.sequence_elec_flash = None; self.sequence_elec_flash_error = ''
            self.sequence_gate_reported = ''; self.sequence_manual_folder = None
            # Selecting/repeating a task does not change the workpiece or its
            # connections. Reuse the existing permit, including an unchecked
            # value; recipe, connection and physical-preparation changes still
            # invalidate it through their own handlers.
            self.sequence.start_single(task, completed=completed, current_only=current_only)
            for key, checks in self.sequence_checks.items():
                for index in range(len(checks)):
                    self._sequence_check(key, index, key != task and key in completed,
                                         '原记录已完成' if key != task and key in completed else '')
            self.sequence_due = time.monotonic()
            if task == 'hall':
                self.sequence_status.set('实验 1 单独测量 · ' + position_step_text(recipe['profile'] == 'medium', self.simulate, single=True))
            else:
                self.sequence_status.set(('峰值补测 · ' if current_only else '仅测量')+TASKS[task]+'；运行许可与检查通过后开始，完成后停止，其他结果保留。')
            self.show_page(task)
            self._sequence_save_state(); self._sequence_render()
        except Exception as exc:
            self.notify(str(exc)); self.sequence_status.set('无法单独测量：'+str(exc))
            messagebox.showwarning('无法单独测量本项', str(exc), parent=self)

    def _sequence_measurement_started(self, task):
        pending = {'hall': ('lut', '待本轮位置表生成后核对'), 'phase_hall': ('comp', '待本轮电流补偿生成后核对'),
                   'elec_alignment': ('kb', '待本轮电角度 K/B 生成后核对')}.get(task)
        if task=='hall':
            self._set_flash_verify('cos','pending','待本轮 COS 表' if self._profile_key()=='medium' else '当前规格不适用')
        if pending:
            self._set_flash_verify(pending[0], 'pending', pending[1])
        self._cancel_saved_results_refresh()
        self.saved_result_views.pop(task, None)
        if self.sequence_remeasure_pending == task:
            self.sequence_remeasure_pending = None
            if task == 'elec_alignment': self.sequence_authorized.discard(task)

    def _resume_paused_sequence(self):
        """Only a node's Continue action resumes the previous run and scope."""
        if self.busy or self.closing or self.sequence.phase not in ('cancelled', 'error'):return
        recipe = self.recipe() if self.sequence.single_task else full_flow_recipe(self.recipe())
        if (self.sequence_recipe != recipe
                or self.sequence_channel != self.channel.get().strip()):
            raise ValueError('工件参数或 CAN 通道与暂停时不同，请重新选择实验')
        task = self.sequence.current
        if task not in ORDER:raise ValueError('当前没有暂停的实验')
        if self.fault_latched:
            return self._sequence_verify_previous_stop(lambda: self.continue_experiment(task))
        self._sequence_invalidate_firmware_check()
        record = self.session.data['measurements'].get(task, {}) if self.session else {}
        self.sequence_resume = (self.sequence_remeasure_pending != task
                                and record.get('state') in ('failed', 'stopped'))
        if self.sequence.single_hall_pending:
            if record.get('state') != 'completed' or not record.get('standalone') or not self.zero_ready:
                raise ValueError('请核对实验 1 制表记录并恢复原零点，再点击实验 1 的“继续”')
        if self.sequence.single_phase_pending:
            if record.get('state') != 'completed' or not record.get('standalone') or not self.zero_ready:
                raise ValueError('请先核对实验 2 采集记录并恢复原零点')
        if task == 'phase_hall' and not self.sequence.single_task:
            self.sequence_restore_task = task if self.sequence_resume else 'hall'
            if not self.zero_ready:
                raise ValueError('请先恢复记录零点，再点击实验 2 的“继续”')
            if self.sequence_resume:
                from prod_phase_resume import check_phase_source
                check_phase_source(self.session)
        if self.sequence_ota_attempt_id and self.sequence_receipt is None:
            self._sequence_prepare_test_firmware()
        # Each explicit Continue grants a fresh automatic retry budget. The
        # controller's restart flag resets only that counter; sequence_resume
        # still selects the existing checkpoint and never discards its data.
        if not self.workpiece_ready.get():
            raise ValueError('请先确认当前工件装夹、行程和方向')
        if not self.bench_connected():
            return self._sequence_inline_notice('台架三设备当前未连接，请在“设备与工件”连接后继续。')
        self._authorize_measurement()
        self.sequence.retry_current(restart=True)
        self.sequence_gate_reported = ''
        self.sequence_due = time.monotonic()
        self.sequence_status.set(('仅继续本项：' if self.sequence.single_task else '继续原流程：')+
                                 TASKS[task]+'；检查通过后'+('从断点继续。' if self.sequence_resume else '开始本项。'))
        if self.sequence.single_hall_pending:
            self.sequence_status.set('实验 1 制表已完成，继续位置表核验和全行程复测')
        if self.sequence.single_phase_pending:
            self.sequence_status.set('实验 2 已采完，继续核对组 2～5')
        self.show_page(task)
        self._sequence_save_state(); self._sequence_render()

    def _authorize_measurement(self):
        self.sequence_power.set(True)
        self.sequence_zero_started = False
        self.sequence_bench_connect_started = False
        self.sequence_motor_connect_started = False
        self.sequence_hall_stroke_started = False
        self.sequence_hall_flash_started = False
        self.sequence_elec_flash_started = False
        self.sequence_elec_flash = None
        self.sequence_elec_flash_error = ''

    def start_sequence(self):
        """Start all four experiments with the current workpiece recipe."""
        if self.busy or self.closing: return
        if self.sequence.active:
            self.notify('流程正在进行；请先停止，再点击“一键全部测量”从第一项开始。')
            return
        try:
            recipe, channel = full_flow_recipe(self.recipe()), self.channel.get().strip()
            if not self.workpiece_ready.get():
                raise ValueError('请先在设备与工件页确认装夹、行程和方向')
            from prod_recipes import validate_task
            kb_sweep_config(recipe, self.config_data['bench'])
            validate_task(recipe, 'hall')
            if self.fault_latched:
                return self._sequence_verify_previous_stop(self.start_sequence)
            session = self.session
            if session is None:
                folder = self._existing_serial_folder(recipe['serial'])
                if folder: session = Workpiece.load(folder, refresh=False)
            if session and session.simulate != self.simulate:
                raise ValueError('模拟记录与实机记录不能混用')
            existing = [TASKS[t] for t in ORDER if session and session.has_measurement(t)]
            from prod_board_position import position_step_text
            position_step = position_step_text(recipe['profile']=='medium', self.simulate)
            if existing and not messagebox.askyesno('开始新一轮实验流程',
                    '以下实验已有数据：\n'+'\n'.join(existing)+
                    '\n\n实验 1　齿槽力、摩擦力与霍尔位置制表\n'
                    f'实验 1 后　{position_step}\n'
                    '实验 2　测量电流对霍尔的影响\n'
                    '实验 3　下发电流补偿，标定电角度并写入 K、B\n'
                    '实验 4　复核板端 K、B，测四角度推力系数。\n\n'
                    '每项实际开始前将该项旧数据归档到“重要数据汇总/历史”。是否继续？',
                    parent=self, default=messagebox.NO): return
            if recipe != full_flow_recipe(self.recipe()) or channel != self.channel.get().strip():
                raise ValueError('确认期间工件参数或 CAN 通道改变，请重新启动')
            if self.busy or self.closing or self.sequence.active:return
            self._cancel_saved_results_refresh()
            self._sequence_prepare_test_firmware()
            self._authorize_measurement()
            self.sequence_generation += 1
            self.sequence_flash = None; self.sequence_flash_due = 0.; self.sequence_flash_error = ''
            self.sequence_elec_flash = None; self.sequence_elec_flash_error = ''
            self.sequence_version_due = 0.; self.sequence_version_error = ''
            self.sequence_ota_attempt_id = None
            self.sequence_pre_ota_evidence = None; self.sequence_post_ota_evidence = None
            if self.sequence_popup is not None:
                self.sequence_popup.destroy(); self.sequence_popup = None
            self.session = session
            self.sequence_recipe = copy.deepcopy(recipe)
            self.sequence_channel = channel
            self.sequence_session = session
            self.sequence_authorized = set(ORDER)
            self.sequence_resume = False; self.sequence_gate_reported = ''
            self.sequence_follow_saved = False; self.sequence_resume_hall_parameters = None
            self.sequence_restore_task = None
            # Until a new category is actually started, a saved stopped/failed
            # record still belongs to the previous run and cannot be resumed.
            self.sequence_remeasure_pending = ORDER[0]
            self.sequence_manual_folder = None
            self.sequence_firmware_proofs = {}
            self.sequence.start(); self.sequence_due = time.monotonic()
            self._clear_vector_display()
            for timer in self.sequence_timers.values():
                timer.set('00:00:00')
            for task, checks in self.sequence_checks.items():
                for index in range(len(checks)): self._sequence_check(task, index, False)
            self.sequence_status.set('已开始完整流程，正在准备 1 mm/s 齿槽力、摩擦力与霍尔位置查表测量。')
            self.show_page(ORDER[0]); self._sequence_save_state(); self._sequence_render()
        except Exception as exc:
            self.notify(str(exc)); self.sequence_status.set(str(exc))

    def _sequence_overwrite_authorized(self, task):
        return (self.sequence_starting and task in self.sequence_authorized
                and self.sequence.active
                and self.sequence_recipe == self.recipe()
                and self.sequence.current == task)

    def _sequence_prior_ready(self, task):
        if task == 'hall':
            return True, ''
        if task in ('phase_hall', 'thrust_scan'):
            if not self.session:
                return False, '当前工件缺少下发参数所需的前序测量'
            previous = 'hall' if task == 'phase_hall' else 'elec_alignment'
            record = self.session.data['measurements'].get(previous, {})
            if record.get('state') != 'completed':
                return False, '上一项'+TASKS[previous]+'尚未完成'
            return result_ready(previous, record.get('result') or {}, self.session.folder/record.get('folder', ''))
        if task == 'elec_alignment':
            if not self.session:
                return False, '当前工件尚未保存前序“霍尔位置查表”与“电流对霍尔影响”记录'
            for req, label in (('hall', '霍尔位置查表'), ('phase_hall', '电流对霍尔影响')):
                record = self.session.data['measurements'].get(req, {})
                if record.get('state') != 'completed':
                    return False, f'前序“{label}”尚未完成'
                ok, reason = result_ready(req, record.get('result') or {}, self.session.folder/record.get('folder', ''))
                if not ok:
                    return False, f'前序“{label}”结果不完整：{reason}'
            hall_res = self.session.data['measurements']['hall'].get('result') or {}
            if uses_scoped_alignment(task, self.session):
                # Verify the limited-range table against original telemetry in the background Flash stage.
                return True, ''
            try:
                board_hall_table(hall_res)
            except ValueError as exc:
                return False, str(exc)
            return True, ''
        return True, ''

    def _sequence_stage_flash_scope(self, task):
        records = self.session.data['measurements'] if self.session else {}
        sources = tuple((name, (records.get(name) or {}).get('started'), id((records.get(name) or {}).get('result')))
                        for name in STAGE_SOURCES[task])
        zero = self.zero_flash_receipt or {}
        position = self.positioning if self.simulate else self.bench
        origin = (zero.get('datum'), zero.get('zero_rad'), position.reference_mm, position.axis_sign)
        return (self.sequence_generation, task, self.serial.get().strip(), self._profile_key(), int(self.motor.get()),
                float(self.travel.get()), id(self.session), sources, origin,
                'simulation' if self.simulate else (id(self.can.client), self.can.motor_id, str(self.can.channel)))

    def _sequence_stage_params_ready(self, task):
        entry = getattr(self, 'sequence_elec_flash', None)
        return bool(entry and entry[0] == self._sequence_stage_flash_scope(task))

    def _sequence_prepare_stage_flash(self, task):
        scope = self._sequence_stage_flash_scope(task)
        if self.sequence_elec_flash_started == scope:
            return
        self.sequence_elec_flash_started = scope
        self.sequence_elec_flash_error = ''
        session, recipe = self.session, self.recipe()
        if task == 'thrust_scan':
            from prod_vector_scan import vector_scan_config
            vector_scan_config(recipe, self.config_data['bench'], task=task)
        keys = {'phase_comp': ('comp',), 'phase_hall': ('lut',), 'elec_alignment': ('lut', 'comp'), 'thrust_scan': ('kb',)}[task]
        names = {'lut': '组10 霍尔位置查表', 'comp': '组2～5 电流补偿', 'kb': '组9 电角度 K/B'}
        if task in ('phase_hall','elec_alignment') and recipe['profile']=='medium':
            keys = ('lut','cos') + keys[1:]
            names['cos'] = '组 13 位置 COS'
        single_hall = self.sequence.single_hall_pending and task == 'phase_hall'
        read_only = False
        if task == 'phase_hall' and not self.simulate:
            from prod_phase_resume import position_readback_done
            read_only = getattr(self, 'sequence_resume', False) or position_readback_done(session)
        stage_label = '实验 1 后 · ' if task == 'phase_hall' else ''
        if single_hall:
            stage_label = '实验 1 单独测量 · '
        elif task == 'phase_comp':
            stage_label = '实验 2 单独测量 · '
        elif read_only:
            stage_label = '实验 2 续测前 · '
        action_text = '正在只读核对组 6、7 及' if read_only else '正在下发或复核'
        message = stage_label + action_text + '、'.join(names[key] for key in keys) + '…'
        for key in keys:
            self._set_flash_verify(key,'active','正在核对')
        self.sequence_status.set(message)
        self.log(message)
        flash = None
        if self.simulate:
            if not hasattr(self.engine, 'simulated_flash'):
                self.engine.simulated_flash = {}
            flash = self.engine.simulated_flash

        progress = {}
        def action():
            if task == 'phase_comp' and not self.simulate:
                self.bench.verify_standstill()
            if read_only or (single_hall and not self.simulate):
                from prod_phase_resume import check_origin, check_phase_source
                if getattr(self, 'sequence_resume', False):
                    check_phase_source(session)
                check_origin(session, recipe, self.bench)
            return verify_stage(task, session, recipe, can=self.can, simulated_flash=flash,
                                zero_receipt=self.zero_flash_receipt, progress=progress,
                                read_only_position=read_only, standalone_hall=single_hall)

        def done(receipt, error):
            if (self.closing or self.destroyed or not self.sequence.active or self.sequence.stage_task != task
                    or self.sequence.single_hall_pending != single_hall or scope != self._sequence_stage_flash_scope(task)):
                return
            if error:
                try:
                    save_observations(session, {source: proof or ('✗ 本项下发或核对未完成', str(error))
                                                for source, proof in progress.items()})
                    session.write_html()
                except (OSError, ValueError, TypeError, KeyError) as exc:
                    error = str(error) + '；保存回读记录失败：' + str(exc)
            else:
                try:
                    save_stage_receipt(session, receipt, preserve_hall=self.sequence.single_task == 'elec_alignment')
                    self._remember_cos(receipt)
                    session.write_html()
                except (OSError, ValueError, TypeError, KeyError) as exc:
                    error = '保存板端回读凭据或报告失败：' + str(exc)
            self._sync_workpiece_flash()
            if error:
                self.sequence_elec_flash_error = str(error)
                blocked = progress.get('hall') and progress['hall'][0] == POSITION_BLOCKED
                self._sequence_fail(stage_label + ('' if blocked else '板端 Flash 回读核验失败，') + str(error))
                return
            self.sequence_elec_flash = (scope, receipt, time.monotonic())
            if not self.simulate and (task == 'phase_hall' or 'cos' in keys):
                # The next tick rechecks the live APP, drive shutdown and current before motion.
                self._sequence_invalidate_firmware_check()
            message = stage_label + ('【模拟】' if self.simulate else '') + '、'.join(names[key] for key in keys) + '已通过板端 Flash 回读核验'
            if scope_info := receipt.get('alignment_range'):
                start, end = scope_info['stroke_mm']
                message += f'，实际测量范围 {start:g} 至 {end:g} mm'
            if task == 'phase_hall':
                self._sequence_check('hall', 3, True)
            elif task == 'phase_comp':
                self._sequence_check('phase_hall', 2, True, message)
            else:
                self._sequence_check(task, 1, True, message)
            self.sequence_status.set(message)
            self.log(message)

        self._background(action, done)

    def _sequence_tick(self):
        if self.destroyed or self.closing: return
        try:
            self._sequence_render()
            if self._auto_zero_preparing():
                self._auto_zero_preparation_tick()
                return
            flow = self.sequence
            if flow.phase not in ('waiting', 'retry', 'manual'): return
            if self.sequence_recipe != self.recipe():
                self._sequence_cancel('工件参数改变，流程已暂停'); return
            if self.sequence_channel is not None and self.sequence_channel != self.channel.get().strip():
                self._sequence_cancel('CAN 通道改变，请核对工件后重新启动流程')
                self._sequence_revoke_ota(); return
            task = flow.current
            if self.busy or self.sequence_flash_notice_open or flow.phase not in ('waiting', 'retry', 'manual'): return
            if self.fault_latched:
                self._sequence_fail(getattr(self, '_fault_reason', '') or '上次停止状态待复核，可点击当前实验的“继续”复核。', popup=False)
                return
            independent = flow.single_task == task
            prior, reason = (True, '') if independent and task in ('hall', 'phase_hall') else self._sequence_prior_ready(task)
            if task == 'phase_hall':
                self._sequence_check(task, 0, prior, '' if prior else reason)
                if not independent:
                    self._sequence_check(task, 2, self.zero_ready)
            elif task == 'elec_alignment' and not prior:
                self._sequence_check(task, 1, False, reason)
            if not prior:
                self._sequence_fail('前序实验未完成或结果不完整：'+reason); return
            if not self.bench_connected():
                if self.sequence_bench_connect_started:
                    self._sequence_fail('无法连接台架：'+self.notice.get())
                else:
                    self.sequence_bench_connect_started = True
                    self.sequence_status.set('正在连接已配置的台架三设备…')
                    self.connect_bench()
                return
            if self.simulate and not self.motor_connected():
                if self.sequence_motor_connect_started:
                    self._sequence_fail('无法连接模拟电机：'+self.notice.get())
                else:
                    self.sequence_motor_connect_started = True
                    self.sequence_ota_handoff = True
                    self.connect_motor(ota_handoff=True)
                    self.sequence_ota_handoff = False
                return
            ok, message = self._sequence_firmware_ready(task)
            index = 1 if task in ('thrust', 'phase_hall') else 0
            self._sequence_check(task, index, ok)
            self.sequence_firmware_note.set(message)
            if task == 'elec_alignment' and not ok and flow.phase in ('waiting', 'retry', 'manual'):
                # Show the actual pending check, including while its background
                # worker holds busy. Never hide it behind a generic preparation label.
                self.sequence_status.set(('单项电角度：' if flow.single_task else '电角度标定：')+message)
            if self.busy or flow.phase not in ('waiting', 'retry', 'manual'): return
            if not ok:
                if self.sequence_firmware_refreshing:
                    self.sequence_status.set('等待固件检查：'+message)
                else:
                    self._sequence_wait('等待固件检查：'+message)
                return
            if not self.workpiece_ready.get() or not self.sequence_power.get():
                self._sequence_fail('工件装夹或运行许可已改变，请重新核对后继续')
                return
            if flow.single_phase_pending:
                position = self.positioning if self.simulate else self.bench
                if (not self.zero_ready or not self.motor_connected() or not self.bench_connected()
                        or self.session.origin_for(task) != dict(reference_mm=position.reference_mm, axis_sign=position.axis_sign)):
                    self._sequence_fail('实验 2 下发前请恢复原零点并确认台架和电机连接')
                    return
                stage = flow.stage_task
                if not self._sequence_stage_params_ready(stage):
                    self._sequence_prepare_stage_flash(stage)
                    return
                receipt = self.sequence_elec_flash[1]
                comp = receipt.get('current_comp_groups2_5') or {}
                record = self.session.data['measurements'][task]
                if (receipt.get('stage') != stage or comp.get('verified') is not True
                        or comp.get('source_started') != record.get('started')
                        or comp.get('serial') != self.recipe()['serial'] or comp.get('node') != self.recipe()['motor_id']):
                    raise ValueError('组 2～5 回读与本轮实验 2 记录不符，已暂停')
                flow.finish_single_check(task)
                self._sequence_check(task, 2, True)
                message = ('【模拟】' if self.simulate else '') + '实验 2 单独测量已完成，组 2～5 四组九点表回读一致'
                self.sequence_status.set(message)
                self.notify(message)
                self._sequence_save_state()
                self._sequence_render()
                return
            if flow.single_hall_pending:
                # No automatic zero reset or acquisition restart after table generation.
                if not self.zero_ready or not self.motor_connected() or not self.bench_connected():
                    self._sequence_fail('实验 1 复测前请恢复原零点并确认台架和电机连接')
                    return
                stage = flow.stage_task
                if not self._sequence_stage_params_ready(stage):
                    self._sequence_prepare_stage_flash(stage)
                    return
                if self._position_checkpoint(stage):
                    return
                if not self.simulate and not self.sequence_elec_flash[1].get('board_checked'):
                    raise ValueError('未通过板端全行程复测，实验 1 已暂停')
                flow.finish_hall_check()
                self._sequence_check('hall', 3, True)
                self.sequence_status.set('实验 1 单独测量已完成 · ' + (
                    '模拟位置表回读一致，未进行实机复测' if self.simulate else '位置表回读一致，全行程复测已通过并保存'))
                self._sequence_save_state()
                self._sequence_render()
                return
            if task == 'hall' and independent and getattr(self,'board_only_generation',None)==self.sequence_generation:
                self._position_checkpoint(task,only=True)
                return
            if task == 'hall':
                self._sequence_check(task, 2, self.zero_ready)
                if not self.zero_ready:
                    if self.sequence_zero_started:
                        self._sequence_fail('工件自动设零失败：'+self.move_status.get())
                    elif self.simulate:
                        self._sequence_prepare_simulated_origin()
                    else:
                        self._require_auto_zero_reference()
                        self.sequence_zero_started = True
                        self._run_verified_auto_zero(sequence_owned=True)
                    return
            if task == 'hall':
                self._sequence_refresh_flash()
                flash_ok = self._sequence_flash_ready()
                self._sequence_check(task, 1, flash_ok, '' if flash_ok else self.sequence_flash_error)
                if flash_ok and self.flash_verify_state.get('hall', ('pending', ''))[0] != 'done':
                    vals = (self.sequence_flash[1] if isinstance(self.sequence_flash, tuple) and len(self.sequence_flash) > 1 else None)
                    if isinstance(vals, (list, tuple)) and len(vals) == 4:
                        self._show_hall_flash_readback(vals)
                    else:
                        self._set_flash_verify('hall', 'done', '组6 四参数 Flash回读一致')
                if self.sequence_flash_query:
                    self.sequence_status.set('正在回读当前板端 Flash 参数…'); return
                if not flash_ok:
                    if self.sequence_flash_error:
                        self._sequence_prepare_hall_flash()
                    return
            if independent and task == 'phase_hall':
                self._sequence_check(task, 2, False)
            elif task in STAGE_SOURCES:
                if not self.zero_ready:
                    self._sequence_wait('等待当前工件零点恢复，核对 Flash 后开始实验。')
                    return
                flash_ok = self._sequence_stage_params_ready(task)
                check_task, index = ('hall', 3) if task == 'phase_hall' else (task, 1)
                self._sequence_check(check_task, index, flash_ok, '' if flash_ok else self.sequence_elec_flash_error)
                if not flash_ok:
                    self._sequence_prepare_stage_flash(task)
                    return
            if not self.motor_connected() or not self.bench_connected():
                self._sequence_wait('等待台架和电机连接恢复。'); return
            if not self.workpiece_ready.get() or not self.zero_ready:
                self._sequence_wait('等待工件装夹确认与原工件零点恢复。'); return
            if not self.sequence_power.get():
                self._sequence_wait('检查点已通过；请确认功率电源已接通且机构可以开始实验。'); return
            if (task == 'elec_alignment' or (task == 'phase_hall' and not independent)) and self._position_checkpoint(task):
                return
            if time.monotonic() >= self.sequence_due:
                self._sequence_launch(task)
        except Exception as exc:
            self._sequence_fail('流程检查失败：'+str(exc))
        finally:
            if not self.destroyed and not self.closing: self.after(300, self._sequence_tick)

    def _sequence_prepare_hall_flash(self):
        """Obtain workpiece-matched ADC extrema without excitation and verify the Flash write."""
        if self.sequence_flash_read_failed:
            self._sequence_fail('无法读取板端霍尔 Flash 参数：'+self.sequence_flash_error)
            return
        if self.sequence_resume and self.sequence_resume_hall_parameters is not None:
            self._sequence_fail('断点所用霍尔参数与板端不同：'+self.sequence_flash_error)
            return
        pending = self.hall_setup_pending
        scope = self._hall_setup_scope()
        if not pending or pending.get('scope') != scope or pending.get('simulated') != self.simulate:
            if self.sequence_hall_stroke_started:
                self._sequence_fail('自动全行程 ADC 采集失败：'+self.hall_setup_status.get())
                return
            self.sequence_hall_stroke_started = True
            self.sequence_status.set('正在关闭励磁并自动往返采集霍尔原始 ADC…')
            self.run_auto_full_stroke(sequence_owned=True)
            return
        if self.sequence_hall_flash_started:
            self._sequence_fail('当前工件霍尔参数写入或回读失败：'+self.hall_setup_status.get())
            return
        self.sequence_hall_flash_started = True
        self.sequence_status.set('正在自动写入当前工件霍尔参数并回读校验…')
        self.hall_setup_power_off.set(True)
        try:
            self._hall_setup_flash(True)
        finally:
            self.hall_setup_power_off.set(False)
        self.sequence_flash = None
        self.sequence_flash_due = 0.
        self.sequence_flash_error = ''

    def _sequence_wait(self, reason):
        self.sequence_status.set(reason)
        if self.sequence.phase == 'retry' and time.monotonic() >= self.sequence_due:
            previous = self.sequence.error
            token = self.sequence.begin_task()
            self._sequence_finished(self.sequence.current, 'failed',
                f'{previous}；续测检查未通过：{reason}', token)

    def _sequence_launch(self, task):
        if self.busy or self.closing: return
        if not self.simulate and not self._sequence_firmware_permit_valid(task):
            self._sequence_invalidate_firmware_check()
            self._sequence_wait('本次启动需要重新确认板端固件；正在等待最新 APP 回读。')
            return
        token = self.sequence.begin_task(task)
        self.sequence_starting = True
        previous_job = self.phase_job if task == 'phase_hall' else self.job
        self.sequence_status.set(TASKS[task]+('：从断点继续测量' if self.sequence_resume else '：正在启动'))
        try:
            if task == 'phase_hall':
                self.show_page(task)
                self.start_phase_hall(resume=self.sequence_resume)
            else:
                self.views[task]['confirm'].set(True)
                if task == 'thrust_scan' and self.sequence.single_current_retest:
                    self.start_test(task, current_only=True)
                else:
                    self.start_test(task, resume=self.sequence_resume)
            job = self.phase_job if task == 'phase_hall' else self.job
            if job is not None and job is not previous_job:
                job.sequence_token = token
                self._sequence_save_state()
            else:
                self._sequence_finished(task, 'failed', self.notice.get() or '实验未能启动', token, retryable=task != 'elec_alignment')
        except Exception as exc:
            self._sequence_finished(task, 'failed', str(exc), token, retryable=task != 'elec_alignment')
        finally:
            self.sequence_starting = False
        self._sequence_render()

    def _sequence_job_finished(self, job):
        token = getattr(job, 'sequence_token', None)
        if token is None: return
        if (getattr(job,'checkpoint_pause',False) and job.state=='stopped' and not self.fault_latched
                and self.sequence.phase=='running' and token==self.sequence._attempt and self.sequence.current==job.task):
            self._sequence_cancel(job.error)
            return
        self._sequence_finished(job.task, job.state, job.error, token, retryable=getattr(job, 'retryable', True))

    def _sequence_finished(self, task, state, error, token, *, retryable=True):
        if self.fault_latched:
            self._sequence_fail(error or getattr(self, '_fault_reason', '') or '设备停止状态待复核。', popup=False); return
        ready = True
        if state == 'completed' and task in ('elec_alignment', 'hall', 'phase_hall', 'thrust_scan'):
            record = self.session.data['measurements'].get(task, {}) if self.session else {}
            folder = self.session.folder/record.get('folder', '') if self.session else None
            ready, reason = result_ready(task, record.get('result'), folder)
            elec_res = record.get('result') or {}
            if (ready and task == 'elec_alignment'
                    and elec_res.get('calibration_schema') != 'kb_b_sweep_v1'
                    and (elec_res.get('force_compensation') or {}).get('state') != 'applied'):
                ready, reason = False, '缺少有效基线或推力系数结果'
            if not ready: error = '本项结果不完整：'+reason
        if task == 'thrust_scan' and state == 'completed' and ready:
            self._sequence_check(task, 2, True)
        if task == 'elec_alignment' and state == 'completed' and ready:
            self._sequence_check(task, 2, True)
            if (record.get('result') or {}).get('calibration_schema') == 'kb_b_sweep_v1':
                self._sync_workpiece_flash()
        if (task == 'hall' and state == 'completed' and ready
                and getattr(self, 'sequence_follow_saved', False) and self.session):
            angle = self.session.data['measurements'].get('elec_alignment', {})
            angle_folder = self.session.folder / angle.get('folder', '')
            angle_res = angle.get('result') or {}
            if (angle.get('state') == 'completed'
                    and (angle_res.get('calibration_schema') == 'kb_b_sweep_v1'
                         or (angle_res.get('force_compensation') or {}).get('state') == 'applied')
                    and result_ready('elec_alignment', angle_res, angle_folder)[0]):
                self.sequence.states['elec_alignment'] = 'done'
        action = self.sequence.finish(task, state, error, token=token, ready=ready, retryable=retryable)
        if action != 'ignore':
            self.sequence_elec_flash = None
            self.sequence_elec_flash_started = False
        if action == 'ignore': return
        if action in ('verify_hall', 'verify_comp'):
            self.sequence_resume = False
            self.sequence_remeasure_pending = None
            self._sequence_invalidate_firmware_check()
            self.sequence_status.set('实验 1 单独测量 · 制表完成，准备自动下发并回读位置表'
                                     if action == 'verify_hall' else '实验 2 单独测量 · 采集完成，准备自动下发并回读组 2～5')
            self._sequence_save_state()
            self._sequence_render()
            return
        if action in ('start_next', 'manual'):
            self._sequence_invalidate_firmware_check()
            self.sequence_remeasure_pending = (self.sequence.current
                if not self.sequence_follow_saved and self.sequence.current in AUTO_TASKS else None)
        self._sequence_save_state()
        if self.fault_latched or self.sequence.phase == 'cancelled': return
        if action in ('start_next', 'manual'):
            record = self.session.data['measurements'].get(self.sequence.current, {}) if self.session else {}
            self.sequence_resume = bool(self.sequence_follow_saved and record.get('state') in ('failed', 'stopped', 'running'))
            if record.get('state') == 'running' and self.sequence_resume: record['state'] = 'stopped'
            self.sequence_gate_reported = ''
            if self.sequence.current == 'phase_hall':
                self.show_page('hall')
                self.sequence_status.set('实验 1 后 · 准备下发位置表并回读核对')
            else:
                self.show_page(self.sequence.current)
            if action == 'manual':
                self.sequence_manual_folder = None
            self.sequence_due = time.monotonic()+.5
        elif action == 'completed':
            message = (TASKS[task]+'单项测量已完成。' if self.sequence.single_task else '四项流程已完成，结果已保存。')
            if self.session and self.sequence.single_task in (None, 'elec_alignment'):
                r = self.session.data['measurements'].get('elec_alignment', {}).get('result') or {}
                if r.get('measurement_complete') and not r.get('quality_valid'):
                    message += ' 电角度拟合需复核，请查看电角度诊断结果。'
            if task == 'thrust_scan' and self.session:
                thrust = self.session.data['measurements'].get(task, {}).get('result') or {}
                if (thrust.get('force_alignment') or {}).get('status') == 'unreliable':
                    alignment = thrust['force_alignment']
                    pending = '、'.join(f"{row['command_deg']:g}°" for row in alignment.get('angles', ())
                                       if row.get('status') == 'unreliable')
                    message += f' 实验四{pending}按原磁栅位置配对，去回程水平对齐需复核。'
            self.sequence_status.set(message)
        elif action == 'retry':
            self.sequence_resume = self.sequence_remeasure_pending != task
            self.sequence_status.set(f'{TASKS[task]}中断：{error}；即将第 {self.sequence.retries[task]}/3 次断点续测')
            self.log(self.sequence_status.get()); self.sequence_due = time.monotonic()+1.5
        elif action == 'error':
            self.sequence_status.set(self.sequence.error or error)
            messagebox.showerror('实验流程已暂停', self.sequence.error or error, parent=self)
        self._sequence_render()

    def _sequence_fail(self, message, *, popup=True):
        if self._auto_zero_preparing():
            self._fail_auto_zero_preparation(message)
            return
        self._sequence_reset_alignment_preparation()
        self.sequence_ota_handoff = False
        self.sequence_hall_handoff = None
        self.sequence.phase = 'error'; self.sequence.error = str(message)
        self.sequence_status.set(str(message)); self._sequence_render()
        if popup and self.sequence_gate_reported != message:
            self.sequence_gate_reported = message
            messagebox.showerror('实验流程检查未通过', str(message), parent=self)

    def _sequence_cancel(self, reason='操作者停止，自动流程已暂停；断点保留'):
        self.sequence_stop_check = None
        self._cancel_auto_zero_preparation(reason)
        self._sequence_invalidate_firmware_check()
        self._sequence_reset_alignment_preparation()
        self.sequence_ota_handoff = False
        self.sequence_hall_handoff = None
        self._sequence_request_ota_stop()
        if self.sequence.phase not in ('idle', 'completed', 'cancelled'):
            self.sequence.cancel(reason)
            if hasattr(self, 'sequence_status'): self.sequence_status.set(reason)
            if self.sequence_popup is not None:
                self.sequence_popup.destroy(); self.sequence_popup = None
            self._sequence_save_state()
        if hasattr(self, 'sequence_nodes'): self._sequence_render()

    def _sequence_save_state(self):
        if not self.session or self.sequence_recipe is None: return
        try:
            from prod_phase_resume import hall_source, phase_comp_source
            phase = self.session.data['measurements'].get('phase_hall') if self.sequence.single_phase_pending else None
            hall = self.session.data['measurements'].get('hall') if self.sequence.stage_task == 'phase_hall' else None
            save_json(self.session.folder/'流程状态.json', dict(task_order=list(ORDER), states=self.sequence.states,
                hall_source=hall_source(hall) if hall else None, single_hall_pending=self.sequence.single_hall_pending,
                single_phase_pending=self.sequence.single_phase_pending,
                phase_comp_source=phase_comp_source(phase) if phase else None,
                phase=self.sequence.phase, current=self.sequence.current, retries=self.sequence.retries,
                single_task=self.sequence.single_task, current_retest_only=self.sequence.single_current_retest,
                remeasure_pending=self.sequence_remeasure_pending,
                error=self.sequence.error, simulated=self.simulate, recipe=self.sequence_recipe,
                firmware_proofs=self.sequence_firmware_proofs,
                alignment_preparation=self.sequence_alignment_confirmation,
                note='仅为过程记录；重新打开程序不会自动启动设备'))
        except Exception as exc:
            self._latch_fault('流程状态保存失败：'+str(exc))
            self.sequence.cancel('流程状态保存失败：'+str(exc))
            self.sequence_status.set('流程状态保存失败：'+str(exc))
            for job in (self.job, self.phase_job):
                if job is not None and job.is_alive(): job.request_stop()

    def _sequence_prepare_simulated_origin(self):
        """Prepare virtual coordinates without changing consent or saved data."""
        if not self.simulate or not self.bench_connected():
            return False
        if self.positioning.reference_mm is None:
            sign = int(production_config(self.config_data).get('coordinate_sign', 1))
            if sign not in (-1, 1):
                raise ValueError('模拟坐标方向必须为 +1 或 -1')
            self.positioning.set_zero(sign)
        reference, sign = self.positioning.reference_mm, self.positioning.axis_sign
        if not math.isfinite(reference) or sign not in (-1, 1):
            raise ValueError('模拟工件零点无效')
        # Preserve an existing reference and position: the Hall Flash proof and
        # saved checkpoints are associated with this coordinate frame.
        self.engine.origin_context = [reference, sign]
        self._set_zero_status(f'模拟工件零点已就绪（绝对位置 {reference:.4f} mm）', ready=True)
        return True

    def _sequence_alignment_ended(self, folder):
        if (self.sequence.current != 'elec_alignment'
                or self.sequence.phase not in ('manual', 'error', 'cancelled')
                or not folder or self.sequence_manual_folder != Path(folder)): return
        if self.fault_latched:
            self._sequence_fail('电角度关断或保存故障尚未解除，流程不能继续。'); return
        if not self.alignment_rows:
            self.sequence_status.set('本轮无有效标定点，电角度节点尚未完成。'); return
        if self.sequence.phase != 'manual':
            # Ending a saved round is an explicit operator action, including
            # after a skipped/failed final point. This never resumes excitation.
            self.sequence.retry_current()
        action = self.sequence.complete_manual()
        if action == 'ignore': return
        self._sequence_check('elec_alignment', 2, True, '人工结束本轮，记录已保存')
        if action == 'start_next':
            task = self.sequence.current
            if self.simulate:
                # No mechanism is detached in simulation. Preserve the user's
                # current confirmations, including an unchecked power permit.
                self._sequence_prepare_simulated_origin()
            else:
                # Real angle calibration uses a disconnected mechanism. Old
                # confirmations cannot authorize the next physical move.
                self.sequence_power.set(False)
                self.workpiece_ready.set(False)
                self._invalidate_origin('电角度标定已结束；请重新连接机械并确认装夹，再设置或恢复工件零点')
            self._sequence_reset_alignment_preparation()
            self._sequence_invalidate_firmware_check()
            self.sequence_flash = None; self.sequence_flash_due = 0.; self.sequence_flash_error = ''
            self.sequence_remeasure_pending = None if self.sequence_follow_saved else task
            self.sequence_restore_task = task if self.sequence_follow_saved else None
            record = self.session.data['measurements'].get(task, {}) if self.session else {}
            self.sequence_resume = bool(self.sequence_follow_saved and record.get('state') in ('failed', 'stopped', 'running'))
            if self.sequence_resume and record.get('state') == 'running': record['state'] = 'stopped'
            self.sequence_gate_reported = ''; self.sequence_manual_folder = None
            self.sequence_due = time.monotonic()+.5
            self.show_page(task)
            self.sequence_status.set(
                '【模拟】电角度已保存；下一项为'+TASKS[task]+'，模拟台架、工件和运行许可检查通过后继续。'
                if self.simulate else
                '电角度已保存；下一项为'+TASKS[task]+'。请先重新连接机械、确认装夹并设置或恢复工件零点，再勾选运行许可。')
        else:
            self.sequence_status.set('电角度单项测量已完成；其他实验结果已保留。'
                                     if self.sequence.single_task else
                                     '四项流程已完成，结果已保存；节点绿色表示流程完成，不代表产品质量合格。')
        self._sequence_save_state(); self._sequence_render()
