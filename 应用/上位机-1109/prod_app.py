"""生产操作台：台架定位与工件设零，各项测试独立启动。"""
from __future__ import annotations
import copy
import csv
import json
import math
import os
import queue
import subprocess
import sys
import webbrowser
import threading
import time
from prod_motion_origin import WORKPIECE_ZERO_TOLERANCE_MM, within_zero_tolerance
from prod_timing import attempt_seconds, clock_text, prepare_timed_resume, saved_time
from pathlib import Path
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

from prod_config import load_config, save_config
from prod_env import ensure_tools_on_path, resolve_tools_dir, result_root, APP_DIR
from prod_recipes import (PROFILES, TASKS, LEGACY_TASKS, THRUST_POSITION_COUNT,
                          production_config, auto_zero_reference,
                          make_recipe, validate_task, safe_name, thrust_iq_levels,
                          thrust_position_plan)
from prod_fixed_angle import SCHEMA as FIXED_ANGLE, VECTOR_SCHEMAS
from prod_devices import BenchLink, CanLink
from prod_hall_setup import HallSetupPanel
from prod_sequence_ui import SequencePanel, full_flow_recipe
from prod_stage_flash import alignment_hall_table, check_hall_normalization
from prod_sequence import ORDER
from prod_vector_scan import PWM_OFF_UNCONFIRMED, STEPPER_STOP_UNCONFIRMED, VECTOR_ANGLE_WAIT_S
from prod_workflow import TestJob, RealMeasurements, SimMeasurements, refresh_hall_result
from prod_report import Workpiece, category_names, save_json, hall_adc_parameter_summary, recipe_caption, quality_caption, force_alignment_caption
from prod_analysis import fit_thrust, thrust_force_value, thrust_fit_available
from prod_alignment_session import (AlignmentSession, AlignmentTemperatureGate,
                                    TEMPERATURE_LIMIT_C)
from prod_chart import Chart
from prod_phase_pwm_view import PhasePwmCurrentView
from prod_scale_delta import ScaleDeltaTrail
from prod_hall_preview import live_preview
from prod_force_acceptance import REPORT_ANCHOR
from prod_force_report_export import EXPORT_DIR, current_report, write_archived_force_report
from prod_force_speed_comparison import speed_palette, hall_result_speed
from prod_positioning import MoveJob, BenchPositioning, SimPositioning
from prod_phase_hall import (PhaseHallJob, SimPhaseHallJob, phase_hall_defaults, phase_hall_positions,
                             PHASE_CCR_SCAN_STEP, PHASE_CURRENT_LIMIT_A, PHASE_POSITION_STABILITY_MM,
                             PHASE_POSITION_WAIT_S)
from prod_dynamic_speed_ui import DynamicSpeedPanel
from prod_manual_force_alignment import ManualForceAlignmentPanel
from prod_elec_alignment import (STEP_BUTTONS, STEP_DEG,
                                  STEP_LABELS, ANGLE_DEG, ANGLE_LABELS,
                                  direction_for_electrical_angle)
from prod_scale_alignment import (SimElecAlignmentJob, RealElecAlignmentJob, alignment_defaults,
                                  scale_alignment_fit, export_scale_alignment_plot, SCHEMA,
                                  ALIGNMENT_CURRENT_LIMIT_A, ALIGNMENT_PWM)
from prod_alignment_roundtrip import roundtrip_fit, roundtrip_series, export_roundtrip_plot, PLOT_NAME, NOTE as ROUNDTRIP_NOTE

BG, INK, MUTED, BLUE = '#eef3f8', '#23364d', '#63758b', '#126bb0'
FONT = 'Microsoft YaHei UI'
CONFIRM_RED, CONFIRM_GREEN = '#c62828', '#198754'


def board_temperature_color(value):
    """Interpolate the display color only; measurement/protection limits are separate."""
    try:
        temperature = float(value)
    except (TypeError, ValueError):
        return MUTED
    if not math.isfinite(temperature):
        return MUTED
    stops = ((40., BLUE), (60., '#a87800'), (70., '#e06b14'), (80., CONFIRM_RED))
    if temperature <= stops[0][0]:
        return stops[0][1]
    for (low, start), (high, end) in zip(stops, stops[1:]):
        if temperature <= high:
            fraction = (temperature-low)/(high-low)
            channels = [round(int(start[i:i+2], 16)*(1-fraction) + int(end[i:i+2], 16)*fraction)
                        for i in (1, 3, 5)]
            return '#' + ''.join(f'{channel:02x}' for channel in channels)
    return stops[-1][1]


class ConfirmCheckbutton(tk.Frame):
    """A consistent, readable confirmation control used across all pages.

    The native ttk indicator is theme-dependent (and is rendered as an x on
    some Windows themes).  Draw the two states explicitly so an unchecked
    confirmation is always red and a checked one always shows a green ballot
    box with a check mark.  The public ``configure(state=...)`` behavior is
    kept for the page locking code.
    """
    def __init__(self, parent, text, variable, **kwargs):
        background = kwargs.pop('background', BG)
        super().__init__(parent, bg=background, highlightthickness=0, bd=0,
                         takefocus=1, **kwargs)
        self.variable = variable
        self._background = background
        self._enabled = True
        self._text = str(text)
        self.marker = tk.Label(self, width=2, text='☐', font=(FONT, 12, 'bold'),
                               bg=background, anchor='w')
        self.label = tk.Label(self, text=self._text, font=(FONT, 11),
                              bg=background, anchor='w', justify='left')
        self.marker.pack(side='left', padx=(2, 0))
        self.label.pack(side='left', fill='x', expand=True)
        for widget in (self, self.marker, self.label):
            widget.bind('<Button-1>', self._toggle, add='+')
            widget.bind('<Return>', self._toggle, add='+')
            widget.bind('<space>', self._toggle, add='+')
            widget.configure(cursor='hand2')
        self.bind('<FocusIn>', lambda _event: self._refresh())
        self.bind('<FocusOut>', lambda _event: self._refresh())
        self._trace = variable.trace_add('write', lambda *_: self._refresh())
        self.bind('<Destroy>', self._remove_trace, add='+')
        self._refresh()

    def _remove_trace(self, _event=None):
        if self._trace is not None:
            try:
                self.variable.trace_remove('write', self._trace)
            except tk.TclError:
                pass
            self._trace = None

    def _toggle(self, _event=None):
        if self._enabled:
            self.variable.set(not bool(self.variable.get()))
        return 'break'

    def _refresh(self):
        checked = bool(self.variable.get())
        color = CONFIRM_GREEN if checked else CONFIRM_RED
        if not self._enabled:
            color = '#9aa6b2'
        self.marker.configure(text='☑' if checked else '☐', fg=color)
        self.label.configure(fg=color)
        self.configure(highlightbackground=color if self.focus_get() is self else self._background)

    def configure(self, cnf=None, **kwargs):
        state = kwargs.pop('state', None)
        result = super().configure(cnf or {}, **kwargs)
        if state is not None:
            self._enabled = state != 'disabled'
            self.marker.configure(state='normal' if self._enabled else 'disabled')
            self.label.configure(state='normal' if self._enabled else 'disabled')
            self._refresh()
        return result

    config = configure


from prod_board_ui import BoardPositionPanel
import prod_board_position as board


class ProductionApp(BoardPositionPanel, SequencePanel, HallSetupPanel, DynamicSpeedPanel, ManualForceAlignmentPanel, tk.Tk):
    def __init__(self, config=None, simulate=False, results=None):
        super().__init__()
        self.title('生产测试上位机 V1.3.2（1228）' + (' · 模拟模式' if simulate else ''))
        self.geometry('1360x900'); self.minsize(1100, 740)
        self.configure(bg=BG)
        self.config_data = copy.deepcopy(config or load_config()[0])
        ensure_tools_on_path(resolve_tools_dir(self.config_data.get('tools_dir')))
        self.simulate = simulate
        self.auto_zero_reference_mm = None
        self.results_root = results or result_root(self.config_data['paths']['results'])
        self.results_root=Path(self.results_root)
        self.restoring=False
        self.events = queue.Queue()
        self.bench = BenchLink(self.config_data, self.log)
        self.can = CanLink(self.config_data, self.log)
        self.engine = SimMeasurements(self.config_data) if simulate else RealMeasurements(self.config_data, self.bench, self.can)
        self.job = None; self.phase_job = None; self.phase_receiver = None; self.phase_last_draw_at = 0.0
        self.phase_rows = []; self._phase_plot_dirty = False
        self.alignment_job = None; self.alignment_rows = []; self.alignment_folder = None; self.alignment_last_draw_at = 0.0
        self.alignment_angle_deg = None; self.alignment_sequence_index = None
        self.alignment_flow = AlignmentSession()
        self.alignment_temperature = AlignmentTemperatureGate()
        self.alignment_scope = None
        self.session = None; self.busy = False; self.closing = False
        # Device snapshots can block while a serial reader is servicing a frame.
        # Keep the Tk thread non-blocking so phase events, live cards and plots continue.
        self.device_samples = {}; self.device_errors = {}; self.device_snapshot_inflight = False
        self.sim_can_connected = False; self.sim_motor_id = None
        self.positioning = SimPositioning(self.config_data,self.engine) if simulate else BenchPositioning(self.config_data,self.bench,self.can,self.log)
        self.move_job = None; self.destroyed = False
        self.unconfirmed_pwm_target = None
        self.unconfirmed_stepper_stop = False
        self._pending_stop_worker = None
        self.zero_ready = False; self.fault_latched = False
        self.overwrite_existing_serial = False
        self._serial_prompted_value = ''
        self.lockables = []; self.pages = {}; self.views = {}; self.live_points = {}
        # Each experiment owns an independent stopwatch.  The timer is driven
        # by Tk's event loop so it never blocks acquisition workers.
        self._timed_jobs = {}
        self._stopwatch_after = {}
        self._report_exports = set()
        self._measurement_view_generation = 0
        self._recipe_display_key = None
        self.saved_result_views = {}
        self._saved_results_generation = 0
        self._saved_results_after = None
        self._poll_exception_reported = False
        self._init_manual_force_alignment()
        self._init_sequence()
        self._style(); self._build()
        self._bind_wheel(self)
        self.after(0,self.restore_last_workpiece)
        self.protocol('WM_DELETE_WINDOW', self.close)
        self.after(100, self._poll)
        self.show_page('setup')
        self.log('模拟模式：不打开串口或 CAN。' if simulate else '核对设备端口、工件与行程后，可在一键实验流程开始测量。')

    def _style(self):
        s = ttk.Style(self); s.theme_use('clam')
        s.configure('.', font=(FONT, 11), background=BG, foreground=INK)
        s.configure('TFrame', background=BG)
        s.configure('Card.TFrame', background='white')
        s.configure('TLabel', background=BG)
        s.configure('Card.TLabel', background='white')
        s.configure('Title.TLabel', font=(FONT, 20, 'bold'))
        s.configure('Sub.TLabel', foreground=MUTED)
        s.configure('TButton', padding=(15, 9))
        s.configure('Accent.TButton', background=BLUE, foreground='white', font=(FONT, 12, 'bold'))
        s.map('Accent.TButton', background=[('disabled', '#9faebb'), ('active', '#075d9b')])
        s.configure('Stop.TButton', background='#b83435', foreground='white', font=(FONT, 13, 'bold'))
        s.configure('TCheckbutton', padding=5)
        s.configure('Treeview', rowheight=30)

    def _label(self, parent, text='', **kw):
        label = ttk.Label(parent, text=text, **kw); label.pack(anchor='w', pady=5)
        return label

    def _editable(self, widget, mode='normal'):
        self.lockables.append((widget, mode)); return widget

    def _confirm_checkbutton(self, parent, text, variable):
        return ConfirmCheckbutton(parent, text=text, variable=variable)

    def _build(self):
        top=ttk.Frame(self,padding=(20,10));top.pack(fill='x')
        ttk.Label(top,text='生产测试'+(' / 模拟' if self.simulate else ''),font=(FONT,18,'bold')).grid(row=0,column=0,padx=(0,18))
        self.live=tk.StringVar(value='设备未连接')
        self.position_value=tk.StringVar(value='—');self.force_value=tk.StringVar(value='—');self.iq_value=tk.StringVar(value='—');self.temperature_value=tk.StringVar(value='—')
        self.position_caption=tk.StringVar(value='位置 · mm')
        self.iq_caption=tk.StringVar(value='Iq · A')
        for column,(caption,var) in enumerate([(self.position_caption,self.position_value),('力 · N',self.force_value),(self.iq_caption,self.iq_value),('板温 · ℃',self.temperature_value)],1):
            card=ttk.Frame(top,style='Card.TFrame',padding=(12,5));card.grid(row=0,column=column,sticky='new',padx=5)
            top.columnconfigure(column,weight=1)
            label=ttk.Label(card,textvariable=caption,style='Card.TLabel') if isinstance(caption,tk.StringVar) else ttk.Label(card,text=caption,style='Card.TLabel')
            label.pack(anchor='w')
            value_label = ttk.Label(card,textvariable=var,font=(FONT,24,'bold'),foreground=BLUE,style='Card.TLabel')
            value_label.pack(anchor='w')
            if var is self.position_value:
                self.position_card = card
            if var is self.temperature_value:
                self.temperature_label = value_label
                value_label.configure(foreground=board_temperature_color(var.get()))
                # Covers live telemetry, simulation, disconnection and stale-data resets.
                var.trace_add('write', lambda *_: self.temperature_label.configure(
                    foreground=board_temperature_color(self.temperature_value.get())))
        ttk.Button(top,text='停止 / 关闭输出',style='Stop.TButton',command=self.stop).grid(row=0,column=5,padx=(15,0))
        # Transparent text floats over the page; no header row is reserved.
        self.scale_delta_trail = ScaleDeltaTrail(self, anchor=self.position_card,
            background=BG, font=(FONT, 17, 'bold'), positive='#ff1744', negative='#00a63c')
        body = ttk.Frame(self, padding=(16, 0, 16, 0)); body.pack(fill='both', expand=True)
        nav = ttk.Frame(body, width=205); nav.pack(side='left', fill='y', padx=(0, 16)); nav.pack_propagate(False)
        self.sidebar = nav
        # Keep the operator workflow in the same order as the physical test
        # sequence.  TASKS remains a data/report mapping, so changing the
        # navigation order does not alter result categories or their storage.
        for key, label in [('setup', '设备与工件'),
                           ('sequence', '一键实验流程'),
                           ('records', '测试记录')]:
            ttk.Button(nav, text=('齿槽力·动摩擦力\n霍尔位置查表' if key=='hall' else label), padding=(15,8),
                       command=lambda k=key:self.show_page(k)).pack(fill='x', pady=4)
        self.nav_info = tk.StringVar(value='尚未建立工件记录')
        ttk.Label(nav, textvariable=self.nav_info, wraplength=195, style='Sub.TLabel',
                  font=(FONT, 10)).pack(fill='x', pady=(8, 6))
        ttk.Label(nav, text='四项实验依次自动测量\n测试结束自动保存',
                  style='Sub.TLabel', font=(FONT, 10)).pack(anchor='w')
        self._build_flash_sidebar(nav)
        self.container = ttk.Frame(body); self.container.pack(side='left', fill='both', expand=True)
        self.container.rowconfigure(0, weight=1); self.container.columnconfigure(0, weight=1)
        nav_task_order = ORDER
        for key in ('setup', 'sequence', 'records'):
            p = ttk.Frame(self.container, padding=12); p.grid(row=0, column=0, sticky='nsew'); self.pages[key]=p
        self._build_sequence()
        for key in nav_task_order:
            p = ttk.Frame(self.sequence_details, padding=8)
            p.grid(row=0, column=0, sticky='nsew'); self.pages[key]=p
        self._build_setup()
        for task in TASKS:
            if task == 'phase_hall':
                self._build_phase_hall()
            elif task == 'thrust_scan':
                from prod_vector_view import build_thrust_scan_page
                build_thrust_scan_page(self)
            elif task == 'elec_alignment':
                self._build_elec_alignment()
            else:
                self._build_test(task)
        self._build_records()
        self._show_sequence_detail(ORDER[0])
        bottom = ttk.Frame(self, padding=(20, 8, 20, 12)); bottom.pack(fill='x')
        self.notice = tk.StringVar(value='就绪')
        ttk.Label(bottom, textvariable=self.notice, wraplength=1280).pack(anchor='w')
        logbar = ttk.Frame(bottom); logbar.pack(fill='x')
        ttk.Label(logbar, text='运行日志', style='Sub.TLabel').pack(side='left')
        ttk.Button(logbar, text='展开 / 收起', command=self.toggle_log).pack(side='right')
        self.logtext = tk.Text(bottom, height=5, font=('Consolas', 10), relief='flat', bg='white', state='disabled')
        self.log_shown=False

    def _build_setup(self):
        outer=self.pages['setup']
        # 小分辨率下可滚动，连接、定位、工件参数均可见。
        canvas=tk.Canvas(outer,bg=BG,highlightthickness=0)
        self.setup_canvas=canvas;self._wheel_delta=0
        scrollbar=ttk.Scrollbar(outer,orient='vertical',command=canvas.yview)
        scrollbar.pack(side='right',fill='y');canvas.pack(fill='both',expand=True)
        canvas.configure(yscrollcommand=scrollbar.set)
        p=ttk.Frame(canvas); item=canvas.create_window((0,0),window=p,anchor='nw')
        p.bind('<Configure>',lambda _:canvas.configure(scrollregion=canvas.bbox('all')))
        canvas.bind('<Configure>',lambda e:canvas.itemconfigure(item,width=e.width))
        self._label(p, '设备与工件', style='Title.TLabel')
        self._label(p, '填写工件信息并确认装夹和行程后，可在“一键实验流程”连续完成四项测量。程序可自动连接设备并使用当前工件零点或本机型的内置零点。', style='Sub.TLabel')
        card=ttk.LabelFrame(p, text='工件信息', padding=10); card.pack(fill='x', pady=8)
        cfg=production_config(self.config_data)
        self.serial=tk.StringVar(); self.profile=tk.StringVar(value=PROFILES[cfg['profile']]['label'])
        spec = PROFILES[cfg['profile']]
        node = self.config_data['can']['motor_id']
        self.motor=tk.StringVar(value=str(node if node in spec['motor_ids'] else spec['default_id']))
        self.travel=tk.StringVar(value=f"{cfg['travel_mm']:g}")
        for col,(name,var,width) in enumerate([('电机编号',self.serial,23),('电机规格',self.profile,10),('Motor ID',self.motor,8),('测试行程 / mm',self.travel,10)]):
            ttk.Label(card,text=name).grid(row=0,column=col,sticky='w',padx=8,pady=4)
            if name=='电机规格':
                w=ttk.Combobox(card,textvariable=var,values=[s['label'] for s in PROFILES.values()],width=width,state='readonly')
                w.bind('<<ComboboxSelected>>', self._profile_changed); mode='readonly'
            elif name=='Motor ID':
                w=ttk.Combobox(card,textvariable=var,values=PROFILES[cfg['profile']]['motor_ids'],width=width,state='readonly')
                self.motor_box=w; mode='readonly'
            else: w=ttk.Entry(card,textvariable=var,width=width);mode='normal'
            w.grid(row=1,column=col,sticky='ew',padx=8,pady=6);self._editable(w,mode)
            if name=='电机编号':
                self.serial_entry=w
                w.bind('<FocusOut>', self._confirm_existing_serial, add='+')
                w.bind('<Return>', self._confirm_existing_serial, add='+')
        self.workpiece_ready=tk.BooleanVar()
        self._editable(self._confirm_checkbutton(
            card, '工件已装夹；0～终点行程内无干涉；测力传感器及运动方向已核对',
            self.workpiece_ready)).grid(row=2,column=0,columnspan=4,sticky='w',pady=8)
        ttk.Label(card, text='行程可填正数或负数，例如 −19 表示从工件零点沿负方向测量 19 mm。',
                  style='Sub.TLabel').grid(row=3,column=0,columnspan=4,sticky='w',padx=8)
        devices=ttk.Frame(p);devices.pack(fill='x',pady=6)
        devices.columnconfigure(0,weight=3);devices.columnconfigure(1,weight=2)
        benchcard=ttk.LabelFrame(devices,text='台架三设备 · RS485',padding=10)
        benchcard.grid(row=0,column=0,sticky='nsew',padx=(0,8))
        cancard=ttk.LabelFrame(devices,text='被测直线电机 · CAN',padding=10)
        cancard.grid(row=0,column=1,sticky='nsew')
        def arrange_devices(event):
            if event.width<980:
                benchcard.grid_configure(row=0,column=0,columnspan=2,padx=0)
                cancard.grid_configure(row=1,column=0,columnspan=2,pady=(8,0))
            else:
                benchcard.grid_configure(row=0,column=0,columnspan=1,padx=(0,8))
                cancard.grid_configure(row=0,column=1,columnspan=1,pady=0)
        devices.bind('<Configure>',arrange_devices)
        self.port_vars=[];self.port_boxes=[]
        self.bench_status_vars={}
        for i,(device,name) in enumerate(zip(self.config_data['bench']['devices'],['步进电机','磁栅尺','测力计'])):
            v=tk.StringVar(value=device['port']); self.port_vars.append(v)
            ttk.Label(benchcard,text=name).grid(row=i,column=0,sticky='w',padx=4,pady=3)
            box=ttk.Combobox(benchcard,textvariable=v,width=9,postcommand=self.refresh_ports)
            box.grid(row=i,column=1,padx=4);self.port_boxes.append(box)
            self._editable(box)
            ttk.Label(benchcard,text=f"{device['baud']} / 站号 {device['address']}",style='Sub.TLabel').grid(row=i,column=2,padx=4)
            status=tk.StringVar(value='未连接');self.bench_status_vars[device['role']]=status
            ttk.Label(benchcard,textvariable=status,width=22).grid(row=i,column=3,padx=4)
        buttons=ttk.Frame(benchcard);buttons.grid(row=3,column=0,columnspan=4,sticky='w',pady=(8,0))
        self._editable(ttk.Button(buttons,text='刷新串口',command=self.refresh_ports)).pack(side='left',padx=(0,5))
        for text,cmd in [('连接台架',self.connect_bench),('断开台架',self.disconnect_bench),('清除报警',self.clear_alarm)]:
            self._editable(ttk.Button(buttons,text=text,command=cmd)).pack(side='left',padx=(0,5))
        self.driver_hint=tk.StringVar(value='')
        ttk.Label(benchcard,textvariable=self.driver_hint,wraplength=520,style='Sub.TLabel').grid(
            row=4,column=0,columnspan=4,sticky='w',pady=(6,0))
        self.channel=tk.StringVar(value=self.config_data['can']['channel'])
        row=ttk.Frame(cancard);row.pack(fill='x',pady=4)
        ttk.Label(row,text='CAN 通道').pack(side='left',padx=(0,8))
        self._editable(ttk.Entry(row,textvariable=self.channel,width=9)).pack(side='left')
        self.can_status=tk.StringVar(value='未连接')
        self._label(cancard,textvariable=self.can_status)
        self._label(cancard,'规格 / Motor ID 使用上方工件选择。',style='Sub.TLabel')
        row=ttk.Frame(cancard);row.pack(fill='x',pady=8)
        for text,cmd in [('连接电机',self.connect_motor),('重新连接电机',self.reconnect_motor),('断开电机',self.disconnect_motor)]:
            self._editable(ttk.Button(row,text=text,command=cmd)).pack(side='left',padx=(0,6))
        self._label(cancard,'“断开电机”仅断开 CAN 通信，不切断电源；实际断电请操作设备电源。',
                    style='Sub.TLabel',wraplength=510)
        motion=ttk.LabelFrame(p,text='步进定位与工件零点',padding=10);motion.pack(fill='x',pady=8)
        self.motion_frame=motion
        self.position_text=tk.StringVar(value='磁栅绝对位置 — mm · 工件相对位置未设零')
        self.target_mode=tk.StringVar(value='磁栅绝对位置')
        self.target=tk.StringVar()
        self.jog_step=tk.StringVar(value='1')
        self.zero_text=tk.StringVar(value='工件零点未设置')
        self.move_status=tk.StringVar(value='点动为每次点击移动一个步长；可随时使用右上角停止按钮。')

        self.manual_motion_body=ttk.Frame(motion)
        self.manual_motion_body.pack(fill='x')
        self.position_status_label=self._label(self.manual_motion_body,textvariable=self.position_text,font=(FONT,12))
        self.move_confirm=tk.BooleanVar()
        self.move_confirm_widget=self._editable(self._confirm_checkbutton(
            self.manual_motion_body, '已断开被测电机功率电源，已确认本次移动路径无干涉',
            self.move_confirm))
        self.move_confirm_widget.pack(anchor='w')
        row=ttk.Frame(self.manual_motion_body);row.pack(fill='x',pady=6)
        self.target_row=row
        self._editable(ttk.Combobox(row,textvariable=self.target_mode,values=['磁栅绝对位置','工件相对位置'],state='readonly',width=14),'readonly').pack(side='left')
        self._editable(ttk.Entry(row,textvariable=self.target,width=11)).pack(side='left',padx=6)
        ttk.Label(row,text='mm').pack(side='left')
        self._editable(ttk.Button(row,text='移动到目标',command=self.move_to_target,style='Accent.TButton')).pack(side='left',padx=12)
        row=ttk.Frame(self.manual_motion_body);row.pack(fill='x',pady=4)
        ttk.Label(row,text='点动步长 / mm').pack(side='left')
        self._editable(ttk.Combobox(row,textvariable=self.jog_step,values=['0.1','0.5','1','5'],width=7)).pack(side='left',padx=8)
        for label,sign in [('− 方向',-1),('+ 方向',1)]:
            self._editable(ttk.Button(row,text=label,command=lambda s=sign:self.jog(s))).pack(side='left',padx=3)
        row=ttk.Frame(self.manual_motion_body);row.pack(fill='x',pady=(6,0))
        self.manual_zero_row=row
        self._editable(ttk.Button(row,text='设置当前位置为工件零点',command=self.set_zero)).pack(side='left')
        self._editable(ttk.Button(row,text='恢复记录零点',command=self.restore_origin)).pack(side='left',padx=6)
        self._editable(ttk.Button(row,text='下一工件',command=self.new_workpiece)).pack(side='left',padx=6)
        ttk.Label(row,textvariable=self.zero_text,wraplength=440).pack(side='left',padx=8)
        self.move_status_label=self._label(self.manual_motion_body,textvariable=self.move_status,wraplength=950,style='Sub.TLabel')

        self.small_motion_body=ttk.LabelFrame(p,text='工件零点',padding=10)
        small_buttons=ttk.Frame(self.small_motion_body);small_buttons.pack(fill='x',pady=4)
        self._editable(ttk.Button(small_buttons,text='自动设置零点',command=self.auto_set_motor_zero,
                                  style='Accent.TButton')).pack(side='left',padx=(0,10))
        self._editable(ttk.Button(small_buttons,text='走一个完整行程',command=self.run_auto_full_stroke,
                                  style='Accent.TButton')).pack(side='left')
        self.restore_zero_button = self._editable(ttk.Button(small_buttons,
            text='恢复记录零点', command=self.restore_origin))
        self.restore_zero_button.pack(side='left', padx=(10,0))
        auto_status=ttk.Frame(small_buttons);auto_status.pack(side='left',fill='x',expand=True,padx=(18,0))
        self.auto_zero_status_label=ttk.Label(auto_status,textvariable=self.zero_text,wraplength=620)
        self.auto_zero_status_label.pack(anchor='w')
        self.auto_move_status_label=ttk.Label(auto_status,textvariable=self.move_status,wraplength=620,style='Sub.TLabel')
        self.auto_move_status_label.pack(anchor='w')
        small_zero=ttk.Frame(self.small_motion_body);small_zero.pack(fill='x',pady=(8,0))
        ttk.Label(small_zero,text='内置零点磁栅位置 / mm').pack(side='left')
        self.auto_zero_reference_var=tk.StringVar()
        self.auto_zero_reference_hint=tk.StringVar()
        self._sync_auto_zero_reference()
        self._editable(ttk.Entry(small_zero,textvariable=self.auto_zero_reference_var,width=14)).pack(side='left',padx=8)
        self._editable(ttk.Button(small_zero,text='修改内置零点',command=self.modify_auto_zero_reference)).pack(side='left')
        self._label(self.small_motion_body,textvariable=self.auto_zero_reference_hint,wraplength=950,style='Sub.TLabel')
        self._refresh_zero_status_color()
        self._update_motion_controls()
        self._label(p,'大、中、小电机均可自动设置零点和执行完整行程；内置零点按规格和 Motor ID 分别保存。\n完整行程按所填正负方向移动，回程返回工件零点。',wraplength=950,style='Sub.TLabel')
        for v in (self.serial,self.profile,self.motor,self.travel): v.trace_add('write',self._recipe_changed)
        self.refresh_ports()

    def refresh_ports(self):
        from prod_devices import available_ports
        try:
            ports=available_ports([v.get() for v in self.port_vars])
        except Exception as exc:
            self.log('扫描串口失败，可手动输入 COM 口：'+str(exc));return
        for box in self.port_boxes:box.configure(values=ports)

    def _existing_serial_folder(self, serial):
        """Return the current result folder for a serial, if it has a record."""
        value=str(serial or '').strip()
        if not value:
            return None
        prefix='模拟_' if self.simulate else ''
        folder=self.results_root/(prefix+safe_name(value))
        return folder if (folder/'工件记录.json').is_file() else None

    def _confirm_existing_serial(self, _event=None):
        """Explain reuse; replacement consent belongs to the selected experiment."""
        if self.restoring or self.busy or self.closing:
            return
        serial=str(self.serial.get() or '').strip()
        if not serial or serial==self._serial_prompted_value:
            return
        self._serial_prompted_value=serial
        self.overwrite_existing_serial=False
        folder=self._existing_serial_folder(serial)
        if folder is None:
            return
        self.notify(f'电机编号“{serial}”已有数据；开始实验时可确认仅覆盖当前实验，其余项目保留。')

    def _measurement_session(self, recipe, task, *, resume=False, restart=True):
        """Reuse a record and obtain consent before any experiment files change."""
        session = self.session
        if session is None:
            if resume:
                raise ValueError('请先恢复包含断点的工件记录')
            folder = self._existing_serial_folder(recipe['serial'])
            if folder is not None:
                session = Workpiece.load(folder, refresh=False)
        if session is not None:
            if session.simulate != self.simulate:
                raise ValueError('模拟记录与实机记录不能混用')
            # Automatic-zero preferences are UI setup values, not capture
            # parameters. A new bench reference must not block reuse of an
            # otherwise identical workpiece's completed experiment records.
            previous = session.recipe_for(task)
            saved, current = copy.deepcopy(previous), copy.deepcopy(recipe)
            for value in (saved, current):
                settings = value.get('settings', {})
                from prod_dynamic_route import KEY, start_endpoint
                if task == 'hall':
                    settings[KEY] = start_endpoint(settings)
                else:
                    settings.pop(KEY, None)
                    settings.pop('dynamic_force_speed_mm_s', None)
                for key in list(settings):
                    if (key.endswith('_auto_zero_reference_by_motor') or
                            key in ('auto_zero_reference_requires_confirmation', 'auto_zero_confirmed_nodes')):
                        settings.pop(key)
            if resume and task == 'hall':
                from prod_force_sweep import saved_sweep_recipe
                saved, current = (saved_sweep_recipe(session, r) for r in (saved, current))
            changed = saved != current
            if changed and (resume or not restart):
                raise ValueError('当前参数与本项原测量参数不一致；断点续测或继续采样须使用本项原参数，'
                                 '如需使用当前参数，请重新开始该实验')
            if (restart and not resume and (session.has_measurement(task) or changed)
                    and not self._sequence_overwrite_authorized(task)):
                title = {**LEGACY_TASKS, **TASKS}[task]
                has_data = session.has_measurement(task)
                detail = (f'\n原记录：{recipe_caption(previous)}\n'
                          f'本次使用：{recipe_caption(recipe)}\n采样参数按当前设置执行。\n' if changed else '')
                if not messagebox.askyesno(
                        '覆盖当前实验数据' if has_data else '按当前参数开始实验',
                        f'电机编号“{recipe["serial"]}”'+
                        (f'已有“{title}”数据。\n' if has_data else f'即将开始“{title}”。\n')+
                        detail+('是否仅覆盖这一项数据，并按当前参数重新开始该实验？\n' if has_data
                                else '是否按当前参数开始这一项实验？\n')+
                        '其他实验数据及其原采集参数保留；本项旧数据将归档到“重要数据汇总/历史”。\n'
                        '选择“否”将取消重测，保留现有数据。',
                        parent=self, default=messagebox.NO):
                    self.notify(f'已取消重测“{title}”，现有实验数据已保留')
                    return None
                if (task == 'elec_alignment' and self.sequence.phase == 'manual'
                        and self.sequence.current == task and self.sequence_recipe == recipe
                        and self.sequence_channel == self.channel.get().strip()):
                    # Reading a modal confirmation can outlast the APP proof.
                    # Keep this explicit consent while a fresh read is obtained;
                    # it is consumed when this category actually starts.
                    self.sequence_authorized.add(task)
                    self.sequence_remeasure_pending = task
        else:
            session = Workpiece(self.results_root, recipe, self.simulate)
        session.select_recipe(recipe)
        if session is not self.session:
            self.session = session
            self.overwrite_existing_serial = False
            self._show_saved_measurements()
        return session

    def _show_saved_measurements(self):
        """Show the reused record without rewriting any saved experiment data."""
        self._cancel_saved_results_refresh()
        from prod_continue import _core
        current = _core(self.recipe())
        self.saved_result_views = {task: entry for task, entry in self.saved_result_views.items()
                                  if _core(entry['recipe']) == current
                                  and entry['folder'].resolve().is_relative_to(self.session.folder.resolve())}
        if self.saved_result_views and self.alignment_flow.round_folder is None:
            self._alignment_scope_check()
        for task, view in self.views.items():
            if task in self.saved_result_views:
                self._display_saved_result(task, self.saved_result_views[task])
                continue
            record = self.session.data['measurements'].get(task, {})
            self.sequence_timers[task].set(clock_text(*saved_time(record)))
            result = record.get('result') or {}
            if task == 'phase_hall':
                self.phase_folder = self.session.folder/record['folder'] if record.get('folder') else None
                self.phase_rows = self._read_phase_rows(self.phase_folder) if self.phase_folder else []
            if task == 'elec_alignment':
                self.alignment_rows = (self._read_alignment_rows(self._alignment_root())
                    if record.get('folder') and result.get('calibration_schema') not in VECTOR_SCHEMAS else [])
            self.clear_charts(view)
            view['progress']['value'] = 100 if record.get('state') == 'completed' else 0
            view['status'].set({'completed':'已恢复结果', 'failed':'上次失败，可重测',
                                'stopped':'上次中断，可续测'}.get(record.get('state'), '尚未测试'))
            view['result'].set(self.result_text(task, result) if result.get('summary')
                               else record.get('error') or '尚未测试')
            if record.get('state') == 'completed' and result:
                self.draw_result(task, result)
            elif task == 'phase_hall' and self.phase_rows:
                view['pwm_current'].set_rows(self.phase_rows)
            if record:
                view['result'].set('本项已保存参数：'+recipe_caption(self.session.recipe_for(task))+'\n'+view['result'].get())

    def _lock_ports(self):
        for box in self.port_boxes:
            box.configure(state='disabled' if self.busy or self.bench_connected() else 'normal')

    def _build_test(self, task):
        p = self.pages[task]
        recipe=tk.StringVar()
        if task=='hall':
            header = ttk.Frame(p)
            header.pack(fill='x', pady=5)
            ttk.Label(header, text=TASKS[task], style='Title.TLabel').pack(side='left')
            self.hall_flash_success_label=ttk.Label(header,textvariable=self.hall_flash_success,
                foreground=CONFIRM_GREEN,font=(FONT,11,'bold'),justify='left',wraplength=360)
            self.hall_flash_success_label.pack(side='right', padx=8)
            self._build_dynamic_speed(p)
        else:
            self._label(p, TASKS[task], style='Title.TLabel')
            self._label(p, '接通被测电机功率电源。按电机行程等距测量 8 个位置（含两端）；每档电流前关闭驱动、归零停稳并重测本档 F0，再测带电力并计算 F−F0。',
                        wraplength=1000, style='Sub.TLabel')
            self._label(p, textvariable=recipe)
        confirm=tk.BooleanVar()
        # Confirmation is shared by the unified sequence above the detail area.
        row=ttk.Frame(p);row.pack(fill='x',pady=8)
        ttk.Button(row,text='打开本项记录',command=lambda:self.open_task(task)).pack(side='right')
        status=tk.StringVar(value='尚未测试');ttk.Label(row,textvariable=status,wraplength=680).pack(side='left',padx=18)
        if task in ('thrust','hall'):
            controls=ttk.Frame(p)
            self._editable(ttk.Button(controls,text='步进回到工件零点',command=lambda:self.return_to_zero(task))).pack(side='left')
            if task=='thrust':
                self._editable(ttk.Button(controls,text='从断点继续测量',command=lambda:self.start_test('thrust',resume=True))).pack(side='left',padx=10)
                self._label(p,'位置偏差超过 0.05 mm 时，确认关闭输出后仅跳过当前电流档；普通采样异常最多续测三次，其他保护按原规则暂停。',style='Sub.TLabel')
            else:
                self.hall_resume_button=self._editable(ttk.Button(row,text='从断点继续测量',
                    command=lambda:self.continue_experiment('hall')))
                self.hall_resume_button.pack(side='right',padx=8)
        progress=ttk.Progressbar(p,mode='determinate');progress.pack(fill='x',pady=5)
        result=tk.StringVar(value='测量完成后在此显示结果；可以单独重测该项。')
        force_chart=None;adc_chart=None
        if task=='hall':
            notebook=ttk.Notebook(p);notebook.pack(fill='both',expand=True,pady=(2,4))
            force_page=ttk.Frame(notebook);hall_page=ttk.Frame(notebook);adc_page=ttk.Frame(notebook)
            notebook.add(hall_page,text='全行程位置误差');notebook.add(force_page,text='齿槽力与动摩擦力');notebook.add(adc_page,text='两路霍尔原始ADC')
            self.hall_values=tk.StringVar(value='Sin — counts   ·   Cos — counts（等待新鲜 CAN 遥测）')
            self._label(adc_page,textvariable=self.hall_values,font=(FONT,12))
            self._label(adc_page,'连续运动中按磁栅位置采点，Sin / Cos 为对应时刻单帧原始 ADC；两路均直接来自 CAN 报文。',style='Sub.TLabel')
            adc_chart=Chart(adc_page,xlabel='工件相对位置 / mm',ylabel='原始 ADC / counts',height=240)
            adc_chart.pack(fill='both',expand=True)
            adc_parameters=tk.StringVar(value='图1重要参数：等待霍尔位置标定结果')
            self._label(adc_page,textvariable=adc_parameters,wraplength=1000,font=(FONT,11))
            self._build_position_controls(notebook,hall_page)
            self._label(force_page,'不同速度自动叠加；同色为同一速度，实线为齿槽力、虚线为摩擦力；红线为 0 N。速度箭头表示“设定→指令”。',style='Sub.TLabel')
            self._build_manual_force_alignment(force_page)
            force_chart=Chart(force_page,xlabel='位置 / mm',ylabel='力 / N',height=340,
                              include_zero=True,zero_color='#d62728',legend_wrap=True)
            force_chart.pack(fill='both',expand=True)
            chart=Chart(hall_page,xlabel='磁栅位置 / mm',ylabel='误差 / mm',height=240,include_zero=True,legend_wrap=True)
            chart.pack(fill='both',expand=True)
        else:
            self._label(p,textvariable=result,wraplength=1000,font=(FONT,12))
            if task == 'thrust':
                charts_frame = ttk.Frame(p)
                charts_frame.pack(fill='both', expand=True, pady=(10, 4))
                chart=Chart(charts_frame, title='八位置推力系数曲线', xlabel='位置 / mm',
                            ylabel='推力系数 Kt / N/A', height=260,
                            empty_text='等待每个位置至少 2 个不同的有效电流点')
                chart.pack(fill='both', expand=True)
                force_chart=Chart(charts_frame, title='各位置力—Iq 实测曲线',
                                  xlabel='实测 Iq / A', ylabel='力 / N', height=260,
                                  empty_text='等待有效力—Iq 测量点')
                force_chart.pack(fill='both', expand=True, pady=(8, 0))
            else:
                chart=Chart(p,xlabel='位置 / mm',ylabel='测量值',height=260)
                chart.pack(fill='both',expand=True,pady=(10,4))
        self.views[task]=dict(recipe=recipe,confirm=confirm,status=status,progress=progress,result=result,chart=chart,force_chart=force_chart,adc_chart=adc_chart,adc_parameters=locals().get('adc_parameters'))

    def _build_phase_hall(self):
        """Compact production page for the migrated current/Hall experiment."""
        p = self.pages['phase_hall']
        self._label(p, TASKS['phase_hall'], style='Title.TLabel')
        recipe = tk.StringVar()
        controls = ttk.Frame(p); controls.pack(fill='x', pady=8)
        controls.columnconfigure(0, weight=3); controls.columnconfigure(1, weight=2)
        button_frame = ttk.Frame(controls); button_frame.grid(row=0, column=0, sticky='nw')
        start = ttk.Button(button_frame, text='开始逐位置测 A/B 相并计算 k', style='Accent.TButton', command=self.start_phase_hall)
        self._editable(start)
        stop = ttk.Button(button_frame, text='停止并关闭驱动', style='Stop.TButton', command=self.stop)
        stop.pack(side='left', padx=8)
        open_button = ttk.Button(button_frame, text='打开结果目录', command=self.open_phase_hall)
        open_button.pack(side='left', padx=8)
        # A/B phase current belongs only to this experiment.  Keep it in the
        # green live-data area beside the experiment buttons; the global
        # top card remains the normal CAN Iq card for every page.
        self.phase_live = tk.StringVar(value='实时 A/B 相电流与测点：等待设备回读…')
        live_frame = tk.LabelFrame(controls, text='实时 A/B 相电流与测点', bg=BG, fg=INK,
                                   padx=10, pady=8, height=126)
        live_frame.grid(row=0, column=1, sticky='nsew', padx=(18, 0))
        live_frame.grid_propagate(False)
        tk.Label(live_frame, textvariable=self.phase_live, bg=BG, fg=BLUE,
                 anchor='nw', justify='left', wraplength=430).pack(fill='both', expand=True)
        resume_row = ttk.Frame(p)
        resume_button = self._editable(ttk.Button(resume_row, text='从断点继续测量',
                                  command=lambda: self.start_phase_hall(resume=True)))
        resume_button.pack(side='left')
        status = tk.StringVar(value='尚未测试')
        ttk.Label(p, textvariable=status, wraplength=1000).pack(anchor='w', pady=4)
        progress = ttk.Progressbar(p, mode='determinate'); progress.pack(fill='x', pady=4)
        result = tk.StringVar(value='测量完成后在此显示每个位置、每个相别的线性拟合结果。')
        self._label(p, textvariable=result, wraplength=1000, font=(FONT, 12))
        canvas = tk.Canvas(p, background='white', highlightthickness=0, height=440)
        canvas.pack(fill='both', expand=True, pady=(8, 4))
        canvas.bind('<Configure>', lambda _event: self.draw_phase_hall())
        pwm_current = PhasePwmCurrentView(p)
        pwm_current.pack(fill='x', pady=(4, 10))
        # The page keeps the same view contract as the existing pages so
        # recipe changes, record refreshes and global locking remain uniform.
        self.views['phase_hall'] = dict(recipe=recipe, confirm=tk.BooleanVar(value=True),
                                       status=status, progress=progress, result=result,
                                       chart=canvas, phase_canvas=canvas, pwm_current=pwm_current)

    def _clear_vector_display(self):
        for task in ('elec_alignment', 'thrust_scan'):
            view = self.views[task]
            self.clear_charts(view)
            view['vector_tabs'].select(0)
            self.live_points[task] = []
            view['progress']['value'] = 0
            view['status'].set('等待本轮'+TASKS[task])
            view['result'].set('等待本轮采集与分析')
        self.alignment_rows = []

    def _build_elec_alignment(self):
        from prod_vector_view import build_vector_page
        build_vector_page(self)

    def _build_records(self):
        p=self.pages['records'];self._label(p,'测试记录',style='Title.TLabel')
        self._label(p,'每次测量保留独立文件夹。汇总显示本工件各项目的最新一次记录。',style='Sub.TLabel')
        self.records=ttk.Treeview(p,columns=('task','state','quality'),show='headings',height=8)
        for key,title,width in [('task','测试项目',220),('state','运行状态',180),('quality','数据质量',420)]:
            self.records.heading(key,text=title);self.records.column(key,width=width)
        self.records.pack(fill='x',pady=20)
        for title,command in [('恢复已保存工件',self.choose_workpiece),('打开本工件报告',self.open_report),('打开结果总目录',lambda:self.open_path(self.results_root))]:
            ttk.Button(p,text=title,command=command).pack(anchor='w',pady=6)
        self.force_export_button = ttk.Button(p, text='离线导出力学判定报告…', command=self.export_force_reports)
        self.force_export_button.pack(anchor='w', pady=6)
        self._label(p,'实验 1 的摩擦力与齿槽力判定见本工件报告。离线导出可选择单个工件或多个工件所在的目录。',
                    wraplength=900,style='Sub.TLabel')
        self.refresh_records()

    def show_page(self,key):
        if key in TASKS:
            self.pages['sequence'].tkraise()
            self._show_sequence_detail(key)
            self.refresh_recipe_text()
            return
        self.pages[key].tkraise();self.refresh_recipe_text()

    def _stopwatch_start(self, task, job):
        self._stopwatch_stop(task)
        record = self.session.data['measurements'].get(task, {}) if self.session else {}
        job.elapsed_before = record.get('elapsed_s', 0.)
        self._timed_jobs[task] = (job, record.get('elapsed_qualifier', ''))
        self._stopwatch_update(task)

    def _stopwatch_update(self, task):
        self._stopwatch_after.pop(task, None)
        entry = self._timed_jobs.get(task)
        if entry:
            job, qualifier = entry
            self.sequence_timers[task].set(clock_text(job.elapsed_before + (attempt_seconds(job, live=True) or 0.), qualifier))
            if getattr(job, 'measurement_finished', None) is None:
                self._stopwatch_after[task] = self.after(200, lambda: self._stopwatch_update(task))

    def _stopwatch_stop(self, task):
        callback = self._stopwatch_after.pop(task, None)
        if callback is not None:
            self.after_cancel(callback)
        entry = self._timed_jobs.pop(task, None)
        if entry:
            job, qualifier = entry
            self.sequence_timers[task].set(clock_text(job.elapsed_before + (attempt_seconds(job) or 0.), qualifier))

    def _profile_key(self):
        return next(k for k,v in PROFILES.items() if v['label']==self.profile.get())

    def _bind_wheel(self,widget):
        widget.bind('<MouseWheel>',self._on_mousewheel,add='+')
        widget.bind('<Button-4>',self._on_mousewheel,add='+')
        widget.bind('<Button-5>',self._on_mousewheel,add='+')
        for child in widget.winfo_children():self._bind_wheel(child)

    def _on_mousewheel(self,event):
        widget=event.widget
        # 日志和记录表使用控件自己的滚轮；设置页即使鼠标在输入框上也滚动整页。
        while widget is not None and widget not in (self.setup_canvas,self.pages['setup'],self.sequence_canvas,self.flash_sidebar_canvas):
            widget=getattr(widget,'master',None)
        if widget is None:return
        delta=getattr(event,'delta',0)
        if getattr(event,'num',None)==4:delta=120
        elif getattr(event,'num',None)==5:delta=-120
        self._wheel_delta+=delta
        steps=int(self._wheel_delta/120)
        if steps:
            canvas = self.setup_canvas if widget is self.pages['setup'] else widget
            canvas.yview_scroll(-steps*3,'units')
            self._wheel_delta-=steps*120
        return 'break'

    @property
    def fault_latched(self):
        return (self._fault_latched or self.unconfirmed_pwm_target is not None or self.unconfirmed_stepper_stop
                or (self._pending_stop_worker is not None and self._pending_stop_worker.is_alive()))

    @fault_latched.setter
    def fault_latched(self, value):
        self._fault_latched = value
        if not value:
            self._fault_reason = ''

    def _latch_fault(self, reason):
        self._fault_latched = True
        self._fault_reason = str(reason)

    def _stop_status_message(self):
        if self._fault_reason:
            return self._fault_reason
        if self._pending_stop_worker is not None and self._pending_stop_worker.is_alive():
            return '停止指令仍在执行，完成后可点击“清除报警”复核'
        if self.unconfirmed_pwm_target is not None:
            channel, node = self.unconfirmed_pwm_target
            return f'等待确认 CAN 通道 {channel}、Motor {node} 的输出已关闭，请点击“清除报警”复核'
        return '上次停止状态待确认，请点击“清除报警”复核步进停稳状态'

    def _remember_stop_failure(self, *, motor=False, stepper=False, worker=None):
        if self.simulate:
            self.fault_latched = True
            return
        if motor and self.unconfirmed_pwm_target is None:
            self.unconfirmed_pwm_target = (str(self.can.channel), self.can.motor_id)
        if stepper:
            self.unconfirmed_stepper_stop = True
        if worker is not None and worker.is_alive():
            self._pending_stop_worker = worker

    def _verify_motor_off(self, target):
        if (str(self.can.channel), self.can.motor_id) != target:
            raise ValueError(f'等待原 CAN 通道 {target[0]} 的 Motor {target[1]}，才能核验关断')
        self.can.check()
        receipt = self.can.disable_and_verify()
        if (not receipt or receipt.get('output_disabled_verified') is not True
                or (receipt.get('channel'), receipt.get('node_id')) != target):
            raise RuntimeError('未取得原通道和电机节点的关断校验记录')

    def reconnect_motor(self):
        if self.busy or self.closing:return
        self._sequence_connection_changed()
        self._clear_hall_flash_success()
        self._clear_hall_setup_values()
        def action():
            if not self.simulate:
                try:
                    if self.can.client:
                        self.can.client.end_power_session();self.can.disable_dut()
                except Exception as exc:self.log('重连前关闭输出未确认：'+str(exc))
                self.can.disconnect()
        def done(value,error):
            self.sim_can_connected=False
            if error:self.notify(error);return
            self.connect_motor()
        self._background(action,done)

    def return_to_zero(self,task='hall'):
        self.return_zero_task=task
        self.start_move(0.,'relative',return_zero=True)

    def _is_auto_position_profile(self):
        return self._profile_key() in PROFILES

    def _auto_position_label(self):
        return PROFILES[self._profile_key()]['label']

    def _require_auto_zero_reference(self):
        if self.simulate:
            return
        profile = self._profile_key()
        node = int(self.motor.get())
        value = auto_zero_reference(self.config_data, profile, node)
        if value is None:
            raise ValueError(f'{PROFILES[profile]["label"]} Motor {node} 尚未设置内置零点；'
                             '请填写当前台架测试起点的磁栅绝对位置，并点击“修改内置零点”')
        production = production_config(self.config_data)
        key = f'{profile}:{node}'
        if (production.get('auto_zero_reference_requires_confirmation')
                and key not in production.get('auto_zero_confirmed_nodes', [])):
            raise ValueError('已更换台架：旧内置零点尚未重新确认；请将新台架测试起点的磁栅绝对位置填入下方，并点击“修改内置零点”后再自动定位')
        self.auto_zero_reference_mm = value

    def auto_set_motor_zero(self):
        """Prepare the selected force firmware, then automatically set the zero."""
        if self.busy or self.closing or self._auto_zero_preparing():return
        if self.fault_latched:
            message = self._stop_status_message()
            self.move_status.set(message)
            self.notify(message)
            return
        try:
            if not self._is_auto_position_profile():raise ValueError('请先选择大、中、小电机规格')
            recipe = self.recipe()
            self._require_auto_zero_reference()
            if not self.workpiece_ready.get():raise ValueError('请先确认工件装夹、行程和方向')
            if not self.bench_connected():raise ValueError('请先连接台架三设备')
            self._prepare_auto_zero_firmware(recipe)
        except Exception as exc:
            self._set_zero_status(str(exc), ready=False)
            message = '自动设零未启动：'+str(exc)
            self.move_status.set(message)
            self.notify(message)
            messagebox.showerror('自动设零未启动', str(exc), parent=self)

    def _run_verified_auto_zero(self, *, sequence_owned=False):
        """Move the selected motor to its configured zero and commit it."""
        if self.busy or self.closing:return
        try:
            if not self._is_auto_position_profile():raise ValueError('请先选择大、中、小电机规格')
            self.recipe()
            self._require_auto_zero_reference()
            if not self.workpiece_ready.get():raise ValueError('请先确认工件装夹、行程和方向')
            if not self.bench_connected():raise ValueError('请先连接台架三设备')
            if not self.motor_connected():
                raise ValueError('请先连接被测电机 CAN；自动定位需要通过 CAN 校验并关闭驱动输出')
            # In simulation there is no physical travel to wait for.  Commit
            # the simulated reference directly so the UI walkthrough reaches
            # the measurement page; the real-device motion path is unchanged.
            if self.simulate:
                self._set_zero_reference(automatic=True, sequence_owned=sequence_owned)
                return
            # If the live scale is already at the built-in reference, skip the
            # positioning job.  The safety step (disable output + verify zero
            # current) still runs before committing the zero, but the UI is not
            # held by a needless motion/driver-parameter transaction.
            sample = self.device_samples.get('scale') if hasattr(self, 'device_samples') else None
            absolute = getattr(sample, 'absolute_mm', None) if sample is not None else None
            fresh = sample is not None and time.monotonic()-sample.t <= 1.0
            arrival = float(self.config_data['bench'].get('manual_arrival_mm', .05))
            if fresh and absolute is not None and math.isfinite(absolute) and abs(absolute-self.auto_zero_reference_mm) <= arrival + 1e-9:
                self.move_status.set('已在内置零点容差内，正在关闭输出并写入工件零点…')
                self._set_zero_reference(automatic=True, verify_current=True, sequence_owned=sequence_owned)
                return
            self.start_move(self.auto_zero_reference_mm,'absolute',safe_automatic=True,auto_zero=True,sequence_owned=sequence_owned)
        except Exception as exc:
            self._set_zero_status(str(exc), ready=False)
            message='自动设零未启动：'+str(exc)
            self.move_status.set(message)
            self.notify(message)

    def modify_auto_zero_reference(self):
        """Confirm and persist a replacement zero reference for this node."""
        if self.busy or self.closing:return
        try:
            if not self._is_auto_position_profile():raise ValueError('请先选择大、中、小电机规格')
            value=float(self.auto_zero_reference_var.get())
            if not math.isfinite(value):raise ValueError
        except (TypeError,ValueError):
            self.notify('内置零点磁栅位置必须是有限数值');return
        if not messagebox.askyesno('确认修改内置零点',
                                    f'确认将当前台架 Motor {self.motor.get()} 的测试起点设为磁栅绝对位置 {value:.5f} mm？',
                                    parent=self):
            self._sync_auto_zero_reference()
            return
        motor_id=str(int(self.motor.get()))
        profile_key=self._profile_key()
        production=self.config_data.setdefault('production',{})
        references=production.setdefault(profile_key+'_auto_zero_reference_by_motor',{})
        references[motor_id]=value
        confirmed=production.setdefault('auto_zero_confirmed_nodes', [])
        key=f'{profile_key}:{motor_id}'
        if key not in confirmed:confirmed.append(key)
        self.auto_zero_reference_mm=value
        self.auto_zero_reference_var.set(f'{value:.5f}')
        try:
            save_config(self.config_data)
        except Exception as exc:
            self.notify('内置零点已在本次运行中生效，但配置保存失败：'+str(exc));return
        self.notify(f'Motor {motor_id} 的自动零点已修改为 {value:.5f} mm')

    # Backward-compatible method names retained for callers from the earlier
    # small-motor-only implementation.
    def auto_set_small_zero(self):
        return self.auto_set_motor_zero()

    def modify_small_zero_reference(self):
        return self.modify_auto_zero_reference()

    def run_auto_full_stroke(self, *, sequence_owned=False):
        """Traverse to the signed endpoint, then return to workpiece zero."""
        if self.busy or self.closing or self._auto_zero_preparing():return
        try:
            if not self._is_auto_position_profile():raise ValueError('请先选择大、中、小电机规格')
            recipe=self.recipe()
            if not self.workpiece_ready.get() or not self.zero_ready:
                raise ValueError('请先点击“自动设置零点”并等待完成')
            if not self.bench_connected():raise ValueError('请先连接台架三设备')
            if not self.motor_connected():
                raise ValueError('请先连接被测电机 CAN；完整行程需要通过 CAN 校验并关闭驱动输出')
            length=float(recipe['end_mm'])
            if not math.isfinite(length) or length==0:raise ValueError('电机完整行程必须为有限非零数')
            self._begin_hall_stroke()
            self.auto_stroke_length=length
            self.auto_stroke_phase=0
            self.start_move(length,'relative',safe_automatic=True,full_stroke=True,sequence_owned=sequence_owned)
            if not self.busy:
                self.auto_stroke_phase=None;self._end_hall_stroke(False)
        except Exception as exc:
            self._end_hall_stroke(False);self.notify(str(exc))
            from prod_hall_setup import HallAdcPreflightError
            if isinstance(exc, HallAdcPreflightError):
                self.move_status.set('完整行程未启动：'+str(exc))
                messagebox.showwarning('完整行程未启动', str(exc), parent=self)

    def run_small_full_stroke(self):
        return self.run_auto_full_stroke()

    def restore_last_workpiece(self):
        if self.session or self.busy:return
        import json
        pointer=self.results_root/('上次模拟工件.json' if self.simulate else '上次工件.json')
        if not pointer.is_file():return
        try:
            value=json.loads(pointer.read_text(encoding='utf-8-sig'))
            folder=(self.results_root/value['folder']).resolve()
            if folder.parent!=self.results_root.resolve():raise ValueError('上次工件路径无效')
            self.load_workpiece(folder)
        except Exception as exc:self.notify('恢复上次记录失败：'+str(exc)+'；可在测试记录页手动选择原工件文件夹')

    def choose_workpiece(self):
        if self.busy or self.closing:return
        folder=filedialog.askdirectory(title='选择包含工件记录.json 的工件文件夹',initialdir=str(self.results_root),parent=self)
        if folder:
            try:self.load_workpiece(folder)
            except Exception as exc:self.notify('恢复失败：'+str(exc))

    def load_workpiece(self,folder):
        if self.busy:raise ValueError('任务运行中不能切换工件')
        session=Workpiece.load(folder)
        if bool(session.data.get('simulated'))!=self.simulate:raise ValueError('模拟记录与实机记录不能混用，请用对应模式打开')
        recipe=session.data['recipe']
        self.restoring=True
        try:
            self.serial.set(recipe['serial']);self.profile.set(PROFILES[recipe['profile']]['label'])
            self.motor_box.configure(values=PROFILES[recipe['profile']]['motor_ids'])
            self.motor.set(str(recipe['motor_id']));self.travel.set(str(recipe['end_mm']))
        finally:self.restoring=False
        self._sync_auto_zero_reference()
        # Show the serial reuse hint once; actual replacement is confirmed
        # separately for each experiment when its start button is clicked.
        self._serial_prompted_value=str(recipe['serial']).strip()
        self.overwrite_existing_serial=False
        self._update_motion_controls()
        self.session=session;self.alignment_angle_deg=None;self.alignment_sequence_index=None
        self._alignment_scope_check()
        self.workpiece_ready.set(False)
        self._invalidate_origin('记录已恢复；确认原工件仍在，连接台架后点击“恢复记录零点”')
        self.nav_info.set(f"已恢复工件 {recipe['serial']}\n原有数据已保留")
        for task,v in self.views.items():
            record=session.data['measurements'].get(task,{})
            self.sequence_timers[task].set(clock_text(*saved_time(record)))
            result=record.get('result') or {}
            if task=='hall' and record.get('state')=='completed' and record.get('folder'):
                result=refresh_hall_result(session.folder/record['folder'],result,session.recipe_for(task)['settings'])
                record['result']=result;record['quality_valid']=result['quality_valid']
            if task=='phase_hall':
                self.phase_folder = session.folder / record['folder'] if record.get('folder') else None
                self.phase_rows = self._read_phase_rows(self.phase_folder) if self.phase_folder else []
            if task == 'elec_alignment':
                self.alignment_rows = (self._read_alignment_rows(self._alignment_root())
                    if record.get('folder') and result.get('calibration_schema') not in VECTOR_SCHEMAS else [])
            self.clear_charts(v);v['progress']['value']=100 if record.get('state')=='completed' else 0
            v['status'].set({'completed':'已恢复结果','failed':'上次失败，可续测','stopped':'上次中断，可续测'}.get(record.get('state'),'尚未测试'))
            if task == 'hall' and result.get('hall_node_error'):
                v['status'].set('节点检查失败')
            v['result'].set(self.result_text(task,result) if result.get('summary') else record.get('error') or '尚未测试')
            if record.get('state')=='completed' and result:self.draw_result(task,result)
            elif task=='phase_hall' and self.phase_rows:v['pwm_current'].set_rows(self.phase_rows)
            if record:
                v['result'].set('本项已保存参数：'+recipe_caption(session.recipe_for(task))+'\n'+v['result'].get())
        self.refresh_recipe_text();self.refresh_records();self._sync_workpiece_flash(restore_base=True)
        self.notify('工件记录已恢复；零点需核对并恢复，程序不会自动运动')
        self._schedule_saved_results_refresh()

    def restore_origin(self):
        if self.busy or self.closing or self._auto_zero_preparing():return
        if self.sequence.active:
            self.notify('请先停止当前实验流程，再恢复记录零点')
            return
        try:
            if not self.session:raise ValueError('请先恢复工件记录，再点击对应实验的“继续”')
            recipe = self.recipe()
            context = self._recorded_origin_context(recipe)
            self._prepare_auto_zero_firmware(recipe, restore=context)
        except Exception as exc:
            self.notify(str(exc) + self._restore_recorded_hall_setup())

    def _recorded_origin_context(self, recipe):
        # Validate the record before authorizing OTA, then compare it again after reconnect.
        from prod_phase_resume import phase_origin_task
        from prod_continue import same_origin_recipe
        session = self.session
        selected = self.sequence_restore_task
        resume_origin = None if self.simulate else phase_origin_task(session, selected)
        task = resume_origin or selected
        origin = session.origin_for(task) if task else session.data.get('origin')
        if not origin:raise ValueError('当前记录没有保存零点，请按原磁栅绝对位置重新定位、核对后设零')
        if not self.workpiece_ready.get():raise ValueError('请确认仍是原工件，装夹、行程未改变')
        previous = session.recipe_for(task) if task else session.data['recipe']
        if not same_origin_recipe(previous, recipe):raise ValueError('工件参数与原记录不一致')
        if not self.bench_connected():raise ValueError('请先连接台架')
        reference=float(origin['reference_mm']);sign=int(origin['axis_sign'])
        if not math.isfinite(reference) or sign not in (-1,1):raise ValueError('记录零点无效')
        proof = None
        if not self.simulate:
            proof = session.data['measurements'].get(task, {}).get('position_datum') if task else None
            saved_datum = session.data.get('position_datum') or {}
            for pending in (saved_datum, getattr(self.bench, 'position_datum', None) or {}):
                if not within_zero_tolerance(pending.get('adc_rebase_at_mm', 0.0)):
                    proof = pending
            proof = proof or saved_datum
            if resume_origin and not proof:
                raise ValueError('续测缺少原板端零点凭据，已暂停')
            if proof and (proof['reference_mm'] != reference or proof['axis_sign'] != sign
                          or proof['node'] != recipe['motor_id'] or not math.isfinite(proof['zero_rad'])):
                raise ValueError('记录零点的磁栅参考、方向或电机节点与当前不一致')
        return dict(session=session, selected_task=selected, task=task, resume_origin=resume_origin,
                    reference=reference, sign=sign, proof=copy.deepcopy(proof))

    def _run_verified_restore_origin(self, context):
        # A restore must never move to the built-in reference or recalculate group 7.
        session, task = context['session'], context['task']
        reference, sign = context['reference'], context['sign']
        resume_origin = context['resume_origin']
        cycle = self.sequence_firmware_cycle
        self.move_status.set('统一测试固件已核验，正在恢复原工件零点…')

        def check_current():
            if (self.closing or self.fault_latched or self.session is not session
                    or self.sequence_firmware_cycle != cycle):
                raise ValueError('恢复已停止或连接已改变，请重新核对原工件零点')

        def action():
            check_current()
            absolute=self._absolute_position()
            if self.simulate:
                from bench_stepper import Mechanics
                Mechanics(**self.config_data['bench']['mechanics']).check_position((absolute-reference)*sign)
                self.positioning.reference_mm=reference;self.positioning.axis_sign=sign
                self.engine.position=(absolute-reference)*sign;self.engine.origin_context=[reference,sign]
            else:
                from bench_stepper import wait_stopped
                from bench_travel import stable_scale
                wait_stopped(self.bench.service);stable_scale(self.bench.service)
                self.bench.mechanics().check_position((absolute-reference)*sign)
                check_current()
                self.bench.service.set_position_reference(reference_mm=reference,axis_sign=sign)
                from prod_motion_origin import restore_motion_origin, legacy_hall_origin
                mechanics=self.bench.mechanics()
                record=session.data['measurements'].get(task,{}) if task else {}
                saved=record.get('origin_motion') if task else session.data.get('origin_motion')
                if not saved and task:
                    saved=session.data.get('legacy_context',{}).get('origin_motion')
                if not saved:
                    record=session.data['measurements'].get('hall',{})
                    names = (record['folder'],) if record.get('folder') else category_names('hall')
                    for name in names:
                        saved = legacy_hall_origin(session.folder/name, reference, sign, mechanics)
                        if saved: break
                restore_motion_origin(self.bench.service,mechanics,saved)
                check_current()
                proof = context['proof']
                if proof:
                    info = self.can.position_info()
                    rel_now = (absolute - reference) * sign
                    if (proof['reference_mm'] != reference or proof['axis_sign'] != sign
                            or proof['node'] != self.can.motor_id):
                        raise ValueError('记录零点的磁栅参考、方向或电机节点与当前不一致')
                    pending_rebase = not within_zero_tolerance(proof.get('adc_rebase_at_mm', 0.0))
                    if resume_origin and (pending_rebase or info.get('from_flash') != 1
                                          or info.get('datum') != proof['datum']
                                          or info.get('zero_rad') != proof['zero_rad']):
                        raise ValueError('续测时组 7 零点与原记录不符，已暂停，未改写板端')
                    if pending_rebase:
                        # Keep the workpiece reference pending until Hall capture returns to it.
                        proof = dict(proof, zero_rad=info['zero_rad'], datum=info['datum'])
                    elif (info.get('from_flash') != 1 or info.get('datum') != proof['datum']
                          or abs(info['zero_rad'] - proof['zero_rad']) > 1e-5):
                        # This angle was measured at this workpiece's physical zero. Restoring
                        # that recorded value never redefines the current position as the origin.
                        check_current()
                        restored_zero = self.can.save_position_zero(proof['zero_rad'],
                            tolerance=WORKPIECE_ZERO_TOLERANCE_MM, verify_at_zero=within_zero_tolerance(rel_now))
                        proof = dict(restored_zero, reference_mm=reference, axis_sign=sign)
                    return proof

        def done(value,error):
            try:
                check_current()
            except ValueError as exc:
                error = str(exc)
            if error:
                self._set_zero_status('恢复工件零点未确认', ready=False)
                self.move_status.set('恢复记录零点失败：'+error)
                self.notify(error + self._restore_recorded_hall_setup());return
            if not self.simulate:
                self.bench.position_datum = value or None
                if value and within_zero_tolerance(value.get('adc_rebase_at_mm', 0.0)):
                    self.zero_flash_receipt = value
            restored = self._restore_recorded_hall_setup()
            self._set_zero_status(f'已恢复原零点（磁栅绝对 {reference:.4f} mm）', ready=True)
            self.target_mode.set('工件相对位置');self.target.set('0')
            self.move_status.set('统一测试固件已核验，原工件零点已恢复')
            self.notify('原工件零点已恢复；检查供电状态后可继续未完成的测量' + restored)
        self._background(action,done)

    def recipe(self):
        recipe = make_recipe(self.config_data,self._profile_key(),self.motor.get(),self.serial.get(),self.travel.get(),
                             small_firmware=production_config(self.config_data).get('small_firmware',False))
        if self.sequence.active and self.sequence.single_task is None:
            return full_flow_recipe(recipe)
        return recipe

    def _profile_changed(self,_=None):
        profile = self._profile_key()
        spec=PROFILES[profile];self.motor_box.configure(values=spec['motor_ids']);self.motor.set(str(spec['default_id']))
        self._sync_auto_zero_reference()
        self._update_motion_controls()

    def _sync_auto_zero_reference(self):
        """Keep each motor profile/node's configured reference independent."""
        try:
            value=auto_zero_reference(self.config_data,self._profile_key(),self.motor.get())
            self.auto_zero_reference_mm=value
            if hasattr(self,'auto_zero_reference_var'):
                self.auto_zero_reference_var.set('' if value is None else f'{value:.5f}')
            if hasattr(self,'auto_zero_reference_hint'):
                self.auto_zero_reference_hint.set(
                    '本规格 / ID 尚未设置内置零点；实机首次使用请填写测试起点的磁栅绝对位置，并点击“修改内置零点”。'
                    if value is None else '内置零点仅用于当前规格 / Motor ID，修改后保存供下次使用。')
        except (TypeError,ValueError):
            self.auto_zero_reference_mm=None
            if hasattr(self,'auto_zero_reference_var'):
                self.auto_zero_reference_var.set('')
            if hasattr(self,'auto_zero_reference_hint'):
                self.auto_zero_reference_hint.set('内置零点配置无效，请填写并确认当前规格 / ID 的测试起点。')

    def _refresh_zero_status_color(self):
        if hasattr(self,'auto_zero_status_label'):
            self.auto_zero_status_label.configure(
                foreground=CONFIRM_GREEN if self.zero_ready else CONFIRM_RED)

    def _set_zero_status(self, message, ready=None):
        if ready is not None:
            self.zero_ready=bool(ready)
        self.zero_text.set(message)
        self._refresh_zero_status_color()

    def _update_motion_controls(self):
        """Use the same zeroing and positioning layout for all three sizes."""
        if not hasattr(self, 'manual_motion_body'):
            return
        automated = self.profile.get() in {spec['label'] for spec in PROFILES.values()}
        if automated:
            self.small_motion_body.pack(fill='x',before=self.motion_frame)
            self.motion_frame.configure(text='步进定位')
            self.position_status_label.pack_forget()
            self.move_confirm_widget.pack_forget()
            self.target_row.pack_forget()
            self.manual_zero_row.pack_forget()
            self.move_status_label.pack_forget()
            self.manual_motion_body.pack(fill='x')
        else:
            self.small_motion_body.pack_forget()
            self.motion_frame.configure(text='步进定位与工件零点')
            self.position_status_label.pack(anchor='w',pady=5)
            self.move_confirm_widget.pack(anchor='w')
            self.target_row.pack(fill='x',pady=6)
            self.manual_zero_row.pack(fill='x',pady=(6,0))
            self.move_status_label.pack(anchor='w',pady=5)
            self.manual_motion_body.pack(fill='x')

    def _recipe_changed(self,*_):
        key = tuple(var.get() for var in (self.serial, self.profile, self.motor, self.travel))
        if not self.restoring and key == self._recipe_display_key:return
        self._recipe_display_key = key
        self._cancel_saved_results_refresh()
        self._measurement_view_generation += 1
        self._sequence_recipe_changed()
        if hasattr(self,'hall_setup_current'):
            self._clear_hall_flash_success()
            self._clear_hall_setup_values()
        self._clear_measurement_display()
        if self.restoring:return
        # A recipe edit never authorizes replacement of a saved experiment.
        self.overwrite_existing_serial=False
        if self.serial.get().strip()!=self._serial_prompted_value:
            self._serial_prompted_value=''
        # Keep programmatic/profile changes consistent with the combobox event:
        # a small-motor selection must never retain a large-motor node id.
        try:
            spec=PROFILES[self._profile_key()]
            if int(self.motor.get()) not in spec['motor_ids']:
                self.motor.set(str(spec['default_id']))
        except (KeyError, TypeError, ValueError):
            pass
        self._sync_auto_zero_reference()
        self._update_motion_controls()
        self.session=None;self.alignment_angle_deg=None;self.alignment_sequence_index=None;self.zero_ready=False
        self.move_confirm.set(False)
        self._set_zero_status('工件信息已改变，请重新设置零点', ready=False)
        self.workpiece_ready.set(False)
        self.nav_info.set('当前工件未开始测量');self.refresh_records();self.refresh_recipe_text()
        self.notify('工件参数已改变，旧结果保留；请重新确认装夹与工件零点。')
        self._schedule_saved_results_refresh()

    def _clear_measurement_display(self):
        """Clear capture presentation; keep saved records and device positions."""
        self._clear_manual_force_alignment()
        self.saved_result_views = {}
        self.live_points.clear()
        self.phase_rows = []; self.phase_folder = None; self.phase_receiver = None
        self.phase_meta = {}; self.phase_last_draw_at = 0.
        self.alignment_rows = []; self.alignment_folder = None; self.alignment_last_draw_at = 0.
        self.alignment_terminal_text = ''
        for task, view in self.views.items():
            self._stopwatch_stop(task)
            self.sequence_timers[task].set(clock_text(0))
            view['confirm'].set(False)
            for key in ('physical_confirm', 'free_space_confirm'):
                if key in view:view[key].set(False)
            view['status'].set('尚未测试');view['result'].set('尚未测试')
            view['progress']['value'] = 0
            self.clear_charts(view)
        if hasattr(self, 'phase_live'):self.phase_live.set('实时 A/B 相电流与测点：等待当前设备回读…')
        if self.simulate and not self.busy:
            self.engine.phase_current_A = 0.;self.engine.iq_A = 0.;self.engine.force_N = 0.
            if hasattr(self.engine, 'hall_adc_current'):del self.engine.hall_adc_current

    def _cancel_saved_results_refresh(self):
        self._saved_results_generation += 1
        if self._saved_results_after is not None:
            self.after_cancel(self._saved_results_after)
            self._saved_results_after = None

    def _saved_results_display_context(self):
        return (not self.closing and not self.destroyed
                and not self.restoring and self.sequence.phase == 'idle'
                and self.sequence.current is None
                and self.alignment_flow.round_folder is None)

    def _schedule_saved_results_refresh(self):
        """Debounce recipe edits; reading history never locks or operates devices."""
        self._cancel_saved_results_refresh()
        if self._saved_results_display_context():
            self._saved_results_after = self.after(250, self._restore_matching_saved_results)

    def _restore_matching_saved_results(self):
        self._saved_results_after = None
        if not self._saved_results_display_context():return
        if self.busy:
            self._saved_results_after = self.after(250, self._restore_matching_saved_results)
            return
        try:
            recipe = self.recipe()
            folder = self._existing_serial_folder(recipe['serial'])
        except (ValueError, KeyError, OSError):
            return
        if folder is None:return
        generation = self._saved_results_generation
        attempt_serial = self.sequence._serial
        simulated = self.simulate
        def read():
            try:
                from prod_history import find_saved_results
                session = Workpiece.load(folder, refresh=False)
                if (session.data.get('simulated') is not simulated
                        or session.data.get('serial') != recipe['serial']
                        or session.data['recipe'].get('serial') != recipe['serial']):
                    raise ValueError('工件记录的编号或模拟／实机模式与当前设置不一致')
                entries = find_saved_results(folder, recipe, simulated)
                error = ''
            except Exception as exc:
                session, entries, error = None, {}, str(exc)
            self.events.put(('saved_results', (generation, attempt_serial, recipe,
                                               session, entries, error)))
        threading.Thread(target=read, daemon=True).start()

    def _apply_saved_results(self, payload):
        generation, attempt_serial, recipe, session, entries, error = payload
        if (generation != self._saved_results_generation
                or attempt_serial != self.sequence._serial
                or not self._saved_results_display_context()):return
        try:
            if self.recipe() != recipe:return
        except (ValueError, KeyError):return
        if self.busy:
            self._schedule_saved_results_refresh()
            return
        if error:
            self.sequence_status.set('历史结果未恢复：'+error)
            return
        # The writable session remains the actual active record, even when a
        # displayed result comes from an archive of a different specification.
        self.session = session
        self._alignment_scope_check()
        self.saved_result_views = entries
        self.phase_rows = [];self.phase_folder = None
        self.alignment_rows = [];self.alignment_folder = None
        completed = 0
        for task, view in self.views.items():
            self.clear_charts(view)
            view['progress']['value'] = 0
            view['status'].set('尚未测试');view['result'].set('尚未测试')
            entry = entries.get(task)
            if not entry:
                from prod_continue import _core
                record = session.data['measurements'].get(task) if session else None
                if record:
                    try:
                        if _core(session.recipe_for(task)) != _core(recipe):
                            record = None
                    except ValueError:
                        record = None
                self.sequence_timers[task].set(clock_text(*saved_time(record)))
            self.sequence.states[task] = 'pending'
            if not entry:continue
            self._display_saved_result(task, entry)
            done = entry['completed']
            completed += int(done)
            self.sequence.states[task] = 'done' if done else 'pending'
        for task, checks in self.sequence_checks.items():
            for index in range(len(checks)):
                self._sequence_check(task, index, False)
        if session is not None:
            self._sync_workpiece_flash(restore_base=True)
        hall_done = bool(entries.get('hall', {}).get('completed'))
        phase_done = bool(entries.get('phase_hall', {}).get('completed'))
        thrust_done = bool(entries.get('thrust_scan', {}).get('completed'))
        self._sequence_check('thrust_scan', 2, thrust_done)
        self._sequence_check('phase_hall', 0, hall_done)
        self._sequence_check('elec_alignment', 1, bool(hall_done and phase_done))
        self.sequence_status.set(
            f'已自动恢复匹配结果：{completed} 项完成；绿色表示原实验已完成，测量前仍需重新检查。'
            if entries else '当前参数没有可准确匹配的历史结果；可单独测量或一键全部测量。')
        self.nav_info.set(f"工件 {recipe['serial']}\n{recipe['motor_size']}\n已恢复 {completed} 项完成结果"
                          if entries else '当前参数尚无匹配实验结果')
        self._sequence_render()

    def _display_saved_result(self, task, entry):
        """Render one validated historical view; damaged content stays ungreen."""
        view = self.views[task]
        self.sequence_timers[task].set(clock_text(*saved_time(entry.get('record'))))
        self.clear_charts(view)
        try:
            result = entry['result']
            if task == 'phase_hall':
                self.phase_folder = entry['folder']
                self.phase_rows = self._read_phase_rows(entry['folder'])
            elif task == 'elec_alignment':
                self.alignment_rows = ([] if result.get('calibration_schema') in VECTOR_SCHEMAS
                    else self._read_alignment_rows(entry['round_folder'] or entry['folder']))
            done = entry['completed']
            source = '历史归档' if entry['archived'] else '已保存记录'
            view['status'].set(('已恢复完成结果' if done else '已恢复未完成记录')+' · '+source)
            view['progress']['value'] = 100 if done else 0
            view['result'].set(self.result_text(task, result) if result.get('summary')
                               else entry.get('error') or '已保存记录')
            if (task == 'elec_alignment' and self.alignment_rows
                    and (entry.get('record') or {}).get('state') == 'completed'):
                view['status'].set('历史吸附电角度已保存')
            if result and (done or task == 'thrust_scan' or result.get('calibration_schema') in VECTOR_SCHEMAS):
                self.draw_result(task, result)
            elif task == 'phase_hall' and self.phase_rows:view['pwm_current'].set_rows(self.phase_rows)
            elif task == 'elec_alignment' and self.alignment_rows:self.draw_elec_alignment()
            caption = dict(entry['recipe'])
            caption.setdefault('motor_size', PROFILES[caption['profile']]['label'])
            view['result'].set('本项已保存参数：'+recipe_caption(caption)+'\n'
                               +view['result'].get()+('' if done else '\n'+entry.get('error', '')))
        except (OSError, ValueError, TypeError, KeyError, AttributeError, IndexError, OverflowError, csv.Error) as exc:
            entry['completed'] = False
            entry['error'] = '结果内容无法显示：'+str(exc)
            view['status'].set('原记录不完整，请检查本项结果文件')
            view['result'].set(entry['error'])
            view['progress']['value'] = 0
            self.clear_charts(view)

    def _measurement_emitter(self, task=None):
        """Tag display messages so old queued points cannot redraw a new recipe."""
        if task == 'hall':
            self._clear_manual_force_alignment()
            self._live_force_speed = None
        self._cancel_saved_results_refresh()
        if task is not None:self.saved_result_views.pop(task, None)
        if not self.simulate and not self._sequence_manual_firmware_session(task):
            self._sequence_invalidate_firmware_check()
        self._measurement_view_generation += 1
        generation = self._measurement_view_generation
        display_events = {'progress', 'point', 'kb_curve', 'force_pass', 'hall_node_retry', 'position_datum', 'phase_status', 'phase_point',
                          'alignment_status', 'alignment_point'}
        def emit(kind, value):
            if kind in display_events:
                self.events.put(('measurement_view', (generation, kind, value)))
            else:
                # Keep completion, shutdown and log events for normal cleanup.
                self.events.put((kind, value))
        return emit

    def refresh_recipe_text(self):
        if not hasattr(self,'profile'): return
        try:
            length=float(self.travel.get());spec=PROFILES[self._profile_key()]
            phase_targets = ' / '.join(f'{target:g}' for target in phase_hall_positions(self._profile_key(), length))
            phase_current_limit = PHASE_CURRENT_LIMIT_A[self._profile_key()]
            from prod_force_sweep import REFERENCE
            dynamic_speed = (REFERENCE if self.sequence.active and self.sequence.single_task is None else
                             float(production_config(self.config_data)['dynamic_force_speed_mm_s']))
            from prod_dynamic_speed import resolve_speed
            dynamic_actual=resolve_speed(dynamic_speed, self.config_data['bench']['mechanics'])['actual_mm_s']
            from prod_dynamic_route import route_label
            dynamic_route=route_label(production_config(self.config_data))
            speed_text = f'首轮设定 {dynamic_speed:g} mm/s（实际指令 {dynamic_actual:g} mm/s），往返一次'
            for task,v in self.views.items():
                if task == 'hall':
                    detail=f'{dynamic_route} · {speed_text} · 磁栅每 0.3 mm 即时单次读力'
                elif task == 'thrust_scan':
                    from prod_thrust_scan import PEAK_WINDOWS_MM
                    from prod_vector_scan import THRUST_ANGLES, THRUST_SPEED_MM_S
                    angles = '、'.join(f'{a:g}°' for a in THRUST_ANGLES)
                    lo, hi = PEAK_WINDOWS_MM[self._profile_key()]
                    detail = (f'固定电角度 {angles}，新测速度 {THRUST_SPEED_MM_S:g} mm/s，每个角度往返一次。'
                              f'{spec["label"]}取峰区间 {lo:g} 至 {hi:g} mm，去回程力自动水平对齐后取平均。')
                elif task == 'phase_hall':
                    detail=(f'位置（mm）：{phase_targets}，换位后关断等待 {PHASE_POSITION_WAIT_S:g} 秒'
                            f' · 每 {PHASE_CCR_SCAN_STEP} CCR 采点 · 相电流停止阈值 {phase_current_limit:g} A'
                            f' · 磁栅偏移容差 ±{PHASE_POSITION_STABILITY_MM:g} mm')
                else:
                    continue
                v['recipe'].set(f"{spec['label']} · Motor {self.motor.get()} · 行程 0～{length:g} mm\n{detail}")
        except (ValueError,StopIteration):
            for view in self.views.values():
                if 'recipe' in view:
                    view['recipe'].set('工件参数待完善，请核对规格、Motor ID 与行程。')
        self._sync_manual_force_controls()

    def lock(self,flag):
        self.busy=flag
        if flag:
            self.can.alignment_temperature_monitor_enabled = False
        locked = flag or self._auto_zero_preparing()
        for w,mode in self.lockables:w.configure(state='disabled' if locked else mode)
        self._sync_dynamic_speed_controls()
        self._sync_manual_force_controls()
        self._lock_ports()

    def _background(self, action, callback):
        if self.busy or self.destroyed:return
        self.lock(True)
        def work():
            try: result=action();error=None
            except Exception as exc:result=None;error=str(exc)
            self.events.put(('background',(callback,result,error)))
        threading.Thread(target=work,daemon=True).start()

    def bench_connected(self):
        return self.positioning.connected if self.simulate else self.bench.running

    def motor_connected(self):
        return self.sim_can_connected if self.simulate else self.can.running

    def _invalidate_origin(self, message='工件零点未设置'):
        self._set_zero_status(message, ready=False)
        self.move_confirm.set(False)
        for v in self.views.values():v['confirm'].set(False)

    def connect_bench(self):
        if self.busy or self.closing:return
        if self.bench_connected():self.notify('台架已连接；修改串口前请先断开台架');return
        ports=[v.get().strip().upper() for v in self.port_vars]
        if any(not p for p in ports) or len(set(ports))!=3:
            self.notify('步进电机、磁栅尺、测力计须填写三个不同串口');return
        for d,v,port in zip(self.config_data['bench']['devices'],self.port_vars,ports):
            d['port']=port;v.set(port)
        self._invalidate_origin()
        def action():
            if not self.simulate:self.bench.connect();save_config(self.config_data)
            return '台架三设备已连接，可以先定位，再设置工件零点'
        def done(result,error):
            if not error:
                if self.simulate:
                    self.positioning.connected=True;self.positioning.reference_mm=None
                    self.engine.position=0.
                    self.engine.reset_force_zero()
                self.fault_latched=False
                self.target_mode.set('磁栅绝对位置')
                try:self.target.set(f"{self._absolute_position():.4f}")
                except Exception:pass
            self._lock_ports()
            self.notify(error or result)
        self._background(action,done)

    def connect_motor(self, *, ota_handoff=False):
        if self.busy or self.closing:return
        try:
            node=int(self.motor.get());spec=PROFILES[self._profile_key()]
            if node not in spec['motor_ids']:raise ValueError('规格与 Motor ID 不一致')
            channel = self.channel.get().strip()
            pending_off = self.unconfirmed_pwm_target
            if pending_off is not None and (channel, node) != pending_off:
                raise ValueError(f'请在 CAN 通道 {pending_off[0]} 重新连接 Motor {pending_off[1]}，核验上次励磁关断')
            if self.motor_connected() and pending_off is None:
                same_node = (self.sim_motor_id == node if self.simulate else
                             self.can.motor_id == node and self.can.age() < 1 and self.can.channel == self.channel.get().strip())
                if same_node:
                    restored = '' if ota_handoff else self._restore_recorded_hall_setup()
                    self.notify('CAN 遥测正常' + restored);return
            if not channel:raise ValueError('请填写 CAN 通道')
            self.config_data['can'].update(channel=channel,motor_id=node)
        except Exception as exc:self.notify(str(exc));return
        def action():
            if not self.simulate:
                if self.can.client:
                    self.can.client.end_power_session()
                    try:self.can.disable_dut()
                    except Exception as exc:self.log('重连前关闭输出未确认：'+str(exc))
                self.can.connect(channel,node)
                if pending_off is not None:
                    self._verify_motor_off(pending_off)
                save_config(self.config_data)
            result = f'直线电机 CAN 已连接：Motor {node}'
            if pending_off is not None:
                result += '，已验证 PWM 关闭且两相电流归零'
            return result
        def done(result,error):
            if self.simulate and not error:self.sim_can_connected=True;self.sim_motor_id=node
            if not error and self.unconfirmed_pwm_target == pending_off:
                self.unconfirmed_pwm_target = None
            for v in self.views.values():v['confirm'].set(False)
            restored = self._restore_recorded_hall_setup() if not error and not ota_handoff else ''
            self.notify(error or result + restored)
        self._sequence_connection_changed(ota_handoff=ota_handoff)
        self._clear_hall_flash_success()
        if not ota_handoff:self._clear_hall_setup_values()
        self._background(action,done)

    def disconnect_bench(self):
        if self.busy or self.closing:return
        self._sequence_cancel(
            '人工断开台架，流程已暂停；重新连接后点击当前实验节点的“继续”，已有结果保留。')
        self.sequence_power.set(False)
        def action():
            if self.simulate:return
            try:self.positioning.stop()
            finally:self.bench.disconnect()
        def done(result,error):
            if self.simulate:self.positioning.connected=False;self.positioning.reference_mm=None
            self._lock_ports()
            self._invalidate_origin('台架已断开，请连接后重新设置工件零点')
            if error:self._remember_stop_failure(stepper=True)
            self.notify(error or '台架已断开；直线电机 CAN 连接独立保留')
        self._background(action,done)

    def disconnect_motor(self):
        if self.busy or self.closing:return
        # An operator disconnect must not be treated as OTA's temporary CAN
        # release: pause first, before any timer can schedule a reconnect.
        self._sequence_cancel(
            '人工断开电机 CAN，流程已暂停；恢复供电并手动连接后点击当前实验节点的“继续”。')
        self._sequence_connection_changed()
        self._clear_hall_flash_success()
        self._clear_hall_setup_values()
        def action():
            if self.simulate:return
            try:
                if self.can.client:
                    self.can.client.end_power_session();self.can.disable_dut()
            finally:self.can.disconnect()
        def done(result,error):
            self.sim_can_connected=False;self.sim_motor_id=None
            for v in self.views.values():v['confirm'].set(False)
            self.move_confirm.set(False)
            if error:self._remember_stop_failure(motor=True)
            self.notify(error or '直线电机 CAN 已断开，流程保持暂停；这不代表电源已切断，实际断电须人工操作。')
        self._background(action,done)

    def _disconnect(self):
        try:
            if not self.simulate:self.positioning.stop()
        finally:
            try:self.can.disconnect()
            finally:self.bench.disconnect()
            if self.simulate:self.positioning.connected=False;self.sim_can_connected=False

    def _absolute_position(self):
        if not self.bench_connected():raise ValueError('台架未连接')
        if self.simulate:return self.positioning.absolute_mm
        samples=self.bench.snapshot()
        scale=samples.get('scale')
        if scale is None or time.monotonic()-scale.t>1:raise ValueError('磁栅尺读数缺失或过期')
        value=scale.absolute_mm if scale.absolute_mm is not None else scale.value
        if not math.isfinite(value):raise ValueError('磁栅尺读数无效')
        return value

    def move_to_target(self):
        mode='absolute' if self.target_mode.get()=='磁栅绝对位置' else 'relative'
        try:value=float(self.target.get())
        except ValueError:self.notify('请填写目标位置（mm）');return
        if mode=='relative' and not self.zero_ready:
            self.notify('工件相对定位须先设置工件零点；设零前可使用磁栅绝对定位或点动');return
        self.start_move(value,mode)

    def jog(self,sign):
        try:
            step=float(self.jog_step.get())
            if not math.isfinite(step) or step<=0:raise ValueError()
        except ValueError:self.notify('点动步长须为有限正数');return
        self.start_move(sign*step,'delta',bench_only=True)

    def start_move(self,value,mode,return_zero=False,*,safe_automatic=False,auto_zero=False,full_stroke=False,bench_only=False,sequence_owned=False):
        if self.busy or self.closing:return
        if not sequence_owned:
            self.sequence_power.set(False)
        try:
            if self.fault_latched and not bench_only:raise ValueError('上次停止未确认，请检查设备并重新连接台架')
            if not self.bench_connected():raise ValueError('请先连接台架三设备')
            if return_zero and not self.zero_ready:raise ValueError('请先设置工件零点，或恢复记录中的原零点')
            if safe_automatic and not self._is_auto_position_profile():
                raise ValueError('请先选择大、中、小电机规格')
            if not bench_only and not self.move_confirm.get() and not ((return_zero or safe_automatic) and self.motor_connected()):
                raise ValueError('请先在设备页确认功率电源断开、移动路径无干涉；CAN 已连接时回零可自动关闭输出并确认归零')
            if self.move_job and self.move_job.stop_worker and self.move_job.stop_worker.is_alive():
                raise ValueError('上次定位的停止线程尚未退出')
            self.move_job=MoveJob(self.positioning,value,mode,float(self.config_data['bench']['move_speed_mm_s']),
                                  self.results_root/'台架定位',lambda k,v:self.events.put((k,v)),
                                  verify_current=(return_zero or safe_automatic) and self.motor_connected())
            self.move_job.bench_only=bench_only
            self.move_job.return_zero=return_zero
            self.move_job.sequence_owned=sequence_owned
            self.move_job.auto_zero=auto_zero
            self.move_job.full_stroke=full_stroke
            self.move_job.hall_capture=getattr(self,'hall_setup_capture',None) if full_stroke else None
        except Exception as exc:
            message='定位未启动：'+str(exc)
            self.move_status.set(message)
            self.notify(message)
            return
        # Automatic positioning verifies and disables CAN output
        # itself, so an already checked test-power confirmation remains valid
        # for the subsequent measurement.  Manual positioning still forces a
        # fresh confirmation after every move.
        if not safe_automatic:
            for v in self.views.values():v['confirm'].set(False)
        self.move_status.set('步进点动中…' if bench_only else '自动零点定位中…' if auto_zero else
                             '完整行程运行中…' if full_stroke else
                             '定位中…到位后仍需单独点击“设置当前位置为工件零点”')
        if return_zero:
            self.views[getattr(self,'return_zero_task','hall')]['status'].set('回零中：关闭输出并确认停止 / 到位反馈…')
            self.notify('正在返回工件零点…')
        self.lock(True)
        self.move_job.started_at = time.monotonic()
        self.move_job.watchdog_s = 45.0 if auto_zero else (180.0 if full_stroke else 150.0)
        self.move_job.start()

    def _finish_move(self,job):
        # Completion can be observed both through the event queue and through
        # the worker fallback below.  Mark it once so a delayed queue item
        # cannot run the zero-writing sequence twice.
        if getattr(job, 'ui_finished', False):
            return
        job.ui_finished = True
        self.lock(False)
        if job.stop_errors or (not self.simulate and getattr(self.bench.service,'stop_unconfirmed',False)):
            self._remember_stop_failure(stepper=True, motor=bool(job.stop_errors) and not getattr(job, 'bench_only', False),
                                        worker=getattr(job, 'stop_worker', None))
        if getattr(job, 'bench_only', False):
            self.move_status.set((f"步进点动完成：{job.value:+g} mm（{job.result['pulses']:+d} pulse）"
                                  if job.state=='completed' else '步进点动未完成：'+job.error))
            self.notify(self.move_status.get())
            return
        if job.state=='completed':
            self.move_status.set(f"定位完成：磁栅绝对 {job.result['position_absolute_mm']:.4f} mm。到达测试起点后可设置工件零点。")
        else:
            self.move_confirm.set(False)
            self.move_status.set(('已停止：' if job.state=='stopped' else '定位失败：')+job.error)
        sequence_owned = getattr(job, 'sequence_owned', False)
        if sequence_owned and not self.sequence.active:
            if getattr(job, 'full_stroke', False):
                self.auto_stroke_phase = None
                self._end_hall_stroke(False)
            return
        if getattr(job,'auto_zero',False) and job.state=='completed':
            self.move_status.set(f'已到达{self._auto_position_label()}内置零点，正在写入工件零点…')
            self._set_zero_reference(automatic=True, already_stopped=True, sequence_owned=sequence_owned)
            return
        if getattr(job,'full_stroke',False):
            if job.state!='completed':
                self.auto_stroke_phase=None
                self._end_hall_stroke(False)
                self._set_zero_status('完整行程未完成，请重新自动设置零点', ready=False)
                self.move_status.set('完整行程未完成：'+job.error)
            else:
                self._continue_auto_full_stroke(sequence_owned=sequence_owned)
            return
        if getattr(job,'return_zero',False):
            text='回零完成，原工件零点及已有测量记录已保留' if job.state=='completed' else '回零未完成：'+job.error
            self.views[getattr(self,'return_zero_task','hall')]['status'].set(text);self.move_status.set(text)
        self.notify(self.move_status.get())

    def _continue_auto_full_stroke(self, *, sequence_owned=False):
        phase=getattr(self,'auto_stroke_phase',None)
        length=getattr(self,'auto_stroke_length',None)
        if phase is None or length is None:return
        if phase==0:
            self.auto_stroke_phase=1
            # The return target is the saved workpiece zero itself.  Do not
            # command another -L target: if the outbound leg stopped short,
            # travelling a fixed length on return would cross zero and can
            # drive the slider into the end cover.
            self.start_move(0.,'relative',safe_automatic=True,full_stroke=True,sequence_owned=sequence_owned)
            if not self.busy:
                self.auto_stroke_phase=None;self._end_hall_stroke(False)
        else:
            self.auto_stroke_phase=None
            adc_error = self._end_hall_stroke(True)
            message = f'{self._auto_position_label()}往返完成：去程目标 {length:g} mm，回程已到工件零点'
            self.move_status.set(message + ('。' + adc_error if adc_error else ''))
            self.notify(self.move_status.get())

    def _set_zero_reference(self, automatic=False, verify_current=False, already_stopped=False, *, sequence_owned=False):
        if not sequence_owned:
            self.sequence_power.set(False)
        try:
            sign=int(production_config(self.config_data).get('coordinate_sign',1))
            if sign not in (-1,1):raise ValueError('工程配置 coordinate_sign 必须为 +1 或 -1')
        except Exception as exc:
            self._set_zero_status('自动零点设置失败，请检查台架状态', ready=False)
            self.notify(str(exc));return
        # A firmware swap/reconnect can invalidate the live zero flag while
        # the current workpiece already contains completed measurements.
        # Keep that record and update its origin when the operator sets zero
        # again; otherwise the next test tries to create a duplicate serial.
        existing_session = self.session
        try:
            existing_recipe = self.recipe()
        except Exception:
            existing_session = None
            existing_recipe = None
        def action():
            if self.simulate:
                self.engine.position_generation = 0x4C550000 | ((getattr(self.engine, 'position_generation', 0) + 1) & 0xffff)
                value = self.positioning.set_zero(sign)
                receipt = dict(
                    datum=self.engine.position_generation,
                    zero_rad=0.0,
                    from_flash=1,
                    reference_mm=value,
                    axis_sign=sign,
                    verified=True,
                    simulated=True,
                    timestamp=time.strftime('%Y-%m-%d %H:%M:%S'),
                )
                return value, receipt
            self.can.check()
            if not existing_recipe or self.can.motor_id != existing_recipe['motor_id']: raise ValueError('设零时 CAN 节点与工件不一致')
            self.bench.position_datum = None
            if not already_stopped:
                from bench_stepper import wait_stopped
                wait_stopped(self.bench.service)
            from bench_travel import stable_scale
            stopped = stable_scale(self.bench.service)
            # Unify board Hall position zero (0x20E Group 7 hallZeroAngleRad) with magnetic scale 0.0 mm right at auto-zero.
            proof = self.can.recalculate_position_zero(tolerance=WORKPIECE_ZERO_TOLERANCE_MM,
                limit_A=production_config(self.config_data).get('current_zero_limit_A', .05))
            final = stable_scale(self.bench.service)
            if not within_zero_tolerance(final.absolute_mm - stopped.absolute_mm):
                raise ValueError('板端取零期间磁栅位置发生变化，请停稳后重新设零')
            value = self.bench.set_zero_here(axis_sign=sign)
            receipt = dict(
                proof,
                reference_mm=value,
                axis_sign=sign,
                verified=True,
                simulated=False,
                timestamp=time.strftime('%Y-%m-%d %H:%M:%S'),
            )
            self.bench.position_datum = receipt
            return value, receipt
        def done(payload,error):
            if error:
                self._set_zero_status('设零未确认，请检查板端和磁栅反馈', ready=False)
                if hasattr(self, '_set_flash_verify'):
                    self._set_flash_verify('zero', 'failed', str(error))
                self.notify(error);return
            try:
                value, zero_receipt = payload if isinstance(payload, tuple) else (payload, None)
                value=float(value)
                if not math.isfinite(value):raise ValueError('零点反馈不是有限数')
                self.zero_ready=True
                self.zero_flash_receipt = zero_receipt
                if self.simulate:self.engine.origin_context=[value,sign]
                z_rad = float((zero_receipt or {}).get('zero_rad', 0.0))
                sim_tag = '【模拟】' if self.simulate else ''
                kind_txt = f'{self._auto_position_label()}自动零点' if automatic else '工件零点'
                message = (f'{sim_tag}{kind_txt}已与板端统一并写入 Flash'
                           f'（组7 霍尔零点={z_rad:+.5f} rad，磁栅绝对 {value:.4f} mm → 0.0000 mm）')
                self._set_zero_status(message, ready=True)
                if hasattr(self, '_set_flash_verify'):
                    self._set_flash_verify(
                        'zero', 'done',
                        f'{sim_tag}组7={z_rad:+.5f} rad · Flash回读一致（磁栅 {value:.4f} mm ↔ 板端 0.000 mm）',
                    )
                self.target_mode.set('工件相对位置');self.target.set('0')
                self.move_status.set('板端与磁栅零点已统一校验完成，可开始测试。')
            except Exception as exc:
                self.zero_ready=False
                self._set_zero_status('零点反馈无效，未解锁测量', ready=False)
                self.notify(str(exc));return
            preserve_session = (existing_session is not None and self.session is existing_session
                                and existing_session.data.get('recipe') == existing_recipe)
            if preserve_session:
                existing_session.data['position_datum'] = None if self.simulate else self.bench.position_datum
                if self.zero_flash_receipt:
                    existing_session.data['zero_unification'] = self.zero_flash_receipt
                existing_session.set_origin(value, sign)
            else:
                self.session=None
                self.alignment_angle_deg=None
                self.alignment_sequence_index=None
            try:
                if preserve_session:
                    # Keep completed electrical-angle data and only require a
                    # fresh power confirmation after a reconnect.
                    if not automatic:
                        for v in self.views.values():v['confirm'].set(False)
                    self.refresh_records()
                else:
                    for v in self.views.values():
                        if not automatic:v['confirm'].set(False)
                        v['status'].set('尚未测试');v['result'].set('尚未测试');v['chart'].clear();v['progress']['value']=0
                    self.refresh_records()
                    self.nav_info.set('当前工件未开始测量')
            except Exception as exc:
                self.log('零点完成后的记录界面刷新失败：'+str(exc))
            self.notify((f'{self._auto_position_label()}自动零点已设置。可执行完整行程；完成后确认供电状态即可开始测试。'
                         if automatic else '零点已设置。选择任一项目，确认供电状态后开始。'))
        self._background(action,done)

    def set_zero(self):
        if self.busy or self.closing:return
        try:
            self.recipe()
            if not self.workpiece_ready.get():raise ValueError('请先确认工件装夹、行程和方向')
            if not self.bench_connected():raise ValueError('请先连接台架三设备')
            if not self.move_confirm.get():raise ValueError('设零前请确认已断开被测电机功率电源，且运动路径无干涉')
        except Exception as exc:self.notify(str(exc));return
        self._set_zero_reference()

    def new_workpiece(self):
        if self.busy:return
        self.serial.set('');self._recipe_changed();self.show_page('setup')

    def clear_alarm(self):
        if self.busy or self.closing or self.destroyed:
            return
        target = self.unconfirmed_pwm_target
        stepper_pending = self.unconfirmed_stepper_stop
        worker = self._pending_stop_worker
        service, client = self.bench.service, self.can.client
        simulated = self.simulate

        def original_motor_selected():
            return target is None or (self.channel.get().strip(), self.motor.get().strip()) == (target[0], str(target[1]))

        if not original_motor_selected():
            self.notify(f'请先选择原 CAN 通道 {target[0]}、Motor {target[1]}，再复核关闭输出')
            return
        ticket = self.sequence_stop_check = object()

        def clear_and_verify():
            if worker is not None and worker.is_alive():
                worker.join(3.)
                if worker.is_alive():
                    raise RuntimeError('停止指令仍在执行，请待结束后再复核')
            if simulated:
                return '模拟台架已确认停稳'
            alarms = self.bench.clear_alarm()
            self.bench.verify_standstill()
            if target is not None:
                self._verify_motor_off(target)
            return ('驱动器报警已清除，步进已停稳' if alarms['before'] else '步进已停稳，驱动器报警码为 0')

        def done(message, error):
            if ticket is not self.sequence_stop_check or self.closing or self.destroyed:
                return
            self.sequence_stop_check = None
            if (self.simulate != simulated or self.bench.service is not service
                    or self.unconfirmed_pwm_target != target or self.unconfirmed_stepper_stop != stepper_pending
                    or self._pending_stop_worker is not worker
                    or (target is not None and (self.can.client is not client or not original_motor_selected()))):
                self.notify('复核期间连接或停止请求已改变，请重新点击“清除报警”')
                return
            if error:
                self.move_status.set(error)
                self.notify(error)
                return
            self.unconfirmed_pwm_target = None
            self.unconfirmed_stepper_stop = False
            self._pending_stop_worker = None
            if self._fault_reason:
                message += '。'+self._fault_reason
            else:
                self.fault_latched = False
                if target is not None:
                    message += '，电机输出已确认关闭'
                if '停止' in self.zero_text.get() and not self.zero_ready:
                    self._set_zero_status('当前工件待设置或恢复零点')
            self.move_status.set(message)
            self.notify(message)

        self._background(clear_and_verify, done)

    def _require_angle_inputs(self):
        from prod_position_protocol import extract_current_comp_groups
        record = self.session.data['measurements'].get('hall') or {}
        if record.get('state') != 'completed' or not record.get('folder'):
            raise ValueError('请先完成本工件的实验 1，取得有效的霍尔位置补偿表')
        phase_record = self.session.data['measurements'].get('phase_hall') or {}
        if phase_record.get('state') != 'completed' or not phase_record.get('folder'):
            raise ValueError('请先完成本工件的“电流对霍尔影响”实验')
        table = alignment_hall_table(record.get('result') or {}, self.session.recipe_for('hall'))
        extract_current_comp_groups(phase_record.get('result') or {})
        if self.simulate and table['datum'] != getattr(self.engine, 'position_generation', table['datum']):
            raise ValueError('模拟工件的霍尔零点已改变，请重新测量位置补偿表')

    def _refresh_compensated_vector_view(self):
        if not self.session: return
        record = self.session.data['measurements'].get('elec_alignment', {})
        result = record.get('result') or {}
        compensation = result.get('force_compensation') or {}
        if not compensation or record.get('state') != 'completed': return
        self.saved_result_views.pop('elec_alignment', None)
        view = self.views['elec_alignment']
        ready = compensation.get('state') == 'applied'
        status = '已按 1 mm/s 基线校正' if ready else '推力系数待校正'
        if ready and compensation.get('method') == 'zero_current_roundtrip_baseline':
            speed = (result.get('scan_config') or {}).get('speed_mm_s')
            status = f'已按 {speed:g} mm/s 的 0 A 往返基线校正' if isinstance(speed, (int, float)) else '已按本轮 0 A 往返基线校正'
        if result.get('calibration_schema') == FIXED_ANGLE and not result['fit'].get('valid'):
            ready, status = False, result['fit']['reason']
        view['status'].set(status)
        view['result'].set(self.result_text('elec_alignment', result))
        self.draw_result('elec_alignment', result)
        self._sequence_check('elec_alignment', 2, ready, '' if ready else (compensation.get('reason') or status))

    def start_test(self,task,resume=False, *, current_only=False):
        if self.busy or self.closing:return
        if self.sequence.active and not self.sequence_starting:
            self.notify('统一流程正在进行，请使用顶部流程控制');return
        if task in ('elec_alignment', 'thrust_scan') and not self.sequence_starting:
            return (self.continue_experiment(task) if resume else
                    self.remeasure_experiment(task, current_only=current_only))
        try:
            independent = self.sequence.single_task == task
            if task in ('elec_alignment', 'thrust_scan') and not self._sequence_stage_params_ready(task):
                raise ValueError('当前工件的本项板端参数尚未通过 Flash 回读核验')
            if task in ('elec_alignment', 'hall', 'thrust', 'thrust_scan'):self._sequence_require_start_firmware(task)
            if self.fault_latched:raise ValueError(self._stop_status_message())
            if self.job and self.job.stop_worker and self.job.stop_worker.is_alive():raise ValueError('停止指令仍在处理，请等待')
            if task == 'hall' and not self.sequence.active and not resume:
                self.commit_dynamic_speed()
            recipe=self.recipe();validate_task(recipe,task)
            if not self.workpiece_ready.get():raise ValueError('请在“设备与工件”页勾选工件装夹、行程和方向确认')
            if not self.zero_ready:raise ValueError('当前工件尚未设零；请在“设备与工件”页设置或恢复工件零点')
            if not self.views[task]['confirm'].get():raise ValueError('请重新勾选本页“已接通被测电机功率电源”，再点击“开始测量”')
            if self.simulate:
                if not self.bench_connected():raise ValueError('台架三设备未连接')
                if task!='force':
                    if not self.sim_can_connected:raise ValueError('直线电机 CAN 未连接')
                    if self.sim_motor_id!=recipe['motor_id']:raise ValueError('CAN 连接的 Motor ID 与工件不同，请重新连接电机')
            else:
                if not self.bench.running:raise ValueError('台架未连接')
                if task!='force':
                    self.can.check()
                    if self.can.motor_id!=recipe['motor_id']:raise ValueError('当前 CAN 连接的 Motor ID 与工件不同，请重新连接')
            vector_config = None
            if current_only and task != 'thrust_scan':
                raise ValueError('本项不支持推力峰值补测')
            if task == 'thrust_scan':
                from prod_vector_scan import vector_scan_config
                vector_config = vector_scan_config(recipe, self.config_data['bench'], task=task,
                    preflight_flash=self.sequence_elec_flash[1])
            if self._measurement_session(recipe, task, resume=resume or current_only) is None:
                return
            if task in ('elec_alignment', 'hall', 'thrust', 'thrust_scan'):self._sequence_require_start_firmware(task)
            if resume and task == 'thrust_scan':
                record = self.session.data['measurements'].get(task) or {}
                stored = record.get('result') or {}
                current_only = bool(record.get('current_retest_active') or stored.get('force_retest_angles')
                                    or (stored.get('current_retest') or {}).get('pending'))
            reference=self.positioning.reference_mm if self.simulate else self.bench.reference_mm
            axis=self.positioning.axis_sign if self.simulate else self.bench.axis_sign
            if (current_only or resume) and task != 'elec_alignment' and self.session.origin_for(task)!=dict(reference_mm=reference,axis_sign=axis):
                raise ValueError('零点与记录不一致，请点击恢复记录零点；不要重新设零后混合数据')
            if task == 'elec_alignment':
                self._require_angle_inputs()
                category = self.session.folder/self.session.data['measurements'].get(task, {}).get('folder', '电角度标定')
                from prod_kb_sweep import (
                    CHECKPOINT_FILE, LegacyBoardBCheckpoint, kb_sweep_config, load_sweep_checkpoint,
                    resume_sweep_options,
                )
                options = resume_sweep_options(category) if resume else {}
                vector_config = kb_sweep_config(
                    recipe, self.config_data['bench'], thrust_cfg=self.config_data.get('thrust_test'),
                    preflight_flash=self.sequence_elec_flash[1], **options)
                if resume and (category/CHECKPOINT_FILE).is_file():
                    try:
                        load_sweep_checkpoint(category, vector_config, simulated=self.simulate)
                    except LegacyBoardBCheckpoint as exc:
                        self.log(f'{exc} 本项原记录将归档。')
                        resume = False
                elif resume:
                    self.log('当前记录没有 B 扫参断点，归档已有数据后开始新一轮电角度标定')
                    resume = False
            if self.simulate:
                self.engine.origin_context=[reference,axis]
            if resume and not current_only and task != 'elec_alignment':
                from prod_workflow import validate_force_zero_resume
                candidate=self.session.folder/self.session.data['measurements'][task]['folder']
                validate_force_zero_resume(candidate,self.engine.force_zero_metadata(), task=task)
                if task == 'hall':
                    from prod_continue import _hall_resume
                    _hall_resume(self.session,candidate,recipe,self.simulate)
            from prod_motion_origin import motion_origin
            origin_motion=None if self.simulate else motion_origin(self.bench.service,self.bench.mechanics())
            self.session.data['position_datum'] = None if self.simulate else getattr(self.bench,'position_datum',None)
            if getattr(self, 'zero_flash_receipt', None):
                self.session.data['zero_unification'] = self.zero_flash_receipt
            if current_only:
                from prod_vector_compensation import pending_current_record
                from prod_workflow import validate_force_zero_resume
                folder, record = pending_current_record(self.session, task)
                validate_force_zero_resume(folder, self.engine.force_zero_metadata(), task=task)
                prepare_timed_resume(record)
                record.update(state='running', current_retest_active=True, attempts=record.get('attempts', 1)+1, error='')
                self.session.save()
            else:
                self.session.set_origin(reference,axis,origin_motion)
                folder=self.session.resume(task) if resume else self.session.start(task, standalone=independent)
            if task == 'hall':
                self._refresh_compensated_vector_view()
            if not resume:self._sequence_measurement_started(task)
            self._invalidate_alignment_for_other_operation()
            from prod_force_sweep import PLAN
            # Only an interrupted legacy three-speed plan can dispatch more than one pass.
            sweep = task == 'hall' and resume and (folder/PLAN).is_file()
            self.job=TestJob(self.engine,task,recipe,folder,self._measurement_emitter(task),resume=resume,
                             speed_sweep=sweep, vector_config=vector_config, current_only=current_only,
                             fixed_hall_speed=(task == 'hall' and self.sequence.active and self.sequence.single_task is None))
        except Exception as exc:
            # The footer may be outside a short window. Show the rejected
            # start on the experiment page as well, without discarding data.
            message=str(exc)
            view=self.views[task]
            view['status'].set('未开始测量 · '+message)
            view['result'].set('未启动原因：'+message+'\n已保存的实验数据仍保留。')
            self.notify(message)
            return
        for k,v in self.views.items():
            if k!=task:v['confirm'].set(False)
        self.move_confirm.set(False)
        self.live_points[task]=[];view=self.views[task];self.clear_charts(view);view['result'].set('正在采集…');view['status'].set('准备测量');view['progress']['value']=0
        self.nav_info.set(f"工件 {recipe['serial']}\n{recipe['motor_size']}\n0～{recipe['end_mm']:g} mm")
        self.lock(True);self.refresh_records();self.job.start();self._stopwatch_start(task, self.job)

    def start_phase_hall(self, resume=False):
        """Start the compact, production-safe current/Hall experiment."""
        if self.busy or self.closing:
            return
        if self.sequence.active and not self.sequence_starting:
            self.notify('统一流程正在进行，请使用顶部流程控制');return
        if not self.sequence_starting:
            return self.continue_experiment('phase_hall') if resume else self.remeasure_experiment('phase_hall')
        try:
            if self.sequence.single_task != 'phase_hall':
                if not self._sequence_stage_params_ready('phase_hall'):
                    raise ValueError('当前工件霍尔位置表尚未通过板端回读核验')
                if not self.simulate and not self.sequence_elec_flash[1].get('board_checked'):
                    raise ValueError('当前工件尚未通过板端全行程复测，已暂停实验 2')
            self._sequence_require_start_firmware('phase_hall')
            if self.fault_latched:raise ValueError(self._stop_status_message())
            recipe = self.recipe()
            validate_task(recipe, 'phase_hall')
            # Simulation has no physical zeroing step; establish its reference
            # on demand so a fresh UI walkthrough can start immediately.
            if self.simulate and not self.zero_ready and self.workpiece_ready.get() and self.bench_connected():
                self.positioning.set_zero(1)
                self.zero_ready = True
            if not self.workpiece_ready.get() or not self.zero_ready:
                raise ValueError('请在设备与工件页确认装夹并设置当前工件零点')
            if not self.bench_connected():
                raise ValueError('请先连接台架三设备')
            if not self.motor_connected():
                raise ValueError('请先连接被测电机 CAN')
            if not self.simulate:
                self.can.check()
                if self.can.motor_id != recipe['motor_id']:
                    raise ValueError('当前 CAN 连接的 Motor ID 与工件不一致，请重新连接电机')
            cfg, meta = phase_hall_defaults(
                recipe['profile'], node=recipe['motor_id'], travel_mm=recipe['end_mm'],
                mechanics=self.config_data['bench'],
                force_limit_N=self.config_data['bench'].get('force_limit_N'))
            if self._measurement_session(recipe, 'phase_hall', resume=resume) is None:
                return
            self._sequence_require_start_firmware('phase_hall')
            reference = self.positioning.reference_mm if self.simulate else self.bench.reference_mm
            axis = self.positioning.axis_sign if self.simulate else self.bench.axis_sign
            origin = dict(reference_mm=reference, axis_sign=axis)
            if resume and self.session.origin_for('phase_hall') != origin:
                raise ValueError('零点与原记录不一致，请恢复原工件零点后续测；不要重新设零混合数据')
            from dataclasses import asdict
            from prod_phase_checkpoint import PhaseHallCheckpoint
            context = dict(origin, mechanics=None if self.simulate else asdict(self.bench.mechanics()))
            if resume:
                record = self.session.data['measurements'].get('phase_hall', {})
                if record.get('state') not in ('failed','stopped'):
                    raise ValueError('本项没有需要继续的断点')
                candidate = (self.session.folder/record['folder']).resolve()
                if candidate.parent != self.session.folder.resolve():raise ValueError('记录目录无效')
                # Read/validate before changing the workpiece state or any capture files.
                checkpoint = PhaseHallCheckpoint(candidate,cfg,meta,context,self.simulate,resume=True)
                folder = self.session.resume('phase_hall')
            else:
                self.session.set_origin(reference, axis)
                folder = self.session.start('phase_hall', standalone=self.sequence.single_task == 'phase_hall')
                checkpoint = PhaseHallCheckpoint(folder,cfg,meta,context,self.simulate)
                checkpoint.save()  # Persist the empty scan before clearing the handoff marker.
                self._sequence_measurement_started('phase_hall')
            self.phase_rows = checkpoint.rows
            self.phase_last_draw_at = 0.0
            self.phase_meta = meta
            self.phase_folder = Path(folder)
            self.phase_progress_phases = {('A' if phase == 1 else 'B') for phase in cfg.get('phases', (1, 2))}
            if not cfg.get('ccr_scan'):
                # Historical fixed-level runs retain their original progress
                # scale. New sweeps have a measured, variable endpoint.
                levels_count = len(meta.get('current_levels_A', ()))
                phase_count = len(cfg.get('phases', (1,)))
                leg_count = 2 if cfg.get('reverse') else 1
                zero_points = 0 if self.simulate else 2
                self.phase_expected_points = len(cfg.get('positions_mm', ())) * phase_count * (levels_count * leg_count + zero_points)
            if self.simulate:
                job = SimPhaseHallJob(cfg, folder,
                                      self._measurement_emitter('phase_hall'),
                                      profile_meta=meta, checkpoint=checkpoint)
            else:
                from bench_phase_hall_positions import PhasePositioner
                from bench_phase_pwm import PwmReceiver
                receiver = PwmReceiver()
                positioner = PhasePositioner(
                    self.bench.service, self.bench.mechanics(), cfg, threading.Event(),
                    can_check=self.can.check, log=self.log)
                job = PhaseHallJob(
                    self.can.client, receiver, cfg, folder, positioner,
                    self._measurement_emitter('phase_hall'),
                    profile_meta=meta, can_link=self.can, checkpoint=checkpoint)
                # Use the job's cancellation event for both PWM and RS485
                # movement checks; the stop button then stops the whole run.
                positioner.cancel = job.cancel
                self.phase_receiver = receiver
            self._invalidate_alignment_for_other_operation()
            self.phase_job = job
            view = self.views['phase_hall']
            if resume and checkpoint.next_position > len(cfg['positions_mm']):
                view['status'].set('全部位置已采完，正在核对关断并恢复结果')
            else:
                view['status'].set(f'从位置{checkpoint.next_position}继续测量' if resume else '准备测量')
            view['result'].set(f'保留 {len(self.phase_rows)} 个已完成位置测点；正在采集…')
            self._update_phase_progress()
            self.iq_caption.set('Iq · A')
            self.clear_charts(view)
            self.draw_phase_hall()
            self.nav_info.set(f"工件 {recipe['serial']}\n{recipe['motor_size']}\n电流对霍尔影响")
            self.lock(True)
            self.refresh_records()
            job.start()
            self._stopwatch_start('phase_hall', job)
        except Exception as exc:
            self.views['phase_hall']['status'].set('未开始测量 · '+str(exc))
            self.views['phase_hall']['result'].set('未启动原因：'+str(exc)+'\n已保存的实验数据仍保留。')
            self.notify(str(exc))

    def open_phase_hall(self):
        folder = self.saved_result_views.get('phase_hall', {}).get('folder') or getattr(self, 'phase_folder', None)
        if folder is None and self.session:
            record = self.session.data['measurements'].get('phase_hall', {})
            if record.get('folder'):
                folder = self.session.folder / record['folder']
        self.open_path(Path(folder) if folder else self.results_root)

    def _alignment_category(self):
        if not self.session:
            return None
        record = self.session.data['measurements'].get('elec_alignment', {})
        folder = record.get('folder')
        return (self.session.folder / folder).resolve() if folder else None

    def _alignment_root(self):
        flow = getattr(self, 'alignment_flow', None)
        if flow is not None and flow.round_folder is not None:
            return flow.round_folder
        category = self._alignment_category()
        if category is None:
            return None
        latest = self.session.data['measurements'].get('elec_alignment', {}).get('latest_round')
        if latest:
            candidate = (category / latest).resolve()
            if candidate.parent == category and candidate.is_dir():
                return candidate
        return category

    def _alignment_scope_check(self):
        scope = (id(self.session), self._profile_key(), self.motor.get(),
                 id(self.can.client) if not self.simulate else self.sim_can_connected,
                 id(self.bench.service) if not self.simulate else self.bench_connected())
        if self.alignment_scope != scope:
            old = self.alignment_flow
            if old.round_folder is not None:
                save_json(old.round_folder / '轮次状态.json', dict(old.metadata(), state='interrupted',
                          reason='工件、规格或连接已改变；禁止自动恢复角度参考'))
            self.alignment_flow = AlignmentSession()
            self.alignment_scope = scope
            self.alignment_rows = []
            self.alignment_terminal_text = ''

    def _invalidate_alignment_for_other_operation(self):
        flow = self.alignment_flow
        if flow.round_folder is not None:
            save_json(flow.round_folder / '轮次状态.json', dict(flow.metadata(), state='interrupted',
                      reason='开始其它测试；角度参考失效，请重新建立吸附与测量起点'))
        self.alignment_flow = AlignmentSession()

    def _alignment_read_scale_absolute(self):
        if not self.bench_connected():
            raise ValueError('请先连接台架磁栅尺；电角度标定需要实时磁栅位置')
        if self.simulate:
            return float(self.positioning.absolute_mm)
        from bench_elec_scale import scale_absolute, DEFAULTS
        samples, errors = self.bench.service.snapshot()
        sample = samples.get('scale')
        if sample is None or errors.get('scale') or not sample.accepted:
            raise ValueError('磁栅暂无有效读数：' + errors.get('scale', '等待数据'))
        if not 0 <= time.monotonic()-sample.t <= DEFAULTS['freshness_s']:
            raise ValueError('磁栅读数已过期')
        return scale_absolute(sample)

    def _prepare_alignment_workpiece(self, *, restart=False):
        self._sequence_require_start_firmware('elec_alignment', manual=True)
        recipe = self.recipe()
        if self.fault_latched:
            raise ValueError('上次停止未确认，请检查设备并重新连接')
        if not self.workpiece_ready.get():
            raise ValueError('请在设备与工件页确认工件装夹、行程和方向')
        if not self.motor_connected():
            raise ValueError('请先连接被测电机 CAN')
        if not self.simulate:
            self.can.check()
            if self.can.motor_id != recipe['motor_id']:
                raise ValueError('CAN 节点与工件不一致，请重新连接电机')
        self._alignment_read_scale_absolute()
        if self._measurement_session(recipe, 'elec_alignment', restart=restart) is None:
            return None
        self._sequence_require_start_firmware('elec_alignment', manual=True)
        self._alignment_scope_check()
        category = self._alignment_category()
        if restart or category is None:
            category = self.session.start('elec_alignment')
            self._sequence_measurement_started('elec_alignment')
            self.session.data['measurements']['elec_alignment'].update(state='preparing', quality_valid=False)
            self.session.save()
            self.alignment_rows = []
        return recipe, category

    def set_alignment_origin(self):
        if self.busy or self.closing:
            return
        if not self._sequence_alignment_controls_ready():
            self.notify('请先完成统一测试固件检查，并在节点检查点旁确认机械脱开和步进回零已完成');return
        try:
            self._alignment_scope_check()
            if not self.views['elec_alignment']['physical_confirm'].get():
                raise ValueError('请先观察通电点动确实改变位置、未顶住止挡且关断回弹后已停稳、未人为移动，再勾选确认项；仅电流正常或霍尔稳定不够')
            _recipe, category = self._prepare_alignment_workpiece()
            flow = self.alignment_flow
            zero_mm = self._alignment_read_scale_absolute()
            folder = flow.set_origin(category, free_alignment_confirmed=True, scale_zero_absolute_mm=zero_mm)
            save_json(folder / '轮次状态.json', dict(flow.metadata(), state='ready',
                      simulated=self.simulate, physical_start_confirmed=True))
            record = self.session.data['measurements']['elec_alignment']
            record.update(latest_round=folder.name, state='ready', quality_valid=False,
                          result=None, error='')
            self.session.save()
            self.alignment_rows = []
            self.alignment_terminal_text = f'本轮磁栅零点 {zero_mm:.6f} mm，相对指令角0°；请点击“采集当前点”。设置起点未发送励磁指令。'
            if self.sequence.phase == 'manual':self.sequence_manual_folder = Path(folder)
            self.views['elec_alignment']['status'].set('起点已设置，尚未采集首点')
            self.draw_elec_alignment()
        except Exception as exc:
            self.notify(str(exc))
        self._sync_alignment_controls()

    def skip_alignment_point(self):
        if self.busy or self.closing or self.fault_latched:
            return
        self._alignment_scope_check()
        flow = self.alignment_flow
        if not flow.can_skip():
            self.notify('只能跳过本轮已施加励磁且确认关断的当前失败点')
            return
        try:
            # Persist before granting permission to step past this missing point.
            updated = copy.deepcopy(flow)
            entry = updated.skip_current()
            root = updated.round_folder
            summary = dict(self._read_alignment_progress(root), **updated.metadata())
            summary.update(state='point_skipped', quality_valid=False,
                           physical_full_travel_verified=False,
                           summary=f'本轮已保存 {len(self.alignment_rows)} 个磁栅有效点；含跳过记录，不据此判定全行程完整')
            save_json(root / '跳过记录.json', updated.skipped_points)
            save_json(root / '轮次状态.json', summary)
            save_json(root / '结果.json', summary)
            save_json(self._alignment_category() / '结果.json', summary)
            record = self.session.data['measurements']['elec_alignment']
            record.update(state='point_skipped', quality_valid=False, result=summary,
                          latest_round=root.name)
            self.session.save()
            self.alignment_flow = updated
            view = self.views['elec_alignment']
            view['physical_confirm'].set(False)
            view['status'].set('当前失败点已跳过，等待手动继续')
            self.alignment_terminal_text = (
                f'已跳过励磁指令 {entry["command_angle_deg"]:+g}°（相对起点 {entry["relative_command_deg"]:+g}°）。'
                '失败记录保留，不作为有效测点；本次未发送励磁或移动指令。\n'
                '确认未顶住止挡、关断回弹后已停稳且未人为移动，并重新勾选确认项，再选择±45°并采集；也可原角度重试。')
            self.draw_elec_alignment()
            self.refresh_records()
        except Exception as exc:
            self._latch_fault('跳过记录保存失败：' + str(exc))
            self.notify(self._fault_reason)
        self._sync_alignment_controls()

    def end_alignment_round(self):
        if self.busy or self.closing:
            return
        flow = self.alignment_flow
        if flow.round_folder is None:
            return
        try:
            ended_folder = flow.round_folder
            save_json(flow.round_folder / '轮次状态.json', dict(flow.metadata(), state='ended',
                      physical_full_travel_verified=False, finished=time.strftime('%Y-%m-%dT%H:%M:%S')))
            if self.alignment_rows and not self.fault_latched:
                # The last point may have been explicitly skipped. Completion
                # belongs to the ended round, while its quality/skip data stays.
                record = self.session.data['measurements']['elec_alignment']
                if record.get('latest_round') != ended_folder.name:
                    raise ValueError('当前电角度记录与结束轮次不一致，未推进流程')
                previous_state = record.get('state')
                record['state'] = 'completed'
                try:
                    self.session.save()
                except Exception:
                    record['state'] = previous_state
                    raise
            flow.end_round()
            self.views['elec_alignment']['physical_confirm'].set(False)
            self.views['elec_alignment']['free_space_confirm'].set(False)
            self.views['elec_alignment']['status'].set('本轮已结束并保存；新一轮请重新建立吸附')
            self.alignment_terminal_text = '本轮已归档；累计指令跨度不代表已独立验证实际全行程。若关断未确认，仍须处理关断故障。'
            self.draw_elec_alignment()
            self._sequence_alignment_ended(ended_folder)
        except Exception as exc:
            self.notify('结束本轮保存失败：' + str(exc))
        self._sync_alignment_controls()

    @staticmethod
    def _read_alignment_progress(root):
        if root is None:
            return {}
        path = Path(root) / '结果.json'
        if not path.is_file():
            return {}
        try:
            value = json.loads(path.read_text(encoding='utf8'))
        except (OSError, ValueError):
            return {}
        return value if isinstance(value, dict) else {}

    def _read_alignment_rows(self, root):
        rows = []
        if root is None or not Path(root).is_dir():
            return rows
        for path in sorted(Path(root).glob('*/points.csv')):
            if path.parent == Path(root):
                continue  # root points.csv is the generated aggregate, not a new run
            try:
                outcome = json.loads((path.parent / 'result.json').read_text(encoding='utf8'))
                if not isinstance(outcome, dict) or outcome.get('state') != 'completed' or outcome.get('jog_only'):
                    continue
                with path.open(encoding='utf-8-sig', newline='') as stream:
                    for row in csv.DictReader(stream):
                        for key in ('step', 'repeat', 'alignment_sequence_index',
                                    'target_elec_deg', 'target_elec_rad',
                                    'hall_raw_rad', 'hall_current_comp_rad', 'source_foc_error_deg',
                                    'scale_absolute_mm', 'scale_relative_mm', 'scale_zero_absolute_mm',
                                    'theta_i_unwrapped_deg', 'command_unwrapped_deg',
                                    'repeat_position_span_mm', 'repeat_angle_span_deg', 'repeat_count',
                                    'alpha_A', 'beta_A', 'phase_step_sign'):
                            if key not in row or row[key] in ('', None):
                                continue
                            try:
                                row[key] = float(row[key])
                                if key in ('step', 'repeat', 'alignment_sequence_index'):
                                    row[key] = int(row[key])
                            except (TypeError, ValueError):
                                pass
                        row['valid'] = str(row.get('valid', 'True')).lower() not in ('false', '0', '')
                        rows.append(row)
            except (OSError, csv.Error, ValueError):
                continue
        return rows

    def start_elec_alignment(self, direction):
        if self.busy or self.closing:
            return
        if not self._sequence_alignment_controls_ready():
            self.notify('请先完成统一测试固件检查，并在节点检查点旁确认机械脱开和步进回零已完成');return
        if self.sequence.phase == 'manual':
            ready, reason = self._sequence_firmware_ready('elec_alignment')
            if not ready:self.notify(reason);return
        try:
            self._sequence_require_start_firmware('elec_alignment', manual=True)
            self._alignment_scope_check()
            if direction == 'initialize' and not self.views['elec_alignment']['free_space_confirm'].get():
                raise ValueError('请先确认输出已关闭，将动子移到行程内部并勾选两侧有活动空间；不能在未知相位下从止挡处建立参考')
            # Reject invalid actions or missing confirmations before replacing
            # any saved category, including a still-active alignment round.
            self.alignment_flow.plan(direction, self._profile_key())
            jog_only = direction in ('initialize', 'jog_neg45', 'jog_pos45')
            if not jog_only and not self.views['elec_alignment']['physical_confirm'].get():
                raise ValueError('请重新观察并确认动子未顶限位、未人工移动，再采集当前点')
            if not self.simulate:
                self.alignment_temperature.require_ready(self.can.latest_pwm_snapshot())
            prepared = self._prepare_alignment_workpiece(restart=direction == 'initialize')
            if prepared is None:
                return
            recipe, category = prepared
            flow = self.alignment_flow
            target_angle = flow.plan(direction, recipe['profile'])
            run_direction = direction_for_electrical_angle(target_angle)
            cfg = alignment_defaults(recipe['profile'], recipe['motor_id'], directions=(run_direction,))
            origin = flow.origin_deg
            cfg.update(target_elec_deg_by_direction={run_direction: target_angle},
                       alignment_sequence_index=flow.sequence,
                       alignment_step_direction=direction, alignment_action=direction,
                       alignment_target_angle_deg=target_angle,
                       alignment_baseline=(not jog_only and not self.alignment_rows),
                       jog_only=jog_only, scale_zero_absolute_mm=flow.scale_zero_absolute_mm,
                       temperature_managed=True, temperature_limit_C=TEMPERATURE_LIMIT_C,
                       origin_command_angle_deg=origin,
                       relative_command_deg=None if origin is None else target_angle-origin,
                       alignment_round_id=None if flow.round_folder is None else flow.round_folder.name)
            from datetime import datetime
            root = category / '准备点动' if jog_only else flow.round_folder
            root.mkdir(parents=True, exist_ok=True)
            capture_folder = root / (direction + '_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
            self.alignment_folder = capture_folder
            self.alignment_last_draw_at = 0.
            emit = self._measurement_emitter('elec_alignment')
            if self.simulate:
                job = SimElecAlignmentJob(cfg, capture_folder, emit)
            else:
                from bench_phase_pwm import PwmReceiver
                job = RealElecAlignmentJob(self.can.client, PwmReceiver(), self.can, cfg,
                    capture_folder, emit, temperature_gate=self.alignment_temperature, bench_link=self.bench)
            if not jog_only:
                flow.reference_ready = True  # Explicit operator confirmation, never inferred from current/Hall.
                record = self.session.data['measurements']['elec_alignment']
                record.update(state='running', quality_valid=False, error='')
                save_json(flow.round_folder / '轮次状态.json', dict(flow.metadata(), state='running',
                          pending_target_angle_deg=target_angle, pending_action=direction))
                self.session.save()
            else:
                self.views['elec_alignment']['physical_confirm'].set(False)
            self.alignment_terminal_text = ''
            view = self.views['elec_alignment']
            view['status'].set(('准备点动' if jog_only else '正式采集') + f'：励磁指令 {target_angle:+g}°')
            view['result'].set('核验磁栅位置、板温和关断状态后采集；操作结束自动关闭励磁。')
            view['progress']['maximum'] = 1 if jog_only else cfg['repeats']
            view['progress']['value'] = 0
            self.nav_info.set(f"工件 {recipe['serial']}\n{recipe['motor_size']}\n电角度标定")
            self.alignment_job = job
            self.lock(True)
            self.can.alignment_temperature_monitor_enabled = False
            job.start()
            self._stopwatch_start('elec_alignment', job)
        except Exception as exc:
            if self.alignment_job is not None and self.alignment_job.thread.ident is None:
                self.alignment_job = None
                self.lock(False)
            self.alignment_terminal_text = '未能启动：' + str(exc)
            self.views['elec_alignment']['status'].set('未能启动')
            self.views['elec_alignment']['result'].set(self.alignment_terminal_text)
            self.notify(str(exc))
        self._sync_alignment_controls()

    def draw_elec_alignment(self):
        if not hasattr(self, 'views') or 'elec_alignment' not in self.views:
            return
        view = self.views['elec_alignment']
        chart = view.get('angle_chart') or view['chart']
        error_chart = view.get('residual_chart') or view.get('error_chart')
        if 'vector_table' in view:
            view['vector_tabs'].select(1)
            view['chart'].set_series([], empty_text='历史吸附实验没有往返测力曲线')
            view['force_chart'].set_series([], empty_text='历史吸附实验无 B 扫参曲线')
        rows = getattr(self, 'alignment_rows', [])
        data = scale_alignment_fit(rows)
        points = [(x, y) for x, y, _ in data['sequence_points']]
        residuals = [(x, y) for x, y, _ in data['sequence_residuals']]
        xlabel = '磁栅相对位置 / mm（原始值 − 本轮零点）'
        chart.set_series([
            dict(name='两次吸附均值', color=BLUE, points=points, style='scatter'),
            dict(name='位置→电角度拟合', color='#dc8532', points=sorted(data['sequence_fit']), style='line'),
        ], xlabel=xlabel, ylabel='吸附电角度 / °（实测电流矢量）', empty_text='尚无磁栅标定数据')
        if error_chart is not None:
            error_chart.set_series([
                dict(name='零残差', color='#9aa6b2', points=[
                    (min((x for x, _ in points), default=0.), 0.),
                    (max((x for x, _ in points), default=1.), 0.)], style='line', dash=(4, 3)),
                dict(name='拟合残差', color=BLUE, points=residuals, style='scatter'),
            ], xlabel=xlabel, ylabel='线性拟合残差 / °', empty_text='至少3个不同位置后显示残差')
        fit = data['fit']
        if fit:
            summary = (f"{len(points)}个有效点；y = {fit['slope_deg_per_mm']:.6f} x + "
                       f"{fit['intercept_at_reference_deg']:.6f}°；电周期 {fit['electrical_period_mm']:.5f} mm；"
                       f"RMSE {fit['rmse_deg']:.3f}°，最大残差 {fit['max_abs_error_deg']:.3f}°")
        elif rows and not points:
            summary = '这是历史霍尔标定数据，未包含磁栅真值；请新建一轮磁栅标定。'
        else:
            summary = f'已保存 {len(points)} 个有效磁栅点；至少3个不同位置且跨度≥0.1 mm后拟合。'
        terminal = getattr(self, 'alignment_terminal_text', '')
        self.views['elec_alignment']['result'].set((terminal+'\n' if terminal else '') + summary)
        view = self.views['elec_alignment']
        if view.get('paired_chart') is not None:
            paired = roundtrip_fit(rows)
            view['paired_summary'].set(paired['summary'])
            view['paired_chart'].set_series(roundtrip_series(paired))

    def save_alignment_roundtrip(self):
        if self.busy or self.closing:
            return
        if 'elec_alignment' in self.saved_result_views and self.alignment_flow.round_folder is None:
            self.notify('当前显示的是已保存结果；请用“打开结果目录”查看原图表，或点击“单独测量”开始新一轮。')
            return
        root = self._alignment_root()
        if root is None or not self.alignment_rows:
            self.notify('本轮尚无有效磁栅测点，请先采集或恢复记录')
            return
        try:
            data = export_roundtrip_plot(self.alignment_rows, root / PLOT_NAME)
            if self.session:self.session.write_html()
            self.notify(f'已保存往返均值图、SVG、配对CSV和拟合JSON：{root}；{data["summary"]}')
        except Exception as exc:
            self.notify('往返均值图保存失败：'+str(exc))

    def open_elec_alignment(self):
        saved = self.saved_result_views.get('elec_alignment', {})
        self.open_path(saved.get('round_folder') or saved.get('folder') or self._alignment_root() or self.results_root)

    def _finish_elec_alignment(self, job):
        if getattr(job, 'ui_finished', False):
            return
        job.ui_finished = True
        self._stopwatch_stop('elec_alignment')
        result = job.result or {}
        jog_only = bool(job.config.get('jog_only'))
        action = job.config['alignment_action']
        target = float(job.config['alignment_target_angle_deg'])
        if result.get('shutdown_confirmed') is False and result.get('excitation_started'):
            self._remember_stop_failure(motor=True)
            job.state = 'failed'
        flow = self.alignment_flow
        flow.finish_command(action, target, job.state == 'completed', result.get('excitation_started', False),
            shutdown_confirmed=result.get('shutdown_confirmed'),
            failure_record=(dict(attempt_folder=Path(job.folder).name, error=job.error)
                            if job.state == 'failed' else None))
        self.alignment_angle_deg = flow.command_deg
        self.alignment_sequence_index = flow.sequence
        if job.state != 'completed':
            self.views['elec_alignment']['physical_confirm'].set(False)
        try:
            if not jog_only:
                root = flow.round_folder
                self.alignment_rows = self._read_alignment_rows(root)
                from bench_elec_scale import save_session
                save_session(root, self.alignment_rows, dict(flow.metadata(), schema=SCHEMA))
                plot_data = export_scale_alignment_plot(self.alignment_rows, root / '电角度标定_磁栅.png',
                    title=f"{self.session.data.get('serial', '')}｜{root.name}｜电角度标定")
                paired_data = export_roundtrip_plot(self.alignment_rows, root / PLOT_NAME)
                summary = dict(flow.metadata(), state=job.state, error=job.error,
                               points=len(self.alignment_rows), round_id=root.name,
                               folder=str(root), quality_valid=(job.state == 'completed' and plot_data.get('fit') is not None
                                                               and not flow.skipped_points),
                                scale_fit=plot_data.get('fit'), calibration_schema=SCHEMA,
                                roundtrip_fit=paired_data['fit'], roundtrip_pairs=len(paired_data['means']),
                                shutdown_confirmed=result.get('shutdown_confirmed'),
                               physical_full_travel_verified=False,
                               summary=f'本轮已保存 {len(self.alignment_rows)} 个磁栅有效点；跳过记录 {len(flow.skipped_points)} 条；实际全行程未经独立验证')
                save_json(root / '结果.json', summary)
                save_json(root / '轮次状态.json', dict(summary, state='ready' if job.state == 'completed' else job.state))
                save_json(self._alignment_category() / '结果.json', summary)
                record = self.session.data['measurements']['elec_alignment']
                record.update(state=job.state, error=job.error, result=summary,
                              quality_valid=summary['quality_valid'], latest_round=root.name)
                self.session.save()
            else:
                # Preparation commands have their own raw frames/commands/result,
                # and never replace a completed measurement round's summary.
                save_json(Path(job.folder) / '点动状态.json', dict(flow.metadata(), state=job.state,
                          error=job.error, jog_only=True, action=action, result=result))
        except Exception as exc:
            self._latch_fault('电角度结果保存失败：' + str(exc))
            flow.capture_ok = False
            job.state = 'failed'
            job.error = (job.error + '；' if job.error else '') + '结果保存失败：' + str(exc)
        finally:
            if self.alignment_job is job:
                self.alignment_job = None
            self.lock(False)
        view = self.views['elec_alignment']
        if job.state == 'completed':
            if jog_only:
                message = f'准备指令 {target:+g}° 已执行并关闭励磁；这不证明吸附成功。须观察通电时位置响应，未响应或顶住止挡请停止并重新准备。未生成标定点。'
            else:
                message = f'励磁指令 {target:+g}° / 相对起点 {target-flow.origin_deg:+g}° 已采集并关闭励磁。'
                point = result.get('point') or {}
                if point:
                    message += (f" 2次一致性通过：位置差{point['repeat_position_span_mm']:.6f} mm，"
                                f"电流矢量角差{point['repeat_angle_span_deg']:.3f}°。")
            view['status'].set('准备点动完成' if jog_only else '本点采集完成')
        else:
            off = ('已确认关闭励磁。' if result.get('shutdown_confirmed') else
                   ('本次未启动励磁。' if result.get('excitation_started') is False else '请核实关断状态。'))
            message = f'{job.error or "操作已停止"}\n{off}失败尝试保留，但不进入本轮拟合。'
            view['status'].set('已停止' if job.state == 'stopped' else '本次操作失败')
        self.alignment_terminal_text = message
        view['progress']['value'] = view['progress']['maximum'] if job.state == 'completed' else 0
        self.draw_elec_alignment()
        self.refresh_records()
        self.notify(message)
        if (job.state == 'failed' and self.sequence.current == 'elec_alignment'
                and self.sequence.phase == 'manual'):
            # Manual workers do not go through _sequence_job_finished. Pause on
            # failure so the next firmware poll cannot overwrite the real cause.
            self._sequence_fail('电角度标定失败：'+message)
            self._sequence_save_state()
        self._sync_alignment_controls()

    def draw_phase_hall(self):
        if not hasattr(self, 'views') or 'phase_hall' not in self.views:
            return
        view = self.views['phase_hall']
        self._phase_plot_dirty = False
        self.phase_last_draw_at = time.monotonic()
        canvas = view['phase_canvas']
        try:
            # PWM pools all positions, matching the report; Hall shows the latest position.
            view['pwm_current'].set_rows(self.phase_rows)
            from bench_phase_hall_plot import draw_canvas
            rows = self.phase_rows
            if rows:
                latest = max(row.get('position_index', 1) for row in rows)
                rows = [row for row in rows if row.get('position_index', 1) == latest]
            draw_canvas(canvas, rows)
            if rows:
                from bench_phase_hall_fit import fit_rows
                fits = [row for row in fit_rows(rows) if row.get('leg') == 'combined']
                valid = [row for row in fits if row.get('valid')]
                position = rows[0].get('position_mm')
                if position is None:
                    position = rows[0].get('target_position_mm')
                details = '；'.join(
                    f"{row['phase']}→{'Sin' if row['channel']=='hall_sin' else 'Cos'} "
                    f"k={row['k_counts_per_A']:+.3f} counts/A"
                    + (f"，R²={row['r_squared']:.4f}" if row.get('r_squared') is not None else "，R²=—")
                    + (f"，残差RMSE={row['rmse_counts']:.2f} counts" if row.get('rmse_counts') is not None else '')
                    for row in valid)
                self.views['phase_hall']['result'].set(
                    f"工件相对位置 {position:+.3f} mm · 当前已生成拟合 {len(valid)}/{len(fits)}"
                    + (f"\n{details}" if details else '')
                    + '\n拟合已生成不等于模型已验证；请核对曲线与残差。')
        except Exception as exc:
            self.log('电流—霍尔曲线刷新失败：' + str(exc))

    @staticmethod
    def _read_phase_rows(folder):
        """Load the portable points.csv produced by a completed run."""
        path = Path(folder) / 'points.csv'
        if not path.is_file():
            return []
        rows = []
        numeric = ('step', 'position_index', 'target_ccr', 'target_A',
                   'target_position_mm', 'position_mm',
                   'measured_A', 'hall_sin', 'hall_cos', 'hall_sin_std', 'hall_cos_std',
                   'ia_A', 'ib_A', 'ia_raw_mean', 'ib_raw_mean', 'current_std_A',
                   'scale_reference_mm', 'coordinate_sign', 'position_std_mm',
                   'position_min_mm', 'position_max_mm', 'position_anchor_mm',
                   'ccr_pa0', 'ccr_pa1', 'ccr_pa25', 'ccr_pa22')
        try:
            with path.open(encoding='utf-8-sig', newline='') as stream:
                for row in csv.DictReader(stream):
                    # A CCR scan has no target-current knot. Blank legacy
                    # columns must not mask the fitter's target_ccr fallback.
                    if row.get('target_A') in ('', None):
                        row.pop('target_A', None)
                    for key in numeric:
                        if key not in row or row[key] in ('', None):
                            continue
                        try:
                            row[key] = float(row[key])
                            if key in ('step', 'position_index'):
                                row[key] = int(row[key])
                        except (TypeError, ValueError):
                            pass
                    for key in ('scan_segment_end', 'ccr_confirmed', 'motor_present',
                                'current_pwm_saturated', 'current_target_reached'):
                        if key in row:
                            row[key] = str(row[key]).strip().lower() in ('true', '1')
                    rows.append(row)
        except (OSError, csv.Error):
            return []
        return rows

    def _update_phase_progress(self, completed=False):
        """Variable-length CCR sweeps advance when both phase scans finish."""
        progress = self.views['phase_hall']['progress']
        rows = getattr(self, 'phase_rows', [])
        meta = getattr(self, 'phase_meta', {})
        if meta.get('ccr_scan'):
            maximum = max(1, len(meta.get('positions_mm', ())))
            expected = getattr(self, 'phase_progress_phases', {'A', 'B'})
            finished = {}
            for row in rows:
                if row.get('scan_segment') == 'final_zero' and row.get('scan_segment_end') is True:
                    finished.setdefault(row.get('position_index'), set()).add(row.get('phase'))
            value = sum(expected.issubset(phases) for phases in finished.values())
        else:
            maximum = max(1, getattr(self, 'phase_expected_points', 1))
            value = len(rows)
        progress['maximum'] = maximum
        progress['value'] = maximum if completed else min(maximum, value)

    def _finish_phase_hall(self, job):
        if getattr(job, 'ui_finished', False):
            return
        job.ui_finished = True
        self._stopwatch_stop('phase_hall')
        stop_errors = list(getattr(job, 'stop_errors', ()) or ())
        if (not self.simulate
                and getattr(getattr(self.bench, 'service', None), 'stop_unconfirmed', False)):
            stop_errors.append('步进停止未确认')
        if stop_errors:
            self._remember_stop_failure(motor=bool(getattr(job, 'stop_errors', ())), stepper=True)
            detail = '关闭输出或停止未确认：'+'；'.join(dict.fromkeys(stop_errors))
            job.error = (job.error+'；' if job.error else '')+detail
            job.state = 'failed'
            if isinstance(job.result, dict):
                job.result.update(state='failed', error=job.error, quality_valid=False,
                                  stop_errors=stop_errors)
            self.log(detail)
        try:
            if stop_errors and isinstance(job.result, dict):
                save_json(Path(job.folder)/'结果.json', job.result)
            if self.session:
                self.session.complete(job)
        except Exception as exc:
            self._latch_fault('电流—霍尔记录保存失败：' + str(exc))
            self.log(self._fault_reason)
        self.lock(False)
        self.phase_job = None
        self.phase_receiver = None
        self.iq_caption.set('Iq · A')
        self.phase_folder = Path(job.result.get('folder')) if job.result and job.result.get('folder') else getattr(self, 'phase_folder', None)
        view = self.views['phase_hall']
        view['status'].set('测量完成 · 质量未判定' if job.state == 'completed' else ('已停止' if job.state == 'stopped' else '测量失败'))
        if job.result:
            text = job.result.get('summary', '')
            if job.error:
                text = (text + '\n' if text else '') + job.error
            if job.result.get('notes'):
                text += '\n' + '；'.join(job.result['notes'])
            view['result'].set(text or job.error or '本轮未产生有效测点')
        self._update_phase_progress(completed=job.state == 'completed')
        self.draw_phase_hall()
        self.refresh_records()
        if job.state == 'completed':
            self.notify('实验 2 采集已保存，准备核验组 2～5' if self.sequence.single_task == 'phase_hall'
                        else '电流对霍尔影响测量完成，结果已保存')
        else:
            self.notify(job.error or '电流对霍尔影响测量已停止')
        self._sequence_job_finished(job)

    def stop(self):
        self._sequence_cancel()
        self.sequence_power.set(False)
        if self.sequence_ota_process is not None:
            self.notify('正在停止自动烧录并释放 CAN；流程不会自动重启。');return
        if hasattr(self,'hall_setup_cancel'):self.hall_setup_cancel.set()
        if self.move_job and self.move_job.is_alive():
            self.move_job.request_stop();self.notify('正在停止台架定位…')
        elif self.phase_job and self.phase_job.is_alive():
            self.phase_job.request_stop();self.notify('正在停止电流—霍尔测量并关闭驱动…')
        elif self.alignment_job and self.alignment_job.is_alive():
            self.alignment_job.request_stop();self.notify('正在停止电角度标定并关闭励磁…')
        elif self.job and self.job.is_alive():
            self.job.request_stop();self.notify('正在停止运动并关闭被测电机输出…')
        elif not self.busy:
            def done(value,error):
                if error:
                    self._remember_stop_failure(motor=not self.simulate and self.can.client is not None, stepper=True)
                self.notify(error or '已发送停止及关闭输出指令')
            self._background(self.positioning.stop,done)

    def _finish(self,job):
        # A queued ``finished`` event can be followed by the worker watchdog
        # observing the same thread as already stopped.  Make completion
        # idempotent and release the generic job reference immediately so a
        # stopped run can be started again without inheriting stale state.
        if getattr(job, 'ui_finished', False):
            return
        job.ui_finished = True
        if getattr(job,'board_check',None):
            return self._finish_board_pass(job)
        self._stopwatch_stop(job.task)
        try:self.session.complete(job)
        except Exception as exc:
            self._latch_fault('工件记录保存失败：'+str(exc))
            self.notify(self._fault_reason)
            self.log(self._fault_reason)
        self.lock(False)
        if self.job is job:
            self.job = None
        pwm_target = getattr(job, 'unconfirmed_pwm_target', None)
        stop_errors = job.stop_errors
        if pwm_target is not None:
            self.unconfirmed_pwm_target = pwm_target
            stop_errors = [e for e in stop_errors if e != PWM_OFF_UNCONFIRMED]
        if (STEPPER_STOP_UNCONFIRMED in stop_errors
                or (not self.simulate and getattr(self.bench.service, 'stop_unconfirmed', False))):
            self.unconfirmed_stepper_stop = True
            stop_errors = [e for e in stop_errors if e != STEPPER_STOP_UNCONFIRMED]
        if stop_errors:
            self._remember_stop_failure(motor=True, stepper=True, worker=getattr(job, 'stop_worker', None))
        v=self.views[job.task];v['confirm'].set(False)
        if job.state=='completed':
            result=job.result
            hall_fit_failed=(job.task=='hall' and result.get('hall_fitted') is False)
            hall_partial=(job.task=='hall' and result.get('hall_partial_fit') is True)
            hall_missing=(job.task=='hall' and result.get('hall_missing_count',0)>0)
            sampling_short=(job.task=='hall' and result.get('sampling_coverage',{}).get('sufficient') is False)
            v['status'].set(('测量完成 · 霍尔位置表未生成' if hall_fit_failed
                             else '数据不足 · 请降低速度重测' if sampling_short
                             else '测量完成 · 霍尔按有效点拟合（有缺点）' if hall_missing
                             else '测量完成 · 霍尔局部拟合' if hall_partial
                             else '推力系数待校正' if job.task == 'elec_alignment' and (result.get('force_compensation') or {}).get('state') == 'pending'
                             else '测量完成 · 电角度需复核' if job.task == 'elec_alignment' and not result.get('quality_valid')
                             else '测量完成' if result.get('quality_valid') else '测量完成 · 数据需复核'))
            text=self.result_text(job.task,result)
            v['result'].set(text);v['progress']['value']=100;self.draw_result(job.task,result)
            self.notify(TASKS[job.task]+(
                '已完成，但霍尔位置表未生成' if hall_fit_failed
                else '数据不足，已保留原始记录，请降低速度重测' if sampling_short
                else '已完成，霍尔仅完成局部拟合' if hall_partial
                else '制表数据已保存，待核验位置表' if job.task == 'hall' and self.sequence.single_task == 'hall'
                else '已完成，结果已自动保存'))
        else:
            point_pause = getattr(job,'checkpoint_pause',False)
            v['status'].set('测点待复测 · 已保存断点' if point_pause else ('已停止' if job.state=='stopped' else '测量失败'))
            partial='\n'+job.result.get('summary','') if job.result and job.task=='thrust' else ''
            hint=('；排除故障并恢复工件零点后，可点击“从断点继续测量”'
                  if job.task=='hall' and job.state!='completed' else '')
            detail = job.error+partial+'\n已采集记录保存在本项文件夹，可在查明原因后重测'+hint
            if job.task == 'elec_alignment':
                detail = job.error if point_pause else job.error+'\n有效测点已保留。可点击本项的“继续”恢复断点。'
            if getattr(job, 'node_retests_exhausted', False):
                detail = job.error + '\n前几轮原始记录在工件目录的“重要数据汇总/历史”，最后一轮在本项文件夹。'
                if getattr(job, 'sequence_token', None) is None:
                    messagebox.showerror('实验 1 节点检查失败', detail, parent=self)
            v['result'].set(detail);self.notify(job.error)
        self.refresh_records()
        if job.task=='hall':
            self._refresh_compensated_vector_view()
            self._refresh_dynamic_speed_preview()
        self._sequence_job_finished(job)
        if job.state=='completed' and job.task=='hall' and getattr(job,'sequence_token',None) is None:
            hall_fit_failed=result.get('hall_fitted') is False
            hall_partial=result.get('hall_partial_fit') is True
            if hall_fit_failed or hall_partial:
                reason='；'.join(result.get('notes') or []) or result.get('summary') or '霍尔原始数据不足'
                force_note=('齿槽力和摩擦力数据已经保存，可以在“齿槽力与摩擦力”页查看。\n'
                            if result.get('force',{}).get('pairs') else '')
                chart_note=('霍尔位置标定数据不完整。\n'
                            if hall_fit_failed else
                            '已生成霍尔误差图和初步六参数，但该结果不能用于完整行程标定。\n')
                messagebox.showwarning(
                    '霍尔位置表未生成' if hall_fit_failed else '霍尔仅完成局部拟合',
                    reason+'\n\n'+force_note+chart_note+
                    '请按提示检查板端零点、磁栅读数与采样覆盖。',
                    parent=self)

    def result_text(self,task,result):
        if task == 'hall' and hasattr(self, '_manual_force_generation'):
            result = self._hall_result_for_display(result)
        text=result.get('summary','')
        if task == 'hall' and (result.get('force') or {}).get('alignment'):
            text += '\n'+force_alignment_caption(result['force'])
        elif task == 'hall' and result.get('force'):
            text += '\n当前显示按原始位置配对的齿槽力与摩擦力。'
        if task=='hall' and board.applicable(result):
            text=board.caption(result)
        if task=='hall' and result.get('position_lut'):
            table = result['position_lut']
            n_pts = len(table['offset_um'])
            if 'codes' in table:
                text += f"\n板端位置表 · 每 0.1 mm 一个节点，每点 1 字节 · {n_pts} 点 · 板端零角 {table['zero_rad']:.8g} rad"
            elif 'delta_um' in table:
                text += f"\n0.1 mm 差分位置表 · 首点 int16 + int8 差分 · {n_pts} 点（载荷 {n_pts + 1} B）· 板端零角 {table['zero_rad']:.8g} rad"
            else:
                text += f"\n0.1 mm 位置表 · {n_pts} 点 · 板端零角 {table['zero_rad']:.8g} rad"
        if task=='hall' and result.get('firmware_coefficients'):
            parameters=list(result['firmware_coefficients'].items())
            text+='\n工件坐标六参数：'+ '  '.join(f'{k}={x:.10g}' for k,x in parameters[:3])
            text+='\n'+'  '.join(f'{k}={x:.10g}' for k,x in parameters[3:])
            offset=result.get('parameter_reference',{}).get('raw_offset_mm')
            if offset is not None:text+=f'\n输入：原始板端位置 − {offset:.10g} mm；φ 使用原始霍尔角'
        if task == 'hall' and result.get('hall_adc'):
            adc = hall_adc_parameter_summary(result)
            text += ('\n图1 ADC参数：'
                     f"Sin直流分量={self._number_text(adc.get('sin_dc_counts'))}，Sin幅值={self._number_text(adc.get('sin_amplitude_counts'))}；"
                     f"Cos直流分量={self._number_text(adc.get('cos_dc_counts'))}，Cos幅值={self._number_text(adc.get('cos_amplitude_counts'))}")
        if task == 'phase_hall':
            nine = result.get('nine_point_fit') or {}
            for phase, label in (('A', 'A相→Hall Sin'), ('B', 'B相→Hall Cos')):
                points = (nine.get('tables') or {}).get(phase) or []
                if points:
                    values = '；'.join(f"{float(p.get('current_A')):.6g}A/{float(p.get('delta_counts')):.6g}count"
                                       for p in points)
                    text += f'\n九点法 {label}（电流/霍尔差值）：{values}'
        if result.get('notes'):text+='\n'+'；'.join(result['notes'])
        return text

    def _thrust_fit(self, levels):
        thrust_cfg = self.config_data['thrust_test']
        return fit_thrust(
            levels,
            min_points=int(thrust_cfg.get('kt_min_points', 3)),
            min_span_a=float(thrust_cfg.get('kt_min_span_a', 1.0)),
            min_r2=float(thrust_cfg.get('kt_min_r2', .90)))

    def draw_thrust_force_chart(self, positions):
        """Draw per-current force differences, retaining historical raw-force plots."""
        chart = self.views['thrust'].get('force_chart')
        if chart is None:
            return
        items = []
        for position in positions or []:
            levels = list(position.get('levels') or [])
            try:
                x_position = float(position.get('position_mm', position.get('target_mm')))
            except (TypeError, ValueError):
                x_position = float('inf')
            items.append((x_position, str(position.get('name') or '位置'), levels))
        items.sort(key=lambda item: item[0])
        colors = [BLUE, '#dc8532', '#219478', '#9455aa',
                  '#c05a8f', '#8a6d3b', '#007f7f', '#6b5b95']
        series = []
        for index, (_position, name, levels) in enumerate(items):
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
            color = colors[index % len(colors)]
            series.append(dict(name=name + '实测', color=color, points=measured))
            fit = self._thrust_fit(levels)
            if thrust_fit_available(fit) and len(measured) >= 2:
                x_values = sorted({point[0] for point in measured})
                if len(x_values) >= 2:
                    series.append(dict(
                        name=name + ('拟合' if fit.get('valid') else '拟合（需复核）'), color=color,
                        points=[(x_values[0], fit['kt_N_per_A'] * x_values[0] + fit['intercept_N']),
                                (x_values[-1], fit['kt_N_per_A'] * x_values[-1] + fit['intercept_N'])],
                        width=1, dash=(5, 3)))
        chart.set_series(series, xlabel='实测 Iq / A', ylabel=('推力差 F−F0 / N' if any(r.get('baseline_method')=='per_current' for _,_,ls in items for r in ls) else '力 / N'),
                         title='各位置力—Iq 实测曲线',
                         empty_text='等待有效力—Iq 测量点')

    def draw_thrust_curve(self, rows=None):
        """Draw both the Kt-versus-position curve and the original force plot."""
        chart = self.views['thrust']['chart']
        rows = list(self.live_points.get('thrust', []) if rows is None else rows)
        grouped = {}
        for row in rows:
            name = row.get('position_name') or row.get('name')
            if name:
                grouped.setdefault(name, []).append(row)
        points = []
        positions = []
        for name, levels in grouped.items():
            fit = self._thrust_fit(levels)
            try:
                position = float(next(row.get('position_mm') for row in reversed(levels)
                                      if row.get('position_mm') not in ('', None)))
            except (StopIteration, TypeError, ValueError):
                continue
            positions.append(dict(name=name, position_mm=position, target_mm=position,
                                  levels=levels))
            try:
                coefficient = float(fit.get('kt_N_per_A'))
            except (TypeError, ValueError):
                continue
            if math.isfinite(position) and math.isfinite(coefficient):
                points.append((position, coefficient, name, bool(fit.get('valid'))))
        points.sort(key=lambda row: row[0])
        all_points = [(x, y) for x, y, _name, valid in points]
        review_points = [(x, y) for x, y, _name, valid in points if not valid]
        series = []
        if all_points:
            series.append(dict(name='推力系数 Kt（全部位置）', color=BLUE, points=all_points))
        if review_points:
            series.append(dict(name='数据需复核', color='#dc8532', points=review_points,
                               style='scatter'))
        chart.set_series(series, xlabel='位置 / mm', ylabel='推力系数 Kt / N/A',
                         title='八位置推力系数曲线',
                         empty_text='等待每个位置至少 2 个不同的有效电流点')
        self.draw_thrust_force_chart(positions)

    def draw_result(self,task,result):
        if task == 'thrust_scan':
            from prod_vector_view import draw_thrust_scan_result
            draw_thrust_scan_result(self, result)
            return
        if task == 'elec_alignment':
            if result.get('calibration_schema') in VECTOR_SCHEMAS:
                from prod_vector_view import draw_vector_result
                draw_vector_result(self, result)
            else:
                self.draw_elec_alignment()
            return
        if task == 'phase_hall':
            self.draw_phase_hall()
            return
        chart=self.views[task]['chart'];series=[];xlabel='位置 / mm';ylabel='力 / N'
        if task=='hall':
            from prod_calibration import reference_hall_result
            from prod_position_lut import hall_error_plot_data
            from prod_report import _hall_segmented_curves, _board_position_curves
            result=self._hall_result_for_display(result)
            result=reference_hall_result(result)
            ylabel='误差 / mm'
            using_board=board.applicable(result)
            if using_board:
                s, _, measured=board.presentation(result)
                self._show_board(result)
            else:
                measured=False
                s, _ = hall_error_plot_data(result)
            fitted=s.get('fit_mask',[True]*len(s.get('direction',[])))
            recipe = self.session.recipe_for(task) if getattr(self, 'session', None) else None
            speed = hall_result_speed(result, recipe)
            corrected_label = '修正后（局部）' if result.get('hall_partial_fit') else '修正后'
            for d, label, before_color, after_color in (
                ('outbound', '去程', '#d97706', '#1d4ed8'),
                ('return', '回程', '#e11d48', '#0f766e'),
            ):
                if measured and 'group10_mm' in s:
                    curves = _board_position_curves(s, d)
                    for name, color, xs, errors in (curves if self.show_raw.get() else curves[1:]):
                        series.append(dict(name=label+name, color=color, dash=(6, 3) if d == 'return' else None,
                                           radius=0, preserve_order=True, points=list(zip(xs, errors))))
                    continue
                xs, before_err, after_err = _hall_segmented_curves(s, d, fitted)
                if not measured or self.show_raw.get():
                    raw_label = '补偿前·原始霍尔' if measured else ('原始' if using_board else '修正前')
                    series.append(dict(name=label + raw_label,
                        color=before_color, dash=(6,3), radius=0, preserve_order=True,points=list(zip(xs,before_err))))
                if measured or not using_board:
                    series.append(dict(name=label+('补偿后·板端反馈' if measured else corrected_label),
                        color=after_color, dash=None,radius=0,preserve_order=True,points=list(zip(xs,after_err))))
            if using_board:
                xlabel='磁栅位置 / mm'
        elif task=='force':
            from prod_force_alignment import display_force_segments
            from prod_force_speed_comparison import chart_pair_points
            segments = display_force_segments(result)
            color = speed_palette(hall_result_speed(result)).force
            for key,label,dash in [('cogging_force_N','齿槽力',None),('friction_force_N','摩擦力',(6, 3))]:
                series.append(dict(name=label,color=color,dash=dash,points=chart_pair_points(segments, key)))
        else:
            points = []
            review = []
            for p in result.get('positions', []):
                kt = p.get('kt', {})
                try:
                    position = float(p.get('position_mm', p.get('target_mm')))
                    coefficient = float(kt.get('kt_N_per_A'))
                except (TypeError, ValueError):
                    continue
                if not (math.isfinite(position) and math.isfinite(coefficient)):
                    continue
                points.append((position, coefficient))
                if not kt.get('valid'):review.append((position, coefficient))
            if points:
                series.append(dict(name='推力系数 Kt（全部位置）', color=BLUE, points=sorted(points)))
            if review:
                series.append(dict(name='数据需复核', color='#dc8532', points=sorted(review),
                                   style='scatter'))
            xlabel='位置 / mm'; ylabel='推力系数 Kt / N/A'
        chart.set_series(series,xlabel=xlabel,ylabel=ylabel,
                         title='八位置推力系数曲线' if task=='thrust' else ((('三路对比' if 'group10_mm' in s else '板端实测')+' · 全行程反馈误差' if measured else ('制表时原始位置误差' if using_board else '霍尔位置误差')) if task=='hall' else None))
        if task=='thrust':
            self.draw_thrust_force_chart(result.get('positions', []))
        if task=='hall':
            self.draw_hall_adc(result.get('hall_adc',{}), speed)
            self.update_hall_adc_parameters(result)
        if task=='hall' and self.views[task].get('force_chart'):
            self._draw_hall_force_result(result)

    def draw_live_hall(self,rows):
        view=self.views['hall']
        settings=self.job.recipe.get('settings',{}) if self.job is not None else {}
        speed = getattr(self, '_live_force_speed', None) or settings.get('dynamic_force_speed_mm_s', 1.)
        preview=live_preview(rows,position_tolerance_mm=float(settings.get('hall_arrival_mm',.05)), speed_mm_s=speed)
        view['chart'].set_series(preview['hall_series'],title='霍尔位置误差 · 实时预览',
            xlabel='位置 / mm',ylabel='误差 / mm',empty_text='等待首个有效霍尔测点')
        view['force_chart'].set_series(self._force_speed_live_series(preview['force_series']),title='齿槽力与摩擦力 · 实时预览 / 速度对比',
            xlabel='相对行程 / mm',ylabel='力 / N',empty_text='等待首个有效力测点')
        view['result'].set('正在采集 · '+preview['message']+'；完整往返后按原始位置计算，需要时再按按钮对齐')
        valid=[r for r in rows if 'hall_sin_raw_mean' in r and 'hall_cos_raw_mean' in r]
        self.draw_hall_adc(dict(position_mm=[float(r['magnetic_relative_mm']) for r in valid],
            direction=[r['direction'] for r in valid],sin_raw=[float(r['hall_sin_raw_mean']) for r in valid],
            cos_raw=[float(r['hall_cos_raw_mean']) for r in valid]), speed)

    def draw_hall_adc(self,adc,speed_mm_s=1.):
        chart=self.views['hall'].get('adc_chart')
        if chart is None:return
        series=[]
        palette=speed_palette(speed_mm_s)
        for direction,label,dash in [('outbound','去程',None),('return','回程',(6, 3))]:
            for key,channel,color in [('sin_raw','Sin',palette.sin),('cos_raw','Cos',palette.cos)]:
                series.append(dict(name=label+' '+channel,color=color,dash=dash,points=[(x,y)
                    for d,x,y in zip(adc.get('direction',[]),adc.get('position_mm',[]),adc.get(key,[])) if d==direction]))
        chart.set_series(series,xlabel='工件相对位置 / mm',ylabel='原始 ADC / counts',empty_text='尚无可核验的两路原始 ADC 数据')

    def update_hall_adc_parameters(self, result):
        variable = self.views.get('hall', {}).get('adc_parameters')
        if variable is None:
            return
        values = hall_adc_parameter_summary(result or {})
        variable.set(
            '图1重要参数（counts）：'
            f"Sin直流分量={self._number_text(values.get('sin_dc_counts'))}，"
            f"Sin幅值={self._number_text(values.get('sin_amplitude_counts'))}；"
            f"Cos直流分量={self._number_text(values.get('cos_dc_counts'))}，"
            f"Cos幅值={self._number_text(values.get('cos_amplitude_counts'))}。"
            '（直流=(最大+最小)/2，幅值=(最大−最小)/2）')

    @staticmethod
    def _number_text(value):
        try:
            return f'{float(value):.6g}'
        except (TypeError, ValueError):
            return '—'

    def clear_charts(self,view):
        if view is self.views.get('hall'):
            self._clear_board()
        chart=view['chart']
        if 'vector_table' in view:
            from prod_vector_view import configure_angle_view
            configure_angle_view(view)
            view['angle_chart'].clear()
            view['residual_chart'].set_series([], empty_text='尚无电角度拟合残差')
            view['chart'].set_series([], empty_text='等待往返测力数据')
            view['force_chart'].set_series([], empty_text='等待 B 扫参净推力')
            view['vector_formula'].set('')
        for key in ('vector_table', 'peak_table'):
            table = view.get(key)
            if table is not None:
                table.delete(*table.get_children())
        if hasattr(chart, 'clear'):
            chart.clear()
        else:
            chart.delete('all')
        if view.get('force_chart'):view['force_chart'].clear()
        if view.get('adc_chart'):view['adc_chart'].clear()
        if view.get('adc_parameters') is not None:
            view['adc_parameters'].set('图1重要参数：等待霍尔位置标定结果')
        if view.get('error_chart'):view['error_chart'].clear()
        if view.get('paired_chart'):view['paired_chart'].clear()
        if view.get('paired_summary') is not None:view['paired_summary'].set('等待同一轮往返数据')
        if 'pwm_current' in view:
            self._phase_plot_dirty = False
            view['pwm_current'].set_rows(())
        if view.get('phase_canvas') is not None and view.get('phase_canvas') is not chart:
            view['phase_canvas'].delete('all')

    def refresh_records(self):
        if not hasattr(self,'records'):return
        self._sync_workpiece_flash()
        self.records.delete(*self.records.get_children())
        names={'running':'测量中','completed':'已完成','stopped':'已停止','failed':'失败'}
        titles={**TASKS,**{k:v for k,v in LEGACY_TASKS.items() if self.session and k in self.session.data['measurements']}}
        for task,title in titles.items():
            r=self.session.data['measurements'].get(task,{}) if self.session else {}
            quality=quality_caption(task,r)
            self.records.insert('', 'end',values=(title,names.get(r.get('state'),'未测试'),quality))

    def _poll(self):
        """Run the UI event pump without allowing one bad live row to kill it."""
        try:
            self._poll_impl()
            self._poll_exception_reported = False
        except Exception as exc:
            # Tk stops invoking a callback after an uncaught exception.  That
            # leaves worker threads running while the page appears frozen,
            # exactly the failure mode seen during real electrical-angle
            # captures.  Keep the worker untouched, expose the error, and
            # schedule the next poll so its completion can still be handled.
            if not self._poll_exception_reported:
                self._poll_exception_reported = True
                message = '界面刷新异常，采集线程仍在运行：' + str(exc)
                try:
                    self.notice.set(message)
                    self.log(message)
                except Exception:
                    pass
            if not self.destroyed and not self.closing:
                self.after(100, self._poll)

    def _poll_impl(self):
        self._sequence_poll_ota()
        hall_preview_generation=None
        count=0
        while count<300:
            try:kind,value=self.events.get_nowait()
            except queue.Empty:break
            count+=1
            if kind == 'measurement_view':
                generation, kind, value = value
                if generation != self._measurement_view_generation:continue
            if kind=='log':self._log_line(value)
            elif kind=='saved_results':self._apply_saved_results(value)
            elif kind in ('sequence_read', 'report_export'):
                callback,result,error=value
                callback(result,error)
            elif kind=='background':
                callback,result,error=value
                # A callback exception must never kill the 100 ms UI poller;
                # otherwise a completed zero/motion worker leaves the page in
                # its last busy-looking status forever.
                self.lock(False)
                try:
                    callback(result,error)
                except Exception as exc:
                    self.lock(False)
                    message = '后台操作完成回调异常：' + str(exc)
                    try:
                        self.notify(message)
                    except Exception:
                        self.move_status.set(message)
            elif kind == 'position_datum':
                self.zero_flash_receipt = value
                self.sequence_elec_flash = None
                self.session.data.update(position_datum=value, zero_unification=value)
                self.session.data['measurements']['hall']['position_datum'] = value
                self.session.save()
                self._set_flash_verify('zero', 'done', '已在工件磁栅零点重新核对板端组 7')
            elif kind=='hall_node_retry':
                self._live_force_speed = value['speed']
                message = value['message']
                view = self.views['hall']
                self.live_points['hall'] = []
                self.clear_charts(view)
                view['result'].set(message)
                view['status'].set(message)
                view['progress']['value'] = 0
                self.notify(message)
            elif kind=='force_pass':
                self._live_force_speed=value['speed']
                self.live_points['hall']=[]
                self.clear_charts(self.views['hall'])
            elif kind=='progress':
                v=self.views[value['task']];v['status'].set(value['message'])
                if value['total']:v['progress']['value']=100*value['current']/value['total']
            elif kind == 'kb_curve':
                from prod_vector_view import accept_kb_curve
                self._kb_live_generation = self._measurement_view_generation
                accept_kb_curve(self.views['elec_alignment'], value)
            elif kind=='point':
                row = dict(value['row'])
                if value['task'] == 'thrust':
                    # Real RatedThrust rows call the measured current
                    # iq_measured_A and publish validity as two telemetry
                    # fields; simulation rows already use iq_A/valid.
                    row.setdefault('iq_A', row.get('iq_measured_A'))
                    row.setdefault('valid', bool(row.get('iq_reference_matches') is True
                                                 and row.get('can_samples', 0) >= 5
                                                 and row.get('force_N') not in ('', None)))
                rows=self.live_points.setdefault(value['task'],[]);rows.append(row)
                if value['task']=='hall':
                    hall_preview_generation=self._measurement_view_generation
                elif value['task']=='thrust_scan':
                    now = time.monotonic()
                    if now-self.vector_last_draw >= .5:
                        self.vector_last_draw = now
                        from prod_vector_view import draw_thrust_scan_live
                        from prod_vector_scan import THRUST_ANGLES
                        view = self.views['thrust_scan']
                        draw_thrust_scan_live(view['chart'], rows)
                        if row.get('scan_id'):
                            view['progress']['value'] = 100*(row['scan_id']-1)/(2*len(THRUST_ANGLES))
                elif value['task']=='elec_alignment':
                    if row.get('kind') == 'kb_scan':
                        self._kb_live_generation = None
                        from prod_vector_view import draw_kb_sweep_live
                        draw_kb_sweep_live(self, row)
                    else:
                        now = time.monotonic()
                        if now-self.vector_last_draw >= .5:
                            self.vector_last_draw = now
                            from prod_vector_view import draw_force
                            view = self.views['elec_alignment']
                            draw_force(view['chart'], rows)
                            view['progress']['value'] = 100*(row['scan_id']-1)/16
                elif value['task']=='thrust':
                    self.draw_thrust_curve(rows)
            elif kind=='phase_status':
                self.views['phase_hall']['status'].set(str(value))
            elif kind=='device_snapshot':
                # Kept for compatibility with snapshots queued by an older
                # worker; current snapshots update the cache directly so they
                # cannot wait behind hundreds of phase messages.
                self.device_snapshot_inflight = False
                samples, errors = value
                self.device_samples = samples or {}
                self.device_errors = errors or {}
            elif kind=='phase_point':
                # Feed simulated points through the same live-card path as
                # real PWC1/CAN telemetry so a UI walkthrough exposes moving
                # position, current and Hall values instead of stale 0/nan.
                if self.simulate:
                    try:
                        self.engine.position = float(value.get('position_mm', value.get('target_position_mm', 0.0)))
                        self.engine.phase_current_A = float(value.get('measured_A', 0.0))
                        self.engine.hall_adc_current = (float(value.get('hall_sin', 0.0)),
                                                        float(value.get('hall_cos', 0.0)))
                    except (TypeError, ValueError):
                        pass
                self.phase_rows.append(value)
                self._update_phase_progress()
                self._phase_plot_dirty = True
            elif kind=='phase_finished':
                try:
                    self._finish_phase_hall(value)
                except Exception as exc:
                    self.lock(False)
                    self.notify('电流霍尔任务完成处理异常：'+str(exc))
            elif kind=='alignment_status':
                self.views['elec_alignment']['status'].set(str(value))
            elif kind=='alignment_point':
                self.alignment_rows.append(value)
                view = self.views['elec_alignment']
                view['progress']['value'] = min(view['progress']['maximum'],
                                                view['progress']['value'] + 1)
                now = time.monotonic()
                if now - self.alignment_last_draw_at >= .10:
                    self.alignment_last_draw_at = now
                    self.draw_elec_alignment()
            elif kind=='alignment_finished':
                try:
                    self._finish_elec_alignment(value)
                except Exception as exc:
                    self.lock(False)
                    self.notify('电角度标定完成处理异常：'+str(exc))
            elif kind=='finished':
                try:
                    self._finish(value)
                except Exception as exc:
                    self.lock(False)
                    self.notify('测量完成处理异常：'+str(exc))
            elif kind=='move_finished':
                try:
                    self._finish_move(value)
                except Exception as exc:
                    self.lock(False)
                    message='自动定位完成处理异常：'+str(exc)
                    self.move_status.set(message)
                    self.notify(message)
        if getattr(self, '_kb_live_generation', None) is not None:
            view = self.views['elec_alignment']
            if (self._kb_live_generation == self._measurement_view_generation and self.job is not None
                    and self.job.task == 'elec_alignment' and not getattr(self.job, 'ui_finished', False)):
                from prod_vector_view import paint_kb_curve
                paint_kb_curve(view)
            else:
                self._kb_live_generation = None
                view.pop('kb_preview', None)
        # Coalesce incoming phase points; an empty poll still paints the last point
        # before the power-off interval between positions.
        if self._phase_plot_dirty and time.monotonic() - self.phase_last_draw_at >= .25:
            self.draw_phase_hall()
        # Keep raw capture immediate; limit Hall plotting to four redraws/sec.
        # A completion/new measurement in the same batch must keep its final charts.
        if hall_preview_generation is not None:
            self._hall_preview_pending = hall_preview_generation
        if (getattr(self,'_hall_preview_pending',None)==self._measurement_view_generation
                and self.job is not None and self.job.task=='hall'
                and not getattr(self.job,'ui_finished',False)):
            now=time.monotonic()
            if now-getattr(self,'_hall_preview_last_draw',-math.inf)>=.25:
                self.draw_live_hall(self.live_points.get('hall',[]))
                self._hall_preview_last_draw=now
                self._hall_preview_pending=None
        else:
            self._hall_preview_pending=None
        # If a worker finished while its completion event was delayed behind
        # a burst of point/status messages, recover from the worker object.
        # This makes completion/unlock/save deterministic even if a queue item
        # is lost during serial shutdown.
        finished_phase = self.phase_job
        if (finished_phase is not None and not finished_phase.is_alive()
                and not getattr(finished_phase, 'ui_finished', False)):
            if getattr(finished_phase, 'state', None) not in ('completed', 'failed', 'stopped'):
                finished_phase.state = 'failed'
                finished_phase.error = finished_phase.error or '电流—霍尔采集线程已退出，未收到正常完成状态'
            try:
                self._finish_phase_hall(finished_phase)
            except Exception as exc:
                self.lock(False)
                self.notify('电流—霍尔任务完成处理异常：' + str(exc))
        finished_alignment = self.alignment_job
        if (finished_alignment is not None and not finished_alignment.is_alive()
                and not getattr(finished_alignment, 'ui_finished', False)):
            # Completion belongs to the worker, not to the ordering of UI
            # telemetry/log messages.  A real CAN run can leave status events
            # queued while its final shutdown has already completed; waiting
            # for events.empty() made the page look frozen with the buttons
            # disabled even though the capture folder was complete.
            if getattr(finished_alignment, 'state', None) not in ('completed', 'failed', 'stopped'):
                finished_alignment.state = 'failed'
                finished_alignment.error = finished_alignment.error or '电角度标定线程已退出，未收到正常完成状态'
            try:
                self._finish_elec_alignment(finished_alignment)
            except Exception as exc:
                self.lock(False)
                self.notify('电角度标定完成处理异常：' + str(exc))
        finished_move = self.move_job
        if (finished_move is not None and not finished_move.is_alive()
                and finished_move.state in ('completed', 'failed', 'stopped')
                and not getattr(finished_move, 'ui_finished', False)):
            # Do not wait for the queue to become empty.  Completion is tied
            # to the worker object, and stale log/status items must not keep a
            # finished automatic-zero job looking active.
            try:
                self._finish_move(finished_move)
            except Exception as exc:
                self.lock(False)
                message='自动定位完成处理异常：'+str(exc)
                self.move_status.set(message)
                self.notify(message)
        active_move = self.move_job
        if (active_move is not None and active_move.is_alive() and self.busy
                and getattr(active_move, 'started_at', None) is not None
                and time.monotonic()-active_move.started_at > getattr(active_move, 'watchdog_s', 150.0)
                and not active_move.cancel.is_set()):
            self.move_status.set('定位反馈超时，正在安全停止；请检查台架通信与限位…')
            self.log('定位任务超过安全等待时间，已请求停止，不会自动重发运动命令')
            active_move.request_stop()
        if self.destroyed:return
        try:
            self._refresh_devices()
            if self.job is not None and self.job.task in ('elec_alignment','thrust_scan'):
                rows = self.live_points.get(self.job.task, ())
                if rows:
                    latest = rows[-1]
                    self.iq_caption.set('矢量电流 · A')
                    current = latest.get('current_A')
                    fresh = self.simulate or 0 <= time.monotonic()-latest.get('force_t', 0.) < .5
                    self.iq_value.set(f'{current:.3f}' if fresh and current is not None else '—')
                    if self.simulate:
                        self.position_value.set(f"{latest['position_mm']:+.3f}")
                        self.force_value.set(f"{latest['force_N']:+.3f}")
                        self.temperature_value.set(f"{latest['temperature_C']:+.1f}")
            self._sync_manual_force_controls()
        except Exception as exc:self.live.set('设备数据异常：'+str(exc)[:100])
        if self.closing and not self.busy and not (self.job and self.job.is_alive()) and not (self.phase_job and self.phase_job.is_alive()) and not (self.alignment_job and self.alignment_job.is_alive()) and not (self.move_job and self.move_job.is_alive()):
            self._background(self._disconnect,lambda value,error:self._closed(error))
        if not self.destroyed:self.after(100,self._poll)

    def _refresh_devices(self):
        self.position_value.set('—');self.force_value.set('—');self.iq_value.set('—');self.temperature_value.set('—')
        if hasattr(self, 'phase_live'):
            self.phase_live.set('实时 A/B 相电流与测点：等待设备回读…')
        self.hall_values.set('Sin — counts   ·   Cos — counts（无新鲜原始 ADC）')
        if self.simulate:
            connected=self.positioning.connected
            for role,var in self.bench_status_vars.items():var.set('已连接（模拟）' if connected else '未连接')
            self.can_status.set(f'已连接（模拟）· Motor {self.sim_motor_id}' if self.sim_can_connected else '未连接')
            if connected:
                if self.positioning.reference_mm is not None:
                    self.positioning.absolute_mm=self.positioning.reference_mm+self.engine.position*self.positioning.axis_sign
                absolute=self.positioning.absolute_mm
                relative=self.engine.position if self.positioning.reference_mm is not None else None
                text=(f'工件相对 {relative:+.4f} mm · 磁栅绝对 {absolute:.4f} mm'
                      if self.zero_ready and relative is not None
                      else f'磁栅绝对 {absolute:.4f} mm · 工件未设零')
                self.position_text.set(text);self.live.set('台架 '+text+' | 模拟模式')
                self.position_caption.set('相对位置 · mm' if self.zero_ready else '磁栅绝对 · mm')
                self.position_value.set(f'{relative:+.3f}' if self.zero_ready and relative is not None else f'{absolute:.3f}')
                self.scale_delta_trail.observe(
                    relative if self.zero_ready and relative is not None else absolute,
                    scope=('sim', self.zero_ready, self.positioning.reference_mm, self.positioning.axis_sign))
                self.force_value.set(f"{getattr(self.engine,'force_N',0.):+.3f}")
            else:
                self.scale_delta_trail.observe(None)
                self.position_text.set('台架未连接');self.live.set('台架未连接 | '+('电机 CAN 已连接（模拟）' if self.sim_can_connected else '电机 CAN 未连接'))
            self.iq_caption.set('Iq · A')
            self.iq_value.set(f"{getattr(self.engine,'iq_A',0.):+.3f}")
            if self.sim_can_connected:
                # Simulation has no CAN board, so keep a deterministic value
                # that makes the live-card path visible during walkthroughs.
                self.temperature_value.set('+25.0')
            if self.sim_can_connected and hasattr(self.engine,'hall_adc_current'):
                sin,cos=self.engine.hall_adc_current
                self.hall_values.set(f'模拟最近测点：Sin {sin:.2f} counts   ·   Cos {cos:.2f} counts')
            if hasattr(self, 'phase_live'):
                if connected:
                    current = getattr(self.engine, 'phase_current_A', 0.0)
                    adc = getattr(self.engine, 'hall_adc_current', None)
                    hall_text = f'{adc[0]:.1f}/{adc[1]:.1f} counts' if adc is not None else '等待当前测点'
                    relative_text = f'{self.engine.position:+.3f} mm' if self.zero_ready else '未设零'
                    self.phase_live.set(
                        f'实时台架：磁栅 {relative_text} · 测力 {getattr(self.engine, "force_N", 0.0):+.3f} N · '
                        f'步进 已连接（模拟） · PWM A/B {current:+.3f}/{current:+.3f} A · '
                        f'Hall Sin/Cos {hall_text}（模拟）')
                else:
                    self.phase_live.set('实时台架数据：三设备未连接')
            return
        # Never call the serial service synchronously from Tk's event loop.
        # snapshot() may wait for a reader lock; doing that here makes the whole
        # window appear frozen while the worker keeps measuring in the background.
        if self.bench.running and not self.device_snapshot_inflight:
            self.device_snapshot_inflight = True
            service = self.bench.service
            def read_snapshot():
                try:
                    samples, errors = service.snapshot()
                except Exception as exc:
                    samples, errors = {}, {'service': str(exc)}
                # Publish the latest cache directly.  Queuing this behind the
                # phase point/status stream makes the three device cards look
                # frozen even though the serial reader is healthy.
                self.device_samples = samples or {}
                self.device_errors = errors or {}
                self.device_snapshot_inflight = False
            threading.Thread(target=read_snapshot, daemon=True, name='device-snapshot').start()
        elif not self.bench.running:
            self.device_samples = {}; self.device_errors = {}; self.device_snapshot_inflight = False
        samples = self.device_samples
        errors = self.device_errors
        now=time.monotonic()
        for role,var in self.bench_status_vars.items():
            sample=samples.get(role)
            if not self.bench.running:text='未连接'
            elif role in errors:text='读取失败'
            elif sample is None or now-sample.t>1:text='数据过期 / 缺失'
            elif role=='stepper':
                if sample.alarm:
                    text=f'报警 {sample.alarm}'+(' · 急停警告' if int(sample.alarm)==1024 else '')
                else:text='已连接 · '+('停止' if sample.state==2 and abs(sample.speed_rps)<=.01 else '运动中')
            else:text='已连接 · 数据新鲜'
            var.set(text)
        self._refresh_driver_hint(samples,errors)
        if not self.can.running:can_text='未连接'+(' · '+self.can.error if self.can.error else '')
        elif self.can.age()>1:can_text=f'Motor {self.can.motor_id} · 遥测过期'
        else:can_text=f'Motor {self.can.motor_id} · 已连接 · {self.can.rx_count} 帧'
        self.can_status.set(can_text)
        packet=self.can.latest_sample()
        if self.can.running and packet is not None and self.can.age()<=1:
            temperature = packet.packet.get('mcu_temperature_c')
            if temperature is not None and math.isfinite(float(temperature)):
                self.temperature_value.set(f'{float(temperature):+.1f}')
        if self.can.running and packet is not None and self.can.age()<=1 and packet.packet.get('hall_valid'):
            self.hall_values.set(f"Motor {self.can.motor_id}：Sin {packet.packet['hall_sin_raw']} counts   ·   Cos {packet.packet['hall_cos_raw']} counts")
        parts=[];scale=samples.get('scale')
        if scale and 'scale' not in errors and now-scale.t<=1:
            absolute=scale.absolute_mm if scale.absolute_mm is not None else scale.value
            rel=f'工件相对 {scale.value:+.4f} mm' if self.zero_ready else '工件未设零'
            self.position_text.set((f'工件相对 {scale.value:+.4f} mm · 磁栅绝对 {absolute:.4f} mm'
                                   if self.zero_ready else f'磁栅绝对 {absolute:.4f} mm · 工件未设零'))
            parts.append(f'位置 {scale.value:+.3f} mm' if self.zero_ready else f'磁栅绝对 {absolute:.3f} mm')
            self.position_caption.set('相对位置 · mm' if self.zero_ready else '磁栅绝对 · mm')
            self.position_value.set(f'{scale.value:+.3f}' if self.zero_ready else f'{absolute:.3f}')
        else:self.position_text.set('磁栅尺未连接或读数过期')
        self._refresh_scale_delta(scale, errors, now)
        force=samples.get('force')
        if force and 'force' not in errors and now-force.t<=1:
            parts.append(f'力 {force.value:+.3f} N');self.force_value.set(f'{force.value:+.3f}')
        if self.phase_job:
            # The top card is always the normal CAN Iq measurement.  A/B phase
            # current is rendered only in the phase-Hall live area below.
            self.iq_caption.set('Iq · A')
            if self.can.running and self.can.age() <= 1:
                packet = self.can.latest_sample().packet
                iq_value = float(packet.get('iq_meas', 0.0)) * .001374
                self.iq_value.set(f'{iq_value:+.3f}')
                parts.append(f'Iq {iq_value:+.3f} A')
            else:
                self.iq_value.set('—')
        elif self.can.running and self.can.age()<=1:
            packet=self.can.latest_sample().packet
            parts.append(f"Iq {float(packet['iq_meas'])*.001374:+.3f} A")
            self.iq_value.set(f"{float(packet['iq_meas'])*.001374:+.3f}")
        self.live.set(' | '.join(parts) or '设备未连接')
        if hasattr(self, 'phase_live'):
            scale = samples.get('scale')
            force = samples.get('force')
            stepper = samples.get('stepper')
            position_text = '—'
            if scale and 'scale' not in errors and now-scale.t<=1:
                position_text = f'{scale.value:+.3f} mm' if self.zero_ready else f'{(scale.absolute_mm if scale.absolute_mm is not None else scale.value):.3f} mm（绝对）'
            force_text = f'{force.value:+.3f} N' if force and 'force' not in errors and now-force.t<=1 else '—'
            if stepper and 'stepper' not in errors and now-stepper.t<=1:
                step_text = '停止' if stepper.state == 2 and abs(stepper.speed_rps) <= .01 else '运动中'
            else:
                step_text = '未回读'
            hall_text = '—'
            packet = self.can.latest_sample()
            if self.can.running and packet is not None and self.can.age() <= 1 and packet.packet.get('hall_valid'):
                hall_text = f"{packet.packet['hall_sin_raw']}/{packet.packet['hall_cos_raw']} counts"
            if self.phase_job:
                receiver = getattr(self, 'phase_receiver', None)
                current_text = '等待 PWC1'
                sample = receiver.latest() if receiver is not None else None
                if sample is not None and time.monotonic() - sample.t <= 1:
                    current_text = f'{sample.ia_A:+.3f}/{sample.ib_A:+.3f} A'
                self.phase_live.set(f'实时台架：磁栅 {position_text} · 测力 {force_text} · 步进 {step_text} · PWM A/B {current_text} · Hall Sin/Cos {hall_text}')
            else:
                self.phase_live.set(f'实时台架：磁栅 {position_text} · 测力 {force_text} · 步进 {step_text} · Hall Sin/Cos {hall_text}')

    def _refresh_scale_delta(self, scale, errors, now):
        valid = (self.bench.running and scale is not None and 'scale' not in errors
                 and 0 <= now-scale.t <= 1. and getattr(scale, 'accepted', True)
                 and not getattr(scale, 'pending', False))
        if not valid:
            self.scale_delta_trail.observe(None)
            return
        absolute = scale.absolute_mm if scale.absolute_mm is not None else scale.value
        self.scale_delta_trail.observe(scale.value if self.zero_ready else absolute,
            scope=(id(self.bench.service), self.bench.connected_at, self.zero_ready,
                   scale.reference_mm, scale.coordinate_sign), sample_id=(scale.seq,scale.t))

    def _refresh_driver_hint(self,samples,errors):
        """1024 (0x400) is the drive's emergency-stop warning; name its trigger."""
        if not hasattr(self,'driver_hint'):
            return
        motor=samples.get('stepper')
        if not self.bench.running or motor is None or 'stepper' in errors:
            self.driver_hint.set('')
            return
        alarm=int(motor.alarm or 0)
        if alarm==1024:
            reason=str(getattr(self.bench.service,'last_stop_reason','') or '')
            origin=(f'本次由软件急停触发（{reason}）。' if reason
                    else '可能来自急停输入，或此前的软件急停尚未清除。')
            self.driver_hint.set('1024 (0x400) 是驱动器“急停警告”，不是电机本体故障。'+origin
                                 +'清除后先不要点动，观察 1–2 秒；若立刻复现，请检查急停回路与接线。')
        elif alarm:
            self.driver_hint.set(f'驱动器报警 {alarm} (0x{alarm:04X})；请先排查原因再清除，清除不等于故障已排除。')
        else:
            self.driver_hint.set('')

    def _closed(self,error):
        if error:messagebox.showwarning('关闭输出异常',error+'\n请人工确认功率电源及机构已停止。',parent=self)
        self.destroyed=True
        self.destroy()

    def close(self):
        self._sequence_cancel('窗口关闭，流程已停止；重新打开不会自动启动')
        self._sequence_revoke_ota()
        self.closing=True
        if self.move_job and self.move_job.is_alive():self.move_job.request_stop()
        if self.job and self.job.is_alive():self.job.request_stop()
        if self.phase_job and self.phase_job.is_alive():self.phase_job.request_stop()
        if self.alignment_job and self.alignment_job.is_alive():self.alignment_job.request_stop()
        self.notify('正在结束任务并关闭连接…')

    def notify(self,text):
        self.notice.set(text);self.log(text)

    def log(self,text):self.events.put(('log',str(text)))

    def _log_line(self,text):
        self.logtext.configure(state='normal');self.logtext.insert('end',time.strftime('[%H:%M:%S] ')+text+'\n')
        if int(self.logtext.index('end-1c').split('.')[0])>1000:self.logtext.delete('1.0','300.0')
        self.logtext.see('end');self.logtext.configure(state='disabled')

    def toggle_log(self):
        self.log_shown=not self.log_shown
        if self.log_shown:self.logtext.pack(fill='x',pady=4)
        else:self.logtext.pack_forget()

    def open_path(self,path):
        try:
            if not path.exists():raise ValueError('暂无记录，请先完成一次测量')
            os.startfile(str(path))
        except Exception as exc:self.notify(str(exc))

    def open_task(self,task):
        saved = self.saved_result_views.get(task)
        if saved:
            self.open_path(saved['folder'])
            return
        r=self.session.data['measurements'].get(task) if self.session else None
        if r:self.open_path(self.session.folder/r['folder'])
        else:self.notify('本工件尚未开始该项测量')

    def _show_report_file(self, path, *, anchor=''):
        session = self.session
        if (session is not None and session.layout == 2 and Path(path).parent == session.report_path().parent
                and Path(path).name in ('测试报告.html', '含实验1判定_测试报告.html')):
            try:
                from prod_report import refresh_local_flash_report
                self._sync_workpiece_flash()
                refresh_local_flash_report(path, session.folder, session.data)
            except (OSError, ValueError) as exc:
                self.notify('刷新工件报告回读状态失败。'+str(exc))
        if not anchor:
            self.open_path(path)
            return
        try:
            if not webbrowser.open(path.resolve().as_uri()+'#'+anchor):
                self.notify('请用浏览器打开报告 '+str(path))
        except OSError as exc:
            self.notify(str(exc))

    def _start_report_export(self, source, output, *, single=False, anchor=''):
        # Report rendering uses Matplotlib. Isolate it from acquisition workers and Tk's
        # plotting state, and keep all experiment controls available during an export.
        key = output if single else 'batch'
        if key in self._report_exports:
            self.notify('判定报告正在生成')
            return
        self._report_exports.add(key)
        if not single:
            self.force_export_button.configure(state='disabled')
        session, generation = self.session, self._measurement_view_generation
        interpreter = Path(sys.executable).with_name('python.exe')
        command = [str(interpreter if interpreter.is_file() else sys.executable), '-B', '-X', 'utf8',
                   str(Path(__file__).with_name('prod_force_report_export.py')), str(source), str(output)]
        if single:
            command.append('--single')
        if self.simulate:
            command.append('--simulate')

        def finished(path, error):
            self._report_exports.discard(key)
            if self.closing or self.destroyed:
                return
            if not single:
                self.force_export_button.configure(state='normal')
            if error:
                self.notify('判定报告导出失败。'+error)
                return
            self.notify('判定报告已保存到 '+str(path))
            if not single or (self.session is session and self._measurement_view_generation == generation):
                self._show_report_file(path, anchor=anchor)

        def render():
            try:
                process = subprocess.run(command, capture_output=True, text=True, encoding='utf-8', errors='replace',
                                         creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
                if process.returncode:
                    raise ValueError(process.stderr.strip() or '报告导出进程未完成')
                path = Path(process.stdout.strip())
                if not path.is_file():
                    raise ValueError('没有生成 HTML 报告')
                result = (finished, path, '')
            except (OSError, ValueError) as exc:
                result = (finished, None, str(exc))
            self.events.put(('report_export', result))

        self.notify('正在从保存的测量记录生成判定报告…')
        threading.Thread(target=render, daemon=True).start()

    def export_force_reports(self):
        folder = filedialog.askdirectory(title='选择工件目录或包含多个工件的目录',
                                         initialdir=str(self.results_root), parent=self)
        if folder:
            self._start_report_export(Path(folder), self.results_root/EXPORT_DIR)

    def _force_report_record(self):
        if self.session is None or self.closing or self.destroyed:
            return None
        from prod_continue import _core
        from prod_report import hall_report_run_token
        session = self.session
        view = self.saved_result_views.get('hall')
        try:
            core = _core(self.recipe())
            if core[0] != session.data['serial'] or session.data.get('simulated') is not self.simulate:
                return None
            if view and view.get('archived'):
                if _core(view['recipe']) == core and view.get('state') == 'completed' and view.get('result'):
                    return view
                return None
            records = session.data['measurements']
            task = 'hall'
            if session.layout == 1 and not ((records.get(task) or {}).get('result') or {}).get('force'):
                task = 'force'
            record = records.get(task) or {}
            if record.get('state') != 'completed' or _core(session.recipe_for(task)) != core:
                return None
            if view and task == 'hall' and (Path(view['folder']).resolve() != (session.folder/record['folder']).resolve()
                    or (view.get('record') and hall_report_run_token(view['record']) != hall_report_run_token(record))):
                return None
            return record
        except (KeyError, TypeError, ValueError, OSError, AttributeError):
            return None

    def open_force_acceptance_report(self):
        record = self._force_report_record()
        if not record:
            self.notify('完成实验 1 后可查看本轮力学判定')
            return
        if record.get('archived'):
            try:
                report = write_archived_force_report(self.session.folder, record, self.simulate)
                self._show_report_file(report, anchor=REPORT_ANCHOR)
            except (OSError, ValueError, KeyError, TypeError) as exc:
                self.notify('归档判定报告生成失败。'+str(exc))
            return
        self.open_report(force_section=True)

    def open_report(self, *, force_section=False, anchor=''):
        if not self.session:
            self.notify('当前工件尚无测试报告')
            return
        report = self.session.report_path()
        source = self.session.folder/'工件记录.json'
        if force_section:
            anchor = REPORT_ANCHOR
        if not source.is_file() and not force_section:
            self._show_report_file(report, anchor=anchor)
            return
        # Open the current viewer while retaining the original historical report.
        if current_report(report, source):
            self._show_report_file(report, anchor=anchor)
            return
        upgraded = report.with_name('含实验1判定_测试报告.html')
        if current_report(upgraded, source):
            self._show_report_file(upgraded, anchor=anchor)
            return
        self._start_report_export(self.session.folder, upgraded, single=True, anchor=anchor)


def main(argv=None):
    import argparse
    parser=argparse.ArgumentParser(description='生产测试上位机')
    parser.add_argument('--模拟',action='store_true',dest='simulate')
    parser.add_argument('--界面自检',action='store_true',dest='check')
    args=parser.parse_args(argv)
    app=ProductionApp(simulate=args.simulate or args.check)
    if args.check:
        app.update_idletasks()
        for key in app.pages:app.show_page(key);app.update_idletasks()
        app.destroy();return 0
    app.mainloop();return 0
