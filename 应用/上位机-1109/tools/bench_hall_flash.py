"""Independent Hall offset/amplitude Flash controls, sharing the bench CAN receiver."""
import csv
from datetime import datetime
import math
from pathlib import Path
import struct
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

EXTREMA_ID, PARAM_ID = 0x20C, 0x20E
HALL_GROUP = 6
STATUS = {1:'报文或参数非法',2:'Flash擦写或读回校验失败',3:'Flash原始节点ID非法，未执行擦写'}

def validate_params(values):
    values=tuple(values)
    if len(values)!=4 or not all(math.isfinite(v) for v in values):raise ValueError('四个参数必须是有限数值')
    if not all(0<=v<=4095 for v in values[:2]):raise ValueError('直流分量范围为0～4095 ADC counts')
    if not all(1<=v<=4095 for v in values[2:]):raise ValueError('幅值范围为1～4095 ADC counts')
    return values

def params_from_extrema(values):
    smin,smax,cmin,cmax=values
    if not (0<=smin<smax<=4095 and 0<=cmin<cmax<=4095):raise ValueError('极值无效或没有覆盖完整霍尔周期')
    return validate_params(((smin+smax)/2,(cmin+cmax)/2,(smax-smin)/2,(cmax-cmin)/2))

def param_request(node,values=None):
    if not isinstance(node,int) or not 0<=node<=127:raise ValueError('节点范围0～127，不支持广播')
    header = bytes((node,1,int(values is not None),HALL_GROUP,0,0,0,0))
    if values is None:return header
    return (header+struct.pack('<4f',*validate_params(values))).ljust(48,b'\0')

def parse_params(reply,node,op):
    if len(reply)!=48 or reply[:4]!=bytes((node,2,op,HALL_GROUP)):raise ValueError('参数应答节点、操作、组号或长度错误')
    if reply[4]:raise RuntimeError(STATUS.get(reply[4],f'未知设备状态{reply[4]}'))
    if reply[5]!=4 or reply[7]!=1 or reply[6] not in (0,1):raise ValueError('不支持的参数数量、格式或来源')
    return validate_params(struct.unpack_from('<4f',reply,8)),reply[6]

def extrema_from_csv(path,node):
    pairs=(('hall_sin_raw','hall_cos_raw'),('sin_raw','cos_raw'),('霍尔Sin','霍尔Cos'))
    extrema=[4095.,0.,4095.,0.];count=0
    with Path(path).open(encoding='utf-8-sig',newline='') as f:
        reader=csv.DictReader(f)
        fields=reader.fieldnames or []
        keys=next((pair for pair in pairs if all(k in fields for k in pair)),None)
        if keys is None:raise ValueError('请选择原始霍尔CSV（hall_scale_samples.csv、raw_hall.csv或手推记录），不使用逐点均值计算极值')
        for line,row in enumerate(reader,2):
            raw=[row.get(k,'') for k in keys]
            if not any(raw):continue
            if row.get('motor_id','').strip() and int(row['motor_id'])!=node:raise ValueError(f'第{line}行节点与当前节点{node}不符')
            try:s,c=map(float,raw)
            except ValueError:raise ValueError(f'第{line}行霍尔原码不是有效数值')
            if not all(math.isfinite(x) and 0<=x<=4095 for x in (s,c)):raise ValueError(f'第{line}行原码超出0～4095')
            extrema=[min(extrema[0],s),max(extrema[1],s),min(extrema[2],c),max(extrema[3],c)];count+=1
    values=params_from_extrema(extrema)
    return tuple(extrema),values,count

class ReplyBroker:
    """One outstanding exchange; existing CAN RX delivers replies through note()."""
    def __init__(self):
        self.serial=threading.Lock();self.condition=threading.Condition();self.pending=None
    def note(self,arb,payload):
        with self.condition:
            p=self.pending
            if p and arb==p['arb'] and p['match'](bytes(payload)):
                p['reply']=bytes(payload);self.condition.notify_all()
    def exchange(self,send,arb,payload,match,timeout=2.):
        with self.serial:
            p=dict(arb=arb,match=match,reply=None)
            with self.condition:self.pending=p
            try:
                send(arb,payload)  # Exactly one transmission, including writes.
                end=time.monotonic()+timeout
                with self.condition:
                    while p['reply'] is None:
                        left=end-time.monotonic()
                        if left<=0:raise TimeoutError('未收到0x20C/0x20E应答，请确认已烧录统一测试固件（0x20E 组6）。若刚执行保存，结果未知，请先读取参数核对，不自动重发。')
                        self.condition.wait(left)
                    return p['reply']
            finally:
                with self.condition:self.pending=None

def request_params(broker,send,node,values=None,timeout=2.):
    op=0 if values is None else 1
    reply=broker.exchange(send,PARAM_ID,param_request(node,values),lambda r:len(r)==48 and r[:4]==bytes((node,2,op,HALL_GROUP)),timeout)
    result,source=parse_params(reply,node,op)
    if values is not None and (source!=1 or struct.pack('<4f',*result)!=struct.pack('<4f',*values)):
        raise RuntimeError('保存应答与下发值或Flash来源不符；请读取核对，未重发')
    return result,source

def save_and_verify(broker,send,node,values,timeout=2.):
    values=validate_params(values)
    request_params(broker,send,node,timeout=timeout)  # Read support before any write.
    request_params(broker,send,node,values,timeout)
    actual,source=request_params(broker,send,node,timeout=timeout)
    if source!=1 or struct.pack('<4f',*actual)!=struct.pack('<4f',*values):
        raise RuntimeError('保存后的生效参数查询不一致；结果未确认，未重发')
    return actual,source

class HallFlashPanel:
    def _build_hall_flash(self,parent):
        self.hall_flash_broker=ReplyBroker()
        self.hall_flash_values=[tk.StringVar(value='') for _ in range(4)]
        self.hall_flash_current_values=[tk.StringVar(value='—') for _ in range(4)]
        self.hall_flash_current_info=tk.StringVar(value='尚未读取板端参数，请点击“刷新当前参数”')
        self.hall_flash_status=tk.StringVar(value='先完成全行程采集，再读取极值或从原始CSV计算；计算不会写入Flash')
        self.hall_flash_source=tk.StringVar(value='参数来源：尚未读取或计算')
        self.last_hall_capture_folder=None
        box=ttk.LabelFrame(parent,text='独立功能：霍尔直流分量 / 幅值保存到Flash',padding=7)
        box.pack(fill='x',pady=8);self.hall_flash_box=box
        current=ttk.LabelFrame(box,text='板端当前生效参数（ADC counts）',padding=5)
        current.pack(fill='x',pady=(0,7))
        for i,label in enumerate(('Sin直流分量','Cos直流分量','Sin幅值（半峰峰值）','Cos幅值（半峰峰值）')):
            ttk.Label(current,text=label).grid(row=i//2,column=(i%2)*2,sticky='w',padx=3,pady=3)
            ttk.Entry(current,textvariable=self.hall_flash_current_values[i],width=15,state='readonly').grid(row=i//2,column=(i%2)*2+1,padx=3,pady=3)
        self.hall_flash_read_button=ttk.Button(current,text='刷新当前参数',command=lambda:self._hall_flash_action('read'))
        self.hall_flash_read_button.grid(row=2,column=0,sticky='w',padx=3,pady=4)
        ttk.Label(current,textvariable=self.hall_flash_current_info,wraplength=560).grid(row=3,column=0,columnspan=4,sticky='w',padx=3)
        ttk.Label(box,text='待保存参数（可编辑）：').pack(anchor='w',pady=(0,3))
        row=ttk.Frame(box);row.pack(fill='x')
        self.hall_flash_extrema_button=ttk.Button(row,text='读取板端极值并计算',command=lambda:self._hall_flash_action('extrema'))
        self.hall_flash_extrema_button.pack(side='left',padx=2)
        ttk.Button(row,text='从最近霍尔记录计算',command=self._hall_flash_from_latest).pack(side='left',padx=2)
        ttk.Button(row,text='选择原始CSV计算',command=self._hall_flash_pick_csv).pack(side='left',padx=2)
        grid=ttk.Frame(box);grid.pack(fill='x',pady=6)
        for i,label in enumerate(('Sin直流分量','Cos直流分量','Sin幅值（半峰峰值）','Cos幅值（半峰峰值）')):
            ttk.Label(grid,text=label).grid(row=i//2,column=(i%2)*2,sticky='w',padx=3,pady=3)
            ttk.Entry(grid,textvariable=self.hall_flash_values[i],width=15).grid(row=i//2,column=(i%2)*2+1,padx=3,pady=3)
        row=ttk.Frame(box);row.pack(fill='x')
        self.hall_flash_save_button=ttk.Button(row,text='下发保存到Flash并校验',command=lambda:self._hall_flash_action('save'))
        self.hall_flash_save_button.pack(side='left',padx=6)
        ttk.Label(box,textvariable=self.hall_flash_source,wraplength=560).pack(anchor='w',pady=3)
        ttk.Label(box,textvariable=self.hall_flash_status,wraplength=560,foreground='#16496a').pack(anchor='w',pady=3)
        ttk.Label(box,text='''直流=(最大+最小)/2，幅值=(最大−最小)/2，单位ADC counts。
板端极值为本次上电累计，读取不清零；本轮记录计算仅使用所选CSV。
使用当前CAN节点；保存前停止采集并确认功率级物理断电。保存后立即生效，下次上电从Flash加载。''',wraplength=560,foreground='#666').pack(anchor='w')
    def _hall_flash_idle(self):
        if self._busy() or self._other_busy() or self.saved_controls:raise RuntimeError('请先停止台架运动、PWM及采集，再操作霍尔Flash参数')
    def _hall_flash_fill(self,values):
        for var,v in zip(self.hall_flash_values,values):var.set(f'{v:.9g}')
    def _hall_flash_clear_current(self,reason):
        for var in self.hall_flash_current_values:var.set('—')
        self.hall_flash_current_info.set(reason)
    def _hall_flash_show_current(self,value):
        for var,v in zip(self.hall_flash_current_values,value['values']):var.set(f'{v:.9g}')
        self.hall_flash_current_info.set(f"节点{value['node']} · 来源：{value['source']} · 读取时间 {datetime.now():%Y-%m-%d %H:%M:%S}")
    def _hall_flash_from_latest(self):
        folder=Path(self.last_hall_capture_folder) if self.last_hall_capture_folder else None
        if folder:
            path=next((folder/n for n in ('hall_scale_samples.csv','raw_hall.csv') if (folder/n).is_file()),None)
            if path:self._hall_flash_load_csv(path);return
        self._hall_flash_pick_csv()
    def _hall_flash_pick_csv(self):
        try:self._hall_flash_idle()
        except Exception as exc:messagebox.showerror('霍尔Flash参数',str(exc));return
        path=filedialog.askopenfilename(title='选择全行程原始霍尔CSV',initialdir=self.cfg['output'].get(),filetypes=[('CSV','*.csv')])
        if path:self._hall_flash_load_csv(path)
    def _hall_flash_load_csv(self,path):
        try:
            self._hall_flash_idle();node=self._parse_motor_id()
            if node==0:raise ValueError('请选择具体CAN节点，不能使用广播0')
        except Exception as exc:messagebox.showerror('霍尔Flash参数',str(exc));return
        def operation():
            extrema,values,count=extrema_from_csv(path,node)
            self.events.put(('hall_flash_result',dict(action='csv',node=node,values=values,source=f'{Path(path).name}，{count}帧',extrema=extrema)))
        self._background(operation)
    def _hall_flash_action(self,action):
        try:
            self._hall_flash_idle();self._can_check();client=self._client();node=client.motor_id
            if node==0:raise ValueError('请选择具体CAN节点，不能使用广播0')
            values=validate_params(tuple(float(v.get()) for v in self.hall_flash_values)) if action=='save' else None
            if action=='save' and not self.physical_power_off.get():raise RuntimeError('保存前请确认上方“已物理断开功率电源”')
            self.var_monitor.set(True);self._ensure_can_io_running()
        except Exception as exc:messagebox.showerror('霍尔Flash参数',str(exc));return
        if action in ('read','save'):
            self._hall_flash_clear_current('正在读取板端参数…' if action=='read' else '正在保存并读取校验…')
        self.hall_flash_status.set('正在保存并校验…' if action=='save' else '正在读取…')
        def operation():
            try:
                if action=='extrema':
                    reply=self.hall_flash_broker.exchange(client._send,EXTREMA_ID,bytes((node,1,0,0,0,0,0,0)),lambda r:len(r)==12 and r[:2]==bytes((node,2)))
                    if reply[2]!=1:raise RuntimeError('板端尚无有效霍尔采样')
                    extrema=struct.unpack_from('<4H',reply,4)
                    values2=params_from_extrema(extrema);source='板端本次上电累计极值；未保存'
                else:
                    values2,origin=(save_and_verify(self.hall_flash_broker,client._send,node,values) if action=='save' else request_params(self.hall_flash_broker,client._send,node))
                    source='Flash' if origin else '固件默认参数';extrema=None
                self.events.put(('hall_flash_result',dict(action=action,node=node,values=values2,source=source,extrema=extrema)))
            except Exception as exc:
                self.events.put(('hall_flash_error',dict(action=action,node=node,error=str(exc))))
        self._background(operation)
    def _hall_flash_event(self,kind,value):
        if kind=='hall_flash_error':
            if isinstance(value,dict):
                if value['node']!=self._parse_motor_id():return
                if value['action'] in ('read','save'):
                    self._hall_flash_clear_current('本次读取或保存未确认，请重新刷新当前参数')
                value=value['error']
            self.hall_flash_status.set(value);self._log_bench('霍尔Flash参数：'+value);return
        if value['node']!=self._parse_motor_id():return
        if value['action'] in ('read','save'):self._hall_flash_show_current(value)
        if value['action']!='read':
            self._hall_flash_fill(value['values'])
            self.hall_flash_source.set(f"节点{value['node']} · 来源：{value['source']}")
        text='已保存；固件Flash读回通过，主机再次查询一致，当前已生效' if value['action']=='save' else '已读取当前生效参数' if value['action']=='read' else '已计算并填入，尚未发送或保存'
        if value['extrema']:text+=f"；Sin min/max={value['extrema'][0]:g}/{value['extrema'][1]:g}，Cos={value['extrema'][2]:g}/{value['extrema'][3]:g}"
        self.hall_flash_status.set(text);self._log_bench('霍尔Flash参数：'+text)
    def _hall_flash_node_changed(self):
        if hasattr(self,'hall_flash_source'):
            for var in self.hall_flash_values:var.set('')
            self._hall_flash_clear_current('节点已改变，请刷新当前参数')
            self.hall_flash_source.set('节点已改变，请重新读取或计算参数')
            self.hall_flash_status.set('尚未下发参数')
