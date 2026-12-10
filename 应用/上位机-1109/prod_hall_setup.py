"""Full-stroke raw ADC collection and explicit board Flash preparation."""
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox

from prod_calibration import WeakHallSignalError, check_medium_hall_amplitudes
from prod_report import save_json
from prod_motion_origin import WORKPIECE_ZERO_TOLERANCE_MM, within_zero_tolerance


def validate_params(values, motor_size=None):
    from bench_hall_flash import validate_params as validate
    values = validate(values)
    check_medium_hall_amplitudes(values[2:], motor_size)
    return values


def params_from_extrema(values, motor_size=None):
    from bench_hall_flash import params_from_extrema as calculate
    smin, smax, cmin, cmax = values
    if 0 <= smin <= smax <= 4095 and 0 <= cmin <= cmax <= 4095:
        check_medium_hall_amplitudes(((smax-smin)/2, (cmax-cmin)/2), motor_size)
    return calculate((smin, smax, cmin, cmax))


class HallAdcPreflightError(ValueError):
    """A full-stroke capture cannot use the current telemetry source."""


def check_stroke_adc_packet(packet):
    """Validate raw ADC availability only; current is checked after driver-off."""
    if not isinstance(packet, dict):
        raise HallAdcPreflightError('尚未收到有效电机遥测，完整行程未启动；请检查 CAN 连接')
    fmt = packet.get('telemetry_format') or '未知格式'
    if fmt != 'TLM3':
        raise HallAdcPreflightError(
            f'当前遥测为 {fmt}，完整行程霍尔 ADC 采集需要统一测试固件（TLM3）。\n'
            '已有当前工件的 1 mm/s 测力基线时，可在电角度节点点击“继续”。\n'
            '请先点击“自动设置零点”，程序会自动检查并准备统一测试固件；设零完成后再走完整行程。'
            '若烧录后仍提示此错误，请核对当前 Motor ID、CAN 连接和烧录记录。')
    values = (packet.get('hall_sin_raw'), packet.get('hall_cos_raw'))
    if not all(isinstance(value, (int, float)) and not isinstance(value, bool)
               and math.isfinite(value) and 0 <= value <= 4095 for value in values):
        raise HallAdcPreflightError(
            f'TLM3 原始霍尔 ADC 无效：Sin={values[0]}、Cos={values[1]}；'
            '完整行程未启动，请检查板端原始 ADC 反馈')
    return values


def check_stroke_adc_source(can, node=None):
    """Read the existing CAN cache without sending any hardware command."""
    can.check()
    if node is not None and can.motor_id != node:
        raise HallAdcPreflightError('CAN 节点与当前工件不一致，完整行程未启动')
    sample = can.latest_sample()
    if sample is None:
        raise HallAdcPreflightError('尚未收到有效电机遥测，完整行程未启动；请检查 CAN 连接')
    age = time.monotonic() - sample.t
    if not math.isfinite(age) or not 0 <= age <= 1.:
        raise HallAdcPreflightError('电机遥测已过期，完整行程未启动；请等待新鲜 CAN 数据')
    check_stroke_adc_packet(sample.packet)
    return sample


class StrokeAdcCapture:
    def __init__(self, folder, scope, node, simulated=False):
        self.folder=Path(folder);self.scope=scope;self.node=node;self.simulated=simulated
        self.started=time.monotonic();self.lock=threading.Lock()
        self.rows=[];self.error='';self.closed=False;self.armed=False

    def arm(self):
        # Begin the extrema window only after CAN output-off verification.
        with self.lock:
            if not self.armed:
                self.started=time.monotonic();self.armed=True

    def fail(self, message):
        with self.lock:
            if not self.error:self.error=str(message)

    def note(self, sample):
        with self.lock:
            if self.closed or self.error or not self.armed or sample.t<self.started:return
            try:
                s,c=check_stroke_adc_packet(dict(telemetry_format=sample.telemetry_format,
                    hall_sin_raw=sample.sin_raw,hall_cos_raw=sample.cos_raw))
                if not self.simulated:
                    currents=[getattr(sample,k,None) for k in ('iq_meas','iq_ref','ia_counts','ib_counts')]
                    if not all(x is not None and math.isfinite(x) and abs(x)<=36.4 for x in currents):
                        raise ValueError('全行程 ADC 采集期间电流未归零，不能用于无电流霍尔参数')
                if self.rows and sample.seq!=self.rows[-1]['seq']+1:
                    raise ValueError('全行程霍尔帧不连续，本轮参数不用于下发')
                if len(self.rows)>=300000:raise ValueError('全行程 ADC 记录达到上限')
                self.rows.append(dict(motor_id=self.node,seq=sample.seq,t=sample.t,host_s=sample.host_s,
                                     sin_raw=s,cos_raw=c,raw_hex=sample.raw_hex))
            except Exception as exc:self.error=str(exc)

    def check_live(self):
        if self.simulated:return
        with self.lock:
            if self.error:raise RuntimeError(self.error)
            if not self.armed:return
            last=self.rows[-1]['t'] if self.rows else self.started
            if time.monotonic()-last>2.:raise RuntimeError('全行程霍尔反馈超时，停止本轮采集')

    def finish(self, completed):
        with self.lock:
            self.closed=True;rows=list(self.rows);error=self.error
        self.folder.mkdir(parents=True,exist_ok=False)
        with (self.folder/'raw_hall.csv').open('w',encoding='utf-8-sig',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=['motor_id','seq','t','host_s','sin_raw','cos_raw','raw_hex'])
            writer.writeheader();writer.writerows(rows)
        result=dict(completed=completed,simulated=self.simulated,node=self.node,scope=list(self.scope),
                    samples=len(rows),error=error,method='raw ADC extrema: DC=(max+min)/2; amplitude=(max-min)/2')
        try:
            if error:raise ValueError(error)
            if not completed:raise ValueError('完整往返未完成，本轮 ADC 仅保留，不用于下发')
            if len(rows)<10:raise ValueError('全行程有效 ADC 帧不足 10 帧')
            if not self.simulated and (time.monotonic()-rows[-1]['t']>1. or
                    rows[0]['t']-self.started>2. or
                    any(b['t']-a['t']>1. for a,b in zip(rows,rows[1:]))):
                raise ValueError('全行程 ADC 存在过期反馈或采集中断')
            extrema=[min(r['sin_raw'] for r in rows),max(r['sin_raw'] for r in rows),
                     min(r['cos_raw'] for r in rows),max(r['cos_raw'] for r in rows)]
            result['extrema'] = extrema
            result['values'] = list(params_from_extrema(extrema, self.scope[1]))
        except WeakHallSignalError as exc:
            result.update(completed=False, error_code='weak_hall_signal', error=str(exc))
        except Exception as exc:
            result.update(completed=False,error=str(exc))
        save_json(self.folder/'ADC计算结果.json',result)
        return result


def load_stroke_parameters(results_root, identity, simulated):
    """Prefer a measured stroke, then a matching experiment's board Flash readback."""
    from prod_report import SUMMARY_DIR, category_names
    from prod_recipes import PROFILES, safe_name

    serial, profile, node, travel = identity
    records = Path(results_root)/'台架定位'
    for folder in sorted(records.glob('全行程ADC_*'), reverse=True):
        try:
            record = json.loads((folder/'ADC计算结果.json').read_text(encoding='utf-8-sig'))
            if (not isinstance(record, dict) or record.get('simulated') is not simulated
                    or not isinstance(record.get('scope'), list)
                    or tuple(record['scope'][:4]) != identity or type(record.get('node')) is not int
                    or record['node'] != identity[2] or type(record['scope'][2]) is not int
                    or type(record['scope'][3]) not in (int, float)
                    or type(record.get('samples')) is not int or record['samples'] < 10):
                continue
            if record.get('error_code') == 'weak_hall_signal':
                # A newer full stroke observed the fault. Do not revive an older calibration.
                params_from_extrema(record['extrema'], profile)
                continue
            if record.get('completed') is not True or record.get('error'):
                continue
            extrema, values = record['extrema'], record['values']
            if not all(isinstance(group, list) and len(group) == 4 and
                       all(type(n) in (int, float) for n in group) for group in (extrema, values)):
                continue
            if tuple(values) != params_from_extrema(extrema):
                continue
            check_medium_hall_amplitudes(values[2:], profile)
            return dict(record, folder=str(folder))
        except WeakHallSignalError:
            raise
        except (OSError, ValueError, KeyError, TypeError, OverflowError):
            continue

    if profile not in PROFILES or node not in PROFILES[profile]['motor_ids']:
        return None
    workpiece = Path(results_root)/(('模拟_' if simulated else '') + safe_name(serial))
    categories = category_names('hall')
    history = workpiece/SUMMARY_DIR/'历史'
    archives = [p for name in categories for p in history.glob(name+'_*')]
    for folder in [*(workpiece/name for name in categories),
                   *sorted(archives, key=lambda p: p.name.partition('_')[2], reverse=True)]:
        try:
            setup = json.loads((folder/'测试配置.json').read_text(encoding='utf-8-sig'))
            state = json.loads((folder/'运行状态.json').read_text(encoding='utf-8-sig'))
            if (any(item['task'] != 'hall' or item['simulated'] is not simulated
                    for item in (setup, state)) or state['state'] != 'completed' or state.get('error')):
                continue
            recipe = setup['recipe']
            if ((recipe['serial'], recipe['profile'], recipe['motor_id'], recipe['end_mm']) != identity
                    or recipe['start_mm'] != 0 or type(recipe['motor_id']) is not int):
                continue
            capture = json.loads((folder/'原始数据'/'config.json').read_text(encoding='utf-8-sig'))
            config = capture['config']
            if (capture['simulated'] is not simulated or config['hall_parameters_source'] != 'Flash'
                    or type(config['can_motor_id']) is not int or config['can_motor_id'] != node
                    or config['small_firmware'] is not (profile == 'small')
                    or config['start_mm'] != 0 or config['end_mm'] != travel):
                continue
            values = config['hall_parameters']
            if not isinstance(values, list) or not all(type(v) in (int, float) for v in values):
                continue
            return dict(values=list(validate_params(values, profile)), folder=str(folder), scope=list(identity),
                        node=node, completed=True, simulated=simulated, record_source='flash_readback')
        except WeakHallSignalError:
            raise
        except (OSError, KeyError, ValueError, TypeError, OverflowError):
            continue
    return None


def align_workpiece_zero_after_adc(engine, job, proof, check):
    """Re-establish the original workpiece frame after an off-origin ADC save."""
    from bench_travel import stable_scale

    if within_zero_tolerance(proof.get('adc_rebase_at_mm', 0.)):
        return proof
    if job.resume:
        raise ValueError('霍尔 ADC 参数已变更，原断点的坐标不再匹配，请重新开始本项')
    job.status('正在按原工件磁栅零点核对板端零角')
    service = engine.bench.service
    job.check()
    check()
    stopped = stable_scale(service).value
    if not within_zero_tolerance(stopped):
        engine._move(job, 0., label='霍尔零角同步定位', check_can=check)
        job.check()
        check()
        stopped = stable_scale(service).value
    if not within_zero_tolerance(stopped):
        raise ValueError(f'自动回工件零点后磁栅仍为 {stopped:+.4f} mm，超出零角采集容差 ±{WORKPIECE_ZERO_TOLERANCE_MM:.3f} mm')
    updated = engine.can.recalculate_position_zero(tolerance=WORKPIECE_ZERO_TOLERANCE_MM,
                                                   limit_A=job.recipe['settings']['current_zero_limit_A'])
    final = stable_scale(service).value
    if not within_zero_tolerance(final) or not within_zero_tolerance(final - stopped):
        raise ValueError(f'零角采集期间磁栅由 {stopped:+.4f} 变为 {final:+.4f} mm，请停稳后重试')
    updated = dict(updated, reference_mm=engine.bench.reference_mm, axis_sign=engine.bench.axis_sign,
                   timestamp=time.strftime('%Y-%m-%d %H:%M:%S'), simulated=False)
    engine.bench.position_datum = updated
    job.emit('position_datum', updated)
    return updated


class HallSetupPanel:
    def _build_hall_setup(self, parent):
        self.hall_setup_capture=None;self.hall_setup_pending=None
        self.hall_setup_cancel=threading.Event()
        self.hall_setup_values=[tk.StringVar(value='—') for _ in range(4)]
        self.hall_setup_current=tk.StringVar(value='板端参数尚未读取')
        self.hall_setup_status=tk.StringVar(value='点击“走一个完整行程”：同步采集原始 ADC，往返完成后自动计算。')
        # Historical name: consent for software shutdown/current checks,
        # not an assertion that the single supply was physically disconnected.
        self.hall_setup_power_off=tk.BooleanVar(value=False)
        self.hall_flash_success=tk.StringVar(value='')
        self.hall_setup_panel = parent
        self.hall_setup_save_button = self._editable(ttk.Button(parent, text='下发并校验', width=8,
            padding=(1, 2), command=self._confirm_hall_setup_flash))
        self.hall_setup_save_button.grid(row=0, column=1, sticky='e')
        grid = ttk.Frame(parent)
        grid.grid(row=1, column=0, columnspan=2, sticky='ew', pady=(2, 1))
        for col, label in enumerate(('直流分量', '幅值（半峰峰值）'), 1):
            grid.columnconfigure(col, weight=1, uniform='hall')
            ttk.Label(grid, text=label, font=('Microsoft YaHei UI', 8)).grid(row=0, column=col)
        self.hall_setup_entries = []
        for row, channel in enumerate(('Sin', 'Cos'), 1):
            ttk.Label(grid, text=channel, font=('Microsoft YaHei UI', 8)).grid(row=row, column=0, sticky='w')
        for i, variable in enumerate(self.hall_setup_values):
            entry = ttk.Entry(grid, textvariable=variable, state='readonly', width=5, font=('Microsoft YaHei UI', 9))
            entry.grid(row=i%2+1, column=i//2+1, sticky='ew', padx=(2, 0), pady=1)
            self.hall_setup_entries.append(entry)

    def _show_hall_flash_readback(self, values):
        from struct import pack
        pending = self.hall_setup_pending
        tag = '【模拟】' if self.simulate else ''
        if not pending:
            for variable, value in zip(self.hall_setup_values, values):
                variable.set(f'{value:.9g}')
        try:
            check_medium_hall_amplitudes(values[2:], self._profile_key())
        except WeakHallSignalError as exc:
            self.hall_flash_success.set('')
            self._set_flash_verify('hall', 'failed', exc.summary)
            return
        if not pending:
            self._set_flash_verify('hall', 'done', tag+'板端 Flash 回读值')
        elif pack('<4f', *pending['values']) == pack('<4f', *values):
            self._set_flash_verify('hall', 'done', tag+'四参数 Flash 回读一致')
        else:
            self._set_flash_verify('hall', 'pending', tag+'上表待下发，与 Flash 回读值不同')

    def _confirm_hall_setup_flash(self):
        """A restored set can be sent directly by this explicit save action."""
        if self.busy or self.closing:return
        if getattr(self, 'sequence_flash_query', False):
            pending = self.hall_setup_pending
            if pending is not None:
                self.after(100, lambda: self._confirm_hall_setup_flash()
                           if self.hall_setup_pending is pending else None)
            return
        try:
            if not self.motor_connected():raise ValueError('请先连接被测电机 CAN')
            scope=self._hall_setup_scope()
            pending=self.hall_setup_pending
            if not pending or pending['scope']!=scope or pending['simulated']!=self.simulate:
                raise ValueError('请先恢复当前电机的已测参数，或走一个完整行程采集 ADC')
            self._check_hall_setup_motor(scope[2])
            values=validate_params(pending['values'], scope[1])
        except Exception as exc:self.notify(str(exc));return
        details='\n'.join(f'{name}：{value:.9g}' for name,value in zip(
            ('Sin直流分量','Cos直流分量','Sin幅值（半峰峰值）','Cos幅值（半峰峰值）'),values))
        if not pending.get('restored') and not messagebox.askyesno('保存霍尔参数到Flash',
                f'工件 {scope[0]} · Motor {scope[2]}\n{details}\n单位：ADC counts\n\n'
                '保持现有电源和 CAN 接通。程序将关闭驱动并核验零电流，随后下发以上参数并回读校验。\n是否继续？',
                parent=self,default=messagebox.NO):
            self.notify('已取消霍尔参数下发');return
        try:
            if self.hall_setup_pending is not pending or self._hall_setup_scope()!=scope:
                raise ValueError('确认期间工件、节点或采集参数已改变，请核对后重新下发')
        except Exception as exc:self.notify(str(exc));return
        self.hall_setup_power_off.set(True)
        try:self._hall_setup_flash(True)
        finally:self.hall_setup_power_off.set(False)

    def _hall_setup_scope(self):
        reference=self.positioning.reference_mm if self.simulate else self.bench.reference_mm
        return (self.serial.get().strip(),self._profile_key(),int(self.motor.get()),float(self.travel.get()),
                reference,('simulation' if self.simulate else id(self.can.client)))

    def _check_hall_setup_motor(self, node):
        if self.simulate:
            if not self.sim_can_connected or self.sim_motor_id != node:
                raise ValueError('模拟 CAN 节点与当前工件不一致')
        else:
            if self.can.motor_id != node or self.can.channel != self.channel.get().strip():
                raise ValueError('CAN 节点或通道与当前选择不一致，请重新连接电机')
            self.can.check()

    def _clear_hall_setup_values(self):
        self.hall_setup_pending = None
        self.hall_setup_power_off.set(False)
        for var in self.hall_setup_values:
            var.set('—')
        self.hall_setup_current.set('板端参数尚未读取')
        self.hall_setup_status.set('请恢复当前电机的已测参数，或走一个完整行程采集 ADC')

    def _restore_recorded_hall_setup(self):
        # The archive identifies the measured motor. A write always uses the live scope.
        self._clear_hall_flash_success()
        self._clear_hall_setup_values()
        try:
            scope = self._hall_setup_scope()
            if self.motor_connected():
                self._check_hall_setup_motor(scope[2])
            record = load_stroke_parameters(self.results_root, scope[:4], self.simulate)
        except WeakHallSignalError as exc:
            self.hall_setup_status.set(str(exc))
            self._set_flash_verify('hall', 'failed', exc.summary)
            return '。' + str(exc)
        except (ValueError, TypeError, OSError, RuntimeError, StopIteration):
            return ''
        if record is None:
            return ''
        self.hall_setup_pending = dict(record, capture_scope=record['scope'], scope=scope, restored=True)
        for var, value in zip(self.hall_setup_values, record['values']):
            var.set(f'{value:.9g}')
        message = '已载入该电机已测的霍尔参数'
        self.hall_setup_status.set(message)
        return '；' + message

    def _clear_hall_flash_success(self):
        self.hall_flash_success.set('')
        if hasattr(self, 'flash_verify_labels') and 'hall' in self.flash_verify_labels:
            self._set_flash_verify('hall', 'pending', '待回读核对')
        if hasattr(self, 'sequence_flash'):
            self.sequence_generation += 1
            self.sequence_flash = None
            self.sequence_flash_due = 0.

    def _begin_hall_stroke(self):
        scope=self._hall_setup_scope()
        if not self.simulate:
            check_stroke_adc_source(self.can,scope[2])
        # A rejected preflight must not discard the last capture or its Flash
        # status, nor turn a valid workpiece origin into a movement failure.
        self._clear_hall_flash_success()
        self.hall_setup_pending=None;self.hall_setup_power_off.set(False)
        for var in self.hall_setup_values:var.set('—')
        folder=self.results_root/'台架定位'/('全行程ADC_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
        capture=StrokeAdcCapture(folder,scope,scope[2],self.simulate)
        self.hall_setup_capture=capture
        if not self.simulate:
            with self.can.lock:self.can.hall_adc_capture=capture
        self.hall_setup_status.set('完整往返同步采集原始霍尔 ADC 中…')

    def _end_hall_stroke(self, completed):
        capture=getattr(self,'hall_setup_capture',None)
        if capture is None:return
        self.hall_setup_capture=None
        if not self.simulate:
            with self.can.lock:
                if self.can.hall_adc_capture is capture:self.can.hall_adc_capture=None
        if capture.scope!=self._hall_setup_scope():capture.fail('工件、节点或连接已改变，本轮结果失效')
        if completed and capture.simulated:
            capture.arm()
            from types import SimpleNamespace as NS
            from bench_hall_position import source_profile
            p=source_profile(capture.node,capture.scope[1]=='small')
            # Explicitly simulated raw ADC, never eligible for a real CAN write.
            for i in range(241):
                phi=2*math.pi*(i if i<=120 else 240-i)/120
                capture.note(NS(t=time.monotonic(),host_s=time.time(),seq=i+1,telemetry_format='TLM3',
                    sin_raw=round(p.sin_offset+p.sin_amplitude*math.sin(phi)),
                    cos_raw=round(p.cos_offset+p.cos_amplitude*math.cos(phi)),raw_hex=''))
        try:result=capture.finish(completed)
        except Exception as exc:
            self.hall_setup_pending=None
            self.hall_setup_status.set('ADC 记录保存失败：'+str(exc))
            self.notify(self.hall_setup_status.get())
            return self.hall_setup_status.get()
        if result['completed']:
            self.hall_setup_pending=dict(result,folder=str(capture.folder),scope=capture.scope)
            for var,value in zip(self.hall_setup_values,result['values']):var.set(f'{value:.9g}')
            self.hall_setup_status.set(f"已采集 {result['samples']} 帧并计算；尚未下发 Flash。")
        else:
            self.hall_setup_pending=None
            self.hall_setup_status.set('ADC 准备未完成：'+result['error'])
            if result.get('error_code') == 'weak_hall_signal':
                self._set_flash_verify('hall', 'failed', result['error'])
        self.log(self.hall_setup_status.get())
        if not result['completed']:
            return self.hall_setup_status.get()

    def _hall_setup_flash(self, save):
        if self.busy or self.closing:return
        if save:self._clear_hall_flash_success()
        try:
            if not self.motor_connected():raise ValueError('请先连接被测电机 CAN')
            scope=self._hall_setup_scope();node=scope[2]
            self._check_hall_setup_motor(node)
            pending=self.hall_setup_pending
            if save:
                if not pending or pending['scope']!=scope or pending['simulated']!=self.simulate:
                    raise ValueError('请先恢复当前电机的已测参数，或走一个完整行程采集 ADC')
                if not self.hall_setup_power_off.get():raise ValueError('保存前请确认允许程序关闭驱动并校验电流')
                values=validate_params(pending['values'], scope[1])
            else:values=None
            self.hall_setup_cancel.clear()
        except WeakHallSignalError as exc:
            self.hall_setup_status.set(str(exc))
            self._set_flash_verify('hall', 'failed', exc.summary)
            self.notify(str(exc))
            return
        except Exception as exc:self.notify(str(exc));return
        self.hall_setup_status.set('正在下发并回读校验…' if save else '正在读取板端生效参数…')
        if save and hasattr(self, 'flash_verify_labels'):
            self._set_flash_verify('hall', 'active', '正在下发并回读校验')
        self.notify(self.hall_setup_status.get())
        rebase_started = False
        def action():
            nonlocal rebase_started
            if self.simulate:
                from bench_hall_position import source_profile
                key=(scope[1],node)
                cache=getattr(self.engine,'hall_parameters',{})
                if save:cache[key]=values;self.engine.hall_parameters=cache
                p=source_profile(node,scope[1]=='small')
                actual=cache.get(key,(p.sin_offset,p.cos_offset,p.sin_amplitude,p.cos_amplitude))
                source=int(key in cache)
            else:
                if save:
                    from bench_stepper import wait_stopped
                    from bench_travel import stable_scale
                    if not self.bench.running:raise ValueError('请先连接台架并确认停止')
                    self.bench.service.stop_motion().result(2);wait_stopped(self.bench.service)
                    self.can.disable_for_ota()
                    origin = getattr(self.bench, 'position_datum', None)
                    if isinstance(origin, dict):
                        from struct import pack
                        previous, _ = self.can.read_hall_parameters()
                        if pack('<4f', *previous) != pack('<4f', *values):
                            before = stable_scale(self.bench.service).value
                            rebase_started = True
                            self.bench.position_datum = None
                    actual,source=self.can.save_hall_parameters(values,cancel=self.hall_setup_cancel)
                    if rebase_started:
                        stopped = stable_scale(self.bench.service).value
                        if not within_zero_tolerance(stopped - before):
                            raise ValueError('保存 ADC 参数期间磁栅位置发生变化，请重新设零')
                        proof = self.can.recalculate_position_zero(tolerance=WORKPIECE_ZERO_TOLERANCE_MM)
                        final = stable_scale(self.bench.service).value
                        if not within_zero_tolerance(final - stopped):
                            raise ValueError('重算霍尔零角期间磁栅位置发生变化，请重新设零')
                        self.bench.position_datum = dict(proof, reference_mm=self.bench.reference_mm,
                            axis_sign=self.bench.axis_sign, adc_rebase_at_mm=final, simulated=False,
                            timestamp=time.strftime('%Y-%m-%d %H:%M:%S'))
                else:actual,source=self.can.read_hall_parameters()
            if save:
                save_json(Path(pending['folder'])/'Flash校验结果.json',dict(values=actual,source=source,
                    node=node,simulated=self.simulate,verified=True,host_s=time.time()))
            return actual,source
        def done(value,error):
            self.hall_setup_power_off.set(False)
            if rebase_started and scope == self._hall_setup_scope():
                proof = self.bench.position_datum
                aligned = bool(proof and within_zero_tolerance(proof['adc_rebase_at_mm']))
                self.zero_flash_receipt = proof if aligned else None
                if hasattr(self, '_set_flash_verify'):
                    self._set_flash_verify('zero', 'done' if aligned else 'pending',
                        'ADC 改参后已同步工件零点' if aligned else '待在工件磁栅零点同步板端零角')
                if self.session:
                    self.session.data['position_datum'] = proof
                    if aligned:
                        self.session.data['zero_unification'] = proof
                    else:
                        self.session.data.pop('zero_unification', None)
                    self.session.save()
                if self.bench.position_datum is None:
                    self._set_zero_status('ADC 参数变更后需在工件起点重新设零', ready=False)
            if error:
                if save and scope == self._hall_setup_scope() and hasattr(self, 'flash_verify_labels'):
                    self._set_flash_verify('hall', 'failed', str(error))
                self.hall_setup_current.set('本次参数操作未确认，请检查连接后重试')
                self.hall_setup_status.set(error);self.notify(error);return
            if scope!=self._hall_setup_scope():
                self.hall_setup_status.set('操作后工件或连接改变，请核对当前工件后重试')
                self.notify(self.hall_setup_status.get());return
            actual,source=value
            if source and hasattr(self, 'flash_verify_labels'):
                self._show_hall_flash_readback(actual)
            text=' / '.join(f'{x:.9g}' for x in actual)
            self.hall_setup_current.set(('【模拟】' if self.simulate else '')+
                f'板端 Sin直流 / Cos直流 / Sin幅值 / Cos幅值：{text}；来源：'+('Flash' if source else '固件默认'))
            if rebase_started:
                status = '霍尔参数已保存并回读一致，板端霍尔零角已按当前停稳位置重算。'
                if not aligned:
                    status += '下次霍尔位置采集前将返回原工件零点并同步板端零角。'
            else:
                status = '已保存并再次查询一致；后续位置查表采用板端回读值。' if save else '已读取当前生效参数。'
            self.hall_setup_status.set(status)
            if save:
                self.hall_flash_success.set('【模拟】霍尔参数保存及校验成功\n未写入实际 Flash' if self.simulate
                                            else '霍尔参数已保存到 Flash\n回读校验成功')
            self.notify(self.hall_setup_status.get())
        self._background(action,done)
