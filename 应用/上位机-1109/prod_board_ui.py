"""板端复测与位置表界面。复测独立存档，复用既有运动许可、采集与停止路径。"""
from datetime import datetime
import copy
import tkinter as tk
from tkinter import ttk, messagebox

import prod_board_position as board
import prod_cos_lut as cos
from prod_chart import Chart


class BoardPositionPanel:
    def _build_position_controls(self, notebook, page):
        self.position_tabs, self.position_page = notebook, page
        self.board_caption = tk.StringVar(value='待制表 · 位置误差以复测时板端反馈减同步磁栅位置计算')
        ttk.Label(page, textvariable=self.board_caption, font=('Microsoft YaHei UI',11,'bold'),
                  wraplength=950).pack(anchor='w',pady=(4,2))
        row=ttk.Frame(page)
        row.pack(fill='x',pady=(0,4))
        for text,command in [('下发位置表并回读', self.save_workpiece_lut),
                             ('全行程复测',self.start_board_only),('回读核对',self.verify_board_flash)]:
            self._editable(ttk.Button(row,text=text,command=command)).pack(side='left',padx=(0,5))
        self.show_raw = tk.BooleanVar(value=True)
        ttk.Checkbutton(row,text='叠加同帧原始误差',variable=self.show_raw,
                        command=self._redraw_board).pack(side='left')
        self.position_details = tk.StringVar()
        ttk.Label(page,textvariable=self.position_details,wraplength=960).pack(anchor='w')
        self.cos_page=cos_page=ttk.Frame(notebook)
        self.cos_status=tk.StringVar(value='中电机完成实验 1 后自动生成 31 点位置 COS 表')
        ttk.Label(cos_page,textvariable=self.cos_status,wraplength=970).pack(anchor='w',pady=5)
        body=ttk.Frame(cos_page)
        body.pack(fill='both',expand=True)
        self.cos_chart=Chart(body,xlabel='位置 / mm',ylabel='COS / counts',height=230)
        self.cos_chart.pack(side='left',expand=True,fill='both')
        table=ttk.Frame(body)
        table.pack(side='right',fill='y')
        self.cos_grid=grid=ttk.Treeview(table,columns=('n','x','v','r'),show='headings',height=8)
        for i,label,width in [('n','点',40), ('x','位置 mm',76), ('v','制表',82), ('r','板端回读',90)]:
            grid.column(i,width=width,anchor='center',stretch=False)
            grid.heading(i,text=label)
        bar=ttk.Scrollbar(table,orient='vertical',command=grid.yview)
        grid.configure(yscrollcommand=bar.set)
        bar.pack(side='right',fill='y')
        grid.pack(side='right',fill='y')
        grid.tag_configure('bad',foreground='#be123c')
        notebook.select(page)
        self._sync_cos_visibility()
        self.profile.trace_add('write', self._sync_cos_visibility)

    def _sync_cos_visibility(self, *_):
        # Motor 2 is shared by small and medium units. Never select COS by node ID.
        medium = self._profile_key() == 'medium'
        self._sequence_check('hall', 3, False)
        if medium:
            if str(self.cos_page) not in self.position_tabs.tabs():
                self.position_tabs.add(self.cos_page, text='位置 COS 表 · 组 13')
            self.cos_flash_section.grid()
            self._set_flash_verify('cos', 'pending', '待下发')
        else:
            if str(self.cos_page) in self.position_tabs.tabs():
                if self.position_tabs.select() == str(self.cos_page):
                    self.position_tabs.select(self.position_page)
                self.position_tabs.forget(self.cos_page)
            self.cos_flash_section.grid_remove()
            self.flash_verify_state.pop('cos', None)

    def _redraw_board(self):
        if getattr(self,'board_display',None):
            self.draw_result('hall',self.board_display)

    def _clear_board(self):
        if not hasattr(self,'board_caption'):
            return
        self.board_display=None
        self.board_caption.set('待制表或复测 · 板端实际位置与磁栅同步比较')
        self.position_details.set('')
        self.cos_status.set('中电机完成实验 1 后自动生成 31 点位置 COS 表')
        self.cos_chart.clear()
        self.cos_grid.delete(*self.cos_grid.get_children())

    def _show_board(self,result):
        self._clear_board()
        self.board_display=result
        self.board_caption.set(board.caption(result))
        v=board.measurement(result)
        if v:
            self.position_details.set(board.comparison_details(v))
        elif result.get('position_lut'):
            self.position_details.set('组 10 共 %d 点。复测前仅显示原始误差。'%result['position_lut']['count'])
        if self._profile_key() != 'medium' or not board.is_medium(result):
            return
        tab=result.get('position_cos_lut')
        if not tab:
            self.cos_status.set(result.get('cos_error') or '待生成组 13')
            return
        proof=result.get('cos_readback') or {}
        self._show_cos(tab,proof)

    def _show_cos(self,tab,proof):
        if self._profile_key() != 'medium':
            return
        values=tab['values']
        read=proof.get('values') or []
        expected_bytes=cos.WIRE.pack(*values)
        actual_bytes=cos.WIRE.pack(*read) if len(read)==31 else b''
        self.cos_grid.delete(*self.cos_grid.get_children())
        for i,value in enumerate(values):
            same=expected_bytes[4*i:4*i+4] == actual_bytes[4*i:4*i+4]
            self.cos_grid.insert('', 'end',values=(i,f'{-14-i/10:.1f}',f'{value:.2f}',
                f'{read[i]:.2f}' if i < len(read) else '—'),tags=() if not read or same else ('bad',))
        series=[dict(name='COS 表',color='#0369a1',points=[(-14-i/10,x) for i,x in enumerate(values)])]
        if read:
            series.append(dict(name='回读',color='#087962',style='scatter',points=[(-14-i/10,x) for i,x in enumerate(read)]))
        self.cos_chart.set_series(series)
        status = '待回读' if not proof else ('回读一致' if cos.matches(tab,proof) else '无表或回读不一致')
        self.cos_status.set(('【模拟】' if tab.get('simulated') else '')+
            f"31 点 · 124 字节 · CRC32 0x{tab['crc32']:08X} · {status}\n"+'　'.join(tab['warnings']))

    def _board_record(self):
        from prod_continue import _core
        recipe=self.recipe()
        session=self.session
        rec = session.data['measurements'].get('hall') if session else None
        if (not rec or rec.get('state')!='completed' or not rec.get('started')
                or _core(session.recipe_for('hall')) != _core(recipe)
                or session.simulate != self.simulate or not rec['result'].get('position_lut')
                or not rec['result'].get('hall_fitted')):
            raise ValueError('请先完成当前工件的组 10 位置制表')
        if recipe['profile']=='medium' and (rec['result'].get('cos_error')
                or not rec['result'].get('position_cos_lut') or not board.is_medium(rec['result'],recipe)):
            raise ValueError('请先完成当前中电机的组 13 COS 制表')
        if not self.workpiece_ready.get() or self.fault_latched or not self.bench_connected() or not self.zero_ready:
            raise ValueError('请确认装夹、解除停止状态，连接台架并恢复制表时的工件零点')
        return session, recipe, rec

    def _remember_cos(self,receipt):
        if cos.KEY not in receipt or self._profile_key() != 'medium':
            return
        rec=self.session.data['measurements']['hall']
        read=receipt[cos.KEY]
        if rec['started']==read['source_started']:
            if getattr(getattr(self, 'sequence', None), 'single_task', None) not in ('elec_alignment','thrust_scan'):
                rec['result']['cos_readback']=read
            self._show_cos(rec['result']['position_cos_lut'],read)

    def save_workpiece_lut(self):
        from prod_report import save_json
        from prod_stage_flash import verify_stage,save_observations
        if self.busy or self.closing or self.sequence.active:
            return
        try:
            session,recipe,record=self._board_record()
            if not self.motor_connected() or (not self.simulate and self.can.motor_id!=recipe['motor_id']):
                raise ValueError('请连接当前工件对应的 CAN 节点')
            if not self.simulate and not record['result'].get('hall_quality_valid'):
                raise ValueError('标定数据未通过制表检查')
            folder=session.folder/record['folder']
            flash=self.engine.__dict__.setdefault('simulated_flash',{}) if self.simulate else None
            client=None if self.simulate else self.can.client
        except (ValueError,KeyError,TypeError) as exc:
            self.notify(str(exc))
            return
        progress={}
        def action():
            if flash is None:
                from bench_stepper import wait_stopped
                wait_stopped(self.bench.service)
                if self.can.client is not client:
                    raise ValueError('CAN 连接已变化')
            return verify_stage('phase_hall',session,recipe,can=self.can,simulated_flash=flash,
                                zero_receipt=self.zero_flash_receipt,progress=progress)
        def done(receipt,error):
            if self.session is not session or recipe!=self.recipe():
                return
            if error:
                save_observations(session,{k:p or ('✗ 未通过',str(error)) for k,p in progress.items()})
                self._sync_workpiece_flash()
                session.write_html()
                messagebox.showerror('位置表核对失败',str(error),parent=self)
                return
            save_observations(session,progress)
            if cos.KEY in receipt:
                save_json(folder/cos.PROOF, receipt[cos.KEY])
            self._remember_cos(receipt)
            save_json(folder/'位置补偿表写板回读.json',receipt['position_lut_group10'])
            self._sync_workpiece_flash()
            session.save()
            status = (('【模拟】' if self.simulate else '') +
                      ('组 10、13' if cos.KEY in receipt else '组 10')+' 回读一致 · 可单独启动全行程复测')
            self.board_caption.set(board.caption(record['result'], status=status))
        self._background(action,done)

    def start_board_only(self):
        """单独复测复用实验 1 的固件许可和运动保护，不启动制表和后续实验。"""
        if self.busy or self.closing or self.sequence.active:
            return
        try:
            session,recipe,rec=self._board_record()
            if self.simulate:
                raise ValueError('模拟模式不能进行板端实际精度复测')
            if self.alignment_flow.round_folder is not None:
                raise ValueError('请先结束当前电角度轮次')
            if not messagebox.askokcancel('全行程复测',
                    f"工件 {recipe['serial']} · 节点 {recipe['motor_id']} · 0 至 {recipe['end_mm']:g} mm 往返一次。\n"
                    '请确认位置表已回读，工件和磁栅零点保持不变。将按原流程检查统一测试固件（缺少有效凭据时会自动烧录），完成后允许台架运动。\n'
                    '请确认机构可运动。保留首次标定和其他实验的数据。',parent=self,default=messagebox.CANCEL):
                return
            if self.session is not session or self.recipe()!=recipe or self.busy or self.closing:
                return
            self._sequence_prepare_test_firmware()
            self._authorize_measurement()
            self.sequence_generation+=1
            self.sequence_elec_flash=None
            self.sequence_elec_flash_started=False
            self.sequence_bench_connect_started=False
            self.sequence_motor_connect_started=False
            self.board_only_generation=self.sequence_generation
            self.sequence_recipe=copy.deepcopy(recipe)
            self.sequence_channel=self.channel.get().strip()
            self.sequence_session=session
            self.sequence_authorized=set()
            self.sequence_remeasure_pending=None
            self.sequence_follow_saved=False
            self.sequence_resume=False
            self.sequence_gate_reported=''
            self.sequence.start_single('hall',completed=[k for k,r in session.data['measurements'].items()
                if k in self.sequence.states and r.get('state')=='completed'])
            self.sequence_status.set('准备单独复测板端位置，保留制表原始数据')
            self.show_page('hall')
        except Exception as exc:
            self.notify(str(exc))

    def _position_checkpoint(self,task,*,only=False):
        """阻止进入下一实验，直到复测结束。只在实机同一组表上启动一次。"""
        if self.simulate:
            return False
        # All motors need a fresh pass after experiment 1. Only the medium
        # motor has a second checkpoint for a changed table pair before experiment 3.
        if not only and task != 'phase_hall' and not (task == 'elec_alignment' and self._profile_key() == 'medium'):
            return False
        session,recipe,rec=self._board_record()
        if not only:
            medium = recipe['profile'] == 'medium'
            groups = '组 10 和组 13' if medium else '组 10'
            if not self._sequence_stage_params_ready(task):
                raise ValueError('连接或标定来源已改变，请重新核对'+groups)
            receipt = self.sequence_elec_flash[1]
            lut = receipt.get('position_lut_group10') or {}
            cos_read = receipt.get(cos.KEY) or {}
            table = rec['result']['position_lut']
            proofs = (lut, cos_read) if medium else (lut,)
            if (receipt.get('stage') != task or receipt.get('verified') is not True
                    or any(proof.get('verified') is not True or proof.get('simulated') is not False
                           or proof.get('serial') != recipe['serial'] or proof.get('node') != recipe['motor_id']
                           or proof.get('source_started') != rec['started'] or proof.get('datum') != table['datum']
                           for proof in proofs)
                    or lut.get('crc32') != table['crc32']
                    or (medium and (cos_read.get('group10_crc32') != table['crc32']
                                    or cos_read.get('crc32') != rec['result']['position_cos_lut']['crc32']))):
                raise ValueError(groups+'的回读记录与当前工件或位置表不一致，已暂停')
            if receipt.get('board_checked'):
                result = rec['result']
                if task == 'elec_alignment' and self.sequence.single_task == task:
                    proof = getattr(self, '_single_alignment_validation', None)
                    if not proof or proof[0] is not receipt:
                        raise ValueError('实验 3 前的复测记录与当前回读不符，已暂停')
                    result = dict(result, board_validation=proof[1])
                checked = board.measurement(result)
                if not checked or checked['source_started'] != rec['started'] or not checked['effect_observed']:
                    raise ValueError('全行程复测记录与当前制表结果不一致，已暂停')
                return False
            if (task == 'elec_alignment' and lut['reused'] and cos_read['reused']
                    and board.measurement(rec['result'])
                    and rec['result'][board.CHECK]['source_started'] == rec['started']
                    and rec['result'][board.CHECK]['effect_observed']):
                return False
        if not self.bench_connected() or not self.motor_connected():
            raise ValueError('复测前必须恢复台架和电机通信')
        motion_authorized = bool(self.sequence_power.get())
        if not motion_authorized:
            raise ValueError('复测运行许可已撤销，已暂停')
        permit_task = 'hall' if self.sequence.single_hall_pending and task == 'phase_hall' else task
        if not self._sequence_firmware_permit_valid(permit_task):
            return True
        if not only and task == 'phase_hall' and receipt.get('position_read_only'):
            from prod_phase_resume import passed_validation
            if not all(item.get('reused') is True for item in proofs):
                raise ValueError('续测必须重新读到一致的原位置表，已暂停')
            if passed_validation(rec, recipe):
                receipt.update(board_checked=True, board_reused=True)
                self._sequence_check('hall', 3, True)
                message = '原零点和板端参数核对一致，复用本轮全行程复测结果'
                self.sequence_status.set(message)
                self.log(message)
                return False
        from prod_workflow import TestJob
        folder=session.folder/rec['folder']
        run=folder/('板端全行程复测_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
        run.mkdir()
        job=TestJob(self.engine,'hall',recipe,run,self._measurement_emitter('hall'),fixed_hall_speed=True)
        job.board_check=dict(calibration=rec['result'],started=rec['started'],session=session,
                             motion_authorized=motion_authorized,generation=self.sequence_generation,only=only,task=task)
        self.show_page('hall')
        self.position_tabs.select(self.position_page)
        self.board_caption.set('正在复测 · 采集板端实际反馈、原始位置与同步磁栅')
        self.position_details.set('')
        self.views['hall']['chart'].clear()
        self.views['hall']['progress']['value']=0
        stage_label = '实验 1 后 · ' if task == 'phase_hall' else ''
        self.sequence_status.set(stage_label + '板端全行程复测中 · 结束前可用停止按钮中断')
        self.job=job
        self.lock(True)
        try:
            job.start()
        except Exception:
            self.job=None
            self.lock(False)
            raise
        return True

    def _finish_board_pass(self,job):
        from prod_report import save_json,plot_result
        ctx=job.board_check
        self.job=None
        try:
            if job.stop_errors or getattr(self.bench.service,'stop_unconfirmed',False):
                self._remember_stop_failure(motor=True,stepper=True,worker=job.stop_worker)
                self.unconfirmed_stepper_stop=True
                raise ValueError('复测停止状态待核实，已暂停')
            if self.session is not ctx['session'] or self.sequence_generation!=ctx['generation']:
                raise ValueError('工件或测量任务已改变，复测仅保留原始记录')
            rec=self.session.data['measurements']['hall']
            if rec['started']!=ctx['started'] or rec['result'] is not ctx['calibration']:
                raise ValueError('制表来源改变，不能合并复测结果')
            result=rec['result']
            folder=job.folder.parent
            if ctx['task'] == 'elec_alignment' and self.sequence.single_task == 'elec_alignment':
                # The validation already has a separate raw capture and 实测结果.json.
                # Keep experiment 1's saved validation and original plots intact.
                if (job.state != 'completed' or job.cancel.is_set() or not self.sequence.active
                        or self.sequence.stage_task != ctx['task'] or not self._sequence_stage_params_ready(ctx['task'])
                        or self.fault_latched or not self.workpiece_ready.get() or not self.sequence_power.get()):
                    raise ValueError(job.error or '实验 3 前复测中断或运行许可发生变化，已暂停')
                checked = board.measurement(dict(result, board_validation=job.result))
                if not checked or checked['source_started'] != rec['started'] or not checked['effect_observed']:
                    raise ValueError('实验 3 前未验证有效位置补偿，请复核位置表和板端反馈')
                receipt = self.sequence_elec_flash[1]
                self._single_alignment_validation = (receipt, checked)
                receipt.update(board_checked=True, validation_capture=job.folder.name)
                self.show_page(ctx['task'])
                self.sequence_status.set('实验 3 前全行程复测通过，实验 1 原结果已保留')
                self._sequence_save_state()
                return
            result.pop(board.CHECK,None)
            result.pop('board_check_error',None)
            good=job.state=='completed' and not job.cancel.is_set() and self.sequence.active
            if good:
                result[board.CHECK]=job.result
                if not board.measurement(result):
                    raise ValueError('复测与当前工件的位置表不匹配')
            else:
                result['board_check_error']=job.error or '复测中断'
            payload=dict(result,recipe=self.session.recipe_for('hall'),simulated=False,task='hall')
            board.write_errors(folder,payload)
            save_json(folder/'结果.json',payload)
            plot_result(folder,'hall',payload,False)
            self.session.save()
            view=self.views['hall']
            view['result'].set(self.result_text('hall',result))
            view['progress']['value']=100 if good else 0
            view['status'].set(board.caption(result))
            self.draw_result('hall',result)
            self.log(board.caption(result))
            if not good:
                raise ValueError(result['board_check_error'])
            if not job.result['effect_observed']:
                raise ValueError('原始位置与板端反馈未显示预期的补偿差异，已保留实测。请复核固件、位置表加载和补偿使能状态。')
            if ctx['only']:
                self.sequence.phase='completed'
                self.sequence.states['hall']='done'
                self.sequence.current=None
                self.sequence_status.set('全行程复测已保存 · '+board.caption(result))
            else:
                if self.sequence.stage_task != ctx['task'] or not self._sequence_stage_params_ready(ctx['task']):
                    raise ValueError('连接或标定来源已改变，需重新核对')
                self.sequence_elec_flash[1]['board_checked']=True
                if ctx['task'] == 'phase_hall':
                    self._sequence_check('hall', 3, True)
                else:
                    self.show_page(ctx['task'])
                status = '板端全行程复测通过'
                if self.sequence.single_hall_pending:
                    if self.fault_latched or not self.workpiece_ready.get() or not self.sequence_power.get():
                        raise ValueError('装夹或运行许可发生变化，已暂停')
                    self.sequence.finish_hall_check()
                    status = '实验 1 单独测量已完成，位置表回读一致，全行程复测已通过并保存'
                    self.notify(status)
                elif ctx['task'] == 'phase_hall':
                    status = '全行程复测通过，准备进入实验 2'
                self.sequence_status.set(status+' · '+board.caption(result))
            self._sequence_save_state()
        except Exception as exc:
            self.notify(str(exc))
            if self.sequence.active:
                self._sequence_fail('板端复测未通过。'+str(exc))
        finally:
            self.lock(False)
            self._sequence_render()
