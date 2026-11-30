"""Operator-observed travel survey and finite, logged stepper moves."""
from dataclasses import asdict
import json
import math
import time

from bench_static_capture import StaticCapture,Stopped
from bench_stepper import wait_stopped, MotionNotStopped, ScaleReadingPending


def stable_scale(service,after=None,check=None,drain=lambda:None,timeout=2):
    """Confirm a fresh stationary window, without filtering or changing raw data."""
    after=time.monotonic() if after is None else after
    deadline=time.monotonic()+timeout
    window=[];last_seq=None;motor_start=None;motor_sequences=set()
    while time.monotonic()<deadline:
        if check:
            data=check()
        else:
            data,errors=service.snapshot()
            if errors:raise RuntimeError("三设备读取失败："+str(errors))
        s,m=data.get("scale"),data.get("stepper")
        now=time.monotonic()
        if not s or not m or now-s.t>1 or now-m.t>1:
            raise RuntimeError("磁栅或步进反馈缺失 / 过期")
        if getattr(s,"filter_state","") not in ("","accepted"):
            # 运动中的读数或等待步进追平的待确认值不能用于到位确认或再次移动。
            window=[];last_seq=None;motor_start=None;motor_sequences=set()
            drain()
            time.sleep(.01)
            continue
        if m.alarm or m.state==1:
            raise RuntimeError(f"磁栅稳定确认遇到步进故障 {m.alarm} / 状态 {m.state}，已禁止继续运动")
        if m.state!=2 or abs(m.speed_rps)>.01:
            # State and speed come from separate Modbus reads. A closed-loop
            # drive may briefly correct its final pulse after reporting STOP.
            # Restart the stationary window; do not relax the speed threshold
            # or turn a normal settling transient into an acquisition fault.
            window=[];last_seq=None;motor_start=None;motor_sequences=set()
            drain()
            time.sleep(.01)
            continue
        if not math.isfinite(s.value):raise RuntimeError("磁栅位置不是有限数")
        drain()
        if s.t>after and s.seq!=last_seq:
            raw_reader = getattr(service, "raw_readings_since", None)
            if window and raw_reader is not None and any(not getattr(r, "accepted", True)
                                                        for r in raw_reader("scale", window[-1].seq)):
                window=[];motor_start=None;motor_sequences=set()
            last_seq=s.seq
            if (window and ((s.reference_mm,s.coordinate_sign)!=(window[0].reference_mm,window[0].coordinate_sign)
                            or abs(m.position-motor_start)>1
                            or max([s.value]+[x.value for x in window])-min([s.value]+[x.value for x in window])>.02)):
                window=[];motor_sequences=set()
            if not window:motor_start=m.position
            window.append(s);motor_sequences.add(m.seq)
            if len(window)>=3 and len(motor_sequences)>=2 and s.t-window[0].t>=.12:
                return s
        time.sleep(.01)
    raise RuntimeError("未获得新鲜停稳磁栅窗口（至少 3 条、0.12 s、变化≤0.02 mm）；未继续运动")


class PositionShortfall(RuntimeError):
    """A completed, verified pulse move left a stable ruler position off target."""
    def __init__(self, start, end, target):
        self.start, self.end, self.target = start, end, target
        super().__init__(f"步进已停稳，但磁栅 {end.value:.6f} mm 与目标 {target:.6f} mm "
                         f"相差 {end.value-target:+.6f} mm；请检查磁栅/机构，不自动补走")


class PositionNoProgress(RuntimeError):
    """Verified stopped move did not reduce ruler error; caller chooses point policy."""
    def __init__(self, start, end, target):
        self.start, self.end, self.target = start, end, target
        self.progress_mm = abs(target-start.value)-abs(target-end.value)
        super().__init__('补走禁止：磁栅未向目标产生足够位移，可能存在机械阻挡或方向异常')


class TravelSurvey:
    def __init__(self, scale):
        self.reference=scale.reference_mm
        self.axis_sign=scale.coordinate_sign
        self.low=self.high=scale.value
        self.endpoints={}

    def observe(self, scale):
        if (scale.reference_mm,scale.coordinate_sign)!=(self.reference,self.axis_sign):
            raise ValueError("测量期间相对零点改变，请重新开始行程测量")
        self.low=min(self.low,scale.value);self.high=max(self.high,scale.value)
        if self.high-self.low>50.003:raise ValueError("探测累计覆盖范围超过 50 mm")

    def mark(self, name, scale):
        self.observe(scale)
        self.endpoints[name]=asdict(scale)

    def result(self, zero):
        if set(self.endpoints)!={"A","B"}:raise ValueError("请先人工确认并记录端点 A 和 B")
        def absolute(row):return row["absolute_mm"] if row["absolute_mm"] is not None else row["value"]
        a,b=absolute(self.endpoints["A"]),absolute(self.endpoints["B"])
        length=abs(b-a)
        if not .01<length<=50:raise ValueError("实测两端间距须大于 0.01 mm 且不超过 50 mm")
        if zero not in ("A","B"):raise ValueError("请选择 A 或 B 为零点")
        origin,other=(a,b) if zero=="A" else (b,a)
        return dict(length_mm=length,zero_endpoint=zero,reference_mm=origin,
                    coordinate_sign=1 if other>origin else -1,endpoints=self.endpoints,
                    method="operator-defined test interval; magnetic scale difference",
                    measured_host_s=time.time())


class ManualMove(StaticCapture):
    def __init__(self,service,mechanics,config,folder,log=lambda _:None,survey=None):
        super().__init__(service,lambda:[],lambda:None,lambda:None,mechanics,config,folder,log)
        self.survey=survey

    def check(self):
        if self.cancel.is_set():raise Stopped("用户停止")
        data=self.service._guard_check()
        if self.service.motion_inhibit.is_set():raise Stopped("运动已停止 / 保护触发")
        if any(n>self.error_baseline.get(r,0) for r,n in self.service.error_totals().items()):
            raise RuntimeError("本次移动发生通信错误")
        if self.survey:self.survey.observe(data["scale"])
        return data

    def arrive(self,target,start=None,*,skip_tolerance_mm=None,on_shortfall=None):
        if not self.config.get('allow_arrival_correction', False):
            return ManualMove._arrive_once(self, target, start, skip_tolerance_mm=skip_tolerance_mm)
        # Production positioning and experiment target moves opt in. Never resend a failed
        # write or bypass pulse feedback, the fixed zero reference or limits.
        deadline = time.monotonic()+self.config['point_timeout_s']
        corrections = self.config['arrival_corrections'] = []
        history = self.config.setdefault('arrival_correction_history', [])
        total_mm = 0.
        correction_gain = 1.
        minimum_progress = max(.002, self.mechanics.mm_per_rev/self.mechanics.pulses_per_rev)
        while True:
            try:
                end = ManualMove._arrive_once(self, target, start, skip_tolerance_mm=skip_tolerance_mm,
                                        overall_deadline=deadline, move_gain=correction_gain)
                if corrections:
                    corrections[-1]['end_mm'] = end.value
                    corrections[-1]['remaining_mm'] = target-end.value
                    self.log(f'补走完成：磁栅 {end.value:.6f} mm，目标 {target:.6f} mm，已满足到位容差')
                return end
            except PositionShortfall as exc:
                # Continuous acquisition opts in to disarming its crossing grid
                # before any correction. Other callers retain the same behavior.
                if on_shortfall is not None:
                    on_shortfall(exc)
                remaining = target-exc.end.value
                intended = target-exc.start.value
                progress = abs(intended)-abs(remaining)
                if corrections:
                    corrections[-1].update(end_mm=exc.end.value, remaining_mm=remaining)
                if intended*remaining <= 0:
                    # A verified overshoot may reverse even if its error grew.
                    # Reduce the gain; the shared count/distance/time budgets
                    # and all feedback, coordinate and motion guards still apply.
                    correction_gain = max(.125, correction_gain*.5)
                    self.log(f'越过目标，误差 {abs(intended):.6f} → {abs(remaining):.6f} mm；'
                             f'按剩余距离的 {correction_gain:.0%} 反向回补并重新确认')
                elif progress < minimum_progress:
                    raise PositionNoProgress(exc.start, exc.end, target) from exc
                if len(corrections) >= 10 or total_mm+abs(remaining)*correction_gain > 2.:
                    raise RuntimeError('补走达到上限（10次 / 累计2 mm），仍未到位；请检查机构') from exc
                if time.monotonic() >= deadline:
                    raise RuntimeError('自动定位到位超时，已停止补走') from exc
                self.check()
                if not corrections:
                    history.append(dict(target_mm=target, corrections=corrections))
                corrections.append(dict(index=len(corrections)+1, start_mm=exc.end.value,
                                        target_mm=target, requested_delta_mm=remaining*correction_gain))
                total_mm += abs(remaining)*correction_gain
                self.log(f'自动定位尚差 {remaining:+.6f} mm；第{len(corrections)}次按磁栅剩余距离补走')
                # A fresh stationary window is required before every new move.
                start = None

    def _arrive_once(self,target,start=None,*,skip_tolerance_mm=None,overall_deadline=None,move_gain=1.):
        start_timeout = self.config["point_timeout_s"]
        start_deadline = time.monotonic()+start_timeout
        if overall_deadline is not None:
            start_deadline = min(start_deadline, overall_deadline)
        def check_start_deadline():
            if time.monotonic() >= start_deadline:
                raise RuntimeError(f"启动前等待步进停稳超过 {start_timeout:g} s；本步位移指令尚未发送")
        def check_waiting():
            check_start_deadline()
            return self.check()
        self.mechanics.check_position(target)
        skip_mm = self.config["arrival_mm"] if skip_tolerance_mm is None else skip_tolerance_mm
        while True:
            check_start_deadline()
            try:
                start=start or stable_scale(self.service,check=check_waiting,drain=self.drain_raw,
                                           timeout=start_deadline-time.monotonic())
            except RuntimeError:
                check_start_deadline()
                raise
            if self.config.get("scale_block_recovery"):
                recover=getattr(self.service,"recover_scale_block",None)
                if recover is not None and recover(self.mechanics):
                    # The recovery publishes a corrected accepted sample.  Wait
                    # for a fresh stable window before calculating any command.
                    start=stable_scale(self.service,check=check_waiting,drain=self.drain_raw,
                                       timeout=start_deadline-time.monotonic())
            verify=getattr(self.service,'validate_motion_reference',None)
            if verify:verify(start,self.check()['stepper'],self.mechanics)
            if abs(start.value-target)<=skip_mm+1e-9:return start
            before=self.check()["stepper"]
            pulses=self.mechanics.bounded_pulses(start.value,start.value+(target-start.value)*move_gain)
            if not pulses:raise RuntimeError("目标与当前位置之差不足一个可达脉冲")
            self.log(f"确认磁栅 {start.value:.6f} mm；单次移动 {pulses} pulse 至 {target:.6f} mm")
            check_start_deadline()
            try:
                self.service.move_pulses(pulses,self.mechanics,start.value,self.config["arrival_mm"])
                break
            except (MotionNotStopped, ScaleReadingPending) as exc:
                # This typed rejection guarantees that neither the distance nor
                # start command was written. Never retry other write failures.
                self.log(f"启动前反馈变化，本步尚未发送；重新等待停稳：{exc}")
                start=None
        launched=time.monotonic();deadline=launched+self.config["point_timeout_s"]
        if overall_deadline is not None:
            deadline = min(deadline, overall_deadline)
        def check_arrival():
            if time.monotonic() >= deadline:
                raise RuntimeError("步进到位确认超时；不自动重发运动命令")
            return self.check()
        previous=None
        while time.monotonic()<deadline:
            data=self.check();m=data["stepper"];self.drain_raw()
            if m.seq>before.seq and m.t>launched+.1 and m.state==2 and abs(m.speed_rps)<=.01:
                if previous and m.seq>previous.seq and abs(m.position-previous.position)<=1:
                    expected=before.position+pulses
                    if abs(m.target-expected)>1 or abs(m.position-expected)>1:
                        raise RuntimeError(f"步进位移回读不符：期望 {expected} pulse，实际 {m.position}，目标 {m.target}；"
                                           f"磁栅 {data['scale'].value:.6f} mm，测试目标 {target:.6f} mm。"
                                           "请检查实际可用行程、机械阻挡、失步及驱动器限位；不自动补走")
                    end=stable_scale(self.service,after=m.t,check=check_arrival,drain=self.drain_raw,
                                     timeout=max(0.,deadline-time.monotonic()))
                    if verify:verify(end,self.check()['stepper'],self.mechanics)
                    if hasattr(self, 'files'):
                        self._row('position_arrivals', dict(host_s=time.time(), target_mm=target,
                            start_mm=start.value, end_mm=end.value, commanded_pulses=pulses,
                            motor_start_pulse=before.position, motor_end_pulse=m.position,
                            remaining_mm=target-end.value,
                            correction_index=len(self.config.get('arrival_corrections', []))))
                    if abs(end.value-target)>self.config["arrival_mm"]+1e-9:
                        raise PositionShortfall(start, end, target)
                    return end
                if previous is None or m.seq>previous.seq:previous=m
            else:previous=None
            self.cancel.wait(.01)
        raise RuntimeError("步进停止反馈超时；已请求停止，不自动重发运动命令")

    def execute(self,target,delta_mm=None):
        self.folder.mkdir(parents=True,exist_ok=False)
        self.state="running"
        (self.folder/"config.json").write_text(json.dumps(dict(target_mm=target,config=self.config,
            mechanics=asdict(self.mechanics),bus=self.service.metadata()),ensure_ascii=False,indent=2),encoding="utf8")
        self.last_seq={r:s.seq for r,s in self.service.snapshot()[0].items()}
        try:
            start=stable_scale(self.service,check=self.check,drain=self.drain_raw)
            if delta_mm is not None:target=start.value+delta_mm
            self.config.update(confirmed_start_mm=start.value,target_mm=target)
            self.arrive(target,start);self.state="completed"
        except Stopped as exc:self.state,self.error="stopped",str(exc)
        except Exception as exc:self.state,self.error="failed",str(exc)
        finally:
            try:
                self.service.stop_motion().result(2)
                wait_stopped(self.service)
            except Exception as exc:
                self.service.stop_unconfirmed=True;self.state="failed"
                self.error+=("；" if self.error else "")+"停止未确认："+str(exc)
            try:self.drain_raw()
            finally:
                for f in self.files.values():f.close()
            (self.folder/"commands.json").write_text(json.dumps(self.service.command_log,ensure_ascii=False,indent=2),encoding="utf8")
            (self.folder/"config.json").write_text(json.dumps(dict(target_mm=target,config=self.config,
                mechanics=asdict(self.mechanics),bus=self.service.metadata()),ensure_ascii=False,indent=2),encoding="utf8")
            (self.folder/"result.json").write_text(json.dumps(dict(state=self.state,error=self.error),ensure_ascii=False,indent=2),encoding="utf8")
