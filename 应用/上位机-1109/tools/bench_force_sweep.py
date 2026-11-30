"""Power-off reciprocating force acquisition; no CAN/Hall dependency.

Finite moves use the stepper's internal acceleration/deceleration. Force is
paired to bracketing scale and motor samples, never to the latest cached point.
All phases are retained; speed feedback labels the cruise portions for plots.
"""
from bisect import bisect_left
from collections import deque
from dataclasses import asdict
import json
import math
import time

from bench_static_capture import StaticCapture, Stopped
from bench_force_plot import svg_chart
from bench_stepper import wait_stopped

FIELDS=("cycle","direction","phase","force_seq","host_s","force_t", "force_raw","force_unit","force_N",
        "position_mm","absolute_position_mm","reference_mm","stroke_mm","motor_speed_rps","motor_speed_mm_s","scale_velocity_mm_s",
        "scale_left_seq","scale_right_seq","scale_gap_ms","motor_gap_ms","valid_pair","cruise","pair_error",
        "motor_valid_pair","motor_pair_error")


def validate_sweep_config(c,mechanics,*,require_separate_endpoints=True):
    verified_combined=(c.get('combined_force_hall') is True and c.get('power_supply_on_confirmed') is True
                       and c.get('drive_output_disabled_verified') is True)
    if c.get("physical_power_off_confirmed") is not True and not verified_combined:
        raise ValueError("必须确认已物理断电，或联测供电已接通且驱动输出已校验关闭")
    mechanics.validate()
    for name in ("start_mm","end_mm","speed_mm_s","dwell_s","arrival_mm","point_timeout_s","pair_gap_s","speed_tolerance"):
        if not math.isfinite(c[name]):raise ValueError(f"{name} 须为有限数")
    for name in ("start_mm","end_mm"):mechanics.check_position(c[name])
    if require_separate_endpoints and abs(c["end_mm"]-c["start_mm"])<=2*c["arrival_mm"]:
        raise ValueError("往返行程须大于两倍到位容差")
    if c["dwell_s"]<0 or c["arrival_mm"]<=0 or c["point_timeout_s"]<=0:
        raise ValueError("端点停稳时间须非负；到位容差与超时须大于 0")
    if not .02<=c["pair_gap_s"]<=1 or not 0<c["speed_tolerance"]<=.2:
        raise ValueError("对齐间隔须为 20..1000 ms；匀速筛选容差须为 0..20%（不含 0）")
    if not isinstance(c["cycles"],int) or not 1<=c["cycles"]<=100:
        raise ValueError("往返次数须为 1..100 的整数")
    return mechanics.speed(c["speed_mm_s"])


def bracket(samples,t,max_gap):
    index=bisect_left([s.t for s in samples],t)
    if index<len(samples) and abs(samples[index].t-t)<1e-9:
        # Preserve an exact position while using a neighbouring interval for
        # direction/speed qualification; synchronous clocks must not discard
        # every otherwise valid cruise sample.
        if index>0 and 0<samples[index].t-samples[index-1].t<=max_gap+1e-9:
            return samples[index-1],samples[index],1.
        if index+1<len(samples) and 0<samples[index+1].t-samples[index].t<=max_gap+1e-9:
            return samples[index],samples[index+1],0.
        return samples[index],samples[index],0.
    if index==0 or index==len(samples):raise ValueError("无双侧时间样本")
    a,b=samples[index-1],samples[index]
    if b.t-a.t>max_gap+1e-9:raise ValueError("样本时间间隔超过对齐上限")
    return a,b,(t-a.t)/(b.t-a.t)


def pair_force(force,scales,motors,segment,c,mechanics):
    row=dict(zip(FIELDS,(None,)*len(FIELDS)))
    row.update(cycle=segment["cycle"] if segment else 0,direction=segment["direction"] if segment else "idle",
               phase="idle" if not segment else "nonuniform",force_seq=force.seq,host_s=force.host_s,force_t=force.t,
               force_raw=force.raw,force_unit=force.unit,force_N=force.value,valid_pair=False,cruise=False,pair_error="",
               motor_valid_pair=False,motor_pair_error="")
    try:
        a,b,u=bracket(scales,force.t,c["pair_gap_s"])
        if (a.reference_mm,a.coordinate_sign) != (b.reference_mm,b.coordinate_sign):
            raise ValueError("磁栅相对零点发生变化，不能跨参考点配对")
        p=a.value+(b.value-a.value)*u
        absolute_a=a.absolute_mm if a.absolute_mm is not None else a.value
        absolute_b=b.absolute_mm if b.absolute_mm is not None else b.value
        stroke_sign=1 if c["end_mm"]>c["start_mm"] else -1
        velocity=(b.value-a.value)/(b.t-a.t) if b.t>a.t else None
        row.update(position_mm=p,absolute_position_mm=absolute_a+(absolute_b-absolute_a)*u,
                   reference_mm=a.reference_mm,stroke_mm=(p-c["start_mm"])*stroke_sign,
                   scale_velocity_mm_s=velocity,scale_left_seq=a.seq,scale_right_seq=b.seq,
                   scale_gap_ms=(b.t-a.t)*1000,valid_pair=True)
    except ValueError as exc:
        row.update(phase="unpaired",pair_error=str(exc))
        return row
    # Slow motor feedback only prevents speed qualification; preserve force/position.
    try:
        ma,mb,v=bracket(motors,force.t,c["pair_gap_s"])
        rps=ma.speed_rps+(mb.speed_rps-ma.speed_rps)*v
        row.update(motor_speed_rps=rps,motor_speed_mm_s=abs(rps)*mechanics.mm_per_rev,
                   motor_gap_ms=(mb.t-ma.t)*1000,motor_valid_pair=True)
        if segment:
            travel_sign=stroke_sign*(1 if segment["direction"]=="outbound" else -1)
            expected_rps=travel_sign*mechanics.direction*c["actual_speed_mm_s"]/mechanics.mm_per_rev
            # Both bracketing motor samples must agree with the selected leg.
            cruise=(ma.state==mb.state==3 and not ma.alarm and not mb.alarm
                    and abs(ma.speed_rps-expected_rps)<=abs(expected_rps)*c["speed_tolerance"]
                    and abs(mb.speed_rps-expected_rps)<=abs(expected_rps)*c["speed_tolerance"]
                    and velocity is not None and velocity*travel_sign>0)
            row.update(cruise=cruise,phase="cruise" if cruise else "nonuniform")
    except ValueError as exc:
        row.update(phase="speed_unknown" if segment else "idle",motor_pair_error=str(exc))
    return row


class ForceSweep(StaticCapture):
    def __init__(self,service,mechanics,config,folder,log=lambda _:None,on_row=lambda _:None,power_check=lambda:None):
        super().__init__(service,lambda:[],lambda:None,lambda:None,mechanics,config,folder,log)
        self.on_row=on_row;self.power_check=power_check
        self.scale_buffer=deque();self.motor_buffer=deque();self.pending_force=deque()
        self.segments=[]

    def check(self):
        if self.cancel.is_set():raise Stopped("用户停止")
        self.power_check()
        samples=self.service._guard_check()
        if self.service.motion_inhibit.is_set():raise Stopped("运动已被停止 / 保护触发")
        if any(n>self.error_baseline.get(role,0) for role,n in self.service.error_totals().items()):
            raise RuntimeError("本轮采集发生通信错误，请检查后重新测量")
        return samples

    def segment_at(self,t):
        for segment in reversed(self.segments):
            if segment["start_t"]<=t and (segment["end_t"] is None or t<=segment["end_t"]):return segment
        return None

    def drain_raw(self,final=False):
        for role,buffer in (("scale",self.scale_buffer),("stepper",self.motor_buffer),("force",self.pending_force)):
            for s in self.service.readings_since(role,self.last_seq.get(role)):
                self.last_seq[role]=s.seq;buffer.append(s)
                self._row("raw_"+role,asdict(s))
        while self.pending_force:
            f=self.pending_force[0]
            ready=(self.scale_buffer and self.scale_buffer[-1].t>=f.t and
                   ((self.motor_buffer and self.motor_buffer[-1].t>=f.t) or
                    self.scale_buffer[-1].t-f.t>=self.config["pair_gap_s"]))
            if not ready and not final:break
            self.pending_force.popleft()
            row=pair_force(f,list(self.scale_buffer),list(self.motor_buffer),self.segment_at(f.t),self.config,self.mechanics)
            self.rows.append(row);self._row("force_samples",row,FIELDS);self.on_row(row)
            for buffer in (self.scale_buffer,self.motor_buffer):
                while len(buffer)>2 and buffer[1].t<f.t-self.config["pair_gap_s"]:buffer.popleft()

    def execute(self):
        c=self.config
        _,c["actual_speed_mm_s"]=validate_sweep_config(c,self.mechanics)
        self.folder.mkdir(parents=True,exist_ok=False)
        self.state="running"
        metadata=dict(config=c,mechanics=asdict(self.mechanics),bus=self.service.metadata(),
                      power_off="operator-confirmed physical disconnection; not electronically verified",
                      alignment="v2: force-scale validity independent of motor speed; force transaction midpoint; internal delay not corrected",
                      force_tare="none; signed original force retained",cruise="bracketing driver speed/state plus measured scale direction")
        (self.folder/"config.json").write_text(json.dumps(metadata,ensure_ascii=False,indent=2),encoding="utf8")
        initial=self.service.snapshot()[0]
        for role,s in initial.items():self.last_seq[role]=s.seq
        # Seed time brackets, but do not turn cached force into new samples.
        if "scale" in initial:self.scale_buffer.append(initial["scale"])
        if "stepper" in initial:self.motor_buffer.append(initial["stepper"])
        try:
            self.check();self.arrive(c["start_mm"]);self.wait(c["dwell_s"],c["start_mm"])
            for cycle in range(1,c["cycles"]+1):
                for direction,target in (("outbound",c["end_mm"]),("return",c["start_mm"])):
                    self.check()
                    segment=dict(cycle=cycle,direction=direction,target_mm=target,start_t=time.monotonic(),end_t=None)
                    self.segments.append(segment)
                    self.log(f"往返 {cycle}/{c['cycles']} · {'去程' if direction=='outbound' else '回程'} → {target:g} mm")
                    try:self.arrive(target)
                    finally:segment["end_t"]=time.monotonic()
                    self.wait(c["dwell_s"],target)
            self.state="completed"
        except Stopped as exc:self.state,self.error="stopped",str(exc)
        except Exception as exc:self.state,self.error="failed",str(exc)
        finally:
            try:
                self.service.stop_motion().result(2)
                wait_stopped(self.service)
            except Exception as exc:
                self.service.stop_unconfirmed=True;self.state="failed"
                self.error+=("；" if self.error else "")+"停止未确认："+str(exc)
            try:self.drain_raw(final=True)
            except Exception as exc:
                self.state="failed";self.error+=("；" if self.error else "")+"原始数据保存失败："+str(exc)
            finally:
                for f in self.files.values():f.close()
            counts={direction:sum(bool(r["cruise"]) and r["direction"]==direction for r in self.rows)
                    for direction in ("outbound","return")}
            full_counts={direction:sum(bool(r["valid_pair"]) and r["direction"]==direction for r in self.rows)
                         for direction in ("outbound","return")}
            warnings=[]
            if self.state=="completed" and any(n<2 for n in full_counts.values()):
                self.state="failed";self.error="去程或回程有效力—位置样本不足；请核对行程和采样率"
            elif self.state=="completed" and any(n<2 for n in counts.values()):
                warnings.append("去程或回程已确认匀速样本不足；全程有效力—位置数据保留，不能当作纯匀速阻力")
                self.log(warnings[-1])
            length=abs(c["end_mm"]-c["start_mm"])
            for include,name in ((False,"force_vs_stroke.svg"),(True,"force_vs_stroke_all.svg")):
                (self.folder/name).write_text(svg_chart(self.rows,include,length),encoding="utf8")
            (self.folder/"segments.json").write_text(json.dumps(self.segments,ensure_ascii=False,indent=2),encoding="utf8")
            (self.folder/"commands.json").write_text(json.dumps(self.service.command_log,ensure_ascii=False,indent=2),encoding="utf8")
            result=dict(state=self.state,error=self.error,samples=len(self.rows),cruise_samples=counts,
                        invalid_pairs=sum(not r["valid_pair"] for r in self.rows),full_samples=full_counts,warnings=warnings,
                        speed_unknown_samples=sum(r["phase"]=="speed_unknown" for r in self.rows))
            (self.folder/"result.json").write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding="utf8")
        return self.rows
