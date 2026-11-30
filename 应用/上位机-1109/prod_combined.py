"""同一批霍尔停稳窗口内读取力，复用运动而不增加第二次往返。"""
import math
import statistics
from bench_hall_steps import HallStepCapture, _InsufficientStepSamples
from bench_force_sweep import bracket
from bench_rs485 import force_before_zero

FORCE_FIELDS=('point_index','cycle','direction','target_stroke_mm','position_mm','force_N','force_std_N',
              'force_samples','force_unit','force_raw','valid_pair','stationary','error_reason','start_mono_s','end_mono_s')


def force_point(row,forces,scales,motors,halls,config):
    result=dict(point_index=row['point_index'],cycle=row['cycle'],direction=row['direction'],
                target_stroke_mm=row['target_mm'],position_mm='',force_N='',force_std_N='',force_samples=0,
                force_unit='',force_raw='',valid_pair=False,stationary=False,error_reason='',
                start_mono_s=row['start_mono_s'],end_mono_s=row['end_mono_s'])
    try:
        begin,end=row['start_mono_s'],row['end_mono_s']
        hs=[h for h in halls if begin<=h.t<=end]
        if len(hs)<5:raise ValueError('同窗口霍尔帧不足')
        host_begin,host_end=hs[0].host_s,hs[-1].host_s
        selected=[s for s in forces if begin<=s.t<=end and s.request_host_s>=host_begin and s.receive_host_s<=host_end]
        result['force_samples']=len(selected)
        if len(selected)<2:raise ValueError('同一霍尔停稳窗口内的新鲜力样本不足 2 条')
        if len({s.unit_code for s in selected})!=1:raise ValueError('力采样期间单位变化')
        if not all(math.isfinite(s.value) and math.isfinite(s.raw) for s in selected):raise ValueError('力样本包含无效数')
        limit=config.get('force_limit_N')
        if limit is not None and any(abs(force_before_zero(s))>limit for s in selected):raise ValueError('采样窗口受力超限')
        positions=[]
        for sample in selected:
            a,b,u=bracket(scales,sample.t,config['pair_gap_s'])
            if (a.reference_mm,a.coordinate_sign)!=(b.reference_mm,b.coordinate_sign):raise ValueError('力与磁栅跨零点配对')
            if (a.reference_mm,a.coordinate_sign)!=(config['scale_reference_mm'],config['coordinate_sign']):raise ValueError('磁栅坐标与本次联测不一致')
            position=a.value+(b.value-a.value)*u
            if not math.isfinite(position) or abs(position-row['target_mm'])>config['arrival_mm']:raise ValueError('力采样时磁栅不在目标位置')
            positions.append(position)
            ma,mb,_=bracket(motors,sample.t,config['pair_gap_s'])
            if any(m.alarm or m.state!=2 or not math.isfinite(m.speed_rps) or abs(m.speed_rps)>.01 for m in (ma,mb)):
                raise ValueError('力采样窗口内步进未停稳')
            if ma.target!=mb.target or abs(ma.position-mb.position)>1:raise ValueError('力采样窗口内步进位置变化')
        if max(positions)-min(positions)>config['step_stability_mm']:raise ValueError('力采样时磁栅不稳定')
        result.update(position_mm=statistics.fmean(positions),force_N=statistics.fmean(s.value for s in selected),
                      force_std_N=statistics.pstdev(s.value for s in selected),force_unit=selected[0].unit,
                      force_raw=statistics.fmean(s.raw for s in selected),valid_pair=True,stationary=True)
    except (ValueError,KeyError,TypeError) as exc:
        result['error_reason']=str(exc)
    return result


class CombinedCapture(HallStepCapture):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        # Resume keeps the force rows of already completed points; new points append.
        self.force_rows=[dict(row) for row in (self.resume.force_rows if self.resume is not None else [])]
        self.pending_force=None
        self.preview_samples=[]

    def validate_point(self,row):
        super().validate_point(row)
        force=force_point(row,self.service.readings_since('force',None),self.service.readings_since('scale',None),
                          self.service.readings_since('stepper',None),self.hall_history(),self.config)
        if not force['valid_pair']:
            self.log('联测力窗口无效，在原位置重新等待采样：'+force['error_reason'])
            raise _InsufficientStepSamples(force['error_reason'])
        self.pending_force=force

    def _row(self,name,data,fields=None):
        if name=='hall_step_points':
            row=self.pending_force
            if row is None or row['point_index']!=data['point_index']:
                raise RuntimeError('联测力数据未经有效窗口核验，禁止提交测点')
            # Hall point is the commit marker; write force and Hall frames first.
            super()._row('force_points',row,FORCE_FIELDS)
            super()._row(name,data,fields)
            self.force_rows.append(row)
            self.pending_force=None
        else:
            super()._row(name,data,fields)
            if name=='point_hall_samples':
                # Only retain this committed window for the display callback.
                # Keep the original writer ordering and persisted fields intact.
                if self.preview_samples and self.preview_samples[-1]['point_index']!=data['point_index']:
                    self.preview_samples=[]
                self.preview_samples.append(dict(data))
