"""工件零点的步进交叉参考；只核验磁栅，不用推算值替代实测位置。"""
import csv
import json
import math
from pathlib import Path


WORKPIECE_ZERO_TOLERANCE_MM = 0.1


def within_zero_tolerance(offset_mm):
    """Compare a measured position difference in mm, including the encoder boundary."""
    return math.isfinite(offset_mm) and abs(offset_mm) <= WORKPIECE_ZERO_TOLERANCE_MM + 1e-9


def motion_origin(service, mechanics):
    if getattr(service, 'scale_mount', 'stepper') == 'mover':
        reference = service.position_reference_mm
        if reference is None or not math.isfinite(reference) or service.position_axis_sign not in (-1,1):
            return None
        return dict(reference_mm=reference, axis_sign=service.position_axis_sign,
                    scale_mount='mover', motor_pulse=None,
                    mechanics={k:getattr(mechanics,k) for k in ('mm_per_rev','pulses_per_rev','direction')})
    pulse=getattr(service,'position_reference_motor_pulse',None)
    if pulse is None:return None
    return dict(reference_mm=service.position_reference_mm,axis_sign=service.position_axis_sign,
                motor_pulse=pulse,mechanics={k:getattr(mechanics,k) for k in
                ('mm_per_rev','pulses_per_rev','direction')})


def restore_motion_origin(service, mechanics, saved):
    mover = getattr(service, 'scale_mount', 'stepper') == 'mover'
    if mover and not saved:
        # The caller has restored/validated the saved magnetic coordinate frame.
        # Old captures need no invented stepper zero for this independent ruler.
        saved = motion_origin(service, mechanics)
    if not saved:
        raise ValueError('记录缺少零点步进交叉参考，不能自动回零；请核对原工件零点后重新测量')
    if (saved['reference_mm'],saved['axis_sign'])!=(service.position_reference_mm,service.position_axis_sign):
        raise ValueError('步进交叉参考与工件零点不一致，禁止运动')
    if any(saved['mechanics'][k]!=getattr(mechanics,k) for k in ('mm_per_rev','pulses_per_rev','direction')):
        raise ValueError('机构换算与原零点不一致，禁止运动')
    if mover:
        samples,errors=service.snapshot()
        if errors:raise ValueError('恢复零点时设备读取失败：'+str(errors))
        service.validate_motion_reference(samples['scale'],samples['stepper'],mechanics)
        service.position_reference_motor_pulse=None
        return
    pulse=float(saved['motor_pulse'])
    if not math.isfinite(pulse):raise ValueError('零点步进交叉参考无效')
    samples,errors=service.snapshot()
    if errors:raise ValueError('恢复零点时设备读取失败：'+str(errors))
    service.validate_motion_reference(samples['scale'],samples['stepper'],mechanics,origin_pulse=pulse)
    service.position_reference_motor_pulse=pulse


def legacy_hall_origin(folder, reference, sign, mechanics):
    """旧版没有零点脉冲字段时，读取本轮最初已成功回零的原始记录。"""
    folder=Path(folder)/'定位'
    try:
        metadata=json.loads((folder/'config.json').read_text(encoding='utf-8-sig'))
        result=json.loads((folder/'result.json').read_text(encoding='utf-8-sig'))
        if result['state']!='completed' or metadata['target_mm']!=0:return None
        bus=metadata['bus']
        if (bus['position_reference_mm'],bus['coordinate_sign'])!=(reference,sign):return None
        keys=('mm_per_rev','pulses_per_rev','direction')
        if any(metadata['mechanics'][k]!=getattr(mechanics,k) for k in keys):return None
        def rows(name):
            with (folder/name).open(encoding='utf-8-sig',newline='') as handle:
                return list(csv.DictReader(handle))
        scales=rows('raw_scale.csv');motors=rows('raw_stepper.csv')
        scale=scales[-1]
        motor=min(motors,key=lambda m:abs(float(m['t'])-float(scale['t'])))
        if (abs(float(scale['value']))>metadata['config']['arrival_mm']+1e-9
            or abs(float(motor['t'])-float(scale['t']))>.2
            or int(motor['alarm']) or int(motor['state'])!=2
            or abs(float(motor['speed_rps']))>.01
            or abs(float(motor['position'])-float(motor['target']))>1):return None
        unit=mechanics.mm_per_rev/mechanics.pulses_per_rev*mechanics.direction
        pulse=float(motor['position'])-float(scale['value'])/unit
        if not math.isfinite(pulse):return None
        return dict(reference_mm=reference,axis_sign=sign,motor_pulse=pulse,
                    mechanics={k:getattr(mechanics,k) for k in keys})
    except (OSError,ValueError,KeyError,IndexError,TypeError):
        return None
