"""生产测量计算：完整同相位周期测距；按原工程口径拟合 H2/H4 六参数。
名义 pitch 只用于重放原始固件位置，不作为实测磁极距的答案。
"""
from __future__ import annotations
import csv
import copy
import json
import math
from pathlib import Path
import numpy as np
from prod_recipes import PRODUCTION_DEFAULTS, PROFILES

NAMES = ('C0_MM', 'C1', 'A2_MM', 'B2_MM', 'A4_MM', 'B4_MM')
TWO_PI = 2*math.pi
PARTIAL_CYCLE_HALL_MOTORS = frozenset(('小电机', '中电机'))
PARTIAL_CYCLE_HALL_MOTOR_IDS = frozenset((1, 2, 4, 5))


def hall_table_filename(result):
    return '位置补偿表.csv' if result.get('position_lut') else '六参数.csv'


def _profile_value(profile, key, default=None):
    """Read a profile field from either the runtime dataclass or saved JSON."""
    if isinstance(profile, dict):
        return profile.get(key, default)
    return getattr(profile, key, default)


def hall_motor_profile(*sizes):
    """Resolve recorded size labels, including shared-node motors, only when they agree."""
    labels = {str(size).strip().lower().removesuffix(' motor') for size in sizes if size}
    return next((key for key, spec in PROFILES.items() if labels and labels <= {key, spec['label']}), None)


def is_medium_hall_motor(*sizes):
    return hall_motor_profile(*sizes) == 'medium'


def check_medium_hall_amplitudes(amplitudes, *sizes):
    if not is_medium_hall_motor(*sizes):
        return
    step = PRODUCTION_DEFAULTS['hall_step_mm']
    pitch = PROFILES['medium']['pitch_mm']
    # At a channel's zero crossing, a step that changes it by less than half
    # an ADC count can quantize to the same code, even at its steepest slope.
    gain = math.sin(math.tau * step / pitch)
    weak = [f'{channel} 半峰峰值 {amplitude:g} 个 ADC 计数'
            for channel, amplitude in zip(('Sin', 'Cos'), amplitudes, strict=True)
            if amplitude * gain < .5]
    if weak:
        raise WeakHallSignalError('，'.join(weak), step)


def hall_result_profile(result, recipe=None):
    recipe = recipe or {}
    recorded = result.get('recipe') or {}
    return hall_motor_profile(_profile_value(result.get('profile'), 'motor_size'),
                              recorded.get('profile'), recorded.get('motor_size'),
                              recipe.get('profile'), recipe.get('motor_size'))


def medium_hall_result(result, recipe=None):
    return hall_result_profile(result, recipe) == 'medium'


def medium_hall_return_note(result, recipe=None):
    if not medium_hall_result(result, recipe):
        return ''
    after = (result.get('metrics') or {}).get('return_validation', {}).get('after', {})
    if not all(isinstance(after.get(k), (int, float)) and math.isfinite(after[k])
               for k in ('rmse_mm', 'max_abs_mm')):
        return ''
    return (f"回程最大绝对误差 {after['max_abs_mm']:.4f} mm。"
            "回程 RMSE 和最大绝对误差仅作记录，均不设门限。")


def hall_return_limits(settings, *sizes, caps=None):
    """Effective RMSE and maximum-error limits for the recorded motor."""
    if is_medium_hall_motor(*sizes):
        return [None, None]
    configured = [settings.get('hall_validation_rmse_mm'), settings.get('hall_validation_max_mm')]
    if caps is None:
        return configured
    limits = []
    for value, maximum in zip(configured, caps, strict=True):
        if value is not None and (not math.isfinite(float(value)) or float(value) <= 0):
            raise ValueError('回程验收门限无效')
        limits.append(min(float(value), maximum) if value is not None else maximum)
    return limits


def _allows_partial_cycle(profile):
    """Small/medium Hall nodes may only expose a partial usable cycle.

    Captures written by older versions did not always persist ``motor_size`` in
    the nested profile.  The node id is authoritative in that case, so use it
    as a second discriminator.  This keeps the rule identical for every
    small/medium motor, rather than depending on which workpiece was measured
    first.
    """
    size = _profile_value(profile, 'motor_size')
    motor_id = _profile_value(profile, 'motor_id')
    try:
        motor_id = int(motor_id)
    except (TypeError, ValueError):
        motor_id = None
    size_alias = str(size).strip().lower() if size is not None else ''
    if (size in PARTIAL_CYCLE_HALL_MOTORS or
            size_alias in {'small', 'medium', 'small motor', 'medium motor'} or
            motor_id in PARTIAL_CYCLE_HALL_MOTOR_IDS):
        return True
    # A few early capture files contain only the numeric Hall profile.  The
    # pitch is still an unambiguous discriminator for the two affected
    # families, so do not make their result depend on a metadata label.
    try:
        pitch = float(_profile_value(profile, 'pitch_mm'))
    except (TypeError, ValueError):
        pitch = None
    return pitch is not None and any(abs(pitch - candidate) < 1e-9 for candidate in (12.4, 17.0))


def float32_coefficients(coefficients):
    return dict(zip(NAMES,map(float,np.asarray([float(f'{coefficients[k]:.12g}') for k in NAMES],dtype=np.float32))))


def read_csv(file):
    with Path(file).open(encoding='utf-8-sig', newline='') as handle:
        return list(csv.DictReader(handle))


def stats(values):
    values = np.asarray(values, dtype=float)
    if not len(values) or not np.all(np.isfinite(values)):
        raise ValueError('误差指标没有有效数据')
    return dict(rmse_mm=float(np.sqrt(np.mean(values**2))),
                max_abs_mm=float(np.max(np.abs(values))), mean_mm=float(np.mean(values)))


def prepare_points(points, samples, profile, current_limit=30., *, require_raw_frames=False,
                   acquisition_mode=None):
    dynamic = acquisition_mode == 'continuous_position_trigger'
    minimum_frames = 1 if dynamic else 5
    if not points or not samples:
        raise ValueError('缺少停稳测点或逐帧霍尔样本')
    groups = {int(p['point_index']): [] for p in points}
    if len(groups) != len(points):
        raise ValueError('测点序号重复')
    for sample in samples:
        index = int(sample['point_index'])
        if index not in groups:
            raise ValueError('帧对应的测点不存在')
        keys = ('sin_raw', 'cos_raw', 'source_hall_angle_rad', 'source_hall_position_mm',
                'comparison_magnetic_mm', 'iq_meas', 'iq_ref', 'ia_counts', 'ib_counts')
        try:
            values = {key: float(sample[key]) for key in keys}
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError('原始帧字段缺失；请用逐点 TLM3 采集') from exc
        if not all(math.isfinite(v) for v in values.values()):
            raise ValueError('原始帧含非有限值')
        if any(abs(values[key]) > current_limit for key in ('iq_meas', 'iq_ref', 'ia_counts', 'ib_counts')):
            raise ValueError('断电采集中检测到超门限电流，不能用于位置标定')
        if not all(0 <= values[key] <= 4095 for key in ('sin_raw', 'cos_raw')):
            raise ValueError('原始霍尔 ADC 超出 12 位范围')
        if require_raw_frames:
            from bench_telemetry import decode_telemetry
            try:
                packet=decode_telemetry(bytes.fromhex(sample['raw_hex']))
            except (KeyError,TypeError,ValueError) as exc:
                raise ValueError('原始霍尔帧缺失或无法解码，不能核验两路 ADC') from exc
            if (packet['telemetry_format']!='TLM3' or packet['hall_sin_raw']!=values['sin_raw']
                    or packet['hall_cos_raw']!=values['cos_raw']):
                raise ValueError('两路霍尔 ADC 与原始 CAN 报文不一致，禁止用于六参数标定')
        phi = math.atan2((values['sin_raw']-profile['sin_offset'])/profile['sin_amplitude'],
                         (values['cos_raw']-profile['cos_offset'])/profile['cos_amplitude'])
        delta = math.atan2(math.sin(phi-values['source_hall_angle_rad']), math.cos(phi-values['source_hall_angle_rad']))
        if abs(delta) > .03:
            raise ValueError('原始 ADC 与记录角度不一致，请核对规格/固件参数')
        raw = values['source_hall_position_mm']
        groups[index].append(([1., raw, math.sin(2*phi), math.cos(2*phi), math.sin(4*phi), math.cos(4*phi)], phi))
    # angle_sign has already been applied by SourceHallPosition when decoding
    # the raw ADC angle. The ruler is already in workpiece coordinates through
    # capture's coordinate_sign; applying angle_sign to it again reverses the
    # medium/large motor reference and creates a false double-travel error.
    if int(profile['angle_sign']) not in (-1, 1):
        raise ValueError('霍尔位置比较方向须为 +1 或 -1')
    matrix, truth, phases, directions = [], [], [], []
    for point in points:
        data = groups[int(point['point_index'])]
        if len(data) != int(point['hall_count']) or len(data) < minimum_frames:
            raise ValueError(f'测点逐帧数量不匹配或不足 {minimum_frames} 帧')
        if int(point['cycle']) != 1 or point['direction'] not in ('outbound', 'return'):
            raise ValueError('生产测量要求一去一回，不能混入其他趟次')
        row = np.mean([item[0] for item in data], axis=0)
        y = float(point['comparison_magnetic_mm'])
        if not math.isfinite(y) or abs(row[1]-float(point['source_hall_position_mm'])) > 1e-7:
            raise ValueError('逐帧重算与测点汇总不一致')
        recorded_sign = int(float(point.get('plot_scale_sign') or -1))
        magnetic = float(point['magnetic_relative_mm'])
        if recorded_sign not in (-1, 1) or abs(y-recorded_sign*magnetic) > 1e-7:
            raise ValueError('记录中的磁栅比较位置与其坐标方向不一致')
        # Legacy files used a separate plotting sign. Recompute derived truth only;
        # keep every measured ADC, scale value, and captured position untouched.
        y = magnetic
        matrix.append(row); truth.append(y)
        phases.append(math.atan2(sum(math.sin(v[1]) for v in data), sum(math.cos(v[1]) for v in data)))
        directions.append(point['direction'])
    return np.asarray(matrix), np.asarray(truth), np.asarray(phases), np.asarray(directions)


def reference_hall_result(result):
    """Use the same workpiece input for curves AND parameters; migrate old board fits once."""
    result=copy.deepcopy(result)
    if result.get('position_lut'):return result
    series=result.get('series')
    if not series or not series.get('raw_mm'):return result
    raw=np.asarray(series.get('raw_absolute_mm',series['raw_mm']),dtype=float)
    truth=np.asarray(series['position_mm'],dtype=float)
    directions=np.asarray(series['direction'])
    if len(raw)!=len(truth) or len(directions)!=len(truth):
        raise ValueError('霍尔比较曲线长度不一致')
    first=np.flatnonzero(directions=='outbound')
    if not len(first):raise ValueError('缺少去程起点，不能统一霍尔比较零点')
    anchor=int(first[0]);offset=float(raw[anchor]-truth[anchor])
    aligned=raw-offset
    fitted=np.asarray(series.get('fit_mask',np.ones(len(truth),dtype=bool)),dtype=bool)
    if len(fitted)!=len(truth):
        raise ValueError('霍尔拟合采用标记长度不一致')
    series['raw_absolute_mm']=raw.tolist()
    series['raw_mm']=aligned.tolist()
    result['coordinate_reference']=dict(version=2,anchor_point_index=anchor+1,
        raw_origin_mm=float(raw[anchor]),magnetic_origin_mm=float(truth[anchor]),raw_offset_mm=offset,
        method='以首个去程点统一六参数输入与曲线的工件坐标；去回程共用同一基准，不调整比例或谐波相位')
    if result.get('parameter_reference',{}).get('input')!='workpiece_relative_raw':
        # y=C0_board+C1*x_board+H(phi), x_local=x_board-offset.
        # Thus C0_local=C0_board+C1*offset; all other coefficients stay identical.
        coefficients=result.get('coefficients') or result.get('firmware_coefficients',{})
        if coefficients and not all(k in coefficients for k in NAMES):
            raise ValueError('六参数不完整，不能转换输入坐标')
        if all(k in coefficients for k in NAMES):
            board=dict(coefficients)
            result['board_coefficients']=board
            result['board_firmware_coefficients']=copy.deepcopy(result.get('firmware_coefficients') or float32_coefficients(board))
            local=dict(board);local['C0_MM']+=local['C1']*offset
            result['coefficients']=local
            result['firmware_coefficients']=float32_coefficients(local)
    result['parameter_reference']=dict(version=2,input='workpiece_relative_raw',raw_offset_mm=offset,
        x_raw_definition='x_raw_relative = source_hall_position_mm - raw_offset_mm',
        phase_definition='phi=atan2((Sin-offset)/amplitude,(Cos-offset)/amplitude)，原始未取负霍尔角；不随工件归零改变')
    result['model']='C0+C1*x_raw_relative+A2*sin(2φ)+B2*cos(2φ)+A4*sin(4φ)+B4*cos(4φ)'
    result['firmware_input']=('主六参数输入为工件相对原始位置 x_raw_relative=板端原始位置-raw_offset_mm；'
                              '板端旧零位直接输入需使用 board_firmware_coefficients；两套参数不可混用')
    if 'metrics' in result:
        result.setdefault('metrics_absolute',copy.deepcopy(result['metrics']))
        for name,mask in [('outbound',directions=='outbound'),('return_validation',directions=='return')]:
            selected=mask&fitted
            result['metrics'][name]['before']=stats((aligned-truth)[selected])
    return result


def hall_adc_series(points,samples, *, acquisition_mode=None):
    minimum_frames = 1 if acquisition_mode == 'continuous_position_trigger' else 5
    groups={int(p['point_index']):[] for p in points}
    for sample in samples:
        groups[int(sample['point_index'])].append((float(sample['sin_raw']),float(sample['cos_raw'])))
    result=dict(position_mm=[],direction=[],sin_raw=[],cos_raw=[])
    for point in points:
        group=groups[int(point['point_index'])]
        if len(group)!=int(point['hall_count']) or len(group)<minimum_frames:
            raise ValueError('两路霍尔 ADC 样本数量与测点不一致')
        values=np.asarray(group,dtype=float)
        if not np.all(np.isfinite(values)) or np.any((values<0)|(values>4095)):
            raise ValueError('两路霍尔 ADC 存在无效数值')
        means=values.mean(axis=0)
        for column,key in enumerate(('hall_sin_raw_mean','hall_cos_raw_mean')):
            if point.get(key) not in (None,'') and abs(float(point[key])-means[column])>1e-7:
                raise ValueError('两路霍尔 ADC 逐帧均值与测点汇总不一致')
        result['position_mm'].append(float(point['magnetic_relative_mm']))
        result['direction'].append(point['direction'])
        result['sin_raw'].append(float(means[0]));result['cos_raw'].append(float(means[1]))
    return result


def fit_hall(matrix, truth, phases, directions, profile, settings, *, capture_sizes=()):
    if not isinstance(profile, dict):
        profile = {key: _profile_value(profile, key) for key in
                   ('motor_size', 'motor_id', 'sin_offset', 'cos_offset',
                    'sin_amplitude', 'cos_amplitude', 'pitch_mm', 'angle_sign')}
    matrix=np.array(matrix,dtype=float,copy=True)
    truth=np.asarray(truth,dtype=float);phases=np.asarray(phases,dtype=float);directions=np.asarray(directions)
    if (matrix.shape!=(len(truth),6) or len(phases)!=len(truth) or len(directions)!=len(truth)
            or not np.all(np.isfinite(matrix)) or not np.all(np.isfinite(truth)) or not np.all(np.isfinite(phases))):
        raise ValueError('六参数输入维度不一致或含非有限数')
    outbound, returning = directions == 'outbound', directions == 'return'
    partial_allowed = _allows_partial_cycle(profile)
    # A normal full-cycle production fit keeps the established 20-point
    # minimum.  For small/medium motors, however, a usable Hall segment can be
    # shorter after end-of-travel attenuation.  Six independent rows are the
    # mathematical minimum for a six-parameter solve; the result is labelled a
    # preliminary fit and is never marked production-valid.
    minimum_points = 6 if partial_allowed else 20
    if np.sum(outbound) < minimum_points or np.sum(returning) < minimum_points:
        raise ValueError(f'六参数至少需要去程、回程各 {minimum_points} 个停稳测点')
    phase_coverage = {}
    phase_prefix = {}
    partial_cycle = False
    for name,mask in (('outbound',outbound),('return',returning)):
        angle = np.unwrap(phases[mask])
        coverage = abs(float(angle[-1]-angle[0]))/TWO_PI
        phase_coverage[name] = coverage
        orientation=np.sign(angle[-1]-angle[0])
        bad_steps=np.flatnonzero((np.diff(angle)*orientation<=0)|
                                 (np.abs(np.diff(angle))>=math.pi/2))
        phase_prefix[name]=(int(bad_steps[0])+1 if len(bad_steps) else len(angle))
        phase_reversed = phase_prefix[name] != len(angle)
        if coverage < 1 or phase_reversed:
            # Small and medium motors can expose less than one electrical
            # cycle in the mechanically usable travel. Produce a labelled
            # preliminary fit from captured valid points so the operator can
            # inspect the curves; never mark these coefficients production-valid.
            if not partial_allowed:
                if coverage < 1:
                    raise ValueError('六参数实际霍尔相位覆盖不足一个完整电周期，请增加行程')
                raise ValueError('六参数单程相位存在回退或跳变，请检查霍尔信号')
            partial_cycle = True
    # Keep the original board values for traceability, but solve in the SAME
    # workpiece frame used by the raw/error curves. Do not shift phi or fit return.
    board_matrix=matrix.copy()
    anchor=int(np.flatnonzero(outbound)[0])
    offset=float(matrix[anchor,1]-truth[anchor])
    matrix[:,1]-=offset
    outbound_indices=np.flatnonzero(outbound)
    returning_indices=np.flatnonzero(returning)
    outbound_fit=outbound.copy()
    returning_fit=returning.copy()
    excluded_fit_points=0
    if partial_cycle:
        # Hall phase reverses where the magnetic field collapses near the rail
        # end.  Keep only the leading monotonic run, then trim its latest points
        # until the local six-parameter mapping has a positive derivative.
        usable=min(phase_prefix['outbound'],len(outbound_indices))
        while usable>=minimum_points:
            candidate=outbound_indices[:usable]
            trial,_,trial_rank,_=np.linalg.lstsq(matrix[candidate],truth[candidate],rcond=None)
            if trial_rank==6:
                phi=np.linspace(-math.pi,math.pi,100001)
                trial_derivative=trial[1]+profile['angle_sign']*(TWO_PI/profile['pitch_mm'])*(
                    2*trial[2]*np.cos(2*phi)-2*trial[3]*np.sin(2*phi)
                    +4*trial[4]*np.cos(4*phi)-4*trial[5]*np.sin(4*phi))
                if np.min(trial_derivative)>0:
                    break
            usable-=1
        # If attenuation starts before a well-conditioned six-parameter
        # prefix, retain the largest full-rank prefix and still produce the
        # preliminary curve.  The quality flag/notes below make the limitation
        # explicit to the operator.
        if usable < minimum_points:
            candidates=[]
            for candidate_size in range(min(len(outbound_indices), phase_prefix['outbound']), minimum_points-1, -1):
                candidate=outbound_indices[:candidate_size]
                trial,_,trial_rank,_=np.linalg.lstsq(matrix[candidate],truth[candidate],rcond=None)
                if trial_rank==6:
                    candidates.append(candidate)
                    break
            if not candidates:
                raise ValueError('六参数矩阵秩不足，当前霍尔有效数据无法形成六参数曲线')
            selected_out=candidates[0]
        else:
            usable=max(minimum_points,min(usable,phase_prefix['outbound']))
            selected_out=outbound_indices[:usable]
        outbound_fit[:]=False;outbound_fit[selected_out]=True

        # The return leg starts at the unstable rail end, so validate only the
        # magnetic positions covered by the usable outbound interval.
        low,high=float(np.min(truth[selected_out])),float(np.max(truth[selected_out]))
        in_range=returning&(truth>=low-1e-7)&(truth<=high+1e-7)
        return_candidates=np.flatnonzero(in_range)
        if len(return_candidates)<minimum_points:
            return_candidates=returning_indices[:phase_prefix['return']]
        return_angle=np.unwrap(phases[return_candidates])
        return_orientation=np.sign(return_angle[-1]-return_angle[0])
        return_bad=np.flatnonzero((np.diff(return_angle)*return_orientation<=0)|
                                  (np.abs(np.diff(return_angle))>=math.pi/2))
        return_prefix=(int(return_bad[0])+1 if len(return_bad) else len(return_angle))
        selected_return=return_candidates[:max(minimum_points, return_prefix)]
        returning_fit[:]=False;returning_fit[selected_return]=True
        excluded_fit_points=int(np.sum(outbound)-len(selected_out)+np.sum(returning)-len(selected_return))
    coefficients, _, rank, singular = np.linalg.lstsq(matrix[outbound_fit], truth[outbound_fit], rcond=None)
    if rank != 6:
        raise ValueError('六参数矩阵秩不足，行程或相位覆盖不足')
    condition = float(singular[0]/singular[-1])
    if not math.isfinite(condition) or condition > 1e8:
        raise ValueError('六参数矩阵病态，不能可靠导出系数')
    firmware = np.asarray([float(f'{c:.12g}') for c in coefficients], dtype=np.float32).astype(float)
    corrected = matrix @ firmware
    board_coefficients=coefficients.copy()
    board_coefficients[0]-=board_coefficients[1]*offset
    board_firmware=np.asarray(list(float32_coefficients(dict(zip(NAMES,board_coefficients))).values()))
    board_corrected=board_matrix@board_firmware
    phi = np.linspace(-math.pi, math.pi, 100001)
    derivative = firmware[1] + profile['angle_sign']*(TWO_PI/profile['pitch_mm'])*(
        2*firmware[2]*np.cos(2*phi)-2*firmware[3]*np.sin(2*phi)
        +4*firmware[4]*np.cos(4*phi)-4*firmware[5]*np.sin(4*phi))
    metrics = {name: dict(before=stats((matrix[:,1]-truth)[mask]), after=stats((corrected-truth)[mask]))
                for name, mask in [('outbound',outbound_fit),('return_validation',returning_fit)]}
    metrics_absolute={name:dict(before=stats((board_matrix[:,1]-truth)[mask]),after=stats((board_corrected-truth)[mask]))
                      for name,mask in [('outbound',outbound_fit),('return_validation',returning_fit)]}
    issues = []
    if partial_cycle:
        issues.append(
            f"实际霍尔相位覆盖不足一个完整电周期（去程 {phase_coverage['outbound']:.3f} 周期、"
            f"回程 {phase_coverage['return']:.3f} 周期）；当前为基于有效测点的局部拟合，"
            "六参数不可用于完整行程标定")
        if excluded_fit_points:
            issues.append(
                f"为保证相位连续且位置单调，局部拟合排除 {excluded_fit_points} 个相位回退/末端异常点；"
                "曲线仍保留全部原始数据")
    if np.min(derivative) <= 0:
        issues.append('位置映射出现回折，六参数不可用于标定')
    limits = hall_return_limits(settings, profile.get('motor_size'), *capture_sizes)
    thresholds = dict(zip(('rmse_mm', 'max_abs_mm'), limits))
    for key, limit in thresholds.items():
        if limit is not None:
            if not math.isfinite(float(limit)) or float(limit) <= 0:
                raise ValueError('回程验收门限必须为有限正数')
            if metrics['return_validation']['after'][key] > float(limit):
                issues.append('回程独立验证 ' + key + ' 超过配置门限')
    return reference_hall_result(dict(coefficients=dict(zip(NAMES, map(float,coefficients))),
                 firmware_coefficients=dict(zip(NAMES,map(float,firmware))),
                 board_coefficients=dict(zip(NAMES,map(float,board_coefficients))),
                 board_firmware_coefficients=dict(zip(NAMES,map(float,board_firmware))),
                 parameter_reference=dict(input='workpiece_relative_raw'),
                 board_replay_max_difference_mm=float(np.max(np.abs(board_corrected-corrected))),
                 metrics_absolute=metrics_absolute,
                metrics=metrics, outbound_points=int(np.sum(outbound)), return_points=int(np.sum(returning)),
                fit_points=int(np.sum(outbound_fit)+np.sum(returning_fit)),
                excluded_fit_points=excluded_fit_points,
                condition_number=condition, minimum_derivative=float(np.min(derivative)),
                maximum_derivative=float(np.max(derivative)), quality_valid=not issues, notes=issues,
                phase_coverage_cycles=phase_coverage, hall_partial_fit=partial_cycle,
                fit_scope=('partial_cycle' if partial_cycle else 'full_cycle'),
                limits_configured=all(v is not None for v in thresholds.values()),
                model='C0+C1*x_raw+A2*sin(2φ)+B2*cos(2φ)+A4*sin(4φ)+B4*cos(4φ)',
                fit=('局部拟合：去程取相位单调且位置映射正向的有效段等权拟合；回程在相同位置范围内验证'
                     if partial_cycle else '去程停稳点等权拟合；逐帧基函数先求均值；回程只验证、不参与拟合'),
                 profile=profile, series=dict(position_mm=truth.tolist(), raw_mm=matrix[:,1].tolist(),raw_absolute_mm=board_matrix[:,1].tolist(),
                    corrected_mm=corrected.tolist(), direction=directions.tolist(),
                    fit_mask=(outbound_fit|returning_fit).tolist())))


class HallFitError(ValueError):
    def __init__(self, error, capture=None):
        super().__init__(str(error))
        self.capture = capture if capture is not None else {}


class PositionNodeError(HallFitError):
    """A retained Hall knot or ruler interval fails the monotonicity check."""


class WeakHallSignalError(HallFitError):
    """A full-stroke Hall channel has insufficient ADC excursion for position sensing."""

    def __init__(self, detail, step_mm):
        self.summary = f'中电机霍尔信号过弱（{detail}）'
        super().__init__(f'{self.summary}，无法可靠分辨 {step_mm:g} mm 测点。'
                         '请核对对应霍尔通道的接线和板端 ADC 输入，恢复后重新走一个完整行程并下发校验。')


def analyze_capture(folder, task, settings, *, lut_point_limit=None, size_by_stroke=True,
                    legacy_prefix=False, medium_cos=True, extend_to_hall=True):
    folder = Path(folder)
    metadata = json.loads((folder/'config.json').read_text(encoding='utf-8-sig'))
    acquisition_mode = metadata.get('config', {}).get('acquisition_mode')
    state = json.loads((folder/'result.json').read_text(encoding='utf-8-sig'))
    if state['state'] != 'completed':
        raise ValueError('采集未完整完成，保留原始数据，不输出完整标定结果')
    points = read_csv(folder/'hall_step_points.csv')
    missing = []
    from bench_hall_resume import read_skipped_points, validate_recorded_targets, HallResumeError
    try:
        skipped = read_skipped_points(folder)
        if skipped:
            config = metadata.get('config', {})
            if not (config.get('combined_force_hall') and config.get('skip_no_progress_point')):
                raise ValueError('当前采集未启用补走无进展跳点，不能将缺失样本视为完成')
            targets = validate_recorded_targets(points, skipped, config, int(state['planned_points']))
            if len(targets) != int(state['planned_points']) or len(skipped) != int(state.get('skipped_count', -1)):
                raise ValueError('跳过点数或计划与采集结果不一致')
    except HallResumeError as exc:
        raise ValueError(str(exc)) from exc
    if (len(points)+len(skipped) != int(state['planned_points']) or
            (acquisition_mode == 'continuous_position_trigger' and not skipped
             and all(k in state for k in ('points', 'processed_points', 'force_points')))):
        if acquisition_mode != 'continuous_position_trigger' or skipped:
            raise ValueError('测点数与计划不符，缺失点不参与完整霍尔标定')
        from prod_dynamic_hall import missing_hall_points
        missing = missing_hall_points(points, read_csv(folder/'force_points.csv'),
                                      metadata['config'], state)
    if not points:
        raise ValueError('全部测点已跳过，没有有效停稳采样可用于拟合')
    profile = dict(metadata['hall_position']['profile'])
    # Older captures stored the node/specification on the capture config but
    # omitted it from the nested Hall profile.  Carry both fields into the fit
    # discriminator so every small/medium Motor ID gets the same treatment.
    capture_config = metadata.get('config', {})
    profile.setdefault('motor_id', capture_config.get('can_motor_id'))
    profile.setdefault('motor_size', capture_config.get('motor_size') or
                       capture_config.get('source_motor_size'))
    capture_sizes = (capture_config.get('motor_size'), capture_config.get('source_motor_size'))
    if not profile.get('motor_size') and is_medium_hall_motor(*capture_sizes):
        profile['motor_size'] = '中电机'
    samples=read_csv(folder/'point_hall_samples.csv')
    if task != 'hall':
        raise ValueError('只支持霍尔位置标定')
    capture = dict(profile=profile, hall_adc=hall_adc_series(points, samples, acquisition_mode=acquisition_mode),
                   adc_source='CAN TLM3 字节 44～45 Sin、46～47 Cos，小端 uint16；原始 ADC counts，不换算为 mm')
    if acquisition_mode == 'continuous_position_trigger':
        capture.update(acquisition_mode=acquisition_mode, hall_capture_complete=not missing,
                       hall_missing_count=len(missing), hall_missing_points=missing,
                       hall_recorded_points=len(points), hall_planned_points=int(state['planned_points']))
    try:
        if 'position_datum' in capture_config:
            from prod_position_lut import make_result
            result = make_result(folder, metadata, profile, settings, lut_point_limit=lut_point_limit,
                                 size_by_stroke=size_by_stroke, legacy_prefix=legacy_prefix, medium_cos=medium_cos,
                                 extend_to_hall=extend_to_hall)
        else:
            matrix, truth, phases, directions = prepare_points(points, samples, profile,
                float(settings['passive_current_limit_counts']), require_raw_frames=not metadata.get('simulated',False),
                acquisition_mode=acquisition_mode)
            result = fit_hall(matrix, truth, phases, directions, profile, settings, capture_sizes=capture_sizes)
    except (PositionNodeError, WeakHallSignalError) as exc:
        exc.capture = capture
        raise
    except (ValueError, OSError, KeyError, TypeError) as exc:
        raise HallFitError(exc, capture) from exc
    result.update(capture)
    if acquisition_mode == 'continuous_position_trigger':
        result['fit'] = result['fit'].replace('去程停稳点等权拟合；逐帧基函数先求均值',
                                            '去程位置触发单帧等权拟合；使用对应时刻磁栅真值')
        if missing:
            result['quality_valid'] = False
            result['notes'].append(
                f'连续采集缺少 {len(missing)} 个霍尔测点（点号 '+
                '、'.join(str(item['point_index']) for item in missing)+
                f'）；已记录 {len(points)} 个有效触发点，全行程完整性需复核')
    if skipped:
        result.update(skipped_count=len(skipped), skipped_points=skipped, quality_valid=False)
        result['notes'].append(f'因补走无进展跳过 {len(skipped)} 个测点；仅按有效点拟合，全行程结果存在缺测')
    result['comparison_frame']=dict(version=2, scale_sign=1,
        definition='magnetic_truth_mm = magnetic_relative_mm',
        raw_definition='source Hall position with angle_sign already applied; one outbound zero shared by both legs',
        method='captured workpiece coordinates; no fitted direction, scale or return-leg zero adjustment')
    if result.get('position_lut'):
        result['comparison_frame'] = dict(version=3, definition='板端未补偿位置、同一时刻磁栅工件真值',
                                          datum=capture_config['position_datum'])
    return result
