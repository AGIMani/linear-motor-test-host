"""1221 板端位置复测。独立往返读取 TLM3/L1，支持中电机 HLP1/HLP2 同帧三路对比。"""
from datetime import datetime
from pathlib import Path
import json
import math

import prod_cos_lut as cos
from prod_calibration import hall_result_profile, medium_hall_result as is_medium

CHECK = 'board_validation'
HLP = ('HLP1', 'HLP2')
LEGACY = 'TLM3/L1 pos_act'
GROUP10_COVERAGE_MM = {'large': 19, 'medium': 15, 'small': 12}
BINS = (('all', '全行程'), ('outbound', '去程'), ('return', '回程'),
        ('transition', '融合区 14.2～15 mm'), ('end', '末段 ≥ 15 mm'))


def position_step_text(medium, simulated, *, single=False):
    groups = '组 10 和组 13' if medium else '组 10'
    if simulated:
        return '模拟下发并回读' + groups
    verified = '两表回读一致' if medium else '回读一致'
    last = '复测通过后结束本项，不启动实验 2' if single else '复测通过后自动进入实验 2'
    return f'下发并回读{groups}，{verified}且安全检查通过后自动全行程复测，{last}'


def applicable(result):
    return bool(result.get('position_lut') or result.get('alignment_position_lut')
                or result.get('host_adc_path') or (is_medium(result) and result.get('position_cos_lut')))


def identity(result):
    table = result.get('position_lut') or {}
    return dict(group10_crc32=table.get('crc32'), datum=table.get('datum'),
                group13_crc32=(result.get('position_cos_lut') or {}).get('crc32') if is_medium(result) else None)


def measurement(result):
    v = result.get(CHECK) or {}
    if (not isinstance(v,dict) or not v or result.get('simulated')
            # Older reports recorded the operator's power confirmation instead of the run permit.
            or v.get('motion_authorized', v.get('power_confirmed')) is not True or v.get('simulated') is not False
            or not v.get('source_started') or v.get('group10_crc32') is None
            or v.get('source') not in (*HLP, LEGACY) or not v.get('series')
            or not v.get('tables_verified') or not v.get('metrics')
            or any(v.get(k) != x for k,x in identity(result).items())
            or (is_medium(result) and v.get('group13_crc32') is None)):
        return None
    if v['source'] in HLP:
        series, metrics = v['series'], v['metrics']
        n = metrics.get('all', {}).get('count', 0)
        if (not is_medium(result) or not n
                or any(len(series.get(k) or []) != n for k in ('direction', 'hall_seq', 'hall_mono_s',
                       'position_mm', 'raw_mm', 'group10_mm', 'corrected_mm', 'pos_act_mm'))
                or not all(isinstance(x, (float, int)) and math.isfinite(x)
                           for k in ('raw_mm','group10_mm','corrected_mm','position_mm','pos_act_mm')
                           for x in series[k])
                or any(not {'group10','cos_rmse_gain_mm','cos_different_frames'} <= metrics.get(k, {}).keys()
                       for k,_ in BINS)):
            return None
    elif 'group10_mm' in v['series']:
        return None
    recipe = result.get('recipe') or {}
    if recipe and (v.get('serial') != recipe.get('serial') or v.get('node') != recipe.get('motor_id')
                   or v.get('stroke') != [recipe.get('start_mm'),recipe.get('end_mm')]):
        return None
    return v


def presentation(result):
    """返回供图表使用的同帧误差。尚未复测时隐藏一切本地拟合值。"""
    v = measurement(result)
    if v:
        return v['series'], v['metrics'], True
    original = result.get('series') or {}
    x = original.get('raw_mm', [])
    return dict(original, corrected_mm=x, fit_mask=[False]*len(x)), {}, False


def _raw_at_ruler(series, target):
    """Use the complete calibration scan, even where the Group 10 fit mask is false."""
    hits = {'outbound': [], 'return': []}
    legs, ruler, raw = (series.get(key) or [] for key in ('direction', 'position_mm', 'raw_mm'))
    joined = series.get('joined')
    seq = series.get('hall_seq')
    breaks = set(series.get('hall_segment_starts') or [])
    previous = None
    for i, (leg, x, y) in enumerate(zip(legs, ruler, raw)):
        if (leg not in hits or not isinstance(x, (int, float)) or not isinstance(y, (int, float))
                or not math.isfinite(x) or not math.isfinite(y)):
            previous = None
            continue
        if math.isclose(x, target, rel_tol=0., abs_tol=1e-9):
            hits[leg].append(y)
        elif previous is not None and previous[0] == leg:
            _, x0, y0 = previous
            if (min(x0, x) < target < max(x0, x) and abs(x - x0) <= .5 and i not in breaks
                    and (joined is None or (i < len(joined) and joined[i]))
                    and (seq is None or (i < len(seq) and isinstance(seq[i-1], int)
                                         and seq[i] == seq[i-1] + 1))):
                hits[leg].append(y0 + (target - x0) * (y - y0) / (x - x0))
        previous = leg, x, y
    return hits


def group10_coverage(result):
    """Check both legs at the motor-specific ruler travel. Never gate a write."""
    from prod_position_lut import STEP, knot_raw_mm
    lut = result.get('position_lut') or {}
    count = lut.get('count')
    if not count or count != len(lut.get('codes') or []) or lut.get('enable') not in (1, 2):
        return ''
    recipe = result.get('recipe') or {}
    profile = hall_result_profile(result)
    check_mm = GROUP10_COVERAGE_MM.get(profile)
    if check_mm is None:
        # Untyped historical records used a single 15 mm reference. Never guess by node ID.
        if (recipe.get('profile') or recipe.get('motor_size')
                or (isinstance(result.get('profile'), dict) and result['profile'].get('motor_size'))):
            return '【警告】机型标记不一致或无法识别，无法确认组 10 覆盖'
        check_mm = 15
    scope = lut.get('alignment_range') or {}
    requested = scope.get('requested_stroke_mm')
    end = recipe.get('end_mm')
    if end is None and requested:
        end = requested[-1]
    requested_points = result.get('lut_requested_points')
    if ((end is not None and abs(end) < check_mm)
            or (end is None and requested_points and (requested_points - 1) * STEP < check_mm)):
        return ''
    last = knot_raw_mm(lut, count - 1)
    target = math.copysign(check_mm, end if end is not None else last)
    series = result.get('series') or {}
    hits = _raw_at_ruler(series, target)
    lo, hi = sorted((0., last))
    readings, outside, missing = [], [], []
    for leg, name in (('outbound', '去程'), ('return', '回程')):
        values = hits[leg]
        if not values:
            missing.append(name)
            continue
        # With repeated crossings show the most restrictive value. Compare before rounding.
        bad = [v for v in values if v < lo - 1e-9 or v > hi + 1e-9]
        if bad:
            outside.append(name)
        value = max(bad or values, key=abs)
        readings.append(f'{name} {value:.3f} mm')
    detail = f'磁栅行程 {check_mm} mm'
    if profile is None:
        detail = '未记录机型，沿用旧版参考点 · ' + detail
    if readings:
        detail += ' 对应原始霍尔位置约为' + '、'.join(readings)
    detail += f'，组 10 表尾 {last:.1f} mm'
    warnings = []
    if outside:
        warnings.append('组 10 未覆盖' + '、'.join(outside))
    if missing:
        warnings.append('、'.join(missing) + '缺少连续实测数据，无法确认覆盖')
    stroke = scope.get('stroke_mm')
    if not warnings and stroke and abs(stroke[-1]) < check_mm:
        # Past a fold, the same raw Hall value can occur at two different ruler positions.
        # Check the physical turn, not the narrower motion limit with arrival tolerance.
        review = result.get('group10_review')
        if review:
            fold = review['fold_bin']
        else:
            # Pre-review tables were cut from the medians, without center interpolation.
            from prod_position_lut import _group10_fold_bin
            pairs = [(d, y, x, 0, i) for i, (d, y, x) in enumerate(zip(
                series['direction'], series['raw_mm'], series['position_mm']))
                if isinstance(x, (int, float)) and isinstance(y, (int, float))
                and math.isfinite(x) and math.isfinite(y)]
            fold = _group10_fold_bin(pairs, 1 if target > 0 else -1, legacy_prefix=True)
        if fold is not None and fold * STEP < check_mm:
            warnings.append(f'磁栅 {check_mm} mm 已超出回折前的制表区间')
    if warnings:
        return '【警告】' + '。'.join(warnings) + '。' + detail
    return detail + '，该检查点已覆盖两程'


def _group10_limit_note(result):
    """A successful checkpoint does not imply coverage all the way to the end."""
    from prod_position_lut import FIRMWARE_MAX_POINTS, knot_raw_mm
    table = result.get('position_lut') or {}
    if (table.get('count') != FIRMWARE_MAX_POINTS or len(table.get('codes') or []) != FIRMWARE_MAX_POINTS
            or table.get('enable') not in (1, 2) or hall_result_profile(result) not in ('large', 'small')):
        return ''
    last = knot_raw_mm(table, FIRMWARE_MAX_POINTS - 1)
    sign = 1 if last > 0 else -1
    validation = measurement(result)
    series = (validation or result).get('series') or {}
    outside = sum(1 for raw in (series.get('raw_mm') or ())
                  if isinstance(raw, (int, float)) and sign * raw > abs(last))
    if not outside:
        return ''
    source = '复测' if validation else '制表'
    return (f'组 10 已达 {FIRMWARE_MAX_POINTS} 点上限，{source}时有 {outside} 帧超过表尾'
            f' {last:.1f} mm，表外使用原始霍尔位置')


def caption(result, *, status=None):
    if status is None:
        status = _measurement_caption(result)
    coverage = group10_coverage(result)
    review = (result.get('group10_review') or {}).get('note')
    return '  '.join(part for part in (status, coverage, _group10_limit_note(result), review) if part)


def _measurement_caption(result):
    v = measurement(result)
    if v:
        values = v['metrics']['all']
        status = '板端全行程实测'
        if not v['effect_observed']:
            status = ('板端末段未观察到补偿差异' if is_medium(result) else '板端未观察到补偿差异')
        if v['source'] in HLP:
            status += f" · {v['source']} 同帧原始霍尔 / 仅组 10 / 融合输出"
            if not v['metrics']['end']['cos_different_frames']:
                status += ' · 末段未观察到组 10 与融合输出的差异，请复核 COS 是否启用'
            return (f"{status} · {values['count']} 帧 · 全程 RMSE（mm） "
                    + ' / '.join(f"{values[k]['rmse_mm']:.4f}" for k in ('before','group10','after')))
        a, b = values['before'], values['after']
        message = (f"{status} · {values['count']} 帧 · 补偿前 → 补偿后"
                   f" · 全程 RMSE {a['rmse_mm']:.4f} → {b['rmse_mm']:.4f} mm"
                   f" · 最大绝对误差 {a['max_abs_mm']:.4f} → {b['max_abs_mm']:.4f} mm")
        if is_medium(result):
            message += ' · TLM3 缺少板端仅组 10 位置，无法单独评价 COS'
        return message
    if is_medium(result) and result.get('cos_error'):
        return '组 13 无效 · '+str(result['cos_error'])
    if result.get('board_check_error'):
        return '未完成板端复测 · '+str(result['board_check_error'])
    if result.get('simulated') or (is_medium(result) and (result.get('position_cos_lut') or {}).get('simulated')):
        return '模拟模式 · 仅验证制表和回读流程，无电机实测精度'
    return '尚未验证板端实际效果 · 当前仅显示制表时的原始误差'


def _stats(data):
    return dict(rmse_mm=math.sqrt(math.fsum(x*x for x in data)/len(data)),
                max_abs_mm=max(map(abs,data)), mean_mm=math.fsum(data)/len(data))


# Keep identical limits for a fresh retest and prod_phase_resume.passed_validation.
ENDPOINT_TOLERANCE_MM = .100001
MAX_SAMPLE_GAP_MM = .5


def _add_arrival_frames(raw, cfg, current_limit, pairs, reported, comparison):
    """Use forward progress in this leg's recorded correction only for board validation."""
    from prod_position_lut import measured_pairs

    status = raw/'result.json'
    if not status.is_file():
        return {}  # Legacy continuous-only recording.
    run = json.loads(status.read_text(encoding='utf-8-sig'))
    if run.get('state') != 'completed' or run.get('error'):
        raise ValueError(run.get('error') or '复测采集中断，不能评价全行程')
    if not cfg.get('allow_arrival_correction'):
        return {}
    segments = json.loads((raw/'segments.json').read_text(encoding='utf-8-sig'))
    targets = {'outbound': cfg['end_mm'], 'return': cfg['start_mm']}
    if len(segments) != 2 or {s['direction'] for s in segments} != set(targets):
        return {}
    added = {}
    for j, seg in enumerate(segments):
        moves = seg.get('arrival_corrections')
        if not moves:
            continue
        leg = seg['direction']
        target = targets[leg]
        sign = 1 if target == max(targets.values()) else -1
        ids = [i for i, p in enumerate(pairs) if p[0] == leg]
        if len(ids) < 2:
            continue
        furthest = max(sign * pairs[i][2] for i in ids)
        if sign * target - furthest <= ENDPOINT_TOLERANCE_MM:
            continue  # Already covered, or overshot. Do not add any dwell or reversal.
        cut, end = seg.get('continuous_end_mono_s'), seg.get('end_mono_s')
        final = seg.get('final_position_mm')
        if (cut is None or end is None or not seg['start_mono_s'] < cut < end
                or (j + 1 < len(segments) and end > segments[j+1]['start_mono_s'])
                or seg.get('target_mm') != target or final is None
                or not abs(target - final) <= cfg['arrival_mm']
                or moves[-1].get('end_mm') != final
                or any(m.get('target_mm') != target or not sign * m['requested_delta_mm'] > 0
                       or not sign * (m['end_mm'] - m['start_mm']) > 0 for m in moves)):
            continue

        # The same reader enforces the physical zero, passive current, ruler
        # bracketing, frame layout and timestamps. Never use commanded positions.
        window = dict(direction=leg, start_mono_s=math.nextafter(cut, math.inf), end_mono_s=end)
        feedback = []
        channels = dict(format=comparison['format']) if comparison is not None else None
        extra = measured_pairs(raw, cfg, current_limit, current_segments=[window],
                               feedback=feedback, comparison=channels)
        keep = []
        before = furthest
        for i, p in enumerate(extra):
            x = sign * p[2]
            if x <= furthest + 1e-9:
                continue
            keep.append(i)
            furthest = x
            if x >= sign * target - 1e-9:
                break
        if not keep:
            continue
        at = ids[-1] + 1
        pairs[at:at] = [extra[i] for i in keep]
        reported[at:at] = [feedback[i] for i in keep]
        if channels is not None and channels['format'] in HLP:
            for key in ('group10_mm', 'pos_act_mm'):
                comparison[key][at:at] = [channels[key][i] for i in keep]
        added[leg] = dict(frames=len(keep), continuous_mm=sign * before,
                          observed_mm=sign * furthest, target_mm=target)
    return added


def _check_coverage(leg, positions, stroke):
    name = '去程' if leg == 'outbound' else '回程'
    xs = sorted(positions)
    if len(xs) < 2:
        raise ValueError(f'{name}复测只有 {len(xs)} 帧有效同步数据，不能评价全行程')
    a, b = max(zip(xs, xs[1:]), key=lambda pair: pair[1]-pair[0])
    if b-a > MAX_SAMPLE_GAP_MM:
        raise ValueError(f'{name}复测数据中断，磁栅 {a:.4f} 至 {b:.4f} mm 之间缺少同步帧，'
                         f'间距 {b-a:.4f} mm 超过 {MAX_SAMPLE_GAP_MM:g} mm')
    for edge in stroke:
        closest = min(xs, key=lambda x: abs(x-edge))
        if abs(closest-edge) > ENDPOINT_TOLERANCE_MM:
            raise ValueError(f'{name}复测未覆盖端点 {edge:g} mm，最近有效同步帧在 {closest:.4f} mm，'
                             f'相差 {abs(closest-edge):.4f} mm，允许 0.1 mm')


def analyze(raw, result, recipe, proof):
    """在两个有效磁栅样本间按时间插值，不使用主机查表值或组 10 局部截断范围。"""
    from prod_position_lut import measured_pairs
    raw = Path(raw)
    metadata = json.loads((raw/'config.json').read_text(encoding='utf-8-sig'))
    cfg = metadata['config']
    if (metadata.get('simulated') is not False or (raw/'previous_capture').exists()
            or cfg['can_motor_id'] != recipe['motor_id'] or cfg['position_datum'] != proof['datum']
            or cfg['position_zero_rad'] != result['position_lut']['zero_rad']
            or [cfg['start_mm'], cfg['end_mm']] != [recipe['start_mm'], recipe['end_mm']]):
        raise ValueError('复测的实机状态、节点、起止位置或零点与制表记录不一致')
    medium = is_medium(result, recipe)
    comparison = {} if medium else None
    reported = []
    current_limit = float(recipe['settings']['passive_current_limit_counts'])
    pairs = measured_pairs(raw, cfg, current_limit, feedback=reported, comparison=comparison)
    arrivals = _add_arrival_frames(raw, cfg, current_limit, pairs, reported, comparison)
    if not pairs or len(reported) != len(pairs):
        raise ValueError('没有可与磁栅同步的板端实测帧')
    leg, raw_mm, truth, times, seq = map(list, zip(*pairs))
    joined = [False]+[leg[i] == leg[i-1] and seq[i] == seq[i-1]+1
                      and abs(truth[i]-truth[i-1]) <= .5 for i in range(1,len(pairs))]
    series = dict(direction=leg, raw_mm=raw_mm, position_mm=truth, corrected_mm=reported,
                  hall_mono_s=times, hall_seq=seq, joined=joined)
    fmt = (comparison or {}).get('format', 'TLM3')
    if cfg.get('position_feedback_format', fmt) != fmt:
        raise ValueError('复测设置与实收遥测格式不一致')
    if fmt in HLP:
        if len(comparison.get('group10_mm', [])) != len(pairs):
            raise ValueError('缺少同帧的板端组 10 位置，无法对比')
        series.update(group10_mm=comparison['group10_mm'], pos_act_mm=comparison['pos_act_mm'])
    before = [x-y for x,y in zip(raw_mm,truth)]
    after = [x-y for x,y in zip(reported,truth)]
    indices = dict(all=list(range(len(pairs))))
    for key in ('outbound','return'):
        ids = indices[key] = [i for i,d in enumerate(leg) if d == key]
        _check_coverage(key, (truth[i] for i in ids), proof['stroke'])
    if medium:
        indices['transition'] = [i for i,x in enumerate(truth) if 14.2 <= -x < 15.]
        indices['end'] = [i for i,x in enumerate(truth) if -x >= 15.]
        if any({leg[i] for i in indices[k]} != {'outbound','return'} for k in ('transition','end')):
            raise ValueError('缺少去回程融合区或 COS 末段的同步反馈')
    metrics = {key:dict(count=len(ids), before=_stats([before[i] for i in ids]),
                        after=_stats([after[i] for i in ids]),
                        observed_mm=[min(truth[i] for i in ids),max(truth[i] for i in ids)])
               for key,ids in indices.items()}
    changes = [abs(a-b) > 1e-5 for a,b in zip(raw_mm,reported)]
    for key, ids in indices.items():
        metrics[key]['different_frames'] = sum(changes[i] for i in ids)
        if fmt in HLP:
            g = series['group10_mm']
            stats = _stats([g[i] - truth[i] for i in ids])
            metrics[key].update(group10=stats,
                                cos_rmse_gain_mm=stats['rmse_mm'] - metrics[key]['after']['rmse_mm'],
                                cos_different_frames=sum(abs(g[i]-reported[i]) > 1e-5 for i in ids))
    changed = any(changes)
    if medium:
        changed = changed and any(changes[i] for i in indices['end'])
    return dict(proof, series=series, metrics=metrics, arrival_coverage=arrivals,
                source=fmt if fmt in HLP else LEGACY, simulated=False,
                timestamp=datetime.now().isoformat(timespec='seconds'), effect_observed=changed,
                actual_speed_mm_s=cfg.get('actual_speed_mm_s'))


HALL_READ_RETRIES = 3


def verify_live(can, result, recipe, folder, *, job, stage):
    from prod_stage_flash import check_hall_normalization
    if can.motor_id != recipe['motor_id']:
        raise ValueError('复测节点已改变')
    def on_retry(attempt):
        job.check()
        message = f'{stage} · 组 6 读取未成功，正在重试 {attempt}/{HALL_READ_RETRIES}'
        job.status(message)
        job.log(message)

    try:
        values = check_hall_normalization(can, result, retries=HALL_READ_RETRIES,
                                          cancel=job.cancel, on_retry=on_retry)
    except TimeoutError as exc:
        job.check()
        raise TimeoutError(f'{stage} · 节点 {can.motor_id} 的 0x20E 组 6 读取超时，'
                           f'已重试 {HALL_READ_RETRIES} 次，流程暂停。请检查 CAN 通信并回读核对。') from exc
    job.check()
    lut = result['position_lut']
    read = can.read_position_table()
    if (not read.get('from_flash') or read.get('count',0) < 2 or not read.get('enable')
            or any(read.get(k) != lut[k] for k in ('crc32','count','enable','codes','datum','zero_rad'))):
        raise ValueError('组 7 零点或组 10 板端表与制表记录不符，禁止复测')
    if recipe['profile'] == 'medium':
        target = cos.expected(result, recipe, False, folder)
        cos.verify_cos(can, target, None, recipe['motor_id'], read_only=True)
    return values


def run_validation(job):
    from prod_report import save_json, csv_rows
    ctx = job.board_check
    result, recipe = ctx['calibration'], job.recipe
    if job.engine.simulated or result.get('simulated') or job.resume or ctx.get('motion_authorized') is not True:
        raise ValueError('实测必须使用独立、完整的实机往返')
    folder = job.folder.parent
    can = job.engine.can
    original = json.loads((folder/'原始数据'/'config.json').read_text('utf-8-sig'))
    cfg = original['config']
    if (original.get('simulated') is not False or cfg['can_motor_id'] != recipe['motor_id']
            or cfg['scale_reference_mm'] != job.engine.bench.reference_mm
            or cfg['coordinate_sign'] != job.engine.bench.axis_sign
            or cfg['position_datum'] != result['position_lut']['datum']):
        raise ValueError('磁栅基准、方向或电机节点与首次标定不同，已阻止复测')
    client, bus, stop, channel = can.client, can.bus, can.stop_event, can.channel

    def check_connection():
        job.check()
        if (job.engine.can is not can or can.client is not client or can.bus is not bus
                or can.stop_event is not stop or stop.is_set() or can.channel != channel
                or can.motor_id != recipe['motor_id']):
            raise ValueError('复测期间 CAN 连接、通道或节点改变，请重新核对')

    job.status('复测前核对板端参数和零点…')
    can.disable_and_verify(limit_A=float(recipe['settings']['current_zero_limit_A']))
    check_connection()
    values = verify_live(can, result, recipe, folder, job=job, stage='复测前')
    check_connection()
    job.fit_hall = False

    def verified_hall():
        check_connection()
        return values

    # Only this capture may reuse the live preflight read, never a saved result.
    ctx['verified_hall'] = verified_hall
    try:
        job.engine.measure(job)
    finally:
        ctx.pop('verified_hall', None)
    check_connection()
    verify_live(can, result, recipe, folder, job=job, stage='复测后')
    check_connection()
    proof = dict(identity(result), serial=recipe['serial'], node=recipe['motor_id'],
                 stroke=[recipe['start_mm'], recipe['end_mm']], source_started=ctx['started'],
                 tables_verified=True, capture=job.folder.name, motion_authorized=ctx['motion_authorized'],
                 validation_mode='manual' if ctx['only'] else 'automatic')
    verified = analyze(job.folder/'原始数据', result, recipe, proof)
    for leg, info in verified.get('arrival_coverage', {}).items():
        name = '去程' if leg == 'outbound' else '回程'
        job.log(f"{name}复测补走采用 {info['frames']} 帧同步位置，"
                f"磁栅从 {info['continuous_mm']:.4f} 至 {info['observed_mm']:.4f} mm")
    save_json(job.folder/'实测结果.json', verified)
    csv_rows(job.folder/'位置误差.csv', error_rows(verified['series']))
    return verified


def error_rows(series):
    if 'group10_mm' in series:
        return [dict(方向=d, 霍尔帧序号=seq, 霍尔时标s=t, 磁栅真值mm=y,
                     板端原始位置mm=x, 仅组10位置mm=g, 组10与组13融合位置mm=z,
                     原始误差mm=x-y, 仅组10误差mm=g-y, 融合误差mm=z-y,
                     板端pos_act含偏置mm=act)
                for d,seq,t,x,y,g,z,act in zip(*(series[k] for k in
                    ('direction','hall_seq','hall_mono_s','raw_mm','position_mm','group10_mm',
                     'corrected_mm','pos_act_mm')), strict=True)]
    return [dict(方向=d, 霍尔帧序号=seq, 霍尔时标s=t, 磁栅真值mm=y,
                 板端原始位置mm=x, 板端实际反馈mm=z, 原始误差mm=x-y, 板端反馈误差mm=z-y)
            for d,seq,t,x,y,z in zip(*(series[k] for k in
                ('direction','hall_seq','hall_mono_s','raw_mm','position_mm','corrected_mm')), strict=True)]


def write_errors(folder, result):
    from prod_report import csv_rows
    v = measurement(result)
    if v:
        rows = error_rows(v['series'])
    else:
        s = result['series']
        rows = [dict(方向=d,霍尔帧序号=seq,霍尔时标s=t,磁栅真值mm=y,板端原始位置mm=x,
                     原始误差mm=x-y,板端反馈误差mm='',状态='制表采集，尚无独立复测')
                for d,seq,t,x,y in zip(*(s[k] for k in ('direction','hall_seq','hall_mono_s','raw_mm','position_mm')))]
    csv_rows(Path(folder)/'位置误差.csv', rows)


def comparison_details(v):
    """Compact same-frame summary for the position tab."""
    if v['source'] not in HLP:
        return '   '.join(
            f"{name} RMSE {m['before']['rmse_mm']:.4f} → {m['after']['rmse_mm']:.4f} mm"
            for k, name in BINS[1:] if (m := v['metrics'].get(k)))
    def triplet(m, field):
        return ' / '.join(f'{m[k][field]:.4f}' for k in ('before','group10','after'))
    m = v['metrics']
    return (f"全程最大绝对误差（mm） {triplet(m['all'], 'max_abs_mm')}   "
            f"去程 / 回程融合 RMSE {m['outbound']['after']['rmse_mm']:.4f} / "
            f"{m['return']['after']['rmse_mm']:.4f} mm\n"
            + '   '.join(f"{name} RMSE {triplet(m[key], 'rmse_mm')}（Δ {m[key]['cos_rmse_gain_mm']:+.4f} mm）"
                         for key,name in (('transition','融合区'),('end','末段'))))


def html(result, hall_name, link):
    """Only the transmitted table summaries precede the full-stroke plots."""
    parts = []
    # The firmware indexes by raw Hall position. Use the transmitted knots,
    # not the longer local fit, the magnetic scale limits or the corrected values.
    lut = result.get('position_lut') or {}
    if lut.get('codes') and lut.get('count') == len(lut['codes']) and lut.get('enable') in (1, 2):
        from prod_position_lut import STEP, knot_raw_mm
        count = lut['count']
        start = knot_raw_mm(lut, 0) or 0.0
        end = knot_raw_mm(lut, count - 1)
        parts.append(f"<p>组 10 位置下发表 · <strong>{count} 点</strong> · "
                     f"原始霍尔位置 <strong>{start:.1f} 至 {end:.1f} mm</strong> · "
                     f"步距 {STEP:.1f} mm · CRC32 0x{lut['crc32']:08X}　"
                     +link(f'{hall_name}/位置补偿表_0x0A下发预览.json', '下发预览')
                     +link(f'{hall_name}/位置补偿表.csv', '码值明细')+'</p>')
    if is_medium(result) and (tab := result.get('position_cos_lut')):
        parts.append(f"<p>组 13 · 31 点 · 14.0～17.0 mm · CRC32 0x{tab['crc32']:08X}　"
                     +''.join(link(f'{hall_name}/位置COS补偿表.{ext}',label) for ext,label in
                              [('json','下发表'),('csv','码值明细'),('svg','插值曲线')])
                     +link(f'{hall_name}/'+cos.PROOF, '板端回读')+'</p>')
    return ''.join(parts)
