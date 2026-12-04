"""Recover electrical calibration at a measured offset or a completed out-and-back pair."""
from __future__ import annotations

from dataclasses import dataclass, field
import csv
import json
import math
import os
from pathlib import Path
from uuid import uuid4

from prod_fixed_angle import (COARSE, TRIALS, PointQuality, analyze_peaks, fine_offsets,
                             positions, station_peak, validate_trial)

RAW = '自动往返原始数据'
ATTEMPTS = '续测轮次'
HEAD = '电角度续测.json'
PAIRS = '已确认往返.json'


def load_json(file):
    return json.loads(file.read_text(encoding='utf-8-sig'))


def capture_dir(folder):
    folder = Path(folder)
    head = folder/HEAD
    if not head.is_file():
        return folder/RAW
    attempt = load_json(head)['attempt']
    if not isinstance(attempt, str) or len(attempt) != 32 or any(c not in '0123456789abcdef' for c in attempt):
        raise ValueError('电角度断点目录无效')
    raw = (folder/ATTEMPTS/attempt/'采集').resolve()
    if not raw.is_relative_to(folder.resolve()):
        raise ValueError('电角度断点不属于当前实验')
    return raw


def read_csv(path, *, partial=False):
    if not path.is_file():
        return []
    # A process/power interruption may leave the last line incomplete. The original file stays intact.
    with path.open('rb') as f:
        lines = f.readlines()
    if partial and lines and not lines[-1].endswith((b'\r', b'\n')):
        lines.pop()
    return list(csv.DictReader((line.decode('utf-8-sig') for line in lines), strict=True))


@dataclass
class Checkpoint:
    source: Path
    trials: dict = field(default_factory=dict)
    vectors: dict = field(default_factory=dict)
    current: float | None = None
    review: set = field(default_factory=set)

    @property
    def progress(self):
        return len(self.trials), len(self.vectors)

    def next_offset(self, config):
        for i, x in enumerate(positions(config['start_mm'],config['end_mm']),1):
            for bias in COARSE:
                if (i,bias) not in self.trials:
                    return x, bias
            best = min(COARSE, key=lambda b:self.trials[i,b]['net_force_N'])
            for bias in fine_offsets(best):
                if (i,bias) not in self.trials:
                    return x, bias
        return None

    def describe(self, config):
        point = self.next_offset(config)
        next_stage = (f'{point[0]:g} mm / {point[1]:g}°' if point else
                      ('往返矢量 '+str(next(a for a in config['angles_deg'] if a not in self.vectors))+'°'
                       if len(self.vectors) < len(config['angles_deg']) else '汇总结果'))
        current = f'，目标电流 {self.current:.3f} A' if self.current is not None else ''
        return f'已保存 {len(self.trials)} 个偏置、{len(self.vectors)} 组往返{current}，继续位置为 {next_stage}'


def verify_config(saved, current, origin):
    # Only compare recipe inputs. The capture also records derived timing and CAN diagnostics.
    keys = ('node','start_mm','end_mm','angles_deg','pwm','speed_mm_s','arrival_mm',
            'current_limit_A','min_current_A','idle_current_max_A','min_prominence_N','fit_error_deg',
            'peak_sign','force_q_sign','nominal_period_mm','production_mechanics','force_limit_N','dwell_s')
    if any(saved.get(k) != current.get(k) for k in keys):
        raise ValueError('电角度断点的节点、行程、励磁或采样参数与当前设置不一致')
    reference, sign = origin
    if (saved.get('scale_zero_absolute_mm'), saved.get('scale_reference_mm'), saved.get('scale_coordinate_sign')) != (reference,reference,sign):
        raise ValueError('电角度断点的磁栅零点或方向与当前工件不一致')
    from prod_position_lut import valid_table
    a,b = saved.get('fixed_angle') or {},current['fixed_angle']
    ta,tb = a.get('position_lut'), b['position_lut']
    if (not valid_table(ta) or any(a.get(k)!=v for k,v in b.items() if k!='position_lut')
            or any(ta.get(k)!=tb[k] for k in ('crc32','datum','zero_rad'))):
        raise ValueError('电角度断点的霍尔零点、位置补偿表或电周期不一致')


def qualified_pair(rows, ids, angle, minimum):
    good = {i:set() for i in ids}
    for r in rows:
        i = int(r['scan_id'])
        if i not in good or float(r['command_deg']) != angle or r['leg'] != ('forward' if i == ids[0] else 'reverse'):
            raise ValueError('往返断点中的矢量或方向不匹配')
        if (r['kind']=='excited' and str(r.get('valid')).lower() in ('true','1')
                and str(r.get('cruise')).lower() in ('true','1') and float(r['current_A']) >= minimum):
            value = float(r['absolute_position_mm'])
            if math.isfinite(value):
                good[i].add(value)
    return all(len(v)>=7 for v in good.values())


def load_segment(raw, cfg, origin, simulated, checkpoint):
    metadata = raw/'config.json'
    if not metadata.is_file():
        if (raw/TRIALS).is_file() or (raw/'points.csv').is_file():
            raise ValueError('断点缺少原始采集配置')
        return
    meta = load_json(metadata)
    if bool(meta.get('simulated', False)) != simulated:
        raise ValueError('电角度断点的实机或模拟模式不一致')
    verify_config(meta['config'],cfg,origin)
    targets = positions(cfg['start_mm'],cfg['end_mm'])
    seen = set()
    for row in read_csv(raw/TRIALS, partial=True):
        point, bias = float(row['point']),float(row['trial_offset_deg'])
        if not point.is_integer() or not 1 <= point <= len(targets) or float(row['target_mm']) != targets[int(point)-1]:
            raise ValueError('断点测量位置与行程不一致')
        key = (int(point),bias)
        if key in seen or not math.isfinite(bias) or not 0 <= bias < 360 or bias % 5:
            raise ValueError('断点含重复或无法识别的偏置')
        seen.add(key)
        try:
            r = validate_trial(row,360./cfg['fixed_angle']['period_mm'])
        except (ValueError,TypeError,KeyError):
            # Keep the measured file for audit and reacquire this identifiable offset.
            continue
        if key in checkpoint.trials and checkpoint.trials[key] != r:
            raise ValueError('同一断点包含相互冲突的有效测量')
        if checkpoint.current is None:
            checkpoint.current = r['target_current_A']
        if not math.isclose(checkpoint.current,r['target_current_A'],rel_tol=1e-8):
            raise ValueError('定点测量目标电流不一致，无法合并断点')
        checkpoint.trials[key] = r

    confirmed = set(load_json(raw/PAIRS)['complete_scans']) if (raw/PAIRS).is_file() else set()
    if (raw/'result.json').is_file():
        status = load_json(raw/'result.json')
        if status.get('shutdown_confirmed') is True and status.get('stop_confirmed') is True:
            confirmed.update(status.get('complete_scans', []))
    if confirmed:
        by_scan = {}
        for r in read_csv(raw/'points.csv',partial=True):
            i = int(r['scan_id'])
            if i in confirmed:
                by_scan.setdefault(i,[]).append(r)
        for n,angle in enumerate(cfg['angles_deg']):
            ids = (n*2+1,n*2+2)
            if set(ids).issubset(confirmed):
                rows = by_scan.get(ids[0],[])+by_scan.get(ids[1],[])
                if qualified_pair(rows,ids,angle,cfg['min_current_A']):
                    checkpoint.vectors[angle] = rows


def inspect_checkpoint(task, cfg, origin, simulated):
    raw = capture_dir(task)
    cp = Checkpoint(Path(task))
    if (Path(task)/HEAD).is_file():
        frozen = raw.parent/'断点'
        load_segment(frozen,cfg,origin,simulated,cp)
        saved_current = load_json(frozen/'config.json').get('target_current_A')
        if saved_current is not None:
            if not isinstance(saved_current,(float,int)) or not math.isfinite(saved_current) or saved_current <= 0:
                raise ValueError('断点的目标电流无效')
            if cp.current is not None and not math.isclose(cp.current,saved_current,rel_tol=1e-8):
                raise ValueError('保存的续测电流与断点不一致')
            cp.current = saved_current
    load_segment(raw,cfg,origin,simulated,cp)
    targets = positions(cfg['start_mm'],cfg['end_mm'])
    k = 360./cfg['fixed_angle']['period_mm']
    peaks = []
    for i,target in enumerate(targets,1):
        rows = [r for (point,b),r in cp.trials.items() if point==i]
        coarse = {r['trial_offset_deg']:r for r in rows if r['trial_offset_deg'] in COARSE}
        allowed = set(COARSE)
        if len(coarse)==len(COARSE):
            best = min(COARSE,key=lambda b:coarse[b]['net_force_N'])
            allowed.update(fine_offsets(best))
        if len(coarse) < len(COARSE):
            # A missing coarse sample can change the refinement angles. Keep all valid coarse trials.
            for r in rows:
                if r['trial_offset_deg'] not in COARSE:
                    cp.trials.pop((i,r['trial_offset_deg']))
            continue
        if any(r['trial_offset_deg'] not in allowed for r in rows):
            raise ValueError('保存的细扫偏置与粗扫负向力峰不一致')
        if len(rows)==len(COARSE)+len(fine_offsets(0)):
            try:
                peaks.append(station_peak(rows,i,target,k,cfg))
            except PointQuality as exc:
                cp.review.update(exc.points)
    if len(peaks)==len(targets):
        try:
            analyze_peaks(peaks,cfg)
        except PointQuality as exc:
            cp.review.update(exc.points)
    if cp.review:
        cp.trials = {key:r for key,r in cp.trials.items() if key[0] not in cp.review}
    return cp


def candidates(task, cfg, recipe, origin, simulated, force_zero):
    from prod_continue import same_recipe
    from prod_workflow import validate_force_zero_resume
    task = Path(task)
    def checked(path):
        if path == task and not (path/'测试配置.json').exists() and not (path/RAW).exists() and not (path/HEAD).exists():
            return Checkpoint(path)  # Interrupted before the first configuration or sample was written.
        setup = load_json(path/'测试配置.json')
        if (setup.get('simulated') is not simulated or setup.get('task') != 'elec_alignment'
                or not same_recipe(setup['recipe'], recipe, include_force_speed=False)):
            raise ValueError('断点的工件或采样设置不一致')
        validate_force_zero_resume(path,force_zero)
        return inspect_checkpoint(path,cfg,origin,simulated)

    current = checked(task)
    older = None
    history = task.parent/'重要数据汇总'/'历史'
    for archive in sorted(history.glob(task.name+'_*'),reverse=True):
        if archive.resolve().parent != history.resolve():
            continue
        try:
            state = load_json(archive/'运行状态.json')
            if state.get('state') not in ('stopped','failed'):
                continue
            cp = checked(archive)
        except (OSError, ValueError, KeyError, TypeError, csv.Error):
            continue
        if cp.progress > (older or current).progress:
            older = cp
    return current,older


def begin_attempt(task, cp, cfg, origin, simulated):
    """Commit the frozen source before pointing the workpiece at a new acquisition."""
    from prod_report import csv_rows, save_json
    task = Path(task)
    name = uuid4().hex
    folder = task/ATTEMPTS/name
    seed = folder/'断点'
    seed.mkdir(parents=True,exist_ok=False)
    reference, sign = origin
    config = dict(cfg,scale_zero_absolute_mm=reference,scale_reference_mm=reference,scale_coordinate_sign=sign)
    save_json(seed/'config.json',dict(config=config,simulated=simulated,target_current_A=cp.current,
              source=cp.source.name,source_capture=os.path.relpath(capture_dir(cp.source),task),
              review_positions=sorted(cp.review)))
    if cp.trials:
        csv_rows(seed/TRIALS,cp.trials.values())
    if cp.vectors:
        csv_rows(seed/'points.csv',(r for rows in cp.vectors.values() for r in rows))
        save_json(seed/PAIRS,dict(complete_scans=scan_ids(cp.vectors,cfg['angles_deg'])))
    save_json(task/HEAD,dict(attempt=name))
    return folder/'采集'


def scan_ids(vectors, angles):
    return [2*i+j for i,a in enumerate(angles) if a in vectors for j in (1,2)]


def typed_vector(row):
    result = {}
    for k,v in row.items():
        if k in ('valid','valid_pair','pwm_valid_pair','cruise','simulated'):
            result[k] = str(v).lower() in ('1','true')
        elif v in ('True','False'):
            result[k] = v=='True'
        elif v in (None,''):
            result[k] = None
        else:
            try:
                result[k] = float(v) if k not in ('scan_id','point_index','vector_index') else int(v)
            except (ValueError,TypeError):
                result[k] = v
    return result
