"""Position-level current/Hall resume. Partial positions are never mixed across attempts."""
import copy
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import shutil


class IncompletePhasePosition(ValueError):
    """A structurally valid capture prefix without a whole A/B position."""


def canonical(value):
    return json.loads(json.dumps(value, ensure_ascii=False, allow_nan=False))


def capture_config(config):
    from bench_phase_pwm import validate_config
    value=copy.deepcopy(config)
    value.pop('actual_position_speed_mm_s',None)
    value['phases']=tuple(value['phases'])
    validate_config(value)
    return canonical(value)


def compatible_config(previous, current):
    """Allow the approved hold-band, skip, and 20-second OFF-wait upgrades."""
    if previous.get('position_wait_s', 0.) == 0. and current.get('position_wait_s') == 20.:
        previous = dict(previous, position_wait_s=20.)
    if previous == current:
        return True
    if previous.get('position_stability_mm') == 0.02 and current.get('position_stability_mm') == 0.05:
        return dict(previous, position_stability_mm=0.05) == current
    if (previous.get('position_stability_mm') in (0.02, 0.05, 0.1)
            and current.get('position_stability_mm') == 0.1
            and current.get('ccr_scan') and current.get('skip_position_deviation') is True):
        return dict(previous, position_stability_mm=0.1, skip_position_deviation=True) == current
    return False


def read_points(file):
    if not Path(file).is_file():return []
    with Path(file).open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
    for row in rows:
        for key,value in list(row.items()):
            if value in ('True','False'):row[key]=value=='True'
            elif value not in ('',None):
                try:row[key]=float(value)
                except ValueError:pass
    return rows


def recorded_a_driver(rows):
    """Identify the wiring used to write a record; older CSVs only have bridge readbacks."""
    drivers = set()
    for row in rows:
        marker = row.get('phase_a_driver')
        if marker:
            drivers.add(marker)
            continue
        phase = row.get('phase')
        if phase not in ('A', 'B') or str(row.get('ccr_confirmed')).lower() not in ('true', '1'):
            continue
        try:
            target = float(row['target_ccr'])
            d1p, d1n, d2p, d2n = (float(row[key]) for key in
                                   ('ccr_pa0', 'ccr_pa1', 'ccr_pa22', 'ccr_pa25'))
        except (KeyError, TypeError, ValueError):
            continue
        if not target or not all(v.is_integer() and 0 <= v <= 4199 for v in (d1p, d1n, d2p, d2n)):
            continue
        if d1p - d1n == target and d2p == d2n == 0:
            drivers.add('DRV1' if phase == 'A' else 'DRV2')
        elif d2p - d2n == target and d1p == d1n == 0:
            drivers.add('DRV2' if phase == 'A' else 'DRV1')
    if not drivers:
        return None
    return drivers.pop() if len(drivers) == 1 else 'mixed'


class PhaseHallCheckpoint:
    def __init__(self,folder,config,meta,context,simulated=False,resume=False):
        self.folder=Path(folder);self.file=self.folder/'电流霍尔断点.json'
        self.context=canonical(dict(config=capture_config(config),meta=meta,origin=context,simulated=simulated))
        self.config=self.context['config'];self.simulated=simulated;self.legacy=False
        self.previous_config=None
        self.data=dict(version=1,context=self.context,completed_positions=0,rows=[],attempts=[],phase_a_driver='DRV1')
        if resume:
            if self.file.is_file():
                self.data=json.loads(self.file.read_text(encoding='utf-8-sig'))
                previous_context=self.data.get('context',{})
                previous_config=previous_context.get('config',{})
                self._validate_scan_mode(previous_config)
                if (self.data.get('version')!=1
                        or dict(previous_context,config=self.config)!=self.context
                        or not compatible_config(previous_config,self.config)):
                    raise ValueError('续测的节点、规格、零点、机构或扫描参数与断点不一致；请恢复原设置')
                if previous_config!=self.config:self.previous_config=copy.deepcopy(previous_config)
                n=self.data['completed_positions']
                if not isinstance(n,int) or not 0<=n<=len(self.config['positions_mm']):raise ValueError('断点位置序号无效')
                rows=self.data['rows']
                expected=[]
                for index in range(1,n+1):
                    selected=[r for r in rows if r['position_index']==index]
                    self.validate_position(index,selected,
                        [r for r in self.skipped_points if r['position_index']==index]);expected.extend(selected)
                if expected!=rows:raise ValueError('断点不是连续完整位置，禁止混合数据')
                if any(r.get('position_index') not in range(1,n+1) for r in self.skipped_points):
                    raise ValueError('跳过记录不属于已完成位置')
            else:
                self._load_legacy()
            if self.data['rows']:
                driver = recorded_a_driver(self.data['rows']) or self.data.get('phase_a_driver')
                if driver != 'DRV1' or self.data.get('phase_a_driver') not in (None, 'DRV1'):
                    raise ValueError('电流霍尔断点的 A/B 通道与当前 A=DRV1、B=DRV2 不一致或无法确认。请重新测量本项，历史数据仍可查看。')

    @property
    def rows(self):return copy.deepcopy(self.data['rows'])
    @property
    def skipped_points(self):return copy.deepcopy(self.data.get('skipped_points', []))
    @property
    def next_position(self):return self.data['completed_positions']+1

    def schedule(self):
        if self.config.get('ccr_scan'):
            raise ValueError('PWM逐点扫描长度由实测电流端点决定，不能生成固定档位表')
        from bench_phase_pwm import levels
        result=[]
        for phase in self.config['phases']:
            name='A' if phase==1 else 'B'
            if self.simulated:
                values=self.context['meta']['current_levels_A']
                for leg,targets in [('increase',values),('decrease',list(reversed(values)))]:
                    result.extend((name,leg,float(t)) for t in targets)
            else:
                result.append((name,'baseline',0.))
                values=(self.config['current_targets_A'] if self.config.get('current_feedback')
                        else levels(self.config,phase))
                for leg,targets in [('increase',values)]+([('decrease',list(reversed(values)))] if self.config['reverse'] else []):
                    result.extend((name,leg,float(t[0]-t[1] if isinstance(t,(list,tuple)) else t)) for t in targets)
                result.append((name,'final_zero',0.))
        return result

    def validate_position(self,index,rows,skipped_points=()):
        if self.config.get('ccr_scan'):
            if skipped_points:
                if not self.config.get('skip_position_deviation'):
                    raise ValueError('当前配置不允许磁栅偏移跳过测点')
                combined = list(rows) + list(skipped_points)
                steps = [r.get('step') for r in combined]
                if (any(not isinstance(s,(int,float)) or isinstance(s,bool) or not math.isfinite(s)
                        or s < 1 or int(s) != s for s in steps) or len(set(steps)) != len(steps)):
                    raise ValueError('有效/跳过测点序号无效或重复')
                rows = sorted(combined, key=lambda r:r['step'])
            return self._validate_ccr_position(index, rows)
        schedule=self.schedule()
        if len(rows)!=len(schedule):raise ValueError('位置未完成 A/B 两相的全部档位')
        target=self.config['positions_mm'][index-1]
        origin=self.context['origin']
        for row,(phase,leg,level) in zip(rows,schedule):
            if (row.get('position_index')!=index or row.get('target_position_mm')!=target
                    or row.get('phase')!=phase or row.get('leg')!=leg
                    or row.get('target_A' if self.simulated or self.config.get('current_feedback') else 'target_ccr')!=level
                    or row.get('ccr_confirmed') is not True):raise ValueError('位置测点顺序或档位不匹配')
            for key in ('measured_A','hall_sin','hall_cos','position_mm'):
                if not isinstance(row.get(key),(int,float)) or not math.isfinite(row[key]):raise ValueError('测点包含无效数值')
            feedback=self.config.get('current_feedback')
            if feedback:
                spread=row.get('current_std_A')
                saturated=(row.get('current_pwm_saturated') is True and level!=0
                           and row.get('target_ccr')==(4199 if level>0 else -4199)
                           and row['measured_A']*level>=0
                           and abs(row['measured_A'])<abs(level)-feedback['tolerance_A'])
                reached=(row.get('current_target_reached') is True
                         and abs(row['measured_A']-level)<=feedback['tolerance_A']+1e-9)
                if (not (reached or saturated)
                        or not isinstance(spread,(int,float)) or not math.isfinite(spread)
                        or spread<0 or spread>feedback['stability_A']+1e-9):
                    raise ValueError('断点中包含电流未达标或不稳定的测点，请重新测量')
            if not self.simulated and (row.get('scale_reference_mm')!=origin['reference_mm']
                                      or row.get('coordinate_sign')!=origin['axis_sign']):
                raise ValueError('测点磁栅零点与当前零点不一致')

    def _validate_scan_mode(self, previous):
        if bool(previous.get('ccr_scan')) != bool(self.config.get('ccr_scan')):
            raise ValueError('旧固定档与新PWM逐点扫描不能混用断点；原数据已保留，请单独重新测量本项')

    def _validate_ccr_position(self, index, rows):
        """Verify the configured endpoints and every commanded step on return."""
        if not isinstance(index, int) or isinstance(index, bool) or not 1 <= index <= len(self.config['positions_mm']):
            raise ValueError('断点位置序号无效')
        scan = self.config['ccr_scan']
        step = int(scan['step_ccr'])
        limit = None if scan.get('endpoint_mode') == 'pwm_limit' else float(scan['max_abs_current_A'])
        zero_tolerance = float(scan['zero_tolerance_A'])
        target = self.config['positions_mm'][index - 1]
        origin = self.context['origin']

        def finite(value):
            return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)

        for row in rows:
            skipped = row.get('skipped') is True
            if (row.get('position_index') != index or row.get('target_position_mm') != target
                    or (not skipped and row.get('ccr_confirmed') is not True)):
                raise ValueError('PWM测点位置或回读确认不匹配')
            if 'target_A' in row and row['target_A'] not in ('', None):
                raise ValueError('PWM逐点扫描不得混入固定目标电流档位')
            if not finite(row.get('target_ccr')):
                raise ValueError('PWM给定值无效')
            ccr = row['target_ccr']
            if int(ccr) != ccr or abs(ccr) > 4199:
                raise ValueError('PWM给定值必须是范围内的整数')
            if not self.simulated and (row.get('scale_reference_mm') != origin['reference_mm']
                                      or row.get('coordinate_sign') != origin['axis_sign']):
                raise ValueError('测点磁栅零点与当前零点不一致')
            if skipped:
                if (not self.config.get('skip_position_deviation')
                        or row.get('skip_kind') != 'position_deviation' or not row.get('skip_reason')
                        or row.get('off_confirmed') is not True
                        or not all(finite(row.get(k)) for k in ('position_mm', 'position_anchor_mm',
                                                              'position_delta_mm', 'position_limit_mm'))
                        or row['position_limit_mm'] != self.config['position_stability_mm']
                        or abs(row['position_delta_mm']) <= row['position_limit_mm'] + 1e-9
                        or abs(row['position_mm']-row['position_anchor_mm']-row['position_delta_mm']) > 1e-9):
                    raise ValueError('磁栅跳过记录缺少超限证据或关断确认')
                observed = row.get('observed_current_A')
                if observed is not None and (not finite(observed) or row.get('ccr_confirmed') is not True
                        or abs(observed) > self.config['current_limit_A'] + 1e-9):
                    raise ValueError('跳过记录的电流端点依据无效')
                continue
            if not all(finite(row.get(key)) for key in ('measured_A', 'hall_sin', 'hall_cos', 'position_mm', 'current_std_A')):
                raise ValueError('测点包含无效数值')
            if (row['current_std_A'] < 0 or row['current_std_A'] > scan['stability_A'] + 1e-9
                    or abs(row['measured_A']) > self.config['current_limit_A'] + 1e-9):
                raise ValueError('断点中包含电流不稳定或超过停止上限的测点')
            if ccr and row['measured_A'] * ccr < -abs(ccr) * zero_tolerance - 1e-9:
                raise ValueError('PWM方向与实测电流方向不一致')
            if not ccr and abs(row['measured_A']) > zero_tolerance + 1e-9:
                raise ValueError('零PWM测点的电流未降至允许范围')

        cursor = 0

        def segment(phase, name, leg):
            nonlocal cursor
            if cursor == len(rows):
                raise IncompletePhasePosition('位置未完成 A/B 两相的全部PWM扫描段')
            start = cursor
            while cursor < len(rows) and rows[cursor].get('phase') == phase and rows[cursor].get('scan_segment') == name:
                if rows[cursor].get('leg') != leg:
                    raise ValueError('PWM扫描方向标签不匹配')
                cursor += 1
            if start == cursor:
                raise ValueError('PWM扫描相别或阶段顺序不匹配')
            return rows[start:cursor]

        def end_flags(group, reason):
            for row in group[:-1]:
                if row.get('scan_segment_end') is not False or row.get('scan_endpoint_reason') != '':
                    raise ValueError('PWM扫描段端点标记不匹配')
            last = group[-1]
            if last.get('scan_segment_end') is not True or last.get('scan_endpoint_reason') != reason:
                raise ValueError('PWM扫描段缺少有效端点标记')

        def zero(group):
            if len(group) != 1 or group[0]['target_ccr'] != 0:
                raise ValueError('零PWM基线段不完整或重复')
            end_flags(group, 'zero')

        def outbound(group, sign):
            def current(row):
                return row.get('observed_current_A') if row.get('skipped') else row['measured_A']
            expected = 0
            for number, row in enumerate(group):
                expected = min(expected + step, 4199)
                if row['target_ccr'] != sign * expected:
                    raise ValueError('PWM去扫网格跳点、重复或步长不匹配')
                measured = current(row)
                if number < len(group) - 1 and (expected == 4199 or
                        (limit is not None and measured is not None and abs(measured) >= limit)):
                    raise ValueError('PWM去扫达到电流或PWM上限后仍继续加大输出')
            last = group[-1]
            if last.get('scan_segment_end') is False and last.get('scan_endpoint_reason') == '' and cursor == len(rows):
                # A last unfinished leg is retained in its attempt but never
                # promoted to a completed-position checkpoint.
                for row in group[:-1]:
                    if row.get('scan_segment_end') is not False or row.get('scan_endpoint_reason') != '':
                        raise ValueError('PWM扫描段端点标记不匹配')
                raise IncompletePhasePosition('位置未完成PWM去扫端点及回扫')
            reason = last.get('scan_endpoint_reason')
            if reason == 'current_limit':
                if limit is None:
                    raise ValueError('本轮按CCR上限回扫，电流端点不能代替±4199端点')
                measured = current(last)
                if measured is None or sign*measured < limit:
                    raise ValueError('PWM电流端点尚未达到测试上限')
            elif reason == 'pwm_limit':
                if abs(last['target_ccr']) != 4199:
                    raise ValueError('PWM端点尚未达到4199')
            else:
                raise ValueError('PWM去扫缺少电流或PWM上限端点')
            end_flags(group, reason)
            return [row['target_ccr'] for row in group]

        def returning(group, outward):
            expected = list(reversed(outward[:-1])) + [0]
            actual = [row['target_ccr'] for row in group]
            if actual != expected[:len(actual)]:
                raise ValueError('PWM回扫必须沿原网格逐点返回零')
            if len(actual) < len(expected) and cursor == len(rows):
                if any(row.get('scan_segment_end') is not False or row.get('scan_endpoint_reason') != '' for row in group):
                    raise ValueError('未完成的PWM回扫包含错误端点')
                raise IncompletePhasePosition('位置未完成PWM回扫至零')
            if len(actual) != len(expected):
                raise ValueError('PWM回扫网格不完整或重复')
            end_flags(group, 'zero')

        for phase_index in self.config['phases']:
            phase = 'A' if phase_index == 1 else 'B'
            zero(segment(phase, 'baseline', 'baseline'))
            positive = outbound(segment(phase, 'positive_out', 'increase'), 1)
            returning(segment(phase, 'positive_return', 'decrease'), positive)
            negative = outbound(segment(phase, 'negative_out', 'decrease'), -1)
            returning(segment(phase, 'negative_return', 'increase'), negative)
            zero(segment(phase, 'final_zero', 'final_zero'))
        if cursor != len(rows):
            raise ValueError('完整位置后仍有多余PWM测点')

    def _load_legacy(self):
        if self.simulated:raise ValueError('旧模拟记录没有完整断点，请重新开始')
        file=self.folder/'config.json'
        if not file.is_file():raise ValueError('没有可恢复的电流霍尔配置记录')
        doc=json.loads(file.read_text(encoding='utf-8-sig'))
        self._validate_scan_mode(doc['config'])
        previous_config=capture_config(doc['config'])
        if not compatible_config(previous_config,self.config):raise ValueError('原测量参数与当前扫描参数不一致')
        if previous_config!=self.config:self.previous_config=previous_config
        old_mechanics=(doc.get('position_bench') or {}).get('mechanics')
        if old_mechanics!=self.context['origin'].get('mechanics'):raise ValueError('原测量机构参数与当前设置不一致')
        rows=read_points(self.folder/'points.csv')
        if self.config.get('ccr_scan'):
            indices=[row.get('position_index') for row in rows]
            if any(not isinstance(index,(int,float)) or isinstance(index,bool)
                   or not math.isfinite(index) or int(index)!=index
                   or not 1<=index<=len(self.config['positions_mm']) for index in indices):
                raise ValueError('PWM测点位置序号无效')
            if indices!=sorted(indices):
                raise ValueError('PWM扫描位置顺序不连续')
        for index in range(1,len(self.config['positions_mm'])+1):
            selected=[r for r in rows if r.get('position_index')==index]
            if self.config.get('ccr_scan'):
                if not selected:
                    if any(r.get('position_index', 0) > index for r in rows):
                        raise ValueError('PWM扫描位置不是连续完整前缀')
                    break
                try:
                    self.validate_position(index, selected)
                except IncompletePhasePosition:
                    if any(r.get('position_index', 0) > index for r in rows):
                        raise ValueError('未完成的PWM位置后仍有后续位置')
                    break
            else:
                if len(selected)!=len(self.schedule()):break
                self.validate_position(index,selected)
            self.data['rows'].extend(selected);self.data['completed_positions']=index
        mapping = doc.get('phase_mapping', '')
        self.data['phase_a_driver'] = 'DRV1' if 'A=DRV1' in mapping else ('DRV2' if 'A=DRV2' in mapping else None)
        self.legacy=True

    def begin(self):
        self.folder.mkdir(parents=True,exist_ok=True)
        stamp=datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        if self.legacy:
            archive=self.folder/'历史尝试'/('旧版_'+stamp);archive.mkdir(parents=True)
            for f in list(self.folder.iterdir()):
                if f.is_file():shutil.copy2(f,archive/f.name)
            self.legacy=False
        attempt=self.folder/'采集尝试'/stamp
        attempt.mkdir(parents=True,exist_ok=False)
        if self.previous_config is not None:
            self.data.setdefault('config_changes',[]).append(dict(
                time=stamp,start_position=self.next_position,
                previous=self.previous_config,current=copy.deepcopy(self.config)))
        self.data['phase_a_driver'] = 'DRV1'
        self.data['context']=copy.deepcopy(self.context)
        self.data['attempts'].append(dict(folder=str(attempt.relative_to(self.folder)),start_position=self.next_position))
        self.save()
        self.previous_config=None
        return attempt

    def commit(self,index,rows,skipped_points=()):
        if index!=self.next_position:raise ValueError('断点位置提交顺序异常')
        self.validate_position(index,rows,skipped_points)
        self.data['rows'].extend(copy.deepcopy(rows));self.data['completed_positions']=index
        self.data.setdefault('skipped_points', []).extend(copy.deepcopy(skipped_points))
        self.save()

    def save(self):
        from prod_report import save_json
        save_json(self.file,self.data)
