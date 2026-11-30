"""推力断点：记录有效采样或确认关闭输出后跳过的单个电流档位。"""
import copy
import json
import math
from pathlib import Path
from prod_report import save_json
from prod_recipes import thrust_position_plan, THRUST_POSITION_COUNT


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def thrust_level_completed(row):
    """A completed prefix may contain measurements or explicit position-drift skips."""
    if not isinstance(row, dict) or row.get('baseline_method') != 'per_current':
        return False
    if not _finite(row.get('iq_set_A')):
        return False
    if row.get('skipped') is not True:
        return (row.get('valid') is True and
                all(_finite(row.get(key)) for key in ('iq_A', 'force_N', 'baseline_force_N')))
    if (row.get('valid') is not False or row.get('skip_reason') != 'position_drift'
            or row.get('shutdown_verified') is not True
            or not isinstance(row.get('note'), str) or not row['note'].strip()
            or not isinstance(row.get('off_state'), str) or not row['off_state'].strip()):
        return False
    if any(row.get(key) != '' for key in
           ('iq_A', 'force_N', 'baseline_force_N', 'delta_force_N', 'baseline_iq_A')):
        return False
    if not all(_finite(row.get(key)) for key in
               ('requested_position_mm', 'confirmed_position_mm', 'position_mm',
                'deviation_mm', 'tolerance_mm')):
        return False
    return (row['tolerance_mm'] > 0 and row['deviation_mm'] > row['tolerance_mm']
            and math.isclose(row['deviation_mm'],
                             abs(row['position_mm']-row['confirmed_position_mm']),
                             rel_tol=1e-9, abs_tol=1e-9))


def _tolerance_update(saved, current):
    """Only the explicitly requested 0.03 -> 0.05 mm change is compatible."""
    if not isinstance(saved, dict) or not isinstance(current, dict):
        return False
    old_config, new_config = saved.get('config'), current.get('config')
    if not isinstance(old_config, dict) or not isinstance(new_config, dict):
        return False
    if old_config.get('arrival_mm') != .03 or new_config.get('arrival_mm') != .05:
        return False
    candidate = copy.deepcopy(saved)
    candidate['config']['arrival_mm'] = .05
    return candidate == current


def _skip_summary(positions):
    skipped = [dict(row, position_name=position['name'])
               for position in positions for row in position['levels'] if row.get('skipped') is True]
    notes = ([f"因位置偏差跳过 {len(skipped)} 个电流档位；跳过档不参与拟合，保留原因和关闭确认"]
             if skipped else [])
    return skipped, notes


class ThrustCheckpoint:
    def __init__(self, folder, recipe, context, resume=False):
        self.file=Path(folder)/'推力断点.json'
        if resume:
            self.data=json.loads(self.file.read_text(encoding='utf-8-sig'))
            if self.data.get('version') != 3:
                raise ValueError('旧推力断点使用共用 F0，不能与每档独立 F0 混用；请开始新一轮测量')
            from prod_dynamic_route import without_start_selection
            if without_start_selection(self.data['recipe'])!=without_start_selection(recipe):
                raise ValueError('工件、零点、机构或测试参数已改变，不能混用旧断点；请恢复原设置或重新测量')
            if self.data['context'] != context:
                if not _tolerance_update(self.data['context'], context):
                    raise ValueError('工件、零点、机构或测试参数已改变，不能混用旧断点；请恢复原设置或重新测量')
                self.data.setdefault('config_updates', []).append(dict(
                    setting='arrival_mm', previous_mm=.03, current_mm=.05,
                    reason='推力位置容差调整；此前有效档位保留，后续档位使用新容差',
                    previous_context=copy.deepcopy(self.data['context'])))
                self.data['context'] = copy.deepcopy(context)
        else:
            self.data=dict(version=3,baseline_method="per_current",recipe=copy.deepcopy(recipe),context=copy.deepcopy(context),state='running',positions=[])
        self.plan=thrust_position_plan(recipe['end_mm'])
        positions=self.data['positions']
        if len(positions)>THRUST_POSITION_COUNT:raise ValueError('推力断点位置数量异常')
        for index,position in enumerate(positions):
            name,target=self.plan[index]
            if position['name']!=name or position['target_mm']!=target:raise ValueError('推力断点测点顺序不符')
            levels=position['levels']
            if len(levels)>len(recipe['iq_levels_A']):raise ValueError('推力断点档位过多')
            for i,row in enumerate(levels):
                if row.get('iq_set_A')!=recipe['iq_levels_A'][i] or not thrust_level_completed(row):
                    raise ValueError('推力断点含无效或不连续的档位')
            if position.get('completed') and len(levels)!=len(recipe['iq_levels_A']):raise ValueError('已完成位置缺少档位')
            if index<len(positions)-1 and not position.get('completed'):raise ValueError('推力断点位置不连续')
        self.data['state']='running';self.save()

    def position(self,index):
        positions=self.data['positions']
        if len(positions)==index:
            name,target=self.plan[index]
            positions.append(dict(name=name,target_mm=target,position_mm=None,levels=[],completed=False,kt=None,drive_off=''))
            self.save()
        return positions[index]

    def commit(self,index,levels,position_mm,drive_off):
        expected=self.data['recipe']['iq_levels_A']
        if len(levels)>len(expected) or any(row.get('iq_set_A')!=expected[i] or
                not thrust_level_completed(row) for i,row in enumerate(levels)):
            raise ValueError('推力断点只接受有效采样或已确认关闭的逐档位置偏差跳过记录')
        position=self.position(index)
        position.update(levels=copy.deepcopy(levels),position_mm=position_mm,drive_off=drive_off)
        self.save()

    def complete_position(self,index,kt):
        self.position(index).update(completed=True,kt=kt)
        self.save()

    def save(self):save_json(self.file,self.data)

    def partial_result(self):
        positions=copy.deepcopy(self.data['positions'])
        done=sum(len(p['levels']) for p in positions)
        total=THRUST_POSITION_COUNT*len(self.data['recipe']['iq_levels_A'])
        skipped,notes=_skip_summary(positions)
        return dict(positions=positions,quality_valid=False,skipped_levels=skipped,skipped_count=len(skipped),
                    notes=['未完成全轮测量，已保存档位可从断点继续']+notes,
                    summary=f'推力已处理 {done}/{total} 个电流档位（实测 {done-len(skipped)}，跳过 {len(skipped)}）；可从断点继续')


def thrust_result(positions):
    positions=copy.deepcopy(positions)
    skipped,notes=_skip_summary(positions)
    valid=not skipped and len(positions)==THRUST_POSITION_COUNT and all(p['completed'] and p['kt']['valid'] for p in positions)
    return dict(positions=positions,quality_valid=valid,skipped_levels=skipped,skipped_count=len(skipped),
                notes=notes+([] if valid else ['部分位置的有效电流点数、电流跨度或线性度未达数据质量要求']),
                summary='\n'.join((f"{p['name']} {p['target_mm']:g} mm：Kt={p['kt']['kt_N_per_A']:.4f} N/A，R²={p['kt']['r2']:.5f}"
                        if isinstance(p['kt']['kt_N_per_A'],(int,float)) else p['name']+'：'+p['kt']['reason']) for p in positions))
