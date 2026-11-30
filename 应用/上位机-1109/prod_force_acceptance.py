"""实验 1 的报告判定。输入为本轮已保存的往返配对点。"""
from __future__ import annotations

from html import escape
import json
import math
from pathlib import Path
from typing import NamedTuple

from prod_analysis import STATUS_PAIRED
from prod_force_speed_comparison import hall_result_speed
from prod_recipes import PROFILES


class ForceLimits(NamedTuple):
    friction_end_mm: float
    friction_peak_N: float
    friction_mean_N: float
    cogging_end_mm: float
    cogging_limit_N: float


START_MM = 1.0
MAX_EXCEED_PERCENT = 10
REPORT_ANCHOR = 'experiment-1-force-acceptance'
LIMITS = {
    'F1/F1L': ForceLimits(11, 3, 2, 9, 2),
    'F2': ForceLimits(12.5, 3, 2.5, 12.5, 3),
    'F3': ForceLimits(12.5, 5.5, 4, 12.5, 3.5),
    'F4': ForceLimits(11.5, 3, 2.5, 9, 3),
}


def _finite(value):
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return number if math.isfinite(number) and not isinstance(value, bool) else None


def _model(recipe):
    profile = recipe.get('profile')
    if not profile:  # Older workpieces only stored the Chinese size label.
        profile = next((key for key, spec in PROFILES.items()
                        if spec['label'] == recipe.get('motor_size')), None)
    motor_id = _finite(recipe.get('motor_id'))
    if not isinstance(profile, str) or profile not in PROFILES or motor_id not in PROFILES[profile]['motor_ids']:
        return None
    if profile == 'small':
        return 'F4' if motor_id == 4 else 'F1/F1L'
    return {'medium': 'F2', 'large': 'F3'}.get(profile)


def _combined(checks):
    """One confirmed failure suffices. A pass requires every check."""
    if False in checks:
        return False
    return True if checks and all(checks) else None


def _window(pairs, zero, direction, upper, field):
    values = []
    grid_points = 0
    for pair in pairs:
        if not isinstance(pair, dict):
            continue
        position = _finite(pair.get('target_stroke_mm'))
        if position is None or not START_MM <= (position - zero) * direction <= upper:
            continue
        grid_points += 1
        value = _finite(pair.get(field))
        if pair.get('status') == STATUS_PAIRED and value is not None:
            values.append(value)
    return values, grid_points


def _assess_run(force, limits, zero, end, requested, actual):
    alignment = (force.get('alignment') or {}).get('status')
    basis = {'applied': '水平对齐后的配对点', 'no_shift': '共同位置配对（无需平移）',
             'measured_position': '磁栅实测位置配对',
             'unreliable': '原始位置配对（自动对齐待复核）'}.get(alignment, '采集记录中的配对点')
    pairs = force.get('pairs') or []
    if alignment == 'unreliable':
        # Match the report's initial force curve when alignment was inconclusive.
        pairs = force.get('raw_pairs') or pairs
    direction = 1 if end > zero else -1
    travel = abs(end - zero)
    friction, friction_grid = _window(pairs, zero, direction, limits.friction_end_mm, 'friction_force_N')
    cogging, cogging_grid = _window(pairs, zero, direction, limits.cogging_end_mm, 'cogging_force_N')
    magnitudes = [abs(value) for value in friction]
    exceed = sum(value > limits.friction_peak_N for value in magnitudes)
    mean = math.fsum(magnitudes) / len(magnitudes) if magnitudes else None
    high, low = max(cogging, default=None), min(cogging, default=None)
    exceed_ok = mean_ok = high_ok = low_ok = None
    if magnitudes and travel >= limits.friction_end_mm:
        exceed_ok = exceed * 100 <= MAX_EXCEED_PERCENT * len(magnitudes)
        mean_ok = mean <= limits.friction_mean_N
    if cogging and travel >= limits.cogging_end_mm:
        high_ok = high <= limits.cogging_limit_N
        low_ok = low >= -limits.cogging_limit_N

    fr = dict(valid_points=len(magnitudes), grid_points=friction_grid, peak_abs_N=max(magnitudes, default=None),
              mean_abs_N=mean, exceed_count=exceed, exceed_ok=exceed_ok, mean_ok=mean_ok,
              passed=_combined([exceed_ok, mean_ok]))
    cg = dict(valid_points=len(cogging), grid_points=cogging_grid, max_N=high, min_N=low,
              max_ok=high_ok, min_ok=low_ok, passed=_combined([high_ok, low_ok]))
    return dict(requested_mm_s=_finite(requested), actual_mm_s=_finite(actual),
                basis=basis if pairs else '本轮缺少力配对数据', friction=fr, cogging=cg,
                passed=_combined([fr['passed'], cg['passed']]))


def experiment_force_assessment(recipe, result, current_folder, runs=()):
    model = _model(recipe)
    assessment = dict(model=model, passed=None, runs=[])
    if model is None:
        return dict(assessment, reason='本项采集时的电机规格与 Motor ID 无法匹配判定表。')
    zero, end = _finite(recipe.get('start_mm', 0)), _finite(recipe.get('end_mm'))
    if zero is None or end is None or zero == end:
        return dict(assessment, reason='本项采集记录缺少有效的起止坐标。')
    limits = LIMITS[model]
    assessment.update(start_mm=START_MM, limits=limits._asdict(), max_exceed_percent=MAX_EXCEED_PERCENT,
                      travel_mm=abs(end - zero))
    sweep = result.get('speed_sweep')
    if sweep:
        # Comparison plots can include earlier acquisitions. Only this sweep owns these verdicts.
        group = {r['requested_mm_s']: r for r in runs
                 if sweep.get('run_id') and r.get('sweep_id') == sweep['run_id']}
        for item in sweep.get('runs', []):
            speed = item.get('requested_mm_s')
            assessment['runs'].append(_assess_run(group.get(speed, {}), limits, zero, end,
                                                  speed, item.get('actual_mm_s')))
    else:
        current = next((r for r in runs if r.get('source') == current_folder), None)
        # A single capture's committed force rows also back its split CSVs. A newly
        # rendered speed-comparison curve must not silently replace those measurements.
        force = result.get('force') or {}
        speed = current.get('requested_mm_s') if current is not None else hall_result_speed(result, recipe, default=None)
        if force.get('acquisition_mode') == 'stationary':
            speed = None
        assessment['runs'].append(_assess_run(force, limits, zero, end, speed,
                                              current.get('actual_mm_s') if current else None))
    assessment['passed'] = _combined([r['passed'] for r in assessment['runs']])
    if not assessment['runs']:
        assessment['reason'] = '本轮缺少速度档位记录。'
    return assessment


def saved_force_assessment(folder, recipe, result):
    """Use this capture's committed force rows, including each member of a speed sweep."""
    from prod_force_sweep import PASS, pass_folder

    folder = Path(folder)
    sweep = result.get('speed_sweep') or {}
    runs = []
    if sweep:
        for item in sweep.get('runs', []):
            speed = item.get('requested_mm_s')
            try:
                saved = json.loads((pass_folder(folder, speed)/PASS).read_text(encoding='utf-8-sig'))
                if (sweep.get('run_id') and saved['run_id'] == sweep['run_id']
                        and saved['round_trip'] == item and isinstance(saved['result']['force'], dict)):
                    runs.append(dict(saved['result']['force'], requested_mm_s=speed, sweep_id=saved['run_id']))
            except (OSError, ValueError, TypeError, KeyError):
                continue  # The missing pass is shown as 未判定 by experiment_force_assessment.
    else:
        try:
            config = json.loads((folder/'原始数据/config.json').read_text(encoding='utf-8-sig'))['config']
            requested = hall_result_speed(result, recipe, default=None)
            if (config['acquisition_mode'] == 'continuous_position_trigger'
                    and requested in (None, config['speed_mm_s'])):
                runs.append(dict(source=folder.name, requested_mm_s=config['speed_mm_s'],
                                 actual_mm_s=config['actual_speed_mm_s']))
        except (OSError, ValueError, TypeError, KeyError):
            pass  # Commanded speed is optional for a saved single round trip.
    return experiment_force_assessment(recipe, result, folder.name, runs)


_STATUS = {True: ('pass', '合格'), False: ('fail', '不合格'), None: ('pending', '未判定')}


def _badge(passed):
    style, label = _STATUS[passed]
    return f'<strong class="fa-verdict fa-{style}">{label}</strong>'


def _newtons(value):
    return '—' if value is None else f'{value:.3f} N'


def _rows(name, stats, end, start, checks):
    interval = f'{start:g}～{end:g} mm'
    count = f"{stats['valid_points']} / {stats['grid_points']} 点有效"
    cells = (f'<th scope="rowgroup" rowspan="2">{name}<br>{_badge(stats["passed"])}</th>'
             f'<td rowspan="2">{interval}<small>{count}</small></td>')
    rows = []
    for metric, value, rule, passed in checks:
        rows.append(f'<tr>{cells}<th scope="row">{metric}</th><td>{value}</td>'
                    f'<td>{rule}</td><td>{_badge(passed)}</td></tr>')
        cells = ''
    return '<tbody>' + ''.join(rows) + '</tbody>'


def force_acceptance_html(assessment):
    model = escape(assessment.get('model') or '型号待核对')
    parts = [f'<div class="force-acceptance" id="{REPORT_ANCHOR}">',
             '<style>.force-acceptance{margin:16px 0 24px;border-top:3px solid #385b72}'
             '.force-acceptance h3{margin:12px 0 6px}.force-acceptance h4{margin:16px 0 5px}'
             '.force-acceptance table{font-size:14px;font-variant-numeric:tabular-nums}'
             '.force-acceptance thead{background:#f1f5f7}.force-acceptance small{display:block;color:#44596b}'
             '.fa-scroll{overflow-x:auto}.fa-verdict{white-space:nowrap}.fa-pass{color:#176044}'
             '.fa-fail{color:#a0262c}.fa-pending{color:#66532f}</style>',
             f'<h3>实验 1 齿槽力与摩擦力判定 · {model} · {_badge(assessment["passed"])}</h3>']
    if assessment.get('reason'):
        parts.append('<p>' + escape(assessment['reason']) + '</p></div>')
        return ''.join(parts)
    start, limits = assessment['start_mm'], assessment['limits']
    pct = assessment['max_exceed_percent']
    parts.append('<p class="muted">取本轮实验的力配对数据。位置从工件零点沿设定行程方向计，取含端点区间内的有效配对点。'
                 '摩擦力取幅值，齿槽力保留正负号。各项使用未舍入数值判定。</p>')
    if len(assessment['runs']) > 1:
        parts.append('<p>各速度档分别判定，本轮所有档位均达标时汇总结论为合格。</p>')
    for run in assessment['runs']:
        speed, actual = run['requested_mm_s'], run['actual_mm_s']
        label = f'设定 {speed:g} mm/s' if speed is not None else '本次往返'
        if actual is not None and actual != speed:
            label += f'（指令 {actual:g} mm/s）'
        parts.append(f'<h4>{label} · {escape(run["basis"])} · {_badge(run["passed"])}</h4>')
        fr, cg = run['friction'], run['cogging']
        n = fr['valid_points']
        exceed = (f'<small>超限 {fr["exceed_count"]}/{n} 点（{100 * fr["exceed_count"] / n:.2f}%）</small>'
                  if n else '')
        f_rows = [('峰值幅值与超限占比', _newtons(fr['peak_abs_N']) + exceed,
                   f'幅值 &gt; {limits["friction_peak_N"]:g} N 的点<br>占比 ≤ {pct:g}%', fr['exceed_ok']),
                  ('平均幅值', _newtons(fr['mean_abs_N']), f'≤ {limits["friction_mean_N"]:g} N', fr['mean_ok'])]
        c_rows = [('正峰（最大值）', _newtons(cg['max_N']), f'≤ {limits["cogging_limit_N"]:g} N', cg['max_ok']),
                  ('负峰（最小值）', _newtons(cg['min_N']), f'≥ −{limits["cogging_limit_N"]:g} N', cg['min_ok'])]
        parts.extend(['<div class="fa-scroll"><table aria-label="实验1区间力学判定"><thead><tr>'
                      '<th>项目</th><th>取值区间</th><th>指标</th><th>实测值</th><th>合格要求</th>'
                      '<th>指标判定</th></tr></thead>',
                      _rows('摩擦力', fr, limits['friction_end_mm'], start, f_rows),
                      _rows('齿槽力', cg, limits['cogging_end_mm'], start, c_rows), '</table></div>'])
    if assessment['travel_mm'] < max(limits['friction_end_mm'], limits['cogging_end_mm']):
        parts.append(f'<p>本次设定行程为 {assessment["travel_mm"]:g} mm，超出该行程的取值区间标为未判定。</p>')
    parts.append('<p class="muted">判定仅用于报告。各项结论均允许继续实验或重新测量。</p></div>')
    return ''.join(parts)
