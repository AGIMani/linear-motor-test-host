"""纯计算：往返配对、齿槽力/摩擦力、推力系数拟合、CSV 写出。

本模块不导入任何 bench_* 模块，可脱离设备单独测试（见 selftest.py）。
"""
from __future__ import annotations

import csv
import math
from pathlib import Path

STATUS_PAIRED = "已配对"
STATUS_WAIT_RETURN = "待回程配对"
STATUS_NO_OUTBOUND = "缺少去程"
STATUS_INVALID = "数据无效"
STATUS_MISMATCH = "位置不一致"
STATUS_OUTSIDE_COMMON = "共同范围外"


VECTOR_THRUST_FORMULA_VERSION = 2


def vector_thrust_coefficient(peak_force, opposite_force, mean_current, version=VECTOR_THRUST_FORMULA_VERSION):
    """Paired signed forces at the same position; current is the mean measured magnitude."""
    if version not in (1, VECTOR_THRUST_FORMULA_VERSION):
        raise ValueError('未知的八位置推力系数公式版本')
    divisor = 4 if version == 1 else 2
    return abs(peak_force - opposite_force) / (divisor * mean_current)


def vector_thrust_formula_text(version):
    if version == VECTOR_THRUST_FORMULA_VERSION:
        return 'Kt = |峰力 − 同位置反向力| ÷ (2 × 平均电流)'
    if version == 1:
        return '历史公式：Kt = |峰力 − 同位置反向力| ÷ (4 × 平均电流)'
    return '未识别的推力系数公式版本'


def _pos(row: dict) -> float:
    return float(row["position_mm"])


def _force(row: dict) -> float:
    return float(row["force_N"])


def located_force(row):
    """A fresh reading at its measured ruler position, independently of cruise speed."""
    fresh = row.get('fresh_force')
    if fresh in ('', None):  # Older captures only recorded the combined validity flag.
        fresh = row.get('valid_pair')
    verified = row.get('position_verified')
    if verified in ('', None):
        # Older files recorded a timing or position rejection in the reason column.
        reason = str(row.get('error_reason') or '')
        if '下一测点' in reason or '即时力读取超时' in reason:
            return False
    elif str(verified).strip().lower() not in ('true', '1'):
        return False
    try:
        samples = int(row.get('force_samples', 1))
        return (str(fresh).strip().lower() in ('true', '1')
                and math.isfinite(_pos(row)) and math.isfinite(_force(row))
                and (samples == 1 if row.get('acquisition_mode') == 'continuous_position_trigger' else samples > 0))
    except (KeyError, TypeError, ValueError, OverflowError):
        return False


def _dynamic_roundtrip_pairs(data, chosen):
    """Evaluate measured curves on one grid, without bridging missing triggers.

    Native readings stay in the raw fields and interpolation_sources.  The
    forward/return force fields are the aligned forces used by the equations.
    """
    mode = 'continuous_position_trigger'
    if any(row.get('acquisition_mode') != mode for row in data):
        raise ValueError('连续动摩擦与停稳力数据不能混用')
    groups = {'outbound': {}, 'return': {}}
    for row in data:
        key = round(float(row['target_stroke_mm']), 6)
        if not math.isfinite(key):
            raise ValueError('连续测点目标位置无效')
        if key in groups[row['direction']]:
            raise ValueError('连续测量同一方向目标位置重复')
        groups[row['direction']][key] = row

    def valid(row):
        try:
            return (located_force(row)
                    and float(row.get('step_mm', .3)) > 0
                    and math.isfinite(float(row.get('step_mm', .3))))
        except (KeyError, TypeError, ValueError, OverflowError):
            return False

    def aligned(group, key):
        own = group.get(key)
        if own is None:
            return None, '该方向缺少本测点，禁止插值补点'
        if not valid(own):
            return None, own.get('error_reason') or '本测点无效，禁止插值补点'
        if abs(_pos(own)-key) <= 1e-9:
            return (_force(own), [own]), ''
        ordered = sorted(group.items())
        for (left_target, left), (right_target, right) in zip(ordered, ordered[1:]):
            if own is not left and own is not right:
                continue
            if not valid(left) or not valid(right):
                continue
            step = float(left.get('step_mm', .3))
            if (abs(step-float(right.get('step_mm', .3))) > 1e-9
                    or abs(right_target-left_target-step) > 1e-6):
                continue
            # Retain sequence continuity as well as geometric grid continuity.
            if left.get('point_index') is not None and right.get('point_index') is not None:
                if abs(int(left['point_index'])-int(right['point_index'])) != 1:
                    continue
            x0, x1 = _pos(left), _pos(right)
            if not 0 < x1-x0 <= 2*step+1e-9 or not x0 <= key <= x1:
                continue
            fraction = (key-x0)/(x1-x0)
            return (_force(left)+fraction*(_force(right)-_force(left)), [left, right]), ''
        positions = [_pos(row) for row in group.values() if valid(row)]
        if positions and not min(positions) <= key <= max(positions):
            return None, '该共同位置在本方向实测范围之外，禁止外推'
        return None, '共同位置无相邻有效样本包围，禁止外推或跨漏点插值'

    pairs = []
    keys = sorted(set(groups['outbound']) | set(groups['return']))
    for key in keys:
        pair = dict(cycle=chosen, target_stroke_mm=key, aligned_position_mm=key,
                    acquisition_mode=mode, forward_position_mm='', return_position_mm='',
                    forward_force_N='', return_force_N='', forward_std_N='', return_std_N='',
                    forward_raw_position_mm='', return_raw_position_mm='',
                    forward_raw_force_N='', return_raw_force_N='',
                    cogging_force_N='', friction_force_N='', status=STATUS_INVALID, note='',
                    interpolation_sources={})
        errors = []
        for direction, prefix, label in (('outbound', 'forward', '去程'), ('return', 'return', '回程')):
            raw = groups[direction].get(key)
            if raw is not None:
                for field in ('position_mm', 'force_N'):
                    pair[prefix+'_raw_'+field] = raw.get(field, '')
                pair[prefix+'_position_mm'] = raw.get('position_mm', '')
            value, error = aligned(groups[direction], key)
            if value is None:
                errors.append(label+'：'+error)
                continue
            force, sources = value
            pair[prefix+'_force_N'] = force
            pair['interpolation_sources'][prefix] = [
                {name: source.get(name, '') for name in
                 ('point_index', 'target_stroke_mm', 'position_mm', 'force_N', 'force_seq', 'capture_segment')}
                for source in sources]
        if not errors:
            forward, backward = pair['forward_force_N'], pair['return_force_N']
            pair.update(status=STATUS_PAIRED, cogging_force_N=(forward+backward)/2.,
                        friction_force_N=(forward-backward)/2.,
                        note='去/回程力为共同目标位置的相邻样本插值；原始位置与单次力另存，不做外推')
        else:
            if key not in groups['return'] and key in groups['outbound']:
                pair['status'] = STATUS_WAIT_RETURN
            elif key not in groups['outbound'] and key in groups['return']:
                pair['status'] = STATUS_NO_OUTBOUND
            elif (key in (keys[0], keys[-1])
                    and all(valid(groups[direction][key]) for direction in groups)
                    and all('本方向实测范围之外' in error for error in errors)):
                # A valid first/last trigger can lie just beyond the overlap
                # due to serial read latency. Never extend this exception to
                # invalid/missing triggers or an interior interpolation gap.
                pair['status'] = STATUS_OUTSIDE_COMMON
            pair['note'] = '；'.join(errors)
        pairs.append(pair)
    return pairs


def roundtrip_pairs(rows: list[dict], *, position_tolerance_mm: float = 0.03,
                    cycle: int | None = None) -> list[dict]:
    """按“目标行程”把去程力与回程力配对，输出齿槽力与摩擦力。

    同一位置只在两侧都有有效数据时给值；缺少一侧或数据无效时保留状态，
    绝不补零。只用 cycle=1（生产配置固定一次往返）。
    """
    data = [dict(r) for r in rows if r.get("direction") in ("outbound", "return")]
    if not data:
        return []
    cycles = sorted({int(r.get("cycle") or 1) for r in data})
    chosen = cycles[0] if cycle is None else int(cycle)
    data = [r for r in data if int(r.get("cycle") or 1) == chosen]
    if any(r.get('acquisition_mode') == 'continuous_position_trigger' for r in data):
        return _dynamic_roundtrip_pairs(data, chosen)

    def valid(row: dict) -> bool:
        try:
            return bool(row.get("valid_pair")) and math.isfinite(_force(row)) and math.isfinite(_pos(row))
        except (TypeError, ValueError, KeyError):
            return False

    groups: dict[str, dict[float, dict]] = {"outbound": {}, "return": {}}
    invalid: dict[tuple[str, float], dict] = {}
    for row in data:
        key = round(float(row["target_stroke_mm"]), 6)
        if valid(row):
            groups[row["direction"]][key] = row
        else:
            invalid.setdefault((row["direction"], key), row)

    used_return: set[float] = set()
    matched: dict[float, tuple[dict, dict]] = {}
    for key, forward in groups["outbound"].items():
        if key in groups["return"]:
            matched[key] = (forward, groups["return"][key])
            used_return.add(key)
    # 目标行程应完全相同；若因断点续测产生微小差异，再按实际位置就近配对。
    for key, forward in groups["outbound"].items():
        if key in matched:
            continue
        best = None
        for other, backward in groups["return"].items():
            if other in used_return:
                continue
            gap = abs(_pos(backward) - _pos(forward))
            if gap <= position_tolerance_mm and (best is None or gap < best[0]):
                best = (gap, other)
        if best is not None:
            matched[key] = (forward, groups["return"][best[1]])
            used_return.add(best[1])

    pairs: list[dict] = []
    for key in sorted(set(groups["outbound"]) | set(groups["return"]) | {key for _, key in invalid}):
        forward = groups["outbound"].get(key)
        backward = groups["return"].get(key)
        pair = {"cycle": chosen, "target_stroke_mm": key,
                "forward_position_mm": "", "return_position_mm": "",
                "forward_force_N": "", "return_force_N": "",
                "forward_std_N": "", "return_std_N": "",
                "cogging_force_N": "", "friction_force_N": "",
                "status": STATUS_INVALID, "note": ""}
        if key in matched:
            forward, backward = matched[key]
            gap = abs(_pos(backward) - _pos(forward))
            pair.update(target_stroke_mm=round(float(forward["target_stroke_mm"]), 6))
            if gap > position_tolerance_mm:
                pair.update(status=STATUS_MISMATCH,
                            note=f"去程与回程实际位置相差 {gap:.4f} mm，超过容差 {position_tolerance_mm:g} mm")
            else:
                forward_force, return_force = _force(forward), _force(backward)
                pair.update(status=STATUS_PAIRED,
                            forward_position_mm=_pos(forward), return_position_mm=_pos(backward),
                            forward_force_N=forward_force, return_force_N=return_force,
                            forward_std_N=forward.get("force_std_N", ""),
                            return_std_N=backward.get("force_std_N", ""),
                            cogging_force_N=(forward_force + return_force) / 2.0,
                            friction_force_N=(forward_force - return_force) / 2.0)
        elif forward is not None:
            if ("return", key) in invalid:
                reason = invalid[("return", key)].get("error_reason", "")
                pair.update(status=STATUS_INVALID, forward_position_mm=_pos(forward),
                            forward_force_N=_force(forward), forward_std_N=forward.get("force_std_N", ""),
                            note="回程该测点无效：" + (reason or "未记录原因"))
            else:
                pair.update(status=STATUS_WAIT_RETURN, forward_position_mm=_pos(forward),
                            forward_force_N=_force(forward), forward_std_N=forward.get("force_std_N", ""),
                            note="回程尚未完成该测点")
        elif backward is not None:
            if ("outbound", key) in invalid:
                reason = invalid[("outbound", key)].get("error_reason", "")
                pair.update(status=STATUS_INVALID, return_position_mm=_pos(backward),
                            return_force_N=_force(backward), return_std_N=backward.get("force_std_N", ""),
                            note="去程该测点无效：" + (reason or "未记录原因"))
            else:
                pair.update(status=STATUS_NO_OUTBOUND, return_position_mm=_pos(backward),
                            return_force_N=_force(backward), return_std_N=backward.get("force_std_N", ""),
                            note="去程没有该测点的有效数据")
        else:
            reasons = [invalid[(direction, key)].get("error_reason", "")
                       for direction in ("outbound", "return") if (direction, key) in invalid]
            pair["note"] = "；".join(r for r in reasons if r) or "去程与回程都没有有效数据"
        pairs.append(pair)
    return pairs


def pair_summary(pairs: list[dict]) -> dict:
    counts: dict[str, int] = {}
    for pair in pairs:
        counts[pair["status"]] = counts.get(pair["status"], 0) + 1
    return {"total": len(pairs), "paired": counts.get(STATUS_PAIRED, 0),
            "by_status": counts}


def _linfit(xs: list[float], ys: list[float]) -> tuple[float, float, float]:
    n = len(xs)
    mean_x, mean_y = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mean_x) ** 2 for x in xs)
    sxy = sum((x - mean_x) * (y - mean_y) for x, y in zip(xs, ys))
    if sxx <= 0:
        raise ValueError("自变量没有变化，无法拟合")
    slope = sxy / sxx
    intercept = mean_y - slope * mean_x
    ss_tot = sum((y - mean_y) ** 2 for y in ys)
    ss_res = sum((y - (slope * x + intercept)) ** 2 for x, y in zip(xs, ys))
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 0 else 0.0
    return slope, intercept, r2


def thrust_force_value(level):
    """New captures fit per-current force differences; historical rows retain raw force."""
    force = float(level.get('force_N'))
    if level.get('baseline_method') == 'per_current':
        baseline = float(level.get('baseline_force_N'))
        if not math.isfinite(baseline):
            raise ValueError('本档 F0 无效')
        return force - baseline
    return force


def fit_thrust(levels: list[dict], *, min_points: int = 3, min_span_a: float = 1.0,
               min_r2: float = 0.90) -> dict:
    """新采集使用每档 F-F0 拟合 Kt；历史记录保留原始力拟合。"""
    usable = []
    for level in levels:
        try:
            iq, force = float(level.get("iq_A")), thrust_force_value(level)
        except (TypeError, ValueError):
            continue
        if level.get("valid") is False or not (math.isfinite(iq) and math.isfinite(force)):
            continue
        usable.append((iq, force))
    result = {"kt_N_per_A": "", "intercept_N": "", "r2": "", "points": len(usable),
              "iq_span_A": (max(i for i, _ in usable) - min(i for i, _ in usable)) if usable else 0.0,
              "valid": False, "reason": ""}
    methods = {l.get('baseline_method', 'legacy') for l in levels}
    result['force_basis'] = 'per_current_delta' if methods == {'per_current'} else 'legacy_raw'
    if len(methods) > 1:
        result['reason'] = '不能混用共用基线与每档独立 F0 数据'
        return result
    # Keep a mathematically possible fit visible even when its quality gates
    # fail. Quality flags must not silently remove a position from the chart.
    if len(usable) < 2:
        result["reason"] = f"有效电流点只有 {len(usable)} 个，至少需要2个不同电流点才能拟合"
        return result
    try:
        slope, intercept, r2 = _linfit([x for x, _ in usable], [y for _, y in usable])
    except ValueError as exc:
        result["reason"] = str(exc)
        return result
    result.update(kt_N_per_A=slope, intercept_N=intercept, r2=r2)
    reasons = []
    if len(usable) < min_points:
        reasons.append(f"有效电流点只有 {len(usable)} 个，少于要求的 {min_points} 个")
    if result["iq_span_A"] < min_span_a:
        reasons.append(f"实际 iq 跨度 {result['iq_span_A']:.3f} A 小于要求的 {min_span_a:g} A")
    if r2 < min_r2:
        reasons.append(f"线性度 R²={r2:.3f} 低于 {min_r2:g}，拟合不可靠")
    if reasons:
        result["reason"] = '；'.join(reasons)
        return result
    result["valid"] = True
    return result


def thrust_fit_available(fit):
    """A drawable numerical fit; this deliberately does not mean quality_valid."""
    try:
        return all(math.isfinite(float(fit[key])) for key in ('kt_N_per_A','intercept_N','r2'))
    except (KeyError,TypeError,ValueError):
        return False


def level_table(levels: list[dict], *,
                position_name: str = "", target_mm: float | None = None,
                position_mm: float | None = None) -> list[dict]:
    """把四档原始点整理成导出表；0 A 档作为基线，不做 F/iq。"""
    legacy_baseline = next((float(l["force_N"]) for l in levels
                     if l.get("iq_set_A") == 0 and l.get("valid")), None)
    rows = []
    for level in levels:
        baseline = level.get('baseline_force_N') if level.get('baseline_method') == 'per_current' else legacy_baseline
        iq_set = level.get("iq_set_A")
        iq = level.get("iq_A")
        force = level.get("force_N")
        valid = bool(level.get("valid")) and iq not in ("", None) and force not in ("", None)
        delta_force = ""
        point_kt = ""
        if valid and baseline is not None:
            delta_force = float(force) - baseline
            if abs(float(iq)) > 1e-6:
                point_kt = delta_force / float(iq)
        rows.append({
            "position": position_name,
            "target_mm": "" if target_mm is None else target_mm,
            "position_mm": "" if position_mm is None else position_mm,
            "iq_set_A": iq_set,
            "iq_A": iq if valid else "",
            "force_N": force if valid else "",
            "baseline_force_N": "" if baseline is None else baseline,
            "delta_force_N": delta_force,
            "point_kt_N_per_A": point_kt,
            "valid": valid,
            "note": level.get("note", ""),
        })
    return rows


PAIR_FIELDS = [
    ("target_stroke_mm", "目标行程mm"),
    ("forward_position_mm", "去程实际位置mm"),
    ("return_position_mm", "回程实际位置mm"),
    ("forward_force_N", "去程力N"),
    ("return_force_N", "回程力N"),
    ("forward_std_N", "去程力标准差N"),
    ("return_std_N", "回程力标准差N"),
    ("cogging_force_N", "齿槽力N"),
    ("friction_force_N", "摩擦力N"),
    ("status", "配对状态"),
    ("note", "说明"),
    ("aligned_position_mm", "共同计算位置mm"),
    ("forward_raw_position_mm", "去程原始单次位置mm"),
    ("return_raw_position_mm", "回程原始单次位置mm"),
    ("forward_raw_force_N", "去程原始单次力N"),
    ("return_raw_force_N", "回程原始单次力N"),
]

THRUST_FIELDS = [
    ("position", "位置"),
    ("target_mm", "目标位置mm"),
    ("position_mm", "实际位置mm"),
    ("iq_set_A", "设定电流A"),
    ("iq_A", "实际iq_A"),
    ("force_N", "推力N"),
    ("baseline_force_N", "0A基线N"),
    ("delta_force_N", "相对0A力差N"),
    ("point_kt_N_per_A", "该点系数N/A"),
    ("kt_N_per_A", "位置推力系数N/A"),
    ("fit_points", "拟合点数"),
    ("fit_r2", "拟合R²"),
    ("method", "计算方法"),
    ("valid", "数据有效性"),
    ("note", "说明"),
]


def _format(value) -> str:
    if value is None:
        return ""
    if isinstance(value, bool):
        return "有效" if value else "无效"
    if isinstance(value, float):
        return format(value, ".10g")
    return str(value)


def write_csv(path: Path, rows: list[dict], fields: list[tuple[str, str]]) -> Path:
    """UTF-8 BOM 便于 Excel 直接打开；列顺序与表头由 fields 决定。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8-sig", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow([title for _, title in fields])
        for row in rows:
            writer.writerow([_format(row.get(key)) for key, _ in fields])
    return path
