"""Import a simulated optimal electrical-angle table theta_sim(x) and convert it
to the board's 0.1 mm residual LUT (0.1 mrad units) on top of nominal K*x + B."""
from __future__ import annotations

from bisect import bisect_left
import csv
import math
from pathlib import Path
from statistics import fmean

from prod_position_protocol import ELEC_LUT_MAX_POINTS, elec_lut_crc


def _interp(curve, x):
    if not curve:
        return 0.0
    if x <= curve[0][0]:
        return curve[0][1]
    if x >= curve[-1][0]:
        return curve[-1][1]
    idx = bisect_left(curve, (x, -math.inf))
    if idx < len(curve) and curve[idx][0] == x:
        return curve[idx][1]
    x0, y0 = curve[idx - 1]
    x1, y1 = curve[idx]
    if x1 == x0:
        return y0
    return y0 + (y1 - y0) * ((x - x0) / (x1 - x0))


def _read_rows(path: Path):
    suffix = path.suffix.lower()
    if suffix == '.xlsx':
        try:
            import openpyxl
        except ImportError as exc:
            raise RuntimeError('当前运行环境未安装 openpyxl，请先将仿真表另存为 CSV 或 TXT 文件') from exc
        wb = openpyxl.load_workbook(path, read_only=True, data_only=True)
        ws = wb.active
        return [list(row) for row in ws.iter_rows(values_only=True)]

    text = path.read_text(encoding='utf-8-sig', errors='replace')
    lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
    if not lines:
        raise ValueError('仿真电角度表文件为空')
    sample = '\n'.join(lines[:10])
    delimiter = ',' if ',' in sample else ('\t' if '\t' in sample else None)
    rows = []
    if delimiter:
        for row in csv.reader(lines, delimiter=delimiter):
            rows.append([c.strip() for c in row])
    else:
        for ln in lines:
            rows.append(ln.split())
    return rows


def load_sim_elec_angle_table(path, *, unit='auto', pos_sign=1.0, pos_offset_mm=0.0):
    """Load a 2-column (position_mm, elec_angle) simulation file.

    Returns dict with sorted, unwrapped (pos_mm, angle_rad) pairs and detected unit.
    """
    p = Path(path)
    if not p.is_file():
        raise FileNotFoundError(f'未找到仿真电角度表：{p}')
    raw_rows = _read_rows(p)
    header_hint = ''
    pairs = []
    for row in raw_rows:
        nums = []
        for cell in row:
            if cell is None or cell == '':
                continue
            try:
                v = float(cell)
                if math.isfinite(v):
                    nums.append(v)
            except (TypeError, ValueError):
                if not pairs:
                    header_hint += ' ' + str(cell).lower()
            if len(nums) >= 2:
                break
        if len(nums) >= 2:
            pairs.append((float(pos_sign) * nums[0] + float(pos_offset_mm), nums[1]))
    if len(pairs) < 2:
        raise ValueError('仿真表有效数值行不足 2 行（需前两列为：位置 mm、电角度）')

    pairs.sort(key=lambda t: t[0])
    merged = []
    for x, a in pairs:
        if merged and abs(x - merged[-1][0]) < 1e-9:
            merged[-1][1].append(a)
        else:
            merged.append([x, [a]])
    xs = [m[0] for m in merged]
    angs = [fmean(m[1]) for m in merged]

    if xs[-1] - xs[0] < 1.0:
        raise ValueError(f'仿真表位置跨度过小（{xs[0]:.3f} ~ {xs[-1]:.3f} mm）')

    u = str(unit).lower()
    if u in ('deg', 'degree', '度'):
        resolved_unit = 'deg'
    elif u in ('rad', 'radian', '弧度'):
        resolved_unit = 'rad'
    else:
        max_abs = max(abs(a) for a in angs)
        if 'rad' in header_hint or '弧度' in header_hint:
            resolved_unit = 'rad'
        elif 'deg' in header_hint or '°' in header_hint or '度' in header_hint or max_abs > 10.0:
            resolved_unit = 'deg'
        else:
            resolved_unit = 'rad'

    rad_raw = [math.radians(a) if resolved_unit == 'deg' else a for a in angs]
    rad_u = [rad_raw[0]]
    for i in range(1, len(rad_raw)):
        rad_u.append(rad_u[-1] + math.remainder(rad_raw[i] - rad_u[-1], math.tau))

    return dict(
        path=str(p),
        name=p.name,
        unit=resolved_unit,
        pos_sign=float(pos_sign),
        pos_offset_mm=float(pos_offset_mm),
        points=list(zip(xs, rad_u)),
        pos_min_mm=xs[0],
        pos_max_mm=xs[-1],
    )


def build_elec_lut_from_sim(sim_data, *, k_base_rad_per_mm, datum):
    """Convert unwrapped theta_sim(x) into board 0.1 mm residual table relative to k_base * x.

    With delta(x) = theta_sim(x) - (k_base * x + c0), the board evaluates:
      theta_e(x) = k_base * x + B + delta(x) = theta_sim(x) + (B - c0),
    so sweeping scalar B via normal B-sweep directly sweeps the simulation table's offset.
    """
    pts = sim_data['points']
    if len(pts) < 2:
        raise ValueError('仿真表点数不足')
    k_base = float(k_base_rad_per_mm)
    if not math.isfinite(k_base):
        raise ValueError('基准斜率 K 无效')

    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]

    mx, my = fmean(xs), fmean(ys)
    denom = sum((x - mx) ** 2 for x in xs)
    k_sim = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / denom if denom > 1e-9 else k_base
    sim_period_mm = math.tau / abs(k_sim) if abs(k_sim) > 1e-6 else 0.0

    raw_res = [y - k_base * x for x, y in zip(xs, ys)]
    c0 = fmean(raw_res)
    res_curve = [(x, r - c0) for x, r in zip(xs, raw_res)]

    idx_lo = int(math.floor(xs[0] * 10.0 + 1e-6))
    idx_hi = int(math.ceil(xs[-1] * 10.0 - 1e-6))
    if idx_hi - idx_lo + 1 < 2:
        raise ValueError('仿真表生成的 0.1 mm 网格点数不足')
    if idx_hi - idx_lo + 1 > ELEC_LUT_MAX_POINTS:
        raise ValueError(f'仿真表跨度 {xs[-1] - xs[0]:.2f} mm 超过板端电角度表上限 ({(ELEC_LUT_MAX_POINTS - 1) * 0.1:.1f} mm)')

    deltas = []
    res_deg_list = []
    grid_points = []
    for idx in range(idx_lo, idx_hi + 1):
        xb = idx * 0.1
        r_rad = _interp(res_curve, xb)
        if abs(r_rad) > 3.2:
            raise ValueError(
                f'仿真表在 x={xb:.1f} mm 处相对基准 Kx 偏差达 {math.degrees(r_rad):+.1f}°，'
                f'超出 ±183° 存储上限（请检查单位 度/弧度 或 位置方向是否取反）'
            )
        q = max(-32000, min(32000, int(round(r_rad * 10000.0))))
        deltas.append(q)
        d_deg = math.degrees(q * 1e-4)
        res_deg_list.append(d_deg)
        grid_points.append((round(xb, 3), d_deg))

    rms_deg = math.sqrt(sum(d * d for d in res_deg_list) / len(res_deg_list))
    max_deg = max(abs(d) for d in res_deg_list)

    table = dict(
        datum=int(datum),
        first_index=int(idx_lo),
        step_mm=0.1,
        unit_rad=1e-4,
        delta_01mrad=deltas,
        source_file=sim_data.get('name', ''),
        k_base_rad_per_mm=k_base,
        c0_rad=c0,
    )
    table['crc32'] = elec_lut_crc(table)
    return dict(
        table=table,
        count=len(deltas),
        pos_min_mm=idx_lo * 0.1,
        pos_max_mm=idx_hi * 0.1,
        k_sim_rad_per_mm=k_sim,
        sim_period_mm=sim_period_mm,
        residual_rms_deg=rms_deg,
        residual_max_deg=max_deg,
        grid_points=grid_points,
    )
