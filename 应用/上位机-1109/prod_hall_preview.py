"""Display-only previews from committed Hall/force points; never export coefficients."""
from __future__ import annotations

import math
import numpy as np

from prod_analysis import roundtrip_pairs
from prod_calibration import prepare_points
from prod_force_speed_comparison import speed_palette


def preview_point(point, samples, profile, force=None, *, current_limit=30., require_raw_frames=False):
    """Carry the same per-frame averaged basis as final analysis, without changing CSV rows."""
    row = dict(point)
    if force is not None:
        row['force'] = dict(force)
    try:
        matrix, _truth, _phases, _directions = prepare_points(
            [point], samples, profile, current_limit=current_limit,
            require_raw_frames=require_raw_frames,
            acquisition_mode=point.get('acquisition_mode'))
        row['preview_basis'] = matrix[0].tolist()
    except (ValueError, TypeError, KeyError, OverflowError, ZeroDivisionError) as exc:
        # A display calculation must not turn a successfully committed point
        # into a failed acquisition or change the final validation rules.
        row['preview_error'] = str(exc)
    if samples and samples[0].get('board_raw_position_mm') is not None:
        row['board_raw_position_mm'] = float(samples[0]['board_raw_position_mm'])
    return row


def restore_preview(points, samples, profile, forces, **kwargs):
    groups = {}
    for sample in samples:
        groups.setdefault(int(sample['point_index']), []).append(sample)
    force_by_index = {int(row['point_index']): row for row in forces}
    return [preview_point(row, groups.get(int(row['point_index']), []), profile,
                          force_by_index.get(int(row['point_index'])), **kwargs)
            for row in points]


def _valid_force(row):
    valid = row.get('valid_pair')
    return valid is True or str(valid).lower() in ('true', '1')


def live_preview(rows, *, position_tolerance_mm=.03, speed_mm_s=1.):
    """Fit only currently acquired outbound points; return points only validate it."""
    unique = {int(row['point_index']): row for row in rows}
    rows = [unique[index] for index in sorted(unique)]
    force_rows = []
    usable = []
    for row in rows:
        force = row.get('force')
        if force:
            try:
                target = float(force['target_stroke_mm'])
                if math.isfinite(target):
                    valid = _valid_force(force)
                    if valid:
                        valid = all(math.isfinite(float(force[key])) for key in ('position_mm', 'force_N'))
                    force_rows.append(dict(force, valid_pair=valid))
            except (KeyError, ValueError, TypeError):
                pass
        try:
            values = [float(row[key]) for key in ('magnetic_relative_mm', 'source_hall_position_mm')]
            if (all(math.isfinite(value) for value in values) and int(row['cycle']) == 1
                    and row['direction'] in ('outbound', 'return')):
                usable.append(row)
        except (KeyError, ValueError, TypeError):
            pass

    force_series = []
    palette = speed_palette(speed_mm_s)
    for direction, label, dash in [('outbound', '去程实测力', None), ('return', '回程实测力', (6, 3))]:
        force_series.append(dict(name=label, color=palette.contrast, dash=dash, points=[
            (float(row['position_mm']), float(row['force_N'])) for row in force_rows if row['direction'] == direction and _valid_force(row)]))
    pairs = [pair for pair in roundtrip_pairs(force_rows, position_tolerance_mm=position_tolerance_mm, cycle=1)
             if pair['status'] == '已配对']
    for key, label, dash in [('cogging_force_N', '齿槽力', None), ('friction_force_N', '摩擦力', (6, 3))]:
        force_series.append(dict(name=label, color=palette.force, dash=dash, points=[(p['target_stroke_mm'], p[key]) for p in pairs]))

    series = []
    fit_rows = []
    anchor = next((row for row in usable if row['direction'] == 'outbound'), None)
    message = ('已记录回程霍尔，待零点→另一端的去程测点到达后统一拟合'
               if usable and anchor is None else '等待首个去程测点')
    if any('board_raw_position_mm' in row for row in usable):
        for direction, label, color in [('outbound','去程',palette.force),('return','回程',palette.contrast)]:
            series.append(dict(name=label+'实测误差', color=color, points=[
                (float(r['magnetic_relative_mm']), r['board_raw_position_mm']-float(r['magnetic_relative_mm']))
                for r in usable if r['direction']==direction and 'board_raw_position_mm' in r]))
        message = '显示板端原始霍尔位置减磁栅真值；完整往返后生成 0.1 mm 表和回程验证'
    elif anchor is not None:
        offset = float(anchor['source_hall_position_mm']) - float(anchor['magnetic_relative_mm'])
        for direction, label, color in [('outbound', '去程修正前', palette.force), ('return', '回程修正前', palette.contrast)]:
            series.append(dict(name=label, color=color, dash=(6, 3), points=[
                (float(row['magnetic_relative_mm']), float(row['source_hall_position_mm']) - offset
                 - float(row['magnetic_relative_mm'])) for row in usable if row['direction'] == direction]))
        for row in usable:
            basis = row.get('preview_basis')
            if basis is not None and len(basis) == 6 and np.all(np.isfinite(basis)):
                fit_rows.append(row)
        outbound_count = sum(row['direction'] == 'outbound' for row in fit_rows)
        message = f'霍尔六参数预览等待足够测点（有效去程 {outbound_count} / 至少 6 点）'
        if outbound_count >= 6:
            matrix = np.asarray([row['preview_basis'] for row in fit_rows], dtype=float)
            truth = np.asarray([float(row['magnetic_relative_mm']) for row in fit_rows])
            outbound = np.asarray([row['direction'] == 'outbound' for row in fit_rows])
            matrix[:, 1] -= offset
            try:
                coefficients, _, rank, singular = np.linalg.lstsq(matrix[outbound], truth[outbound], rcond=None)
                if rank != 6 or singular[-1] <= 0 or singular[0] / singular[-1] > 1e8:
                    message = '霍尔相位覆盖暂不足，继续采集后更新拟合预览'
                else:
                    # The same float32 representation as the final fit, but no
                    # parameter/result object is modified or sent to the board.
                    firmware = np.asarray([float(f'{c:.12g}') for c in coefficients], dtype=np.float32).astype(float)
                    errors = matrix @ firmware - truth
                    if not np.all(np.isfinite(errors)):
                        raise ValueError('拟合产生非有限数')
                    for direction, label, color in [('outbound', '去程临时拟合', palette.force), ('return', '回程临时验证', palette.contrast)]:
                        series.append(dict(name=label, color=color, points=[
                            (float(x), float(error)) for row, x, error in zip(fit_rows, truth, errors)
                            if row['direction'] == direction]))
                    message = f'霍尔临时六参数拟合：{outbound_count} 个去程点；最终结果以完整往返核验为准'
            except (np.linalg.LinAlgError, ValueError, FloatingPointError):
                message = '霍尔拟合暂不可用，继续显示原始误差'
        rejected = sum(bool(row.get('preview_error')) for row in usable)
        if rejected:
            message += f'；{rejected} 点未通过逐帧预览核验'
    force_note = f'已配对 {len(pairs)} 点' if pairs else '实测力已更新，等待另一方向配对齿槽力与摩擦力'
    return dict(hall_series=series, force_series=force_series,
                message=message + '；' + force_note, paired_count=len(pairs))
