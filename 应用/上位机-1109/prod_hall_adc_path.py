"""Host-side position from the two measured Hall ADC channels when board angle folds."""
import math

import numpy as np


TABLE_FILE = '上位机双通道霍尔位置表.csv'
STEP_MM = 0.1
# A distinct position one force-trigger interval away must remain distinguishable.
TRIGGER_MM = 0.3


def valid_path(table):
    try:
        positions = np.asarray(table['position_mm'], dtype=float)
        adc = np.asarray(table['adc'], dtype=float)
        counts = table['outbound_counts']
        return bool(table['version'] == 1 and table['step_mm'] == STEP_MM
                    and table['datum'] >> 16 == 0x4C55 and math.isfinite(table['zero_rad'])
                    and positions.ndim == 1 and 2 <= len(positions) <= 801
                    and len(counts) == len(positions) and all(type(n) is int and n > 0 for n in counts)
                    and np.all(np.isfinite(positions)) and np.all(np.diff(positions) > 0)
                    and np.all(np.diff(np.floor(positions / STEP_MM + .5)) == 1)
                    and adc.shape == (len(positions), 2)
                    and np.all((adc >= 0) & (adc <= 4095))
                    and np.all(np.any(np.diff(adc, axis=0) != 0, axis=1)))
    except (KeyError, TypeError, ValueError, OverflowError):
        return False


def fit_path(pairs, adc, config):
    """Fit only outbound measurements, in consecutive magnetic-scale bins."""
    groups = {}
    for sample, reading in zip(pairs, adc, strict=True):
        direction, _, position, _, _ = sample
        if direction == 'outbound':
            index = math.floor(position / STEP_MM + .5)
            groups.setdefault(index, []).append((position, *reading))
    centers = [np.median(groups[index], axis=0) for index in sorted(groups)]
    table = dict(version=1, step_mm=STEP_MM, datum=config['position_datum'],
                 zero_rad=config['position_zero_rad'], node=config['can_motor_id'],
                 position_mm=[float(c[0]) for c in centers],
                 adc=[c[1:].tolist() for c in centers],
                 outbound_counts=[len(groups[i]) for i in sorted(groups)])
    if not valid_path(table):
        raise ValueError('双通道霍尔轨迹有缺档或相邻位置的 ADC 无法区分，请核对两路原始信号')
    return table


def position_from_adc(table, readings):
    """Project ADC readings onto measured line segments, without scale or direction at inference."""
    adc = np.asarray(readings, dtype=float)
    if (adc.ndim != 2 or adc.shape[1] != 2
            or not np.all((adc >= 0) & (adc <= 4095)) or not valid_path(table)):
        raise ValueError('双通道位置表或原始 12 位 ADC 无效')
    centers = np.asarray(table['adc'])
    x = np.asarray(table['position_mm'])
    segments = np.diff(centers, axis=0)
    length_sq = (segments * segments).sum(axis=1)
    result = np.empty(len(adc))
    for start in range(0, len(adc), 128):
        batch = adc[start:start+128]
        delta = batch[:, None, :] - centers[:-1]
        fraction = np.clip(np.einsum('bsi,si->bs', delta, segments) / length_sq, 0, 1)
        residual = delta - fraction[:, :, None] * segments
        distance = np.sqrt(np.einsum('bsi,bsi->bs', residual, residual))
        nearest = np.argmin(distance, axis=1)
        row = np.arange(len(batch))
        positions = x[:-1] + fraction * np.diff(x)
        # One ADC count of uncertainty must not switch to another trigger position.
        # A broad single minimum is one branch. Distinct local minima indicate competing branches.
        minima = np.ones(distance.shape, dtype=bool)
        minima[:, 1:] &= distance[:, 1:] <= distance[:, :-1]
        minima[:, :-1] &= distance[:, :-1] <= distance[:, 1:]
        possible = minima & (distance <= distance[row, nearest, None] + 1.)
        span = (np.where(possible, positions, -np.inf).max(axis=1)
                - np.where(possible, positions, np.inf).min(axis=1))
        if np.any(span >= TRIGGER_MM):
            raise ValueError('两路霍尔 ADC 在相隔至少 0.3 mm 的位置仍有重叠，请检查传感器安装与有效行程')
        result[start:start+len(batch)] = positions[row, nearest]
    return result


def validation_limits(settings):
    limits = []
    for field, maximum in (('hall_validation_rmse_mm', STEP_MM), ('hall_validation_max_mm', TRIGGER_MM)):
        value = settings.get(field)
        if value is not None and (not math.isfinite(float(value)) or float(value) <= 0):
            raise ValueError('回程验收门限无效')
        limits.append(min(float(value), maximum) if value is not None else maximum)
    return limits


def verified_result(result):
    """Check the stored table against its paired return frames before advancing."""
    try:
        table = result['host_adc_path']
        recipe = result.get('recipe') or {}
        if (not valid_path(table) or result.get('position_lut') or result.get('firmware_coefficients')
                or table['datum'] != result['comparison_frame']['datum']
                or (recipe and recipe['motor_id'] != table['node'])):
            return False
        series = result['series']
        data = np.asarray(series['adc'])
        position = np.asarray(series['position_mm'], dtype=float)
        direction = np.asarray(series['direction'])
        corrected = np.asarray(series['corrected_mm'], dtype=float)
        if (position.ndim != 1 or direction.shape != position.shape or corrected.shape != position.shape
                or data.shape != (len(position), 2) or not np.all(np.isfinite(position))
                or not np.all(np.isin(direction, ('outbound', 'return')))):
            return False
        travel = result['validation_stroke_mm']
        if len(travel) != 2 or not all(math.isfinite(x) for x in travel) or travel[0] == travel[1]:
            return False
        for leg in ('outbound', 'return'):
            x = position[direction == leg]
            if len(x) < 2 or any(np.min(np.abs(x-end)) > STEP_MM for end in travel):
                return False
        estimated = position_from_adc(table, data)
        if not np.allclose(estimated, corrected, rtol=0, atol=1e-8):
            return False
        returning = direction == 'return'
        error = estimated[returning] - position[returning]
        rmse, maximum = float(np.sqrt(np.mean(error**2))), float(np.max(np.abs(error)))
        limits = validation_limits(recipe.get('settings', {}))
        saved = result['metrics']['return_validation']['after']
        return (math.isclose(rmse, saved['rmse_mm'], abs_tol=1e-10)
                and math.isclose(maximum, saved['max_abs_mm'], abs_tol=1e-10)
                and rmse <= limits[0] and maximum <= limits[1])
    except (KeyError, TypeError, ValueError, IndexError, OverflowError):
        return False

