"""Host-side position from the two measured Hall ADC channels when board angle folds."""
import math

import numpy as np

from prod_calibration import hall_return_limits, is_medium_hall_motor

TABLE_FILE = '上位机双通道霍尔位置表.csv'
STEP_MM = 0.1
# A distinct position one force-trigger interval away must remain distinguishable.
TRIGGER_MM = 0.3
PATH_ERROR = '双通道霍尔轨迹有缺档或相邻位置的 ADC 无法区分，请核对两路原始信号'


def valid_path(table):
    try:
        positions = np.asarray(table['position_mm'], dtype=float)
        adc = np.asarray(table['adc'], dtype=float)
        counts = table['outbound_counts']
        if table['version'] == 2:
            ref = table['outbound_zero']
            if (type(ref['frames']) is not int or ref['frames'] < 5
                    or not -STEP_MM <= ref['offset_mm'] <= STEP_MM
                    or not math.isclose(ref['offset_mm'], ref['scale_mm'] - ref['projected_mm'], abs_tol=1e-12)):
                return False
        elif table['version'] != 1:
            return False
        return bool(table['step_mm'] == STEP_MM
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


def _outbound_zero(pairs, adc, table, start_mm):
    """Reference the mean single-frame output to the stationary ruler at departure."""
    indices = []
    for i, (leg, _, x, t, seq) in enumerate(pairs):
        if leg != 'outbound':
            if indices:
                break
            continue
        if not indices:
            if abs(x - start_mm) > STEP_MM / 2:
                return None
            first_x = x
        elif (abs(x - first_x) > .001 or seq != previous_seq + 1
              or not 0 < t - previous_t <= .1):
            break
        indices.append(i)
        previous_t, previous_seq = t, seq
    # Require sustained readings at the same ruler position before using them as a reference.
    if len(indices) < 5 or pairs[indices[-1]][3] - pairs[indices[0]][3] < .1:
        return None
    scale = float(np.mean([pairs[i][2] for i in indices]))
    projected = float(np.mean(position_from_adc(table, [adc[i] for i in indices])))
    offset = scale - projected
    if abs(offset) > STEP_MM:
        raise ValueError('中电机去程起点的霍尔位置与停稳磁栅相差超过 0.1 mm，请复核工件零点')
    return dict(frames=len(indices), scale_mm=scale, projected_mm=projected, offset_mm=offset)


def fit_path(pairs, adc, config, *, motor_size=None, retained_prefix=False):
    """Fit only outbound measurements, in consecutive magnetic-scale bins."""
    groups = {}
    for sample, reading in zip(pairs, adc, strict=True):
        direction, _, position, _, _ = sample
        if direction == 'outbound':
            index = math.floor(position / STEP_MM + .5)
            groups.setdefault(index, []).append((position, *reading))
    bins = [groups[index] for index in sorted(groups)]
    centers = [np.median(samples, axis=0) for samples in bins]
    medium = is_medium_hall_motor(config.get('motor_size'), config.get('source_motor_size'), motor_size)
    if (medium or retained_prefix) and len(centers) >= 2:
        # Quantized samples can have identical component medians in neighboring
        # bins. Only those knots use the mean of their own measured ADC frames.
        tied = np.flatnonzero(np.all(np.diff(np.asarray(centers)[:, 1:], axis=0) == 0, axis=1))
        for i in np.union1d(tied, tied + 1):
            centers[i][1:] = np.mean(bins[i], axis=0)[1:]
    table = dict(version=1, step_mm=STEP_MM, datum=config['position_datum'],
                 zero_rad=config['position_zero_rad'], node=config['can_motor_id'],
                 position_mm=[float(c[0]) for c in centers],
                 adc=[c[1:].tolist() for c in centers],
                 outbound_counts=[len(samples) for samples in bins])
    if not valid_path(table):
        raise ValueError(PATH_ERROR)
    if medium and config.get('start_mm') is not None:
        reference = _outbound_zero(pairs, adc, table, config['start_mm'])
        if reference is not None:
            table.update(version=2, outbound_zero=reference)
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
    if table['version'] == 2:
        result += table['outbound_zero']['offset_mm']
    return result


def validation_limits(settings, *sizes):
    return hall_return_limits(settings, *sizes, caps=(STEP_MM, TRIGGER_MM))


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
        profile = result.get('profile') or {}
        sizes = (recipe.get('profile'), recipe.get('motor_size'),
                 profile.get('motor_size') if isinstance(profile, dict) else None)
        if table['version'] == 2:
            if not isinstance(profile, dict) or not is_medium_hall_motor(*sizes):
                return False
            pairs = list(zip(direction, series['raw_mm'], position, series['hall_mono_s'],
                             series['hall_seq'], strict=True))
            config = dict(can_motor_id=table['node'], position_datum=table['datum'],
                          position_zero_rad=table['zero_rad'], start_mm=travel[0], motor_size='中电机')
            if fit_path(pairs, data, config) != table:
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
        rmse_limit, max_limit = validation_limits(recipe.get('settings', {}), *sizes)
        saved = result['metrics']['return_validation']['after']
        return (math.isfinite(rmse) and math.isfinite(maximum)
                and math.isclose(rmse, saved['rmse_mm'], abs_tol=1e-10)
                and math.isclose(maximum, saved['max_abs_mm'], abs_tol=1e-10)
                and (rmse_limit is None or rmse <= rmse_limit)
                and (max_limit is None or maximum <= max_limit))
    except (KeyError, TypeError, ValueError, IndexError, OverflowError):
        return False

