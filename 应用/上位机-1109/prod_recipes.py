"""生产工件参数：规格与固件口径一致，机械参数继承台架配置。"""
from __future__ import annotations
import copy
import math
import re
from prod_dynamic_speed import resolve_speed

PROFILES = {
    'large': dict(label='大电机', motor_ids=[3, 6], default_id=3, pitch_mm=13.),
    'medium': dict(label='中电机', motor_ids=[2, 5], default_id=2, pitch_mm=17.),
    'small': dict(label='小电机', motor_ids=[1, 2, 4], default_id=1, pitch_mm=12.4),
}
# Initial small-motor automatic-zero reference.  It is the mean of the four
# saved small-motor zero references (1526.892, 1527.087, 1526.891, 1526.723),
# shifted 1.5 mm toward the negative direction as requested.
# Keep this in the main application source; historical result folders remain
# read-only evidence and are never edited by the UI workflow.
SMALL_AUTO_ZERO_REFERENCE_MM = sum((1526.892, 1527.087, 1526.891, 1526.723)) / 4 - 1.5
# Initial large-motor automatic-zero reference.  It is the mean of the five
# saved large-motor zero references (1538.914, 1535.367, 1536.001, 1536.640,
# 1535.857), shifted 1.5 mm toward the negative direction.  Historical result
# folders remain read-only evidence.
LARGE_AUTO_ZERO_REFERENCE_MM = sum((1538.914, 1535.367, 1536.001, 1536.640, 1535.857)) / 5 - 1.5
HALL_MIN_TRAVEL_MM = {'small': 12.4, 'medium': 16.95}
THRUST_POSITION_COUNT = 8
TASKS = {'hall': '齿槽力·动摩擦力与霍尔位置查表', 'phase_hall': '电流对霍尔影响',
         'elec_alignment': '电角度标定', 'thrust_scan': '推力系数测量'}
LEGACY_TASKS = {'thrust': '八位置推力系数（历史单项记录）', 'force':'齿槽力与摩擦力（历史单项记录）'}
# Small motors use four equal intervals from 0 A to the 2 A ceiling.  Keep
# the 0 A baseline because the thrust fit compares powered force with the
# unpowered force at each position.
SMALL_THRUST_IQ_LEVELS_A = [0.0, 0.5, 1.0, 1.5, 2.0]


def thrust_position_plan(travel_mm):
    """Return eight equally spaced thrust-measurement positions, including ends."""
    length = float(travel_mm)
    denominator = THRUST_POSITION_COUNT - 1
    return [(f'位置{index + 1}', length * index / denominator)
            for index in range(THRUST_POSITION_COUNT)]
PRODUCTION_DEFAULTS = dict(profile='large', travel_mm=19., small_firmware=False,
    small_auto_zero_reference_by_motor={'1': SMALL_AUTO_ZERO_REFERENCE_MM,
                                        '2': SMALL_AUTO_ZERO_REFERENCE_MM,
                                        '4': SMALL_AUTO_ZERO_REFERENCE_MM},
    large_auto_zero_reference_by_motor={'3': LARGE_AUTO_ZERO_REFERENCE_MM,
                                        '6': LARGE_AUTO_ZERO_REFERENCE_MM},
    small_thrust_iq_levels_A=list(SMALL_THRUST_IQ_LEVELS_A),
    hall_step_mm=.3, hall_acquisition_mode='continuous_position_trigger', dynamic_force_speed_mm_s=1.,
    dynamic_start_endpoint='zero',
    hall_settle_s=.2, hall_sample_s=.3, hall_arrival_mm=.05, pair_gap_s=.2,
    passive_current_limit_counts=30., current_zero_limit_A=.05,
    hall_validation_rmse_mm=None, hall_validation_max_mm=None)


def production_config(config):
    return {**PRODUCTION_DEFAULTS, **config.get('production', {}),
            'hall_step_mm':.3, 'hall_acquisition_mode':'continuous_position_trigger'}


def auto_zero_reference(config, profile, motor_id):
    """Return this profile/node's absolute reference, or None until configured."""
    if profile not in PROFILES:
        raise ValueError('请选择大、中、小电机规格')
    defaults = {'small': SMALL_AUTO_ZERO_REFERENCE_MM, 'large': LARGE_AUTO_ZERO_REFERENCE_MM}
    references = production_config(config).get(profile+'_auto_zero_reference_by_motor', {})
    if not isinstance(references, dict):
        raise ValueError('内置零点配置须按 Motor ID 保存')
    value = references.get(str(int(motor_id)), defaults.get(profile))
    if value is None:
        return None
    value = float(value)
    if not math.isfinite(value):
        raise ValueError('内置零点磁栅位置必须是有限数值')
    return value


def thrust_iq_levels(config, profile):
    """Return the current setpoints for a motor profile."""
    settings=production_config(config)
    values=(settings.get('small_thrust_iq_levels_A', SMALL_THRUST_IQ_LEVELS_A)
            if profile=='small' else config['thrust_test']['iq_levels_A'])
    try:
        return [float(value) for value in values]
    except (TypeError, ValueError):
        raise ValueError('推力电流档位配置必须是数值列表')


def make_recipe(config, profile, motor_id, serial, travel_mm, *, small_firmware=False):
    if profile not in PROFILES:
        raise ValueError('请选择大、中、小电机规格')
    spec = PROFILES[profile]
    motor_id = int(motor_id)
    if motor_id not in spec['motor_ids']:
        raise ValueError(f"{spec['label']} 对应 Motor ID {spec['motor_ids']}，请核对规格与固件")
    serial = str(serial).strip()
    if not serial or len(serial) > 80:
        raise ValueError('请填写电机编号（1～80 个字符）')
    length = float(travel_mm)
    bounds = config['bench']['mechanics']
    if not math.isfinite(length) or abs(length) < 5:
        raise ValueError('测试行程须为有限数，绝对值至少 5 mm；正负号表示从工件零点出发的方向')
    limits_enabled=bool(bounds.get('position_limits_enabled', True))
    low, high = sorted((0., length))
    if limits_enabled and not float(bounds['minimum_mm']) <= low < high <= float(bounds['maximum_mm']):
        raise ValueError(f"行程 0～{length:g} mm 超出配置的机械范围")
    if small_firmware and profile != 'small':
        raise ValueError('S 固件选项只适用于小电机')
    settings = production_config(config)
    for key in ('hall_step_mm', 'hall_sample_s', 'pair_gap_s', 'hall_arrival_mm', 'current_zero_limit_A', 'dynamic_force_speed_mm_s'):
        if not math.isfinite(float(settings[key])) or float(settings[key]) <= 0:
            raise ValueError(f'工程配置 {key} 必须为有限正数')
    for key in ('hall_settle_s', 'passive_current_limit_counts'):
        if not math.isfinite(float(settings[key])) or float(settings[key]) < 0:
            raise ValueError(f'工程配置 {key} 必须为有限非负数')
    settings['dynamic_force_speed_mm_s'] = resolve_speed(
        settings['dynamic_force_speed_mm_s'], bounds)['requested_mm_s']
    from prod_dynamic_route import KEY, start_endpoint
    settings[KEY] = start_endpoint(settings)
    levels = thrust_iq_levels(config, profile)
    if len(levels) < 3 or abs(levels[0]) > 1e-12 or len(set(levels)) != len(levels):
        raise ValueError('推力电流档位须从 0 A 开始且至少三个互不重复档位')
    maximum = float(config['thrust_test']['max_current_A'])
    if any(not math.isfinite(float(v)) or not 0 <= v <= maximum for v in levels):
        raise ValueError('推力电流档位超出工程配置的上限')
    if profile=='small' and any(v > 2.0 + 1e-12 for v in levels):
        raise ValueError('小电机八位置推力系数电流上限为 2 A')
    return dict(serial=serial, profile=profile, motor_size=spec['label'], motor_id=motor_id,
                start_mm=0., end_mm=length, nominal_pitch_mm=spec['pitch_mm'],
                small_firmware=bool(small_firmware), settings=copy.deepcopy(settings),
                iq_levels_A=levels)


def validate_task(recipe, task):
    if task not in TASKS and task not in LEGACY_TASKS:
        raise ValueError('未知测试项目')
    if task == 'hall':
        actual = abs(recipe['end_mm'] - recipe['start_mm'])
        profile = recipe['profile']
        minimum = HALL_MIN_TRAVEL_MM.get(
            profile, recipe['nominal_pitch_mm']*1.05)
        if actual < minimum:
            required = minimum if profile in HALL_MIN_TRAVEL_MM else minimum+.15
            raise ValueError(f"连续采集行程 {actual:.2f} mm 不足该规格的最小完整行程；"
                             f"请在机构允许范围内将行程绝对值设为至少 {required:.2f} mm，正负号按测试方向选择")


def safe_name(serial):
    value = re.sub(r'[<>:"/\\|?*\x00-\x1f]', '_', serial).strip(' .')
    return (value or '工件')[:70]
