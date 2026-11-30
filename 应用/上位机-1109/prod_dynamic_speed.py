"""Dynamic-force speed bounds from the Y2SD2-S40C manual and bench mechanics."""
import math

DRIVER_SPEED_UNIT_RPS = .01
DRIVER_SPEED_MAX_RPS = 50.
FORCE_STEP_MM = .3


def speed_limits(mechanics):
    lead = float(mechanics['mm_per_rev'])
    maximum = float(mechanics['maximum_speed_mm_s'])
    if not math.isfinite(lead) or lead <= 0 or not math.isfinite(maximum) or maximum <= 0:
        raise ValueError('导程与机构最高速度须为有限正数')
    quantum = lead * DRIVER_SPEED_UNIT_RPS
    driver_maximum = lead * DRIVER_SPEED_MAX_RPS
    last_register = min(5000, math.floor(maximum / quantum + 1e-9))
    if last_register < 1:
        raise ValueError('机构最高速度低于驱动器最小速度档位')
    return dict(minimum_mm_s=quantum, maximum_mm_s=last_register * quantum,
                quantum_mm_s=quantum, driver_maximum_mm_s=driver_maximum,
                mechanical_maximum_mm_s=maximum, lead_mm=lead)


def resolve_speed(value, mechanics):
    bounds = speed_limits(mechanics)
    try:
        if isinstance(value, bool):
            raise ValueError
        requested = float(value)
    except (ValueError, TypeError):
        raise ValueError('动摩擦运动速度须为数字，单位 mm/s') from None
    low, high = bounds['minimum_mm_s'], bounds['maximum_mm_s']
    if not math.isfinite(requested) or not low <= requested <= high:
        raise ValueError(f'动摩擦运动速度须在 {low:g}～{high:g} mm/s 范围内（机构与驱动器限制）')
    # Use exactly the same rounding as Mechanics.speed, including tie handling.
    register = round(requested / bounds['lead_mm'] * 100)
    actual = register / 100 * bounds['lead_mm']
    if not 1 <= register <= 5000 or actual > bounds['mechanical_maximum_mm_s'] + 1e-12:
        raise ValueError('速度量化后超过机构最高速度，请降低速度')
    return dict(bounds, requested_mm_s=requested, actual_mm_s=actual, register=register,
                trigger_interval_s=FORCE_STEP_MM / actual,
                required_reads_per_s=actual / FORCE_STEP_MM)


def position_timeout_s(travel_mm, actual_speed_mm_s, configured_s):
    """Allow a slow leg plus the existing 2 mm correction budget and stopping."""
    return max(float(configured_s), math.ceil((abs(travel_mm) + 2.) / actual_speed_mm_s + 10.))


def force_transport_limits(endpoint):
    """Wire-only ceiling, excluding USB/device delay and ruler/filter limits."""
    if not endpoint:
        return None
    baud = int(endpoint['baud'])
    bits = 1+8+(endpoint.get('parity', 'N').upper() != 'N')+float(endpoint.get('stopbits', 1))
    # Two Modbus reads: 8+9 bytes for force, 8+7 for units; two interframe gaps.
    # Match the existing bench_rs485 minimum gap, which remains 5 ms.
    cycle_s = 32*bits/baud+2*max(.005, 3.5*11/baud)
    return dict(baud=baud, minimum_cycle_s=cycle_s, maximum_reads_per_s=1/cycle_s,
                theoretical_speed_mm_s=FORCE_STEP_MM/cycle_s)


def reference_text(mechanics, force_endpoint=None):
    bounds = speed_limits(mechanics)
    transport = force_transport_limits(force_endpoint)
    wire = (f"当前测力串口 {transport['baud']} baud：每点读力并核验单位，纯通信理论上限约 "
            f"{transport['theoretical_speed_mm_s']:.2f} mm/s；设备响应、USB 延时、磁栅刷新和滤波会进一步降低上限。\n"
            if transport else '')
    return (
        f"输入范围 {bounds['minimum_mm_s']:g}～{bounds['maximum_mm_s']:g} mm/s（机构限速），"
        f"指令分辨率 {bounds['quantum_mm_s']:g} mm/s；完整测力还受采样能力限制，建议先用 1 mm/s。\n"
        f"驱动器手册：0.01～50 转/秒；按当前 {bounds['lead_mm']:g} mm 导程换算为 "
        f"{bounds['minimum_mm_s']:g}～{bounds['driver_maximum_mm_s']:g} mm/s，仍受机构上限限制。\n" + wire +
        "测力参考：每 0.3 mm 读一次，所需有效刷新率 = 实际速度 ÷ 0.3。"
        "若有效刷新为 10 次/秒，理论上限是 3 mm/s，实际需留通信和滤波裕量。\n"
        "SBT9040 转换码率可选 10、20、40、80、160、320、640、1280，最高档约 1.25 kHz；"
        "当前码率/滤波未回读，串口读数频率还会受通信耗时限制，高速可能漏点。"
        "SBT674 手册未给出定量带宽。"
    )
