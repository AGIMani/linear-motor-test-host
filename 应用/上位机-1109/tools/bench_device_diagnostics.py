"""Allow-listed read-only device diagnostics, never calibration or EEPROM writes.

SBT F01F/F03C verified in V1.04 vendor getter handlers; see vendor notes.
BS2T station reads retain the two-word format verified on this rig, despite
BSLink v1.2.11 requesting one word. Unknown firmware values remain visible.
"""
from dataclasses import dataclass
import statistics


POWER_SUPPLY = "LM100-10D0524-30"
DEVICE_INFO = (
    ("电源（用户确认）", POWER_SUPPLY, "5 V/5 A + 24 V/3 A；总额定 97 W"),
    ("步进电缸", "DRS42Z-050LS-6STEBKB", "50 mm；6 mm/转；≤60 mm/s；24 V；相电流 2.5 A；重复精度 ±0.02 mm"),
    ("磁栅", "BS2T", "5 V ±5%；默认 1 μm/count；系统精度 ±20 μm；推荐间隙 0.3±0.1 mm"),
    ("测力", "SBT674 + SBT9040", "本套历史铭牌记录 98 N；±0.1%FS 不等于整机准确度；保留有符号力"),
)


@dataclass(frozen=True)
class Parameter:
    role: str
    key: str
    label: str
    register: int
    count: int
    encoding: str = "u16"
    note: str = ""


PARAMETERS = (
    Parameter("force", "filter", "数字滤波深度", 0xF01F, 1, note="厂家 V1.04；1 不滤波，50 最强；不推算滤波延迟"),
    Parameter("force", "rate", "内部采样档位", 0xF03C, 1, note="档位不是串口 Hz；手册仅明确 1280 档对应 1.25 kHz"),
    Parameter("force", "zero_range", "自动零位跟踪范围", 0xE000, 1, "milli", "校准单位；0 关闭"),
    Parameter("force", "zero_time", "自动零位跟踪时间", 0xE001, 1, "tenths", "秒"),
    Parameter("force", "unit", "输出单位", 0xF014, 1, "unit"),
    Parameter("force", "cal_unit", "校准单位", 0xF015, 1, "unit"),
    Parameter("force", "decimals", "定点数小数位", 0xF011, 1, note="不缩放当前浮点力值"),
    Parameter("force", "range_raw", "量程原码", 0xF012, 2, "u32", "V1.04 三位版与 V1.0 五位版不同，保留原码，不自动改标定"),
    Parameter("force", "address", "站号", 0x0201, 1),
    Parameter("force", "uart", "UART 配置", 0xF03D, 2, "uart", "厂家 V1.04；首字节校验码，后三字节波特率"),
    Parameter("scale", "address", "站号", 0x2005, 2, "u32", "采用本套已验证的双寄存器格式"),
    Parameter("scale", "baud", "波特率", 0x2006, 2, "u32"),
    Parameter("stepper", "mode", "闭环模式 217", 217, 1, note="0 开环，1 闭环"),
    Parameter("stepper", "current_raw", "相电流设置原码 241", 241, 1, note="单位口径需匹配固件确认；不能按驱动器最大电流设置"),
    Parameter("stepper", "encoder", "编码器分辨率 246", 246, 1, note="编码器线数×4，不同于每圈指令脉冲 242"),
    Parameter("stepper", "soft_limits", "软限位使能 324", 324, 1, note="bit0 正向，bit1 反向；不等于电脑软件限位"),
)
BY_KEY = {(p.role, p.key): p for p in PARAMETERS}


def decode_parameter(p, payload):
    if len(payload) != p.count * 2:
        raise ValueError("诊断参数长度不符")
    raw = int.from_bytes(payload, "big")
    if p.encoding == "milli": value = f"{raw / 1000:g}"
    elif p.encoding == "tenths": value = f"{raw / 10:g} s"
    elif p.encoding == "unit": value = {0:"kg",1:"N",2:"g",3:"kN",4:"t"}.get(raw, f"未知单位码 {raw}")
    elif p.encoding == "uart": value = f"校验码 {payload[0]}；{int.from_bytes(payload[1:], 'big')} bps"
    else: value = str(raw)
    note = p.note
    if p.key == "filter" and not 1 <= raw <= 50: note += "；超出已知范围，请核对固件"
    if p.key == "rate" and raw not in (10,20,40,80,160,320,640,1280): note += "；未知档位，请核对固件"
    return dict(value=value, raw=raw, note=note)


def timing_summary(histories, errors, now):
    result = {}
    for role in ("scale", "force", "stepper"):
        samples = list(histories.get(role, ()))
        gaps = [(b.t-a.t)*1000 for a,b in zip(samples,samples[1:]) if b.t>a.t]
        result[role] = dict(samples=len(samples), median_ms=statistics.median(gaps) if gaps else None,
                            max_ms=max(gaps) if gaps else None,
                            age_ms=max(0, (now-samples[-1].t)*1000) if samples else None,
                            error=errors.get(role, ""))
    return result


def inventory():
    return dict(power_supply=POWER_SUPPLY, source="用户确认型号；规格来自所提供手册，非实时电压测量",
                devices=[dict(label=a, model=b, specification=c) for a,b,c in DEVICE_INFO])
