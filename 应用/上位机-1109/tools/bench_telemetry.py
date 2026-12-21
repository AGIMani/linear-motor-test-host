"""CAN telemetry layouts used by this project's Hall correction bench.

HLP1/HLP2: same-frame raw, Group 10 and blended positions at 32/36/44, ADC at 48/50.
TLM2/TLM3/TLM4: signed int32 phase currents at 24/28, raw Hall at 44/46.
TLM4: float board A/count at 56, replacing the old Id field.
Legacy 24B contains no Hall ADC. Never infer a layout from ADC magnitude.
"""
import math
import struct


NO_HALL = "当前为 24B 遥测，不含原始霍尔 ADC；霍尔修正采集需要板端发送 TLM3 64B（Sin/Cos 在字节 44～47），不能由位置反算 ADC"


PASSIVE_CURRENT_FIELDS = ('iq_meas', 'iq_ref', 'ia_counts', 'ib_counts')


class PassiveCurrentExceeded(ValueError):
    pass


def passive_current_complete(values, limit_counts):
    """Missing readings can be retried. Any measured overcurrent fails immediately."""
    complete = True
    for name, value in zip(PASSIVE_CURRENT_FIELDS, values, strict=True):
        if not isinstance(value, (int, float)) or not math.isfinite(value):
            complete = False
        elif abs(value) > limit_counts:
            raise PassiveCurrentExceeded(f'断电测量电流检查未通过：{name}={value} counts，门限 {limit_counts:g}')
    return complete


def decode_telemetry(data, *, allow_missing_passive_current=False):
    data = bytes(data)
    size = len(data)
    if size not in (24, 32, 64):
        raise ValueError(f"不支持的遥测长度 {size}B；需要 24B、历史 32B 或带 TLM2/TLM3/TLM4 或 HLP1/HLP2 标识的 64B")
    if size == 64 and data[60:64] not in (b"TLM2", b"TLM3", b"TLM4", b"HLP1", b"HLP2"):
        raise ValueError("未知 64B 遥测：缺少字节 60～63 的 TLM2/TLM3/TLM4 或 HLP1/HLP2 标识，拒绝猜测霍尔偏移")
    fmt = data[60:64].decode("ascii") if size == 64 else f"legacy{size}"
    theta, position, iq, iq_ref, position_ref = struct.unpack_from("<5f", data)
    grav, temp = struct.unpack_from("<hh", data, 20)
    # This project always sends an electric angle, including exactly zero.
    # Only the imported legacy32 firmware overloaded slot 0 with homing state.
    is_state = fmt == "legacy32" and data[:3] == bytes(3) and data[3] in (0, 1, 2, 3, 4)
    current_complete = math.isfinite(iq) and math.isfinite(iq_ref)
    if (not all(math.isfinite(v) for v in (theta, position, position_ref)) or
            (not current_complete and not (allow_missing_passive_current and fmt in ('TLM3', 'HLP1', 'HLP2')))):
        raise ValueError("遥测包含非有限的位置、电流或电角度，拒绝采集")
    result = dict(telemetry_format=fmt, payload_len=size, elec_angle=theta,
                  theta_valid=not is_state, pos_act=position, iq_meas=iq,
                  iq_ref=iq_ref, pos_ref=position_ref, grav_iq=float(grav),
                  mcu_temperature_c=temp/100., hall_sin_raw=None, hall_cos_raw=None,
                  ia_counts=None, ib_counts=None, ia_amps=None, ib_amps=None, current_a_per_count=None,
                  vq_out=None, va_out=None, vb_out=None,
                  id_meas=None, hall_angle_rad=None, hall_zero_angle_rad=None,
                  hall_valid=size != 24, current_valid=size != 24 and current_complete,
                  raw_hex=data.hex(" "))
    if fmt == "TLM3" and data[20:22] == b"L1":
        result.update(hall_raw_position_mm=position_ref, pos_ref=0., grav_iq=0.)
    if size == 32:
        result["hall_sin_raw"], result["hall_cos_raw"], result["ia_counts"], result["ib_counts"] = struct.unpack_from("<HHhh", data, 24)
    elif fmt in ("HLP1", "HLP2"):
        ia, ib, raw, legacy, cos, blended, sin_adc, cos_adc, zero = struct.unpack_from("<ii4fHHf", data, 24)
        if not all(math.isfinite(v) for v in (raw, legacy, blended, zero)):
            raise ValueError("HLP 原始霍尔、仅组 10、融合位置或零点不是有限数")
        # HLP2 uses the high SIN nibble for homing state. COS-only and the
        # last PID sample can be unavailable during a passive measurement.
        result.update(ia_counts=ia, ib_counts=ib, hall_angle_rad=theta, hall_zero_angle_rad=zero,
                      hall_sin_raw=sin_adc & 0xfff if fmt == "HLP2" else sin_adc, hall_cos_raw=cos_adc,
                      hall_raw_position_mm=raw, hall_group10_mm=legacy, hall_blended_mm=blended,
                      hall_cos_position_mm=cos if math.isfinite(cos) else None)
    elif size == 64:
        values = struct.unpack_from("<iifffHH", data, 24)
        for key, value in zip(("ia_counts", "ib_counts", "vq_out", "va_out", "vb_out", "hall_sin_raw", "hall_cos_raw"), values):
            result[key] = value
        slot14 = struct.unpack_from("<f", data, 56)[0]
        if fmt == "TLM4":
            if not math.isfinite(slot14) or not 0 < slot14 < .01:
                raise ValueError("TLM4 电流A/count换算系数无效")
            if max(abs(result["ia_counts"]), abs(result["ib_counts"])) > 4095:
                raise ValueError("TLM4 电流ADC超出12位范围")
            result["current_a_per_count"] = slot14
            result["ia_amps"] = result["ia_counts"]*slot14
            result["ib_amps"] = result["ib_counts"]*slot14
        else:
            result["id_meas"] = slot14
        if fmt in ("TLM3", "TLM4"):
            result["hall_angle_rad"], result["hall_zero_angle_rad"] = struct.unpack_from("<ff", data, 48)
            if not all(math.isfinite(result[k]) for k in ("hall_angle_rad", "hall_zero_angle_rad")):
                raise ValueError("TLM3 霍尔角度 / 零点不是有限数")
    if result["hall_valid"] and any(not 0 <= result[k] <= 4095 for k in ("hall_sin_raw", "hall_cos_raw")):
        raise ValueError(f"{fmt} 原始霍尔 ADC 超出 12 位范围：Sin={result['hall_sin_raw']}、Cos={result['hall_cos_raw']}；请核对板端协议")
    return result


def require_hall(packet):
    if not packet["hall_valid"]:
        raise ValueError(NO_HALL)
    return packet
