"""生产配置：工程参数集中在此，生产页面只开放少量输入。

所有数值都来自既有工程里已经实机用过的记录，不在这里凭空设定；
每一项在 sources 里标明出处，改动时请同步更新 sources。
"""
from __future__ import annotations

import copy
import json
from pathlib import Path

from prod_env import CONFIG_PATH

DEFAULTS: dict = {
    "version": 2,
    "tools_dir": "",
    "bench": {
        # 与 tools/captures/bench_rs485_connection.json（2026-10-19 实机成功）一致
        "devices": [
            {"role": "stepper", "port": "COM8", "baud": 19200, "address": 1,
             "period_s": 0.01, "parity": "N", "stopbits": 1, "scale": 0.001,
             "offset": 0.0, "gravity": 9.80665, "status_register": 108},
            {"role": "scale", "port": "COM9", "baud": 19200, "address": 2,
             "period_s": 0.01, "parity": "N", "stopbits": 1, "scale": 0.001,
             "offset": 0.0, "gravity": 9.80665, "status_register": None},
            {"role": "force", "port": "COM7", "baud": 19200, "address": 3,
             "period_s": 0.01, "parity": "N", "stopbits": 1, "scale": 0.001,
             "offset": 0.0, "gravity": 9.80665, "status_register": None},
        ],
        # 机构参数：原上位机的默认/已用值（导程 6 mm、4000 pulse/rev、±25 mm、≤60 mm/s）
        "mechanics": {"mm_per_rev": 6.0, "pulses_per_rev": 4000, "direction": 1,
                      "minimum_mm": -25.0, "maximum_mm": 25.0, "maximum_speed_mm_s": 60.0,
                      "position_limits_enabled": False},
        # 定位速度、加减速：2026-10-13 实机 force_static 记录（6.0 mm/s、100 rps²）
        "move_speed_mm_s": 6.0,
        "manual_arrival_mm": 0.05,
        "accel_rps2": 100,
        "decel_rps2": 100,
        "force_limit_N": None,
        "connect_timeout_s": 2.0,
        "scale_block_recovery_enabled": False,
        "scale_mount": "mover",  # 新台架磁栅位于动子连杆，独立于步进位置。
    },
    "can": {
        "channel": "0",
        # 2026-10-19 大电机 V3 采集记录的 can_motor_id；换电机必须修改
        "motor_id": 3,
        "connect_timeout_s": 3.0,
    },
    "force_test": {
        # 2026-10-13 实机 force_static 记录
        "start_mm": 0.0,
        "end_mm": 13.0,
        "speed_mm_s": 6.0,
        "settle_s": 0.4,
        "sample_s": 0.2,
        "arrival_mm": 0.03,
        "stability_mm": 0.02,
        "point_timeout_s": 120.0,
        "cycles": 1,
    },
    "thrust_test": {
        # 推力测量位置由程序按当前工件行程生成 8 个等距点；历史采集曾使用 0/5/10/15/19 mm
        "end_mm": 19.0,
        "iq_levels_A": [0.0, 1.0, 2.0, 3.0],
        "max_current_A": 3.0,
        "speed_mm_s": 6.0,
        "settle_s": 0.4,
        "sample_s": 1.0,
        "arrival_mm": 0.05,
        "stability_mm": 0.02,
        "point_timeout_s": 120.0,
        # 固件 User/App/Inc/app_current_sample.h；与 bench_rated_thrust.A_PER_COUNT 一致
        "a_per_count": 0.001374,
        "current_zero_wait_s": 3.0,
        # 系数有效性判定阈值：本次未取得产品判定标准，先按“数据质量”使用，待确认
        "kt_min_points": 3,
        "kt_min_span_a": 1.0,
        "kt_min_r2": 0.90,
    },
    "paths": {"results": "../../结果"},
    "_sources": {
        "bench.devices": "tools/captures/bench_rs485_connection.json（2026-10-19 11:33 实机成功）",
        "bench.mechanics": "原上位机默认值：导程 6 mm、4000 pulse/rev、±25 mm、≤60 mm/s",
        "bench.move_speed_mm_s": "tools/captures/bench_static/force_static_20261013_* 的 speed_mm_s=6.0",
        "bench.accel_rps2": "同上记录 accel_rps2=100",
        "can.motor_id": "2026-10-19 大电机 V3 采集 rated_thrust_points.csv 的 can_motor_id=3",
        "force_test": "2026-10-13 实机 force_static 配置（settle 0.4 / sample 0.2 / arrival 0.03 / stability 0.02 / timeout 120）",
        "thrust_test.settle_s/sample_s/arrival_mm": "settle 0.4 / sample 1.0 沿用既有配置；2026-11-12 按用户要求将推力位置容差改为 0.05 mm",
        "thrust_test.a_per_count": "固件 app_current_sample.h，与 bench_rated_thrust.A_PER_COUNT 一致",
        "thrust_test.kt_min_*": "未取得产品判定标准；当前仅作为“数据质量”阈值，需确认",
        "thrust_test.max_current_A": "大、中电机最大档位 3 A；小电机使用独立的 0～2 A 四等分档位",
        "thrust_test.small_motor_iq_levels_A": "小电机八位置推力系数档位：0、0.5、1、1.5、2 A",
    },
}


class ConfigError(RuntimeError):
    pass


def _merge(base: dict, override: dict) -> dict:
    out = copy.deepcopy(base)
    for key, value in (override or {}).items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = _merge(out[key], value)
        else:
            out[key] = value
    return out


def load_config(path: Path = CONFIG_PATH) -> tuple[dict, bool]:
    """读取配置；不存在时写出默认配置。返回 (配置, 是否新建)。"""
    path = Path(path)
    if not path.is_file():
        cfg = copy.deepcopy(DEFAULTS)
        save_config(cfg, path)
        return cfg, True
    try:
        raw = json.loads(path.read_text(encoding="utf-8-sig"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ConfigError(f"配置文件无法读取：{path}\n{exc}") from exc
    if not isinstance(raw, dict):
        raise ConfigError(f"配置文件格式错误（应为 JSON 对象）：{path}")
    return _merge(DEFAULTS, raw), False


def save_config(cfg: dict, path: Path = CONFIG_PATH) -> None:
    Path(path).write_text(json.dumps(cfg, ensure_ascii=False, indent=2), encoding="utf-8")


def mechanics_of(cfg: dict) -> dict:
    return dict(cfg["bench"]["mechanics"])


def device_endpoints(cfg: dict) -> list[dict]:
    return [dict(d) for d in cfg["bench"]["devices"]]


def require_finite(name: str, value, *, positive: bool = False) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ConfigError(f"配置项 {name} 不是数字：{value!r}") from exc
    if number != number or number in (float("inf"), float("-inf")):
        raise ConfigError(f"配置项 {name} 不是有限数：{value!r}")
    if positive and number <= 0:
        raise ConfigError(f"配置项 {name} 必须大于 0：{number:g}")
    return number
