"""Replay source Hall position from raw ADC and recorded TLM3 state, stdlib only."""
from dataclasses import asdict, dataclass
import math


@dataclass(frozen=True)
class HallPositionProfile:
    motor_size: str
    sin_offset: float
    cos_offset: float
    sin_amplitude: float
    cos_amplitude: float
    pitch_mm: float
    angle_sign: int


def source_profile(motor_id, small_firmware=False):
    # Mirrors User/App/Inc/hall_angle.h and app_hall_position.c. The label on
    # the existing continuous-capture page remains metadata, not a calibration.
    if not 1 <= motor_id <= 6:
        raise ValueError("源程序解算仅支持已定义节点 1..6，请核对 Motor ID")
    size = "小电机" if small_firmware or motor_id in (1, 4) else "中电机" if motor_id in (2, 5) else "大电机"
    parameters = {"大电机": (2056., 2065., 347., 354., 13.),
                  "中电机": (2203., 2203., 334., 347., 17.),
                  "小电机": (2191., 2189., 300., 296., 12.4)}[size]
    # The sign is determined by the motor geometry, not by the source-tree
    # variant selected for the firmware.  Motors 1/4 are small motors even
    # when the caller did not set the optional small_firmware flag; Motor 2
    # is treated as small only when the production recipe explicitly selects
    # the small-motor profile, because Motor 2 remains a medium-motor node
    # for medium recipes.
    return HallPositionProfile(size, *parameters, 1 if size == "小电机" else -1)


class SourceHallPosition:
    def __init__(self, profile, verify_board_angle=True):
        self.profile = profile
        self.verify_board_angle = bool(verify_board_angle)
        self.previous_angle = None
        self.total_angle = None
        self.zero = None
        self.last_seq = None

    def update(self, sample):
        p = self.profile
        if (sample.telemetry_format not in ("TLM3", "HLP1", "HLP2")
                or sample.hall_zero_angle_rad is None or sample.hall_angle_rad is None):
            raise ValueError("逐点原公式解算需要 TLM3 或 HLP 的霍尔角度与零位，请使用当前 64B 遥测固件")
        values = (sample.sin_raw, sample.cos_raw, sample.hall_zero_angle_rad, sample.hall_angle_rad, sample.hall_mm)
        if not all(math.isfinite(v) for v in values) or not 0 <= sample.sin_raw <= 4095 or not 0 <= sample.cos_raw <= 4095:
            raise ValueError("霍尔原值 / 固件位置状态无效")
        if self.last_seq is not None and sample.seq != self.last_seq + 1:
            raise ValueError("霍尔帧不连续，不能可靠展开位置；已停止逐点采集")
        raw_angle = math.atan2((sample.sin_raw-p.sin_offset)/p.sin_amplitude,
                               (sample.cos_raw-p.cos_offset)/p.cos_amplitude)
        difference = math.atan2(math.sin(raw_angle-sample.hall_angle_rad), math.cos(raw_angle-sample.hall_angle_rad))
        # Production six-parameter fitting must use the raw ADC angle.  The
        # firmware angle may already contain nonlinear Hall calibration, so it
        # is not expected to match the nominal atan2 angle for every motor.
        if self.verify_board_angle and abs(difference) > .03:
            raise ValueError("原始霍尔计算角度与板端不符，请核对电机节点、固件规格或板端标定参数")
        current = p.angle_sign*raw_angle
        if self.previous_angle is None:
            self.zero = sample.hall_zero_angle_rad
            # Recover initial integer cycle from board state, never from BS2T.
            cycle = round((sample.hall_mm*2*math.pi/p.pitch_mm+self.zero-current)/(2*math.pi))
            self.total_angle = current+cycle*2*math.pi
        else:
            if abs(sample.hall_zero_angle_rad-self.zero) > 1e-6:
                raise ValueError("采集中板端霍尔零位改变，禁止跨零位合并位置")
            delta = current-self.previous_angle
            if delta < -math.pi:
                delta += 2*math.pi
            elif delta > math.pi:
                delta -= 2*math.pi
            self.total_angle += delta
        self.previous_angle = current
        self.last_seq = sample.seq
        return dict(source_hall_angle_rad=raw_angle, source_total_angle_rad=self.total_angle,
                    source_hall_position_mm=(self.total_angle-self.zero)*p.pitch_mm/(2*math.pi))

    def metadata(self):
        return dict(profile=asdict(self.profile), formula="(unwrap(angle_sign * atan2((Sin-offset)/amplitude, (Cos-offset)/amplitude)) - recorded_zero) * pitch / (2*pi)",
                    initial_cycle="from CAN position/zero state; not magnetic scale",
                    source="User/App/Inc/hall_angle.h; User/App/Src/hall_angle.c and app_hall_position.c")


def profile_with_params(profile, values):
    """Board-verified normalization; geometry/pitch and raw ADC stay unchanged."""
    from dataclasses import replace
    from bench_hall_flash import validate_params
    so,co,sa,ca=validate_params(values)
    return replace(profile,sin_offset=so,cos_offset=co,sin_amplitude=sa,cos_amplitude=ca)
