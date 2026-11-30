"""Disable-only CAN sequence for passive Hall/force bench measurements.

PWM ON with zero CCRs still enables DRV8243 in this firmware. Never use it
as a substitute for disabling the power stage.
"""

OFF_COMMANDS = (
    ("send_motor_pwr", (False, 3)),
    ("send_sine_ref", (False, 0, 0, 0)),
    ("send_iq_direct", (False, 0.)),
    ("send_grav_comp", (False,)),
    ("send_pwm_direct", (False, 0, 0, 0, 0)),
    ("send_motor_pwr", (False, 3)),
)


class DutDisableError(RuntimeError):
    def __init__(self, failures):
        self.failures = tuple(failures)
        details = "；".join(f"{name}: {error}" for name, error in self.failures)
        super().__init__("被测电机关闭命令发送失败；禁止继续采集运动：" + details)


def disable_dut(client, send=None):
    """Try every OFF command, including final DRVOFF, even if one send fails.

    Success means the host sent frames, not that the board acknowledged OFF.
    Physical power disconnection remains required for passive Hall motion.
    """
    if not 1 <= client.motor_id <= 127:
        raise ValueError("关闭被测电机需要具体 Motor ID，禁止广播")
    errors = []
    for name, args in OFF_COMMANDS:
        try:
            if send is None:
                getattr(client, name)(*args)
            else:
                send(name, *args)
        except Exception as exc:
            errors.append((name, exc))
    if errors:
        raise DutDisableError(errors)


def power_off_frames(node):
    if not 1 <= node <= 127:
        raise ValueError("关闭被测电机需要具体 Motor ID，禁止广播")
    return ((0x221, bytes((node, 2, 3)).ljust(8, b"\0")),
            (0x204, bytes((node, 0)).ljust(16, b"\0")),
            (0x207, bytes((node, 0)).ljust(8, b"\0")),
            (0x208, bytes((node, 0)).ljust(8, b"\0")),
            (0x206, bytes((node, 0)).ljust(12, b"\0")),
            (0x221, bytes((node, 2, 3)).ljust(8, b"\0")))
