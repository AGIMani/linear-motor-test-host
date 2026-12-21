"""两个设备连接对象：台架三设备（RS485）与被测电机（CAN）。

连接成功判据不是“按钮被点击”，而是：
  - RS485：三路都拿到新鲜、无错误的只读样本；
  - CAN：真的收到了该 Motor ID 的遥测帧。
"""
from __future__ import annotations

from collections import deque
from contextlib import contextmanager
from dataclasses import dataclass, replace
import math
import struct
import threading
import time

TELEMETRY_BASE = 0x300  # 与 bench_motor_control.CAN_ID_TELEM_BASE 一致


def available_ports(configured=()):
    """扫描只枚举端口，不打开设备；保留配置值以支持未插入的 USB 转串口。"""
    import re
    from serial.tools import list_ports
    ports={str(p).strip().upper() for p in configured if str(p).strip()}
    ports.update(p.device.strip().upper() for p in list_ports.comports())
    return sorted(ports,key=lambda p:(0,int(p[3:])) if re.fullmatch(r'COM\d+',p) else (1,p))


@dataclass(frozen=True)
class TelemetrySample:
    t: float          # time.monotonic()，供 bench_rated_thrust 判定新鲜度
    host_s: float
    raw_hex: str
    packet: dict
    seq: int = 0


class DeviceError(RuntimeError):
    pass


class BoardProtectionError(DeviceError):
    """A live PWC1 reply reports a latched power-stage protection."""


class BenchLink:
    """三设备 RS485：步进 / 磁栅 / 测力，共用原工程的 MotionBench。"""

    def __init__(self, cfg: dict, log=print):
        self.cfg = cfg
        self.log = log
        self.service = None
        self.state = "未连接"
        self.error = ""
        self.params: dict = {}
        self.last_start_stop_adjustment = None
        self.connected_at = 0.0

    # ---- 连接 ----
    def connect(self) -> None:
        from bench_rs485 import Endpoint
        from bench_stepper import MotionBench

        bench_cfg = self.cfg["bench"]
        endpoints = [Endpoint(**dict(item)) for item in bench_cfg["devices"]]
        ports = [item["port"].strip().upper() for item in bench_cfg["devices"]]
        if len(set(ports)) != 3:
            raise DeviceError("步进、磁栅、测力必须接三个不同的 COM 口，当前配置有重复")
        for endpoint in endpoints:
            endpoint.validate()

        self.state = "连接中"
        self.error = ""
        service = MotionBench(endpoints, self.log)
        service.scale_mount = bench_cfg.get('scale_mount', 'mover')
        if service.scale_mount not in ('mover', 'stepper'):
            raise DeviceError('磁栅安装位置 scale_mount 须为 mover 或 stepper')
        service.scale_block_recovery_enabled = (service.scale_mount == 'stepper' and
            bool(bench_cfg.get('scale_block_recovery_enabled', False)))
        try:
            service.start()
            timeout = float(bench_cfg.get("connect_timeout_s", 2.0))
            deadline = time.monotonic() + timeout
            errors = {}
            while time.monotonic() < deadline:
                samples, errors = service.snapshot()
                if len(samples) == 3 and not errors and all(
                        time.monotonic() - s.t < 1 for s in samples.values()):
                    break
                time.sleep(0.02)
            else:
                missing = sorted({"stepper", "scale", "force"} - set(samples))
                raise DeviceError(
                    "三路只读核验未通过：缺少 " + ("、".join(missing) if missing else "无")
                    + f"；读取错误 {errors or '无'}。\n"
                      "请确认接线、COM 口与站号，并关闭占用串口的厂家软件。")
            self.params = service.parameters()
        except Exception:
            try:
                service.close()
            except Exception:
                pass
            self.state = "连接失败"
            raise
        self.service = service
        self.connected_at = time.time()
        self.state = "已连接"

    def disconnect(self) -> None:
        service, self.service = self.service, None
        self.state = "未连接"
        self.connected_at = 0.0
        if service is not None:
            try:
                service.close()
            except Exception as exc:  # 断开失败不阻塞界面
                self.error = f"断开时出错：{exc}"

    # ---- 状态 ----
    @property
    def running(self) -> bool:
        return self.service is not None and getattr(self.service, "running", False)

    def snapshot(self) -> dict:
        if not self.running:
            return {}
        samples, errors = self.service.snapshot()
        if errors:
            raise DeviceError(f"三设备读取失败：{errors}")
        return samples

    def verify_standstill(self):
        """Verify new stationary feedback on the existing RS485 session."""
        from bench_stepper import wait_stopped
        service = self.service
        if not self.running:
            raise DeviceError('台架三设备当前未连接，无法核验步进停止')
        wait_stopped(service, allow_disabled=True)
        samples = self.snapshot()
        now = time.monotonic()
        for role, name in (('stepper', '步进'), ('scale', '磁栅'), ('force', '测力')):
            sample = samples.get(role)
            if sample is None or not 0 <= now - sample.t < 1.:
                raise DeviceError(name + '回读过期，等待新数据后可再测')
        if self.service is not service or not self.running:
            raise DeviceError('核验期间台架连接已改变')
        motor = samples['stepper']
        if motor.alarm:
            raise DeviceError(f'步进驱动器报警 {motor.alarm} (0x{motor.alarm:04X})')
        if motor.state == 1:
            raise DeviceError('步进驱动器未使能，请检查驱动器状态')
        if motor.state != 2 or not math.isfinite(motor.speed_rps) or abs(motor.speed_rps) > .01:
            raise DeviceError('步进尚未停稳，请等待新的停止反馈')
        if service.protection_error:
            raise DeviceError(str(service.protection_error))

    def live_text(self) -> str:
        try:
            samples = self.snapshot()
        except DeviceError as exc:
            return str(exc)
        if not samples:
            return "无数据"
        parts = []
        if "scale" in samples:
            parts.append(f"位置 {samples['scale'].value:+.4f} mm")
        if "force" in samples:
            parts.append(f"力 {samples['force'].value:+.4f} N")
        if "stepper" in samples:
            motor = samples["stepper"]
            parts.append(f"步进 {'停止' if motor.state == 2 else f'状态{motor.state}'}")
        return " | ".join(parts)

    # ---- 驱动器报警 ----
    def clear_alarm(self) -> dict:
        """清除步进驱动器的报警 / 警告，返回清除前后的报警码。"""
        if not self.running:
            raise DeviceError("台架未连接")
        motor = self.snapshot().get('stepper')
        if motor is None:
            raise DeviceError('尚未收到步进驱动器反馈')
        before = motor.alarm
        try:
            after = self.service.clear_alarm()
        except Exception as exc:
            raise DeviceError(str(exc)) from exc
        return {"before": before, "after": after.alarm}

    def protection_error(self) -> str:
        if not self.running:
            return ""
        return str(getattr(self.service, "protection_error", "") or "")

    # ---- 零点与机构 ----
    def zero_force(self) -> dict:
        if not self.running:
            raise DeviceError("台架未连接，不能力置零")
        return self.service.zero_force()

    def set_zero_here(self, axis_sign=None) -> float:
        if not self.running:
            raise DeviceError("台架未连接")
        return self.service.set_position_reference(axis_sign=axis_sign)

    @property
    def reference_mm(self):
        return getattr(self.service, "position_reference_mm", None) if self.service else None

    @property
    def axis_sign(self):
        return getattr(self.service, "position_axis_sign", 1) if self.service else 1

    def reference_text(self) -> str:
        if not self.running:
            return "未连接"
        reference = self.reference_mm
        if reference is None:
            return "未设置（禁止开始测试）"
        return f"已设置：绝对 {reference:.4f} mm，方向 {self.axis_sign:+d}"

    def mechanics(self):
        from bench_stepper import Mechanics

        base = dict(self.cfg["bench"]["mechanics"])
        pulses = int(self.params.get(242) or base["pulses_per_rev"])
        mechanics = Mechanics(
            mm_per_rev=float(base["mm_per_rev"]), pulses_per_rev=pulses,
            direction=int(base["direction"]), minimum_mm=float(base["minimum_mm"]),
            maximum_mm=float(base["maximum_mm"]),
            maximum_speed_mm_s=float(base["maximum_speed_mm_s"]),
            position_limits_enabled=bool(base.get("position_limits_enabled", True)))
        mechanics.validate()
        if self.service is not None:
            self.service._motion_mm_per_pulse = mechanics.mm_per_rev / mechanics.pulses_per_rev * mechanics.direction
        return mechanics

    def prepare_motion(self, speed_mm_s: float, *, jog_only=False, allow_lower_start_stop=False):
        """回读驱动器参数、设置速度与加减速、臂入保护；返回 (mechanics, actual_speed)。"""
        from bench_stepper import Mechanics

        if not self.running:
            raise DeviceError("台架未连接")
        service = self.service
        params = service.parameters()
        self.params = params
        before = {register: params.get(register) for register in (301, 302)}
        self.last_start_stop_adjustment = dict(original=dict(before), before=dict(before),
                                               after=dict(before), changed=False, persistent=True)
        if service.protection_error and not jog_only:
            raise DeviceError("台架保护尚未解除：" + service.protection_error)
        from bench_stepper import wait_stopped
        stopped = wait_stopped(service)
        if stopped.alarm:
            raise DeviceError(f"步进报警 {stopped.alarm}，请先处理报警")
        mechanics = self.mechanics()
        if params.get(296) != 1:
            raise DeviceError(
                f"驱动器模式参数 296={params.get(296)}，不是内部脉冲模式 1；"
                "请按原厂软件设置运行模式后重启；程序不会自动切换该模式。")
        raw_speed, actual_speed = mechanics.speed(float(speed_mm_s))
        start_stop = max(params.get(301, 0), params.get(302, 0))
        if raw_speed < start_stop:
            if not allow_lower_start_stop:
                raise DeviceError(
                    f"给定量化后的速度 {actual_speed:g} mm/s 低于驱动器起停速度 "
                    f"{start_stop / 100 * mechanics.mm_per_rev:g} mm/s；请确认原厂起停参数。")
            adjustment = service.ensure_start_stop_speed(raw_speed)
            self.last_start_stop_adjustment = adjustment
            params.update(adjustment['after'])
            self.params = params
            if adjustment['changed']:
                old, new = adjustment['before'], adjustment['after']
                self.log(f"低速连续采集：起停参数 301/302 从 {old[301]}/{old[302]} "
                         f"降为 {new[301]}/{new[302]}（0.01 rps），已回读核验并保存到驱动器 EEPROM；"
                         f"本次量化运行速度 {actual_speed:g} mm/s")
        accel = int(self.cfg["bench"]["accel_rps2"])
        decel = int(self.cfg["bench"]["decel_rps2"])
        service.set_temporary_speed(raw_speed, accel, decel)
        limit = self.cfg["bench"].get("force_limit_N")
        if jog_only:
            service.arm_jog(mechanics)
        else:
            service.arm(mechanics, None if limit in (None, "", 0) else float(limit))
        return mechanics, actual_speed


from prod_position_protocol import PositionCalibrationLink


class CanLink(PositionCalibrationLink):
    """被测电机 CAN：命令走原工程 MotorCtrlClient，遥测由本类的接收线程解码。"""

    def __init__(self, cfg: dict, log=print):
        self.cfg = cfg
        self.log = log
        self.bus = None
        self.client = None
        self.control = None
        self.state = "未连接"
        self.error = ""
        self.channel = str(cfg["can"].get("channel", "0"))
        self.motor_id = int(cfg["can"].get("motor_id", 0))
        self.samples: deque[TelemetrySample] = deque(maxlen=30000)
        self.halls = deque(maxlen=30000)
        # Ignore unsolicited diagnostics outside the requesting connection.
        self._hlp_bus = None
        # Keep incomplete-current TLM3/HLP only in the experiment-1 Hall stream.
        self._passive_halls = deque(maxlen=self.halls.maxlen)
        self._passive_seq = 0
        self._partial_passive_sample = None
        self.lock = threading.Lock()
        self.latest: TelemetrySample | None = None
        self.rx_count = 0
        self.bad_frames = 0
        self.stop_event = threading.Event()
        self.thread: threading.Thread | None = None
        # Optional receiver for the direct-PWM experiment.  It is attached only
        # while that experiment is running so normal TLM3/TLM4 telemetry keeps
        # the existing production path unchanged.
        self.pwm_receiver = None
        self.alignment_temperature_monitor_enabled = False
        self.latest_pwm = None
        self.hall_param_broker = None
        self.control_param_broker = None
        self.hall_adc_capture = None
        self._firmware_version_query = None
        self.firmware_version_cache = None
        self.firmware_version_received_at = 0.
        self._ota_safe_lock = threading.Lock()

    def latest_pwm_snapshot(self):
        with self.lock:
            return self.latest_pwm

    def attach_pwm_receiver(self, receiver) -> None:
        """Route PWC1 (0x360 + Motor ID) readbacks to a phase-Hall receiver."""
        with self.lock:
            if self.pwm_receiver is not None and self.pwm_receiver is not receiver:
                raise DeviceError('已有测试占用 PWC1 状态接收，请先停止当前测试')
            self.pwm_receiver = receiver

    def detach_pwm_receiver(self, receiver=None) -> None:
        with self.lock:
            if receiver is None or self.pwm_receiver is receiver:
                self.pwm_receiver = None

    def save_hall_parameters(self, values, timeout=2., cancel=None):
        self.disable_and_verify()
        return self._hall_parameters(values, timeout, cancel)

    def read_hall_parameters(self, timeout=2., *, retries=1, cancel=None, on_retry=None):
        return self._hall_parameters(None, timeout, cancel, read_retries=retries, on_retry=on_retry)

    def read_control_parameters(self, timeout=1., cancel=None):
        """Read 0x20D group 0 on the shared RX thread; never write parameters."""
        from bench_hall_flash import ReplyBroker
        from prod_thrust_diagnostics import parse_control_parameters
        self.check()
        client, bus, node, stop = self.client, self.bus, self.motor_id, self.stop_event
        broker = ReplyBroker()
        with self.lock:
            if self.control_param_broker is not None:
                raise DeviceError('板端控制参数读取仍在进行')
            self.control_param_broker = broker
        try:
            def send(arb, payload):
                self.check()
                if cancel is not None and cancel.is_set():
                    raise DeviceError('控制参数读取已取消')
                if self.client is not client or self.bus is not bus or self.motor_id != node:
                    raise DeviceError('控制参数读取期间 CAN 连接或节点改变')
                client._send(arb, payload)
            reply = broker.exchange(send, 0x20D, bytes((node, 1, 0, 0, 0, 0, 0, 0)),
                lambda r: len(r) == 48 and r[:4] == bytes((node, 2, 0, 0)), timeout)
            self.check()
            if (self.client is not client or self.bus is not bus or self.motor_id != node
                    or self.stop_event is not stop or stop.is_set()
                    or (cancel is not None and cancel.is_set())):
                raise DeviceError('控制参数读取期间连接改变或操作已取消')
            return parse_control_parameters(reply, node)
        except TimeoutError as exc:
            raise DeviceError('读取板端电流上限超时（0x20D 组0）；未发送保存或励磁指令') from exc
        finally:
            with self.lock:
                if self.control_param_broker is broker:
                    self.control_param_broker = None

    def _hall_parameters(self, values, timeout=2., cancel=None, *, read_retries=1, on_retry=None):
        """Read or reconcile a Hall Flash transaction on one live node and connection."""
        from bench_hall_flash import ReplyBroker, request_params, validate_params
        from hcanbus_fd import CanTransmitError

        self.check()
        client, bus, node, channel, stop = self.client, self.bus, self.motor_id, self.channel, self.stop_event
        broker = ReplyBroker()
        with self.lock:
            if self.hall_param_broker is not None:
                raise DeviceError('板端霍尔参数读取仍在进行')
            self.hall_param_broker = broker

        def check_scope():
            if (self.client is not client or self.bus is not bus or self.motor_id != node
                    or self.channel != channel or self.stop_event is not stop or stop.is_set()):
                raise DeviceError('霍尔参数操作期间 CAN 连接、通道或节点改变')
            if cancel is not None and cancel.is_set():
                if values is None:
                    raise DeviceError('组 6 霍尔参数读取已停止')
                raise DeviceError('霍尔参数操作已停止；若已发送保存，请刷新参数核对')

        last_send = None
        def send(arb, payload):
            nonlocal last_send
            if last_send is not None:
                pause = .025 - (time.monotonic() - last_send)
                if pause > 0:
                    time.sleep(pause)
            check_scope()
            self.check()
            try:
                client._send(arb, payload)
            finally:
                last_send = time.monotonic()

        def recover():
            check_scope()
            bus.recover_canfd()
            started = time.monotonic()
            while time.monotonic() - started < 1.:
                check_scope()
                sample = self.latest_sample()
                if sample and started < sample.t <= time.monotonic():
                    self.check()
                    return
                time.sleep(.02)
            raise DeviceError(f'霍尔参数通信恢复后未收到 Motor {node} 的新遥测')

        def read():
            attempt = 0
            while True:
                try:
                    reply = request_params(broker, send, node, timeout=timeout)
                except (CanTransmitError, TimeoutError) as exc:
                    check_scope()
                    if attempt >= read_retries:
                        raise
                    attempt += 1
                    if on_retry is not None:
                        on_retry(attempt)
                    # Recover once on a lost reply. Further reads require live
                    # telemetry in send(), without resetting a healthy adapter.
                    if attempt == 1 or isinstance(exc, CanTransmitError):
                        recover()
                    continue
                check_scope()
                return reply

        def same_flash(reply, target):
            actual, source = reply
            return source == 1 and struct.pack('<4f', *actual) == struct.pack('<4f', *target)

        try:
            before = read()
            if values is None:
                return before
            target = validate_params(values)
            if same_flash(before, target):
                return before
            for attempt in range(2):
                try:
                    request_params(broker, send, node, target, timeout)
                except (CanTransmitError, TimeoutError) as exc:
                    # The adapter can lose the ACK after Flash has already changed.
                    recover()
                    actual = read()
                    if same_flash(actual, target):
                        return actual
                    if attempt == 0 and before[1] == 1 and same_flash(actual, before[0]):
                        # Require the same old Flash value in a second independent reply.
                        confirmed = read()
                        if same_flash(confirmed, target):
                            return confirmed
                        if same_flash(confirmed, before[0]):
                            continue
                    raise DeviceError('霍尔参数写入未确认，恢复后 Flash 回读与目标不符；已停止写入') from exc
                actual = read()
                if same_flash(actual, target):
                    return actual
                raise DeviceError('霍尔参数保存应答已收到，但独立回读的 Flash 来源或四项值不符')
        finally:
            with self.lock:
                if self.hall_param_broker is broker:
                    self.hall_param_broker = None

    def read_firmware_version(self, timeout=1.):
        """Read 0x20A on the existing RX thread without entering Bootloader.

        The reply has no transaction ID.  Require a frame received after this
        request and never satisfy a new request from a cached/unsolicited reply.
        A running CAN connection is sufficient: Bootloader may have no TLM.
        """
        try:
            wait_s = float(timeout)
        except (TypeError, ValueError) as exc:
            raise ValueError('版本查询超时须为正数') from exc
        if not math.isfinite(wait_s) or wait_s <= 0:
            raise ValueError('版本查询超时须为有限正数')
        with self.lock:
            if self._firmware_version_query is not None:
                raise DeviceError('固件版本查询仍在进行，请等待本次查询完成')
            if not self.running or self.stop_event.is_set():
                raise DeviceError('CAN 未连接，无法查询固件版本')
            if self.error:
                raise DeviceError('CAN 接收异常：'+self.error)
            client, bus, node, stop = self.client, self.bus, self.motor_id, self.stop_event
            if not 1 <= node <= 127:
                raise DeviceError('版本查询仅允许具体 Motor ID 1..127')
            query = dict(event=threading.Event(), result=None, error='', client=client,
                         bus=bus, node=node, stop=stop, sent_at=time.monotonic())
            query['deadline'] = query['sent_at'] + wait_s
            self._firmware_version_query = query
            self.firmware_version_cache = None
            self.firmware_version_received_at = 0.
        deadline = query['deadline']
        try:
            # No BOOT/IAP command, no second bus, and no drain_rx: telemetry
            # and other protocol receivers continue consuming their own frames.
            client._send(0x20A, bytes([node, 1]) + struct.pack('<I', 0) + bytes(2))
            while True:
                with self.lock:
                    if (self.client is not client or self.bus is not bus or self.motor_id != node
                            or self.stop_event is not stop or stop.is_set() or not self.running):
                        raise DeviceError('固件版本查询期间 CAN 已断开或连接/节点改变')
                    if query['error']:
                        raise DeviceError(query['error'])
                    if self.error:
                        raise DeviceError('固件版本查询期间 CAN 接收失败：'+self.error)
                    if query['result'] is not None:
                        return dict(query['result'])
                remaining = deadline-time.monotonic()
                if remaining <= 0:
                    raise DeviceError(f'固件版本查询超时（0x20A，Motor {node}，{wait_s:g} s）；未收到本次请求的新鲜应答')
                query['event'].wait(min(remaining, .05))
        finally:
            with self.lock:
                if self._firmware_version_query is query:
                    self._firmware_version_query = None

    def _note_firmware_version(self, payload, received_at, bus, stop, node):
        """Route only a fresh, matching device reply to the outstanding query."""
        data = bytes(payload)
        if len(data) < 8 or data[0] != node or data[1] != 2 or data[7] not in (0, 1):
            return
        reply = dict(node_id=data[0], version=struct.unpack_from('<I', data, 2)[0],
                     active_slot=data[6], in_bootloader=bool(data[7]))
        with self.lock:
            query = self._firmware_version_query
            if (query is None or query['result'] is not None or query['error']
                    or query['node'] != node or query['bus'] is not bus or query['stop'] is not stop
                    or self.bus is not bus or self.stop_event is not stop or self.motor_id != node
                    or self.client is not query['client'] or stop.is_set()
                    or not query['sent_at'] < received_at <= query['deadline']):
                return
            query['result'] = reply
            self.firmware_version_cache = dict(reply)
            self.firmware_version_received_at = received_at
            query['event'].set()

    # ---- 连接 ----
    @staticmethod
    def _shutdown_bus(bus):
        shutdown = getattr(bus, 'shutdown', None) or getattr(bus, 'close', None)
        if shutdown is None:
            raise DeviceError('CAN 驱动没有可用的关闭接口')
        shutdown()

    def connect(self, channel=None, motor_id=None):
        import hcanbus_fd
        from prod_protocol import MotorCtrlClient
        selected = str(self.channel if channel is None else channel).strip()
        node = int(self.motor_id if motor_id is None else motor_id)
        if not 1 <= node <= 127:
            raise DeviceError('生产测试禁止使用广播；Motor ID 须在 1..127')
        # 旧会话必须真正释放，才能打开相同 USB 通道。
        self.disconnect()
        self.channel, self.motor_id = selected, node
        self.state, self.error = '连接中', ''
        bus = None
        try:
            bus = hcanbus_fd.open_can(selected, hcanbus_fd.CanFdParams())
            client = MotorCtrlClient(bus, node)
            self.samples.clear(); self.halls.clear(); self.latest = None
            self._passive_halls.clear()
            self._passive_seq = 0
            self._partial_passive_sample = None
            self.rx_count = self.bad_frames = 0
            stop = threading.Event()
            self.stop_event = stop
            self.bus, self.client = bus, client
            self.thread = threading.Thread(target=self._rx_loop, args=(bus,stop,node), name='production-can-rx', daemon=True)
            self.thread.start()
            timeout = float(self.cfg['can'].get('connect_timeout_s',3.))
            deadline = time.monotonic()+timeout
            while time.monotonic()<deadline:
                if self.error:raise DeviceError(self.error)
                if self.latest_sample() is not None:
                    self.state='已连接';return
                if not self.thread.is_alive():raise DeviceError('CAN 接收线程已退出')
                time.sleep(.02)
            raise DeviceError(f'通道已打开，但 {timeout:g} s 内未收到 Motor {node} 的遥测（0x{TELEMETRY_BASE+node:03X}）；请检查电机控制板供电、Motor ID 和通道')
        except Exception as exc:
            cleanup = ''
            try:
                if self.bus is bus and bus is not None:self.disconnect()
                elif bus is not None:self._shutdown_bus(bus)
            except Exception as close_exc:cleanup='；释放 CAN 失败：'+str(close_exc)
            self.state='连接失败';self.error=str(exc)+cleanup
            raise DeviceError(self.error) from exc

    def _rx_loop(self, bus, stop, node):
        import hcanbus_fd
        from bench_telemetry import decode_telemetry
        from bench_static_capture import HallSample
        from bench_phase_pwm import decode_snapshot, command_payload, COMMAND_ID
        temperature_poll_at = 0.
        take_batch = getattr(bus, 'take_rx_batch', None)
        while not stop.is_set():
            # Idle temperature monitoring sends only command=2 (readback),
            # never an ON, OFF or power-session command. Active jobs own polling.
            if (self.alignment_temperature_monitor_enabled and self.pwm_receiver is None
                    and time.monotonic() >= temperature_poll_at):
                temperature_poll_at = time.monotonic() + .1
                try:
                    self.client._send(COMMAND_ID, command_payload(node, 2, sequence=0))
                except Exception as exc:
                    if not stop.is_set():self.error = '温度读回请求失败：' + str(exc)
                    return
            try:
                if take_batch is not None:
                    frames = take_batch(64)
                else:
                    message = bus.recv(timeout=.05)
                    frames = [] if message is None else [(message.arbitration_id, message.is_extended_id, message.data)]
            except Exception as exc:
                if not stop.is_set():self.error = 'CAN 接收中断：'+str(exc)
                return
            if not frames:
                worker = getattr(bus, '_rx_thread', None)
                if worker is not None and not worker.is_alive():
                    if not stop.is_set():self.error = 'CAN 驱动接收线程已退出，请点击重新连接电机'
                    return
                if take_batch is not None:
                    stop.wait(.001)
                continue
            # Drain the adapter's single RX worker in batches, as on the reference bench.
            for raw_id, extended, payload in frames:
                if stop.is_set():return
                received_at = time.monotonic()
                if extended:continue
                try:arbitration=hcanbus_fd.normalize_std_id11(raw_id)
                except Exception:continue
                if arbitration == 0x20A:
                    self._note_firmware_version(payload, received_at, bus, stop, node)
                    continue
                if arbitration == 0x20D:
                    broker = self.control_param_broker
                    if broker is not None:
                        broker.note(arbitration, bytes(payload))
                    continue
                if arbitration == 0x20E:
                    broker = self.hall_param_broker
                    if broker is not None:
                        broker.note(arbitration, bytes(payload))
                    continue
                # Direct 0x206 PWM firmware publishes a read-only PWC1 snapshot on
                # 0x360 + node.  It is intentionally kept separate from the
                # production TLM3/TLM4 stream and consumed by PwmReceiver.
                if arbitration == 0x360 + node:
                    try:
                        pwm_sample = decode_snapshot(bytes(payload))
                    except ValueError:
                        pwm_sample = None
                    if pwm_sample is not None:
                        # A malformed frame does not remove this connection's
                        # known PWC1 capability. The last valid sample keeps its timestamp.
                        with self.lock:
                            self.latest_pwm = pwm_sample
                    receiver = self.pwm_receiver
                    if receiver is not None:
                        receiver.note(bytes(payload))
                    continue
                if arbitration!=TELEMETRY_BASE+node:continue
                payload=bytes(payload)
                try:packet=decode_telemetry(payload, allow_missing_passive_current=True)
                except Exception:
                    with self.lock:self.bad_frames+=1
                    continue
                if packet['telemetry_format'] in ('HLP1', 'HLP2') and self._hlp_bus is not bus:
                    continue
                sample=TelemetrySample(time.monotonic(),time.time(),payload.hex(),packet,self.rx_count+1)
                try:
                    hall = HallSample(sample.t,sample.host_s,packet['hall_sin_raw'],packet['hall_cos_raw'],packet['pos_act'],sample.raw_hex,sample.seq,
                           telemetry_format=packet['telemetry_format'],hall_angle_rad=packet.get('hall_angle_rad'),
                           hall_zero_angle_rad=packet.get('hall_zero_angle_rad'),iq_meas=packet.get('iq_meas'),iq_ref=packet.get('iq_ref'),
                           ia_counts=packet.get('ia_counts'),ib_counts=packet.get('ib_counts')) if packet.get('hall_valid') else None
                except (KeyError,TypeError,ValueError):
                    with self.lock:self.bad_frames+=1
                    continue
                with self.lock:
                    if stop.is_set():return
                    self._passive_seq += 1
                    if hall is not None:
                        passive = hall if hall.seq == self._passive_seq else replace(hall, seq=self._passive_seq)
                        self._passive_halls.append(passive)
                    if packet['telemetry_format'] in ('TLM3', 'HLP1', 'HLP2') and not packet['current_valid']:
                        self._partial_passive_sample = sample
                        self.bad_frames += 1
                        continue
                    self._partial_passive_sample = None
                    self.samples.append(sample)
                    if hall is not None:self.halls.append(hall)
                    self.latest=sample;self.rx_count+=1
                    capture = self.hall_adc_capture
                if capture is not None and hall is not None:
                    capture.note(hall)

    def disconnect(self):
        with self.lock:
            query = self._firmware_version_query
            if query is not None:
                query['error'] = 'CAN 已断开，本次固件版本查询失效'
                query['event'].set()
            self.firmware_version_cache = None
            self.firmware_version_received_at = 0.
        capture = self.hall_adc_capture
        if capture is not None: capture.fail('CAN 已断开，本轮 ADC 采集无效')
        self.hall_adc_capture = None
        self.stop_event.set()
        self.pwm_receiver = None
        self.latest_pwm = None
        if self.client:self.client.end_power_session()
        thread=self.thread;bus=self.bus
        self.state='断开中'
        # 接收线程持有自己的 bus / Event，绝不复用新连接的对象。
        if thread is not None and thread.is_alive():thread.join(.3)
        errors=[]
        if bus is not None:
            try:self._shutdown_bus(bus)
            except Exception as exc:errors.append('关闭 CAN 失败：'+str(exc))
        if thread is not None and thread.is_alive():thread.join(1.)
        if thread is not None and thread.is_alive():errors.append('CAN 接收线程尚未退出，禁止重开通道')
        if errors:
            self.state='断开失败';self.error='；'.join(errors)
            raise DeviceError(self.error)
        self.thread=self.bus=self.client=None
        with self.lock:
            self.latest=None
            self._partial_passive_sample = None
            self._passive_halls.clear()
        self.state='未连接';self.error=''

    def disable_and_verify(self, timeout=3., limit_A=.05):
        # Signed TLM currents can become zero when PWM is off. Confirm actual
        # raw phase currents and both disabled loops through fresh PWC1 too.
        return self.disable_for_ota(timeout, limit_A, require_pwm=True)

    def verify_preflight_shutdown(self, connection, expected_app):
        """Require the checked unified APP and PWC1 before starting an experiment."""
        if expected_app is None:
            raise DeviceError('缺少已核对的 APP，无法核验关断')
        return self._verify_shutdown_with_recovery(connection, expected_app)

    def verify_pre_ota_shutdown(self, connection):
        """Quiesce this connection before handing it to the OTA tool, including older APPs."""
        return self._verify_shutdown_with_recovery(connection, expected_app=None)

    def _verify_shutdown_with_recovery(self, connection, expected_app):
        from bench_dut_safety import DutDisableError
        from hcanbus_fd import CanTransmitError

        bus, stop = self.bus, self.stop_event
        before_ota = expected_app is None
        had_pwm = self.latest_pwm_snapshot() is not None

        def check_connection():
            if (connection != (id(self.client), self.motor_id, self.channel)
                    or self.bus is not bus or self.stop_event is not stop or stop.is_set()
                    or not self.running or self.error):
                raise DeviceError('实验准备期间 CAN 已断开、接收异常或连接/节点改变')

        def verify_off():
            check_connection()
            proof = self.disable_for_ota(require_pwm=not before_ota, allow_legacy_pre_ota=before_ota,
                                         expected_connection=connection)
            if had_pwm and proof['pwm'] is None:
                raise DeviceError('此前已收到 PWC1，本次关断必须取得新的 PWM 回读')
            check_connection()
            return proof

        try:
            return verify_off()
        except DutDisableError as exc:
            if not all(isinstance(error, CanTransmitError) for _, error in exc.failures):
                raise
            had_pwm = had_pwm or self.latest_pwm_snapshot() is not None
            first_error = str(exc)
        except CanTransmitError as exc:
            # Only the read-only PWC1 query is sent outside the complete OFF group.
            if exc.can_id != 0x206 or exc.payload[:2] != bytes((connection[1], 2)):
                raise
            had_pwm = True
            first_error = str(exc)

        try:
            check_connection()
            bus.recover_canfd()
            # The RX object keeps its last decoded sample across adapter resets.
            # Before OTA an old APP may support only legacy telemetry. After OTA
            # require the same TLM3 APP, version and slot as the verified receipt.
            allowed_formats = ('legacy24', 'legacy32', 'TLM2', 'TLM3', 'TLM4') if before_ota else ('TLM3',)
            reset_at = time.monotonic()
            while True:
                check_connection()
                now = time.monotonic()
                sample = self.latest_sample()
                if (sample and reset_at < sample.t <= now and now - sample.t < .5
                        and sample.packet.get('telemetry_format') in allowed_formats):
                    break
                if now >= reset_at + 1.:
                    raise DeviceError(f'CAN 恢复后未收到 Motor {connection[1]} 的有效新遥测')
                time.sleep(.02)
            app = None
            if not before_ota:
                app = self.read_firmware_version(timeout=1.)
                if any(app[key] != expected_app[key] for key in ('node_id', 'active_slot', 'version', 'in_bootloader')):
                    raise DeviceError('恢复后板端节点、APP 或活动分区与本轮核对结果不一致')
            proof = verify_off()
        except BoardProtectionError as exc:
            raise BoardProtectionError(f'{exc}\nCAN 通道已恢复，已收到同一节点的新遥测。首次发送记录：{first_error}') from exc
        except Exception as exc:
            raise DeviceError(f'{first_error}；同通道恢复后仍未确认关断：{exc}') from exc
        proof['can_recovery'] = dict(first_error=first_error, app_readback=app)
        return proof

    def disable_for_ota(self, timeout=3., limit_A=.05, require_pwm=False, *, release_session=True,
                        retry_off_interval_s=None, allow_legacy_pre_ota=False, expected_connection=None,
                        thermal_pause=False):
        """Disable software output and verify fresh feedback before/after OTA.

        This does not disconnect the shared power supply and does not attest to
        the Bootloader interval.  Normal checks require TLM3/4. Only the OTA
        handoff may explicitly allow the decoder's legacy24/legacy32/TLM2
        layouts, so an old APP can be upgraded before new telemetry is required.
        Legacy24 has only Iq feedback; missing phase currents are never invented
        or reported as verified. After OTA, TLM3 and PWC1 are still mandatory.
        PWC1, when known or observed, must also confirm that its outputs are off.
        No PWM query is sent to an unknown legacy 0x206 implementation.
        A supplied retry interval repeats OFF only, with a fixed overall deadline
        and fresh feedback required after the last OFF attempt.
        """
        from bench_phase_pwm import COMMAND_ID, command_payload
        try:
            timeout, limit_A = float(timeout), float(limit_A)
        except (TypeError, ValueError) as exc:
            raise ValueError('输出关断检查的超时和电流门限必须是正数') from exc
        if not (math.isfinite(timeout) and timeout > 0 and math.isfinite(limit_A) and limit_A > 0):
            raise ValueError('输出关断检查的超时和电流门限必须是有限正数')
        if retry_off_interval_s is not None:
            retry_off_interval_s = float(retry_off_interval_s)
            if not math.isfinite(retry_off_interval_s) or retry_off_interval_s <= 0:
                raise ValueError('关闭指令重发间隔必须是有限正数')
        if not isinstance(require_pwm, bool):
            raise ValueError('require_pwm 必须为布尔值')
        if not isinstance(allow_legacy_pre_ota, bool):
            raise ValueError('allow_legacy_pre_ota 必须为布尔值')
        if require_pwm and allow_legacy_pre_ota:
            raise ValueError('烧录后或运行期的严格关断检查不能启用旧固件升级兼容')
        if thermal_pause and (not require_pwm or release_session or expected_connection is None):
            raise ValueError('温度保护停机回读需要本轮 CAN 会话以及 PWC1 关断反馈')
        if not self._ota_safe_lock.acquire(blocking=False):
            raise DeviceError('输出关断检查仍在进行')
        try:
            if not self.running or self.stop_event.is_set():
                raise DeviceError('CAN 未连接，无法确认输出关断状态')
            client, bus, node, stop = self.client, self.bus, self.motor_id, self.stop_event
            channel = self.channel
            if expected_connection is not None and expected_connection != (id(client), node, channel):
                raise DeviceError('上下文中的 CAN 连接、节点或通道已改变，无法核实本次关断')
            pwm_required = require_pwm or self.latest_pwm_snapshot() is not None
            if release_session:
                client.end_power_session()
            self.disable_dut(client=client)
            sent = time.monotonic()
            first_sent, attempts = sent, 1
            deadline = sent + timeout
            next_off = sent + retry_off_interval_s if retry_off_interval_s is not None else math.inf
            # The six OFF frames already used the bus. Give board feedback a
            # chance to arrive before issuing the first snapshot request.
            next_query = sent + .06
            first_pwm_sequence = None
            reason = '等待关闭输出后的两帧新鲜电流反馈'
            while time.monotonic() < deadline:
                now = time.monotonic()
                if (self.client is not client or self.bus is not bus or self.motor_id != node
                        or self.channel != channel or self.stop_event is not stop or stop.is_set() or not self.running):
                    raise DeviceError('输出关断检查期间 CAN 已断开或连接/节点改变')
                if self.error:
                    raise DeviceError('输出关断检查期间 CAN 接收失败：'+self.error)
                pwm = self.latest_pwm_snapshot()
                pwm_required = pwm_required or pwm is not None
                frames = [sample for sample in self.history() if sent < sample.t <= now]
                currents = []
                tlm_ready = len(frames) >= 2
                if tlm_ready and (frames[-2].t >= frames[-1].t or
                        frames[-2].packet.get('telemetry_format') != frames[-1].packet.get('telemetry_format')):
                    reason, tlm_ready = '等待同一遥测格式的两帧连续新电流反馈', False
                if tlm_ready:
                    for sample in frames[-2:]:
                        if not 0 <= now-sample.t < .5:
                            reason, tlm_ready = '关闭输出后的电流反馈已过期', False
                            break
                        packet = sample.packet
                        try:
                            fmt = packet['telemetry_format']
                            if expected_connection is not None and not allow_legacy_pre_ota and fmt != 'TLM3':
                                raise ValueError('实验前核验需要统一 APP 的 TLM3 电流反馈')
                            if fmt not in ('TLM3', 'TLM4'):
                                legacy_sizes = {'legacy24': 24, 'legacy32': 32, 'TLM2': 64}
                                if not allow_legacy_pre_ota or fmt not in legacy_sizes:
                                    raise ValueError(f'当前遥测格式为 {fmt}；本次检查需要 TLM3/TLM4 两相电流反馈')
                                if packet.get('payload_len') != legacy_sizes[fmt]:
                                    raise ValueError(f'{fmt} 遥测长度不符，拒绝猜测电流字段')
                            phase_present = fmt != 'legacy24'
                            scale = packet['current_a_per_count'] if fmt == 'TLM4' else .001374
                            if (not isinstance(scale, (int, float)) or isinstance(scale, bool)
                                    or not math.isfinite(scale) or not 0 < scale < .01):
                                raise ValueError('板端电流换算系数无效')
                            row = {}
                            keys = ('iq_ref', 'iq_meas', 'ia_counts', 'ib_counts') if phase_present else ('iq_ref', 'iq_meas')
                            for key in keys:
                                value = packet[key]
                                if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value):
                                    raise ValueError(f'{key} 电流读数缺失或不是有限数值')
                                row[key] = value * scale
                                if abs(row[key]) > limit_A:
                                    raise ValueError(f'{key}={row[key]:.6g} A，未回到 ±{limit_A:g} A 以内')
                            # OFF must also remove the current command, retaining
                            # the existing half-count tolerance for a zero Iq ref.
                            if abs(packet['iq_ref']) > .5:
                                raise ValueError(f"Iq 参考仍为 {packet['iq_ref']:g} counts，关闭命令未确认")
                            currents.append(dict(t=sample.t, telemetry_format=fmt,
                                                 a_per_count=scale, currents_A=row,
                                                 phase_currents_present=phase_present))
                        except (KeyError, TypeError, ValueError) as exc:
                            reason, tlm_ready = str(exc), False
                            break
                pwm_evidence = None
                pwm_ready = not pwm_required
                if pwm_required:
                    try:
                        if pwm is None or not sent < pwm.t <= now or not 0 <= now-pwm.t < .5:
                            raise ValueError('尚未收到关闭输出后的新鲜 PWC1 关断回读')
                        if pwm.fault_flags and not (thermal_pause and pwm.fault_flags == 2):
                            from bench_phase_pwm import pwm_fault_names
                            description = '、'.join(pwm_fault_names(pwm.fault_flags)) or '未知故障'
                            message = f'Motor {node} 的 PWC1 仍报告故障：0x{pwm.fault_flags:X}（{description}）'
                            if thermal_pause:
                                raise BoardProtectionError(message)
                            if expected_connection is not None and pwm.fault_flags & 1:
                                raise BoardProtectionError(
                                    f'{message}。板端回读 Ia={pwm.ia_A:.3f} A、Ib={pwm.ib_A:.3f} A，'
                                    f'active={pwm.active}、off_mask={pwm.off_mask}、CCR={tuple(pwm.ccr)}。'
                                    '请停机核查驱动及相电流采样，按台架规程解除过流保护后再测。')
                            raise ValueError(message)
                        if first_pwm_sequence is None:
                            first_pwm_sequence = pwm.sample_seq
                        if not 0 < (pwm.sample_seq - first_pwm_sequence) % (1 << 32) < (1 << 31):
                            raise ValueError('等待关断后的 ADC 样本序号继续更新')
                        if pwm.active != 0 or tuple(pwm.ccr) != (0, 0, 0, 0) or pwm.off_mask != 3:
                            raise ValueError(f'PWC1 未确认关断：active={pwm.active}，CCR={tuple(pwm.ccr)}，off_mask={pwm.off_mask}')
                        if pwm.position_loop != 0 or pwm.current_loop != 0:
                            raise ValueError('PWC1 位置环或电流环仍然启用')
                        if not all(math.isfinite(value) and abs(value) <= limit_A for value in (pwm.ia_A, pwm.ib_A)):
                            raise ValueError(f'PWC1 两相电流未归零：Ia={pwm.ia_A:.6g} A，Ib={pwm.ib_A:.6g} A')
                        pwm_evidence = dict(t=pwm.t, sample_seq=pwm.sample_seq, active=pwm.active, ccr=list(pwm.ccr),
                            off_mask=pwm.off_mask, position_loop=pwm.position_loop,
                            current_loop=pwm.current_loop, ia_A=pwm.ia_A, ib_A=pwm.ib_A)
                        if thermal_pause:
                            pwm_evidence.update(fault_flags=pwm.fault_flags, last_fault_flags=pwm.last_fault_flags,
                                fault_sequence=pwm.fault_sequence if pwm.fault_history_present else None)
                        pwm_ready = True
                    except (AttributeError, TypeError, ValueError) as exc:
                        reason = str(exc)
                if tlm_ready and pwm_ready:
                    phases_verified = all(row['phase_currents_present'] for row in currents) or pwm_evidence is not None
                    legacy_used = any(row['telemetry_format'] not in ('TLM3', 'TLM4') for row in currents)
                    scope = '仅验证本次 APP 反馈，不证明 Bootloader/烧录时间窗的硬件关断'
                    if not phases_verified:
                        scope = '旧版24B仅确认关断后的给定和实测Iq归零；未验证两相电流，仅用于升级前检查；烧录后须重新严格核验'
                    return dict(node_id=node, channel=str(self.channel), checked_at=time.time(),
                                shutdown_sent_at=sent, limit_A=limit_A, tlm=currents,
                                shutdown_first_sent_at=first_sent, shutdown_attempts=attempts,
                                pwm_required=bool(pwm_required), pwm=pwm_evidence,
                                ota_precheck_passed=not thermal_pause, legacy_pre_ota=legacy_used,
                                phase_currents_verified=phases_verified,
                                output_disabled_verified=phases_verified, power_supply_disconnected=False,
                                scope=scope)
                if now >= next_off:
                    # A successful host send is not a board acknowledgement.
                    # Retry through a communication gap, including after a
                    # watchdog trip; OFF preserves firmware fault history.
                    self.disable_dut(client=client)
                    sent = time.monotonic()
                    attempts += 1
                    next_off = sent + retry_off_interval_s
                    next_query = sent + .06
                    first_pwm_sequence = None
                elif pwm_required and not pwm_ready and now >= next_query:
                    client._send(COMMAND_ID, command_payload(node, 2, sequence=0))
                    next_query = time.monotonic() + .1
                time.sleep(.02)
            raise DeviceError('输出关断检查未通过：'+reason)
        finally:
            self._ota_safe_lock.release()

    # ---- 运行期 ----
    @property
    def running(self) -> bool:
        return (self.bus is not None and self.client is not None
                and self.thread is not None and self.thread.is_alive())

    def history(self) -> list[TelemetrySample]:
        with self.lock:
            return list(self.samples)

    def hall_history(self):
        with self.lock:
            return list(self.halls)

    def passive_hall_history(self):
        with self.lock:
            return list(self._passive_halls)

    @contextmanager
    def position_comparison(self, job, limit):
        """Only the independent medium-motor pass may replace TLM3 with HLP."""
        client, bus, node, stop = self.client, self.bus, self.motor_id, self.stop_event
        if (not getattr(job, 'board_check', None) or job.recipe['profile'] != 'medium'
                or job.recipe['motor_id'] != node or client is None or job.resume):
            raise DeviceError('同帧位置采集仅适用于当前中电机的独立复测')

        def connected():
            return (self.client is client and self.bus is bus and self.motor_id == node
                    and self.stop_event is stop and not stop.is_set())

        def request(active):
            if not connected():
                raise DeviceError('位置复测期间 CAN 连接或电机节点改变')
            client._send(0x228, bytes((node, int(active), 2 if active else 0, 0, 0, 0, 0, 0)))

        def wait_format(start, *, restoring=False):
            legacy = False
            while time.monotonic() - start < .55:
                job.check()
                if not connected():
                    raise DeviceError('位置复测期间 CAN 连接或电机节点改变')
                sample = self.check_passive_hall(limit, formats=('TLM3', 'HLP1', 'HLP2'))
                if sample.t >= start:
                    fmt = sample.packet['telemetry_format']
                    if not restoring and fmt in ('HLP1', 'HLP2'):
                        return fmt
                    if fmt == 'TLM3' and 'hall_raw_position_mm' in sample.packet:
                        if restoring:
                            return fmt
                        legacy = True
                time.sleep(.01)
            if not restoring and legacy:
                return 'TLM3'
            raise DeviceError('未收到新鲜的板端位置遥测，请检查统一测试固件和直连 CAN')

        job.check()
        self.check_passive_hall(limit)
        with self.lock:
            if self._hlp_bus is not None or not connected():
                raise DeviceError('位置复测连接已变更或正在使用')
            self._hlp_bus = bus
        active = True
        try:
            request(True)
            fmt = wait_format(time.monotonic())
            if fmt == 'TLM3':
                request(False)
                active = False
                wait_format(time.monotonic(), restoring=True)
                job.log('未收到 HLP，按 TLM3/L1 复测原始位置与实际反馈，无法单独评价 COS')
            else:
                job.log(f'{fmt} 复测原始霍尔、仅组 10 和组 10 + 组 13 融合输出')
            refresh = time.monotonic() + .45

            def check():
                nonlocal refresh
                if not connected():
                    raise DeviceError('位置复测期间 CAN 连接或电机节点改变')
                sample = self.check_passive_hall(limit, formats=(fmt,))
                if active and time.monotonic() >= refresh:
                    request(True)
                    refresh = time.monotonic() + .45
                return sample

            yield fmt, check
        finally:
            try:
                if active and connected():
                    request(False)
            finally:
                with self.lock:
                    self._hlp_bus = None
        # On normal completion restore ordinary telemetry before parameter queries.
        if active:
            wait_format(time.monotonic(), restoring=True)

    def check_passive_hall(self, limit_counts=30.0, *, formats=('TLM3',)):
        from bench_telemetry import PASSIVE_CURRENT_FIELDS, PassiveCurrentExceeded, passive_current_complete
        deadline = time.monotonic() + .12
        while True:
            with self.lock:
                sample = self._partial_passive_sample or self.latest
            self._check_telemetry_age(sample, 1.)
            if sample.packet.get('telemetry_format') not in formats:
                raise DeviceError('霍尔测量需要 ' + '/'.join(formats) + ' 64 字节遥测，采集期间禁止切换格式')
            values = (sample.packet.get(key) for key in PASSIVE_CURRENT_FIELDS)
            try:
                if passive_current_complete(values, limit_counts):
                    return sample
            except PassiveCurrentExceeded as exc:
                raise DeviceError(str(exc)) from exc
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise DeviceError('断电测量电流缺测，等待新遥测帧后仍未收齐四路电流')
            time.sleep(min(.005, remaining))

    def latest_sample(self) -> TelemetrySample | None:
        with self.lock:
            return self.latest

    def age(self) -> float:
        sample = self.latest_sample()
        return float("inf") if sample is None else time.monotonic() - sample.t

    def check(self, *, max_age_s=1.0) -> None:
        self._check_telemetry_age(self.latest_sample(), max_age_s)

    def _check_telemetry_age(self, sample, max_age_s):
        if not self.running:
            raise DeviceError("CAN 未连接")
        if sample is None or time.monotonic() - sample.t >= max_age_s:
            raise DeviceError(f"CAN 遥测已过期（超过 {max_age_s:g} s 没有新帧），请检查总线与被测电机供电")

    def send(self, name: str, *args):
        if self.client is None:
            raise DeviceError("CAN 未连接，无法发送命令")
        return getattr(self.client, name)(*args)

    def disable_dut(self, *, client=None) -> None:
        from bench_dut_safety import disable_dut

        if client is None:
            client = self.client
        if client is None or self.client is not client:
            raise DeviceError("CAN 未连接或会话已改变，无法关闭被测电机驱动")
        bus, stop = self.bus, self.stop_event
        node, channel = self.motor_id, self.channel
        first_frame = True

        def send_off(name, *args):
            nonlocal first_frame
            # The initial bridge OFF is immediate. Back-to-back OFF writes produced
            # TX errors on the bench adapter; space subsequent frames, including the last OFF.
            if not first_frame:
                time.sleep(.025)
            first_frame = False
            if (self.client is not client or self.bus is not bus or self.stop_event is not stop
                    or stop.is_set() or self.motor_id != node or self.channel != channel):
                raise DeviceError('关闭被测电机期间 CAN 连接、节点或通道已改变')
            getattr(client, name)(*args)

        disable_dut(client, send=send_off)

    def status_text(self) -> str:
        if not self.running:
            return "未连接"
        sample = self.latest_sample()
        if sample is None:
            return "已连接（无遥测）"
        packet = sample.packet
        return (f"Motor {self.motor_id} · iq {packet.get('iq_meas', float('nan')) * .001374:+.3f} A · "
                f"帧 {self.rx_count} · {self.age() * 1000:.0f} ms 前")
