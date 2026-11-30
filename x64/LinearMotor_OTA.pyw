#!/usr/bin/env python3
"""
LinearMotor CAN FD OTA — 单文件工具（双击运行，无黑框）

同目录需有 x64/hcanbus.dll（CANFD Analyser 厂商驱动）。
"""

from __future__ import annotations

import os
import queue
import struct
import sys
import threading
import time
import tkinter as tk
import zlib
from ctypes import POINTER, Structure, WinDLL, byref, c_int, c_ubyte, c_uint, c_ushort
from dataclasses import dataclass
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from typing import Callable, Optional

APP_DIR = Path(__file__).resolve().parent
if str(APP_DIR) not in sys.path:
    sys.path.insert(0, str(APP_DIR))

import ota_production_bridge as production_bridge

# --- H7 CAN FD IAP -----------------------------------------------------------

IAP_CAN_CMD_ID = 0x7F0
IAP_CAN_DATA_ID = 0x7F1
IAP_CAN_ACK_ID = 0x7F2
APP_CAN_VERSION_ID = 0x20A
APP_CAN_HALL_ABS_ID = 0x20B
VERSION_SRC_HOST = 0x01
VERSION_SRC_DEVICE = 0x02
VERSION_IMAGE_APP = 0x00
VERSION_IMAGE_BL = 0x01
HALL_ABS_SRC_HOST = 0x01
HALL_ABS_SRC_DEVICE = 0x02
HALL_ABS_STATE_NAMES = {
    0: "禁用/被回零抢占",
    1: "正在采样",
    2: "等待电机规格后匹配",
    3: "匹配成功",
    4: "无 LUT",
    5: "样本不足",
    6: "采样不稳定",
    7: "匹配拒绝",
    8: "ADC 错误",
}
BOOT_NODE_ID_MAX = 127
BOOT_SLOT_A = 0
BOOT_SLOT_B = 1
BOOT_SLOT_SIZE = 0xD800
BOOT_SLOT_A_START = 0x08005000
BOOT_SLOT_B_START = 0x08012800
MDK_ARM_DIR = APP_DIR.parent / "MDK-ARM"
DEFAULT_FW_A = MDK_ARM_DIR / "LinearMotorA.bin"
DEFAULT_FW_B = MDK_ARM_DIR / "LinearMotorB.bin"
FW_A_ALIASES = ("LinearMotorA.bin", "5000.bin", "7800.bin")
FW_B_ALIASES = ("LinearMotorB.bin", "12800.bin", "13800.bin")
BOOT_OTA_USE_RELOC = False
BOOT_APP_LINK_BASE = BOOT_SLOT_A_START
BOOT_APP_LINK_END = BOOT_APP_LINK_BASE + BOOT_SLOT_SIZE
BOOT_SLOT_RELOC_OFFSET = BOOT_SLOT_B_START - BOOT_APP_LINK_BASE
BOOT_RELOC_KEEP_ABS = frozenset(
    {
        BOOT_APP_LINK_BASE,
        0x0800F04F,
        0x0800F242,
        0x0800F247,
    }
)
IAP_BLOCK_SIZE = 256
IAP_DATA_MAX = 62
IAP_DATA_GAP_S = 0.005
DEFAULT_TIMEOUT = 2.0
# 查询分区：先短等 0x20A，无应答再 IAPn（Boot 下无 0x20A，勿等满 UI 超时）
PARTITION_QUERY_PROBE_S = 0.35
MIN_RESPONSE_TIMEOUT = 0.5
MAX_RESPONSE_TIMEOUT = 120.0
BOOT_TO_IAP_DELAY_S = 0.5
IAP_HSW_TIMEOUT_S = 1.5
IAP_RETRY_GAP_S = 0.6
IAP_HSW_RETRIES = 3
IAP_RD_TIMEOUT_S = 15.0
IAP_NX_TIMEOUT_S = 10.0
IAP_OK_TIMEOUT_S = 10.0
APP_AFTER_OTA_S = 1.0
# 通道探测勿用 0x7F0 BOOTn/IAPn，否则 APP 会进 BootLoader
FD_DLC_SIZES = (0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64)

IAP_ERR_NAMES = {
    0x01: "size 非法",
    0x02: "擦槽失败",
    0x03: "编程失败",
    0x04: "CRC 不符",
    0x06: "超时 / seq 错",
    0x07: "向量非法（A/B bin 用反）",
    0x09: "Meta 失败",
}



def slot_name(slot: int) -> str:
    if slot > BOOT_SLOT_B:
        return "无"
    return "A" if slot == BOOT_SLOT_A else "B"


def validate_image_for_slot(image: bytes, target_slot: int) -> None:
    """确认 bin 的 Reset 向量落在目标 Slot 链接区。"""
    if len(image) < 8:
        raise ValueError("固件过短")
    reset = struct.unpack_from("<I", image, 4)[0]
    base = BOOT_SLOT_A_START if target_slot == BOOT_SLOT_A else BOOT_SLOT_B_START
    if not (base <= reset < base + BOOT_SLOT_SIZE):
        raise ValueError(
            f"固件 Reset=0x{reset:08X} 与 OTA 目标 Slot {slot_name(target_slot)} "
            f"(期望 0x{base:08X}..) 不匹配；请使用 Keil LinearMotor"
            f"{'A' if target_slot == BOOT_SLOT_A else 'B'} Target 生成的 bin"
        )


def resolve_firmware_path(target_slot: int, path_a: Path, path_b: Path) -> Path:
    primary = path_b if target_slot == BOOT_SLOT_B else path_a
    if primary.is_file():
        return primary
    for name in (FW_B_ALIASES if target_slot == BOOT_SLOT_B else FW_A_ALIASES):
        candidate = MDK_ARM_DIR / name
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(
        f"缺少 Slot {slot_name(target_slot)} 固件：{primary}"
    )


def format_version(version: int | None) -> str:
    if version is None or version == 0:
        return "未知"
    version &= 0xFFFFFFFF
    aa = (version >> 24) & 0xFF
    bb = (version >> 16) & 0xFF
    cc = (version >> 8) & 0xFF
    dd = version & 0xFF
    return f"v{aa}.{bb}.{cc}.{dd}"


def format_partition_info(info: dict) -> str:
    node = info["node_id"]
    target = info["target_slot"]
    telem_id = 0x300 + (node & 0x7F)
    parts = [
        f"节点 {node}，OTA 将写入分区 {slot_name(target)}"
        f"（请用 LinearMotor{slot_name(target)}.bin）"
    ]
    if info.get("in_bootloader") is True:
        parts.append("当前在 BootLoader（无遥测，断电上电回 APP）")
    elif info.get("in_bootloader") is False:
        ver = info.get("app_version") or info.get("version")
        parts.append(
            f"APP {format_version(ver)} 运行中，遥测 ID=0x{telem_id:03X}"
            f"（Ctrl_Grav Motor ID 填 {node}）"
        )
    return "，".join(parts)


def format_hall_abs_info(info: dict) -> str:
    node = info["node_id"]
    captured = int(info.get("captured") or 0)
    state = int(info.get("state") or 0)
    state_name = HALL_ABS_STATE_NAMES.get(state, "未知")
    hall1 = float(info.get("hall1") or 0.0)
    hall2 = float(info.get("hall2") or 0.0)
    hall3 = float(info.get("hall3") or 0.0)
    saved = "已保存最新一次" if captured else "尚未保存"
    return (
        f"节点 {node}，上电霍尔：{saved}，状态 {state_name}({state})，"
        f"Hall1(Sin)={hall1:.3f}  Hall2(Cos)={hall2:.3f}  Hall3={hall3:.3f}"
    )


def pad_fd_payload(payload: bytes) -> bytes:
    size = len(payload)
    for dlc_size in FD_DLC_SIZES:
        if dlc_size >= size:
            return payload.ljust(dlc_size, b"\x00")
    raise ValueError(f"CAN FD payload too large: {size}")


def pad_boot_cmd(payload: bytes) -> bytes:
    """Boot 命令统一按 8 字节标准帧发送，与分析仪抓包一致。"""
    return pad_fd_payload(payload.ljust(8, b"\x00"))


def pad_ota_write_payload(payload: bytes) -> bytes:
    """WRITE_DATA：cmd+offset+len+data，补齐到 CAN FD DLC（最大 64 字节）。"""
    return pad_fd_payload(payload)


def _in_link_range(word: int) -> bool:
    return BOOT_APP_LINK_BASE <= word < BOOT_APP_LINK_END


def _is_mov_imm_insn_word(word: int) -> bool:
    hw0 = word & 0xFFFF
    if (hw0 & 0xFBF0) in (0xF240, 0xF2C0):
        return True
    if (hw0 & 0xFFF0) == 0xF040:
        return True
    return False


def _decode_imm16(hw0: int, hw1: int) -> int:
    imm16 = hw1 & 0xFF
    imm16 |= (hw1 & 0x7000) >> 4
    imm16 |= (hw0 & 0x80) << (12 - 7)
    imm16 |= (hw0 & 0xF) << 12
    imm16 |= (hw0 & 0x400) << (11 - 10)
    return imm16 & 0xFFFF


def _encode_imm_insn(hw0_template: int, imm16: int) -> int:
    hw0 = hw0_template & 0xFBF0
    hw0 |= hw0_template & 0xF
    hw0 |= ((imm16 >> 12) & 0xF) << 4
    hw0 |= ((imm16 >> 11) & 1) << 10
    hw0 |= ((imm16 >> 10) & 1) << 9
    hw0 |= ((imm16 >> 9) & 1) << 8
    hw1 = imm16 & 0xFF
    hw1 |= ((imm16 >> 8) & 7) << 8
    return hw0 | (hw1 << 16)


def _has_f6_movt_ahead(buf: bytes | bytearray, pos: int, span: int = 16) -> bool:
    end = min(len(buf), pos + span)
    for j in range(pos + 2, end, 2):
        hw = struct.unpack_from("<H", buf, j)[0]
        if (hw & 0xFFF0) == 0xF6C0:
            return True
    return False


def relocate_image(image: bytes) -> bytes:
    """Slot B OTA：重定位结果与 Keil @0x08012800 链接等价。"""
    result = bytearray(image)
    used = bytearray(len(result))

    for i in range(0, len(result) - 7, 2):
        if used[i]:
            continue
        word0 = struct.unpack_from("<I", result, i)[0]
        word1 = struct.unpack_from("<I", result, i + 4)[0]
        hw0, hw1 = word0 & 0xFFFF, word0 >> 16
        hw2, hw3 = word1 & 0xFFFF, word1 >> 16
        if (hw0 & 0xFBF0) != 0xF240 or (hw2 & 0xFBF0) != 0xF2C0:
            continue
        if (hw0 & 0xF) != (hw2 & 0xF):
            continue
        addr = (_decode_imm16(hw2, hw3) << 16) | _decode_imm16(hw0, hw1)
        if not (BOOT_APP_LINK_BASE <= addr < BOOT_APP_LINK_END):
            continue
        new_addr = addr + BOOT_SLOT_RELOC_OFFSET
        struct.pack_into("<I", result, i, _encode_imm_insn(hw0, new_addr & 0xFFFF))
        struct.pack_into(
            "<I", result, i + 4, _encode_imm_insn(hw2, (new_addr >> 16) & 0xFFFF)
        )
        for j in range(i, i + 8):
            used[j] = 1

    for i in range(0, len(result) - 1, 2):
        if used[i]:
            continue
        hw = struct.unpack_from("<H", result, i)[0]
        if hw == 0xF249:
            struct.pack_into("<H", result, i, 0xF245)
        elif hw == 0xF640 and _has_f6_movt_ahead(result, i):
            struct.pack_into("<H", result, i, 0xF64C)

    for i in range(0, len(result) - 3, 4):
        if used[i]:
            continue
        word = struct.unpack_from("<I", result, i)[0]
        lo, hi = word & 0xFFFF, word >> 16
        if hi == 0x467B and lo == 0x0000:
            struct.pack_into("<I", result, i, 0x467B0001)
        elif hi == 0xF64C and lo == 0x0300:
            struct.pack_into("<I", result, i, 0xF64C0301)

    for i in range(0, len(result) - 3, 4):
        if used[i]:
            continue
        word = struct.unpack_from("<I", result, i)[0]
        if _is_mov_imm_insn_word(word):
            continue
        if BOOT_APP_LINK_BASE <= word < BOOT_APP_LINK_END and word not in BOOT_RELOC_KEEP_ABS:
            struct.pack_into("<I", result, i, word + BOOT_SLOT_RELOC_OFFSET)
    return bytes(result)


def image_for_verify(image: bytes, target_slot: int) -> bytes:
    """双 Target OTA：A/B 均用 Keil 对应 bin 原样 CRC；旧重定位模式仅 B 需 PC 侧变换。"""
    if BOOT_OTA_USE_RELOC and target_slot == BOOT_SLOT_B:
        return relocate_image(image)
    return image



from hcanbus_fd import (
    CanFdParams,
    HCanBus,
    PROBE_CAN_ID,
    PROBE_CAN_PAYLOAD,
    attach_can_fd_timing_row,
    build_detection_report,
    check_can_runtime,
    open_can,
    open_can_with_fallback,
    pick_channel,
    probe_hcanbus_channels,
    scan_hcanbus_devices,
)


# --- Boot OTA client ----------------------------------------------------------

ProgressCallback = Callable[[int, int], None]
StopCheck = Callable[[], bool]


class OtaAbortedError(Exception):
    """User pressed abort during firmware transfer."""


class IapError(RuntimeError):
    def __init__(self, err: int) -> None:
        self.err = err & 0xFF
        name = IAP_ERR_NAMES.get(self.err, "")
        msg = f"IAP ER 0x{self.err:02X}"
        if name:
            msg += f" ({name})"
        super().__init__(msg)


class BootOtaClient:
    def __init__(self, bus: HCanBus, node_id: int, timeout: float = DEFAULT_TIMEOUT):
        if not 0 <= node_id <= BOOT_NODE_ID_MAX:
            raise ValueError(f"node_id 必须在 0..{BOOT_NODE_ID_MAX}")
        self.bus = bus
        self.node_id = node_id
        self.timeout = timeout
        self.target_slot = BOOT_SLOT_A

    def _drain_rx(self) -> None:
        self.bus.drain_rx()

    def _prep_cmd_rx(self) -> None:
        """清空软件 RX 队列；勿 drain 驱动（与 RX 线程抢读会拖慢首次发送）。"""
        self.bus.clear_rx_queue()

    def _send_frame(self, arb_id: int, payload: bytes) -> None:
        """非阻塞入队发送，避免 CANFD_Transmit(1000ms) 无 ACK 时卡 1s。"""
        self.bus.send_fd(
            arb_id,
            pad_fd_payload(payload),
            timeout_ms=0,
            bitrate_switch=True,
        )

    def _send_cmd(self, payload: bytes) -> None:
        self._send_frame(IAP_CAN_CMD_ID, payload)

    def _send_data(self, payload: bytes) -> None:
        self.bus.send_fd(
            IAP_CAN_DATA_ID,
            pad_fd_payload(payload),
            timeout_ms=0,
            bitrate_switch=True,
        )

    def _wait_ack(
        self,
        timeout: float,
        *prefixes: bytes,
        should_stop: StopCheck | None = None,
    ) -> bytes:
        deadline = time.time() + timeout
        while time.time() < deadline:
            if should_stop and should_stop():
                raise OtaAbortedError("用户中止升级")
            remain = max(0.02, deadline - time.time())
            rx = self.bus.recv_for_id(IAP_CAN_ACK_ID, timeout=min(remain, 0.2))
            if rx is None:
                continue
            data = bytes(rx.data)
            if len(data) >= 2 and data[:2] == b"ER":
                err = data[2] if len(data) > 2 else 0
                raise IapError(err)
            for prefix in prefixes:
                if data.startswith(prefix):
                    return data
        names = b"/".join(prefixes).decode("ascii", errors="replace")
        raise TimeoutError(
            f"超时({timeout:.1f}s)，未收到 {names} @ 0x{IAP_CAN_ACK_ID:03X}"
            f"（Node ID={self.node_id}）"
        )

    def send_bootn(self) -> None:
        self._send_cmd(b"BOOT" + bytes([self.node_id & 0xFF]))

    def send_iapn(self) -> None:
        self._send_cmd(b"IAP" + bytes([self.node_id & 0xFF]))

    def handshake(
        self, *, send_boot: bool = True, should_stop: StopCheck | None = None
    ) -> dict:
        self._prep_cmd_rx()
        if send_boot:
            self.send_bootn()
            time.sleep(BOOT_TO_IAP_DELAY_S)
        last_err: Exception | None = None
        for attempt in range(IAP_HSW_RETRIES):
            if should_stop and should_stop():
                raise OtaAbortedError("用户中止升级")
            self.send_iapn()
            try:
                ack = self._wait_ack(
                    IAP_HSW_TIMEOUT_S, b"HSW", should_stop=should_stop
                )
                slot = ack[3] if len(ack) > 3 else BOOT_SLOT_A
                if slot > BOOT_SLOT_B:
                    raise RuntimeError(f"HSW slot={slot} 非法")
                self.target_slot = slot
                return {
                    "node_id": self.node_id,
                    "target_slot": slot,
                    "active_slot": 0xFF,
                    "boot_version": 0,
                    "app_version": 0,
                }
            except (TimeoutError, IapError) as exc:
                last_err = exc
                if attempt + 1 < IAP_HSW_RETRIES:
                    time.sleep(IAP_RETRY_GAP_S)
        assert last_err is not None
        raise last_err

    def query_fw_version(self, timeout: float | None = None) -> dict:
        """0x20A 无损查询。APP 与 BL 都应答，不进 Boot。"""
        wait_s = timeout if timeout is not None else max(self.timeout, 1.0)
        self._prep_cmd_rx()
        payload = bytes([self.node_id, VERSION_SRC_HOST]) + struct.pack("<I", 0)
        self._send_frame(APP_CAN_VERSION_ID, payload.ljust(8, b"\x00"))
        deadline = time.time() + wait_s
        while time.time() < deadline:
            remain = max(0.02, deadline - time.time())
            rx = self.bus.recv_for_id(APP_CAN_VERSION_ID, timeout=min(remain, 0.2))
            if rx is None:
                continue
            data = bytes(rx.data)
            if len(data) < 6 or data[1] != VERSION_SRC_DEVICE:
                continue
            if data[0] != (self.node_id & 0xFF) and self.node_id != 0xFF:
                continue
            ver = struct.unpack_from("<I", data, 2)[0]
            active = data[6] if len(data) > 6 else 0xFF
            in_bl = (len(data) > 7 and data[7] == VERSION_IMAGE_BL)
            if active > BOOT_SLOT_B:
                target = BOOT_SLOT_A
            else:
                target = BOOT_SLOT_B if active == BOOT_SLOT_A else BOOT_SLOT_A
            return {
                "node_id": data[0],
                "target_slot": target,
                "active_slot": active,
                "version": ver,
                "app_version": 0 if in_bl else ver,
                "boot_version": ver if in_bl else 0,
                "in_bootloader": in_bl,
            }
        raise TimeoutError(
            f"超时({wait_s:.1f}s)，未收到 0x20A 版本应答（Node ID={self.node_id}）"
        )

    def query_hall_abs(self, timeout: float | None = None) -> dict:
        """0x20B 查询上电三路霍尔快照（仅最新一次）。"""
        wait_s = timeout if timeout is not None else max(self.timeout, 1.0)
        self._prep_cmd_rx()
        payload = bytes([self.node_id, HALL_ABS_SRC_HOST])
        self._send_frame(APP_CAN_HALL_ABS_ID, payload.ljust(16, b"\x00"))
        deadline = time.time() + wait_s
        while time.time() < deadline:
            remain = max(0.02, deadline - time.time())
            rx = self.bus.recv_for_id(APP_CAN_HALL_ABS_ID, timeout=min(remain, 0.2))
            if rx is None:
                continue
            data = bytes(rx.data)
            if len(data) < 16 or data[1] != HALL_ABS_SRC_DEVICE:
                continue
            if data[0] != (self.node_id & 0xFF) and self.node_id != 0xFF:
                continue
            hall1, hall2, hall3 = struct.unpack_from("<fff", data, 4)
            return {
                "node_id": data[0],
                "captured": data[2],
                "state": data[3],
                "hall1": hall1,
                "hall2": hall2,
                "hall3": hall3,
            }
        raise TimeoutError(
            f"超时({wait_s:.1f}s)，未收到 0x20B 霍尔应答（Node ID={self.node_id}）"
        )

    def enter_boot(self, should_stop: StopCheck | None = None) -> dict:
        return self.handshake(send_boot=True, should_stop=should_stop)

    def query(self, should_stop: StopCheck | None = None) -> dict:
        try:
            return self.query_fw_version(timeout=PARTITION_QUERY_PROBE_S)
        except TimeoutError:
            info = self.handshake(send_boot=False, should_stop=should_stop)
            info["in_bootloader"] = True
            return info

    def send_header(
        self, image: bytes, crc32: int, should_stop: StopCheck | None = None
    ) -> None:
        header = struct.pack("<II", len(image), crc32)
        self._send_cmd(header)
        self._wait_ack(IAP_RD_TIMEOUT_S, b"RD", should_stop=should_stop)

    def write_image(
        self,
        image: bytes,
        on_progress: ProgressCallback | None = None,
        should_stop: StopCheck | None = None,
    ) -> None:
        total = len(image)
        offset = 0
        seq = 0
        self._drain_rx()
        while offset < total:
            if should_stop and should_stop():
                raise OtaAbortedError("用户中止升级")
            block_end = min(offset + IAP_BLOCK_SIZE, total)
            pos = offset
            while pos < block_end:
                if should_stop and should_stop():
                    raise OtaAbortedError("用户中止升级")
                chunk = image[pos : pos + IAP_DATA_MAX]
                frame = struct.pack("<H", seq) + chunk
                self._send_data(frame)
                seq += 1
                pos += len(chunk)
                time.sleep(IAP_DATA_GAP_S)
            offset = block_end
            if on_progress:
                on_progress(offset, total)
            if offset < total:
                self._wait_ack(
                    IAP_NX_TIMEOUT_S, b"NX", should_stop=should_stop
                )
        self._wait_ack(IAP_OK_TIMEOUT_S, b"OK", should_stop=should_stop)


def run_ota(
    client: BootOtaClient,
    path_a: Path,
    path_b: Path,
    *,
    skip_enter_boot: bool = False,
    on_progress: ProgressCallback | None = None,
    on_log: Callable[[str], None] | None = None,
    should_stop: StopCheck | None = None,
    production_request: dict | None = None,
) -> dict:
    def log(msg: str) -> None:
        if on_log:
            on_log(msg)

    def stopped() -> bool:
        return bool(should_stop and should_stop())

    if stopped():
        raise OtaAbortedError("用户中止升级")
    log("发送 OTA 命令（非阻塞 TX，避免无 ACK 时卡住）…")
    if skip_enter_boot:
        log(f"跳过 BOOTn，直接 IAPn 握手 node {client.node_id}...")
        info = client.handshake(send_boot=False, should_stop=stopped)
    else:
        log(f"BOOTn + IAPn 握手 node {client.node_id}...")
        info = client.handshake(send_boot=True, should_stop=stopped)
    log(format_partition_info(info))

    fw_path = resolve_firmware_path(info["target_slot"], path_a, path_b)
    image = fw_path.read_bytes()
    if not 0 < len(image) <= BOOT_SLOT_SIZE:
        raise ValueError(f"{fw_path.name} 大小须 1..{BOOT_SLOT_SIZE} 字节")
    validate_image_for_slot(image, info["target_slot"])
    production_metadata = None
    if production_request is not None:
        production_metadata = production_bridge.verify_selected_image(
            production_request, slot=slot_name(info['target_slot']), path=fw_path, image=image)
    crc32 = zlib.crc32(image) & 0xFFFFFFFF
    log(f"固件={fw_path.name} 大小={len(image)} CRC32=0x{crc32:08X}")
    log(f"目标 Slot {slot_name(info['target_slot'])}：发镜像头，等待 RD...")
    client.send_header(image, crc32, should_stop=stopped)
    log("写入固件（每 256 字节等 NX）...")
    client.write_image(image, on_progress=on_progress, should_stop=stopped)
    log("镜像已写入，等待 APP 启动...")
    time.sleep(APP_AFTER_OTA_S)
    try:
        alive = client.query_fw_version()
        if production_request is not None:
            if stopped():
                raise OtaAbortedError('用户中止升级，未发布生产成功凭据')
            production_bridge.checked_app(alive, node=client.node_id,
                                          target_slot=slot_name(info['target_slot']))
            alive['production_proof'] = dict(metadata=production_metadata,
                                             target_slot=slot_name(info['target_slot']), boot_ok=True)
        log(format_partition_info(alive))
        if alive.get("in_bootloader"):
            log("仍在 BootLoader，请断电上电后再看遥测。")
        else:
            log(
                f"APP 已起来。遥测在 0x{0x300 + (alive['node_id'] & 0x7F):03X}，"
                f"Ctrl_Grav 的 Motor ID 填 {alive['node_id']}。"
            )
        return alive
    except Exception as exc:
        log(f"未收到 APP 0x20A（{exc}）。若无遥测：断电上电，Ctrl_Grav Motor ID 填 {client.node_id}。")
        if production_request is not None:
            raise RuntimeError('镜像传输后未确认目标 APP，生产检查点未通过：' + str(exc)) from exc
        return info


def release_production_can(bus):
    """Strict close for the handoff; legacy shutdown suppresses close errors."""
    import hcanbus_fd
    bus._closed = True
    bus._rx_stop.set()
    if bus._rx_thread.is_alive():
        bus._rx_thread.join(timeout=2.0)
    if bus._rx_thread.is_alive():
        raise RuntimeError('CAN 接收线程尚未退出，未发布生产成功凭据')
    with bus._rx_lock:
        bus._rx_queue.clear()
    try:
        with hcanbus_fd._HCANBUS_DLL_LOCK:
            result = int(bus._dev.dll.CAN_CloseDevice(bus.channel))
            if result != hcanbus_fd.STATUS_OK:
                raise RuntimeError(f'CAN_CloseDevice 返回 {result}，未确认通道释放，未发布生产成功凭据')
            hcanbus_fd._HCANBUS_OPEN_CHANNELS.discard(bus.channel)
    except Exception:
        bus._closed = False  # Allow the operator's normal disconnect to retry cleanup.
        raise


def run_production_auto(request_path, *, on_log=None):
    """One headless OTA authorized by a current production request; no retries.

    No Tk instance is created. The parent app must stop motion, disable motor
    outputs, check current feedback and release CAN before starting this process.
    """
    request = production_bridge.load_request(request_path)
    if request is None:
        raise ValueError('自动烧录必须具有有效且未取消的本轮生产请求')
    attempt = production_bridge.begin_attempt(
        request_path, node=request['node'], channel=request['channel'],
        path_a=request['images']['A']['path'], path_b=request['images']['B']['path'],
        expected_request_id=request['request_id'])
    if attempt is None:
        raise ValueError('生产请求已失效，未打开 CAN 或烧录')
    bus = None
    last_check, cancelled = 0.0, False

    def stopped():
        nonlocal last_check, cancelled
        now = time.monotonic()
        if not cancelled and now - last_check >= 0.1:
            last_check = now
            cancelled = not production_bridge.attempt_is_current(attempt)
        return cancelled

    try:
        if stopped():
            raise OtaAbortedError('生产请求已取消或被替换，未执行自动烧录')
        bus = open_can(attempt['channel'], CanFdParams())
        if str(bus.channel) != attempt['channel']:
            raise RuntimeError('实际 CAN 通道与生产请求不符，未发送烧录命令')
        client = BootOtaClient(bus, attempt['node'])
        info = run_ota(client, Path(attempt['images']['A']['path']), Path(attempt['images']['B']['path']),
                       production_request=attempt, should_stop=stopped, on_log=on_log)
        if not production_bridge.attempt_is_current(attempt):
            raise OtaAbortedError('烧录结束时生产请求已取消或被替换，未通过检查点')
        proof = info.pop('production_proof')
        release_production_can(bus)
        bus = None
        return production_bridge.publish_receipt(
            attempt, metadata=proof['metadata'], target_slot=proof['target_slot'],
            app=info, boot_ok=proof['boot_ok'], can_released=True)
    except Exception as exc:
        detail = str(exc)
        if bus is not None:
            try:
                release_production_can(bus)
            except Exception as close_exc:
                detail += '；释放 CAN 失败：' + str(close_exc)
        production_bridge.fail_attempt(attempt, detail)
        raise RuntimeError(detail) from exc


# --- GUI ----------------------------------------------------------------------

class CanOtaApp(tk.Tk):
    def __init__(self, production_request_path=None) -> None:
        super().__init__()
        self.title("LinearMotor CAN OTA")
        self.minsize(720, 580)
        self.geometry("860x640")

        self._worker: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._connecting = False
        self._ui_queue: queue.Queue[tuple[str, object]] = queue.Queue()
        self._bus: HCanBus | None = None
        self._channel = "0"
        self._in_bootloader = False
        self._upgrade_running = False
        self._production_request_path = Path(production_request_path or production_bridge.DEFAULT_REQUEST_PATH)
        self._loaded_production_request_id = None

        self._build_ui()
        self.protocol("WM_DELETE_WINDOW", self._on_app_close)
        self._apply_channel(silent=True)
        self._load_production_request()
        self._startup_can_hint()
        self.after(30, self._poll_ui_queue)

    def _load_production_request(self):
        try:
            request = production_bridge.load_request(self._production_request_path)
            if request is None:
                return
            self._loaded_production_request_id = request['request_id']
            self.var_node_id.set(str(request['node']))
            self.var_channel.set(request['channel'])
            self._channel = request['channel']
            self.var_firmware_a.set(request['images']['A']['path'])
            self.var_firmware_b.set(request['images']['B']['path'])
            kind = {'force': '测力', 'current': '测电流', 'alignment': '电角度标定',
                    'unified': '统一测试', 'original': '原版'}[request['kind']]
            size = '小电机 _S' if request['small'] else '大/中电机'
            self.var_info.set(f"生产请求：工件 {request['serial']} · {kind}固件 · {size} · 节点 {request['node']}")
            self.var_status.set('已载入本轮生产请求；核对后手工点击“开始升级”')
            self._log('已载入生产烧录请求；A/B 由 Boot 握手选择。未自动烧录。')
        except (OSError, ValueError, TypeError, KeyError) as exc:
            self._log('生产请求未载入：' + str(exc))

    def _build_ui(self) -> None:
        pad = {"padx": 8, "pady": 4}
        root = ttk.Frame(self, padding=10)
        root.pack(fill=tk.BOTH, expand=True)

        conn = ttk.LabelFrame(root, text="CAN", padding=10)
        conn.pack(fill=tk.X, **pad)
        row1 = ttk.Frame(conn)
        row1.pack(fill=tk.X)
        self.var_conn = tk.StringVar(value="未连接")
        ttk.Label(row1, text="状态:").pack(side=tk.LEFT)
        ttk.Label(row1, textvariable=self.var_conn, foreground="#036", width=46).pack(
            side=tk.LEFT, padx=(4, 12)
        )
        self.btn_connect = ttk.Button(row1, text="连接", command=self._on_connect)
        self.btn_connect.pack(side=tk.LEFT)
        self.btn_disconnect = ttk.Button(
            row1, text="断开", command=self._on_disconnect, state=tk.DISABLED
        )
        self.btn_disconnect.pack(side=tk.LEFT, padx=6)
        ttk.Button(row1, text="自动检测", command=self._on_detect).pack(side=tk.LEFT, padx=6)
        self.btn_recover = ttk.Button(
            row1, text="总线恢复", command=self._on_recover, state=tk.DISABLED
        )
        self.btn_recover.pack(side=tk.LEFT, padx=6)

        row2 = ttk.Frame(conn)
        row2.pack(fill=tk.X, pady=(8, 0))
        ttk.Label(row2, text="通道").pack(side=tk.LEFT)
        self.var_channel = tk.StringVar(value="0")
        ttk.Combobox(
            row2, textvariable=self.var_channel, values=("0", "1"), width=5, state="readonly"
        ).pack(side=tk.LEFT, padx=(4, 12))
        self.var_hint = tk.StringVar(value="")
        ttk.Label(row2, textvariable=self.var_hint, foreground="#666").pack(side=tk.LEFT)
        self._can_timing = attach_can_fd_timing_row(
            conn, ttk, dat_k="4000", nom_sp="80", dat_sp="80"
        )

        target = ttk.LabelFrame(root, text="目标", padding=10)
        target.pack(fill=tk.X, **pad)
        trow = ttk.Frame(target)
        trow.pack(fill=tk.X)
        ttk.Label(trow, text="Node ID").pack(side=tk.LEFT)
        self.var_node_id = tk.StringVar(value="0")
        ttk.Spinbox(trow, from_=0, to=BOOT_NODE_ID_MAX, textvariable=self.var_node_id, width=6).pack(
            side=tk.LEFT, padx=(4, 16)
        )
        self.var_skip_enter = tk.BooleanVar(value=False)
        ttk.Checkbutton(
            trow,
            text="已在 BootLoader（跳过 BOOTn，只发 IAPn）",
            variable=self.var_skip_enter,
        ).pack(side=tk.LEFT, padx=(0, 16))
        ttk.Label(trow, text="CMD").pack(side=tk.LEFT)
        self.lbl_cmd = ttk.Label(trow, text="0x7F0")
        self.lbl_cmd.pack(side=tk.LEFT, padx=(4, 12))
        ttk.Label(trow, text="DATA").pack(side=tk.LEFT)
        self.lbl_data = ttk.Label(trow, text="0x7F1")
        self.lbl_data.pack(side=tk.LEFT, padx=(4, 12))
        ttk.Label(trow, text="ACK").pack(side=tk.LEFT)
        self.lbl_rsp = ttk.Label(trow, text="0x7F2")
        self.lbl_rsp.pack(side=tk.LEFT, padx=4)
        self.var_node_id.trace_add("write", lambda *_: self._update_ids())

        trow2 = ttk.Frame(target)
        trow2.pack(fill=tk.X, pady=(8, 0))
        ttk.Label(trow2, text="应答超时(s)").pack(side=tk.LEFT)
        self.var_timeout = tk.StringVar(value=str(DEFAULT_TIMEOUT))
        ttk.Spinbox(
            trow2,
            from_=MIN_RESPONSE_TIMEOUT,
            to=MAX_RESPONSE_TIMEOUT,
            increment=0.5,
            textvariable=self.var_timeout,
            width=6,
        ).pack(side=tk.LEFT, padx=(4, 8))
        ttk.Label(
            trow2,
            text="HSW 1.5s×3，RD 15s，每块 NX 10s，OK 10s；BOOTn 无应答",
            foreground="#666",
        ).pack(side=tk.LEFT)

        fw = ttk.LabelFrame(root, text="固件 (Keil LinearMotorA / LinearMotorB)", padding=10)
        fw.pack(fill=tk.X, **pad)
        self.var_firmware_a = tk.StringVar(value=str(DEFAULT_FW_A))
        self.var_firmware_b = tk.StringVar(value=str(DEFAULT_FW_B))
        row_a = ttk.Frame(fw)
        row_a.pack(fill=tk.X, pady=2)
        ttk.Label(row_a, text="Slot A:", width=8).pack(side=tk.LEFT)
        ttk.Entry(row_a, textvariable=self.var_firmware_a).pack(
            side=tk.LEFT, fill=tk.X, expand=True
        )
        ttk.Button(row_a, text="浏览...", command=lambda: self._browse_fw("a")).pack(
            side=tk.LEFT, padx=4
        )
        row_b = ttk.Frame(fw)
        row_b.pack(fill=tk.X, pady=2)
        ttk.Label(row_b, text="Slot B:", width=8).pack(side=tk.LEFT)
        ttk.Entry(row_b, textvariable=self.var_firmware_b).pack(
            side=tk.LEFT, fill=tk.X, expand=True
        )
        ttk.Button(row_b, text="浏览...", command=lambda: self._browse_fw("b")).pack(
            side=tk.LEFT, padx=4
        )

        ops = ttk.LabelFrame(root, text="操作", padding=10)
        ops.pack(fill=tk.X, **pad)
        op = ttk.Frame(ops)
        op.pack(fill=tk.X)
        self.btn_query = ttk.Button(op, text="查询分区", command=lambda: self._start("query"))
        self.btn_query.pack(side=tk.LEFT)
        self.btn_version = ttk.Button(op, text="查询版本", command=lambda: self._start("version"))
        self.btn_version.pack(side=tk.LEFT, padx=8)
        self.btn_hall = ttk.Button(op, text="查询霍尔", command=lambda: self._start("hall_abs"))
        self.btn_hall.pack(side=tk.LEFT, padx=8)
        self.btn_boot = ttk.Button(op, text="进入 Boot", command=lambda: self._start("enter_boot"))
        self.btn_boot.pack(side=tk.LEFT, padx=8)
        self.btn_upgrade = ttk.Button(op, text="开始升级", command=self._on_upgrade)
        self.btn_upgrade.pack(side=tk.LEFT, padx=8)
        self.btn_abort_ota = ttk.Button(op, text="取消 OTA", command=self._on_cancel_ota)
        self.btn_abort_ota.pack(side=tk.LEFT, padx=8)
        self.btn_abort = ttk.Button(op, text="中止", command=self._on_abort, state=tk.DISABLED)
        self.btn_abort.pack(side=tk.LEFT, padx=8)
        ttk.Button(op, text="清空日志", command=self._clear_log).pack(side=tk.RIGHT)
        self._refresh_op_buttons()

        info = ttk.LabelFrame(root, text="设备信息", padding=10)
        info.pack(fill=tk.X, **pad)
        self.var_info = tk.StringVar(value="尚未查询")
        ttk.Label(info, textvariable=self.var_info, wraplength=780).pack(anchor=tk.W)

        prog = ttk.LabelFrame(root, text="进度", padding=10)
        prog.pack(fill=tk.X, **pad)
        self.var_status = tk.StringVar(value="就绪")
        ttk.Label(prog, textvariable=self.var_status).pack(anchor=tk.W)
        self.progress = ttk.Progressbar(prog, maximum=100)
        self.progress.pack(fill=tk.X, pady=(6, 0))

        log_f = ttk.LabelFrame(root, text="日志", padding=10)
        log_f.pack(fill=tk.BOTH, expand=True, **pad)
        self.log = tk.Text(log_f, height=12, wrap=tk.WORD, state=tk.DISABLED)
        sb = ttk.Scrollbar(log_f, command=self.log.yview)
        self.log.configure(yscrollcommand=sb.set)
        self.log.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        self._update_ids()

    def _can_params(self) -> CanFdParams:
        return self._can_timing.params()

    def _can_label(self) -> str:
        if self._bus is not None:
            return self._bus.params.short_label()
        try:
            return self._can_params().short_label()
        except ValueError:
            return "1000k/4000k"

    def _apply_channel(self, silent: bool = False) -> None:
        label = self._can_label()
        if silent:
            self._channel = "0"
            self.var_channel.set("0")
            self.var_hint.set(f"ch0 @ {label} — 点「连接」或「自动检测」选通道")
            return
        ch, reason = pick_channel(params=self._can_params())
        self._channel = ch
        self.var_channel.set(ch)
        self.var_hint.set(f"ch{ch} @ {label} — {reason}")
        self._log(f"建议通道 {ch}: {reason}")

    def _update_ids(self) -> None:
        self.lbl_cmd.configure(text="0x7F0")
        self.lbl_data.configure(text="0x7F1")
        self.lbl_rsp.configure(text="0x7F2")

    def _log(self, text: str) -> None:
        self.log.configure(state=tk.NORMAL)
        self.log.insert(tk.END, text + "\n")
        self.log.see(tk.END)
        self.log.configure(state=tk.DISABLED)

    def _clear_log(self) -> None:
        self.log.configure(state=tk.NORMAL)
        self.log.delete("1.0", tk.END)
        self.log.configure(state=tk.DISABLED)

    def _set_conn(self, connected: bool) -> None:
        self.btn_connect.configure(state=tk.DISABLED if connected else tk.NORMAL)
        self.btn_disconnect.configure(state=tk.NORMAL if connected else tk.DISABLED)
        self.btn_recover.configure(state=tk.NORMAL if connected else tk.DISABLED)

    def _refresh_op_buttons(self) -> None:
        connected = self._bus is not None
        worker_busy = self._worker is not None and self._worker.is_alive()

        self.btn_abort.configure(state=tk.NORMAL if self._upgrade_running else tk.DISABLED)

        cancel_ok = connected and not self._upgrade_running and not worker_busy
        self.btn_abort_ota.configure(state=tk.NORMAL if cancel_ok else tk.DISABLED)

    def _set_busy(self, busy: bool) -> None:
        st = tk.DISABLED if busy else tk.NORMAL
        for b in (
            self.btn_query,
            self.btn_version,
            self.btn_hall,
            self.btn_boot,
            self.btn_upgrade,
            self.btn_connect,
        ):
            b.configure(state=st)
        if not busy and self._bus is None:
            self.btn_connect.configure(state=tk.NORMAL)
        if not busy:
            self._set_conn(self._bus is not None)
        self._refresh_op_buttons()

    def _sync_channel(self) -> None:
        self._channel = self.var_channel.get().strip() or "0"

    def _on_connect(self) -> None:
        if self._bus or self._connecting:
            return
        try:
            params = self._can_params()
        except ValueError as exc:
            messagebox.showerror("失败", str(exc))
            return
        self._sync_channel()
        self._log(f"连接 CAN 通道 {self._channel} @ {params.short_label()}...")
        self._connecting = True
        self._set_busy(True)

        def worker() -> None:
            bus = None
            try:
                bus, ch = open_can_with_fallback(self._channel, params)
                self._channel = ch
                self._bus = bus
                bus = None
                self._ui_queue.put(("connected", self._bus))
                self._ui_queue.put(("log", f"CAN 已连接 通道 {ch}"))
            except OSError as exc:
                self._ui_queue.put(("force_disconnect", None))
                self._ui_queue.put(("error", str(exc)))
            except Exception as exc:
                self._ui_queue.put(("error", str(exc)))
            finally:
                if bus is not None:
                    try:
                        bus.shutdown()
                    except Exception:
                        pass
                self._ui_queue.put(("connecting_done", None))

        threading.Thread(target=worker, daemon=True).start()

    def _on_disconnect(self) -> None:
        if self._bus:
            try:
                self._bus.shutdown()
            except Exception:
                pass
            self._bus = None
        self._in_bootloader = False
        self.var_conn.set("未连接")
        self._set_conn(False)
        self._log("已断开")
        self._refresh_op_buttons()

    def _on_app_close(self) -> None:
        try:
            self._on_disconnect()
        except Exception:
            pass
        self.destroy()

    def _on_recover(self) -> None:
        if not self._bus:
            return
        try:
            self._bus.recover_canfd()
            self._log("总线恢复完成")
        except Exception as exc:
            messagebox.showerror("失败", str(exc))

    def _on_detect(self) -> None:
        try:
            params = self._can_params()
        except ValueError as exc:
            messagebox.showerror("失败", str(exc))
            return
        self._log("检测中...")
        self._set_busy(True)

        def worker() -> None:
            try:
                probed = probe_hcanbus_channels(params)
                self._ui_queue.put(("log", build_detection_report(params, probed=probed)))
                ch, reason = pick_channel(probed, params=params)
                self._ui_queue.put(("channel", (ch, reason)))
            finally:
                self._ui_queue.put(("done", None))

        threading.Thread(target=worker, daemon=True).start()

    def _browse_fw(self, slot: str) -> None:
        p = filedialog.askopenfilename(filetypes=[("Firmware", "*.bin"), ("All", "*.*")])
        if not p:
            return
        if slot == "b":
            self.var_firmware_b.set(p)
        else:
            self.var_firmware_a.set(p)

    def _on_upgrade(self) -> None:
        path_a = Path(self.var_firmware_a.get().strip())
        path_b = Path(self.var_firmware_b.get().strip())
        if not path_a.is_file() and not (MDK_ARM_DIR / FW_A_ALIASES[0]).is_file():
            messagebox.showwarning("提示", f"请指定 Slot A 固件\n（默认 {DEFAULT_FW_A}）")
            return
        if not path_b.is_file() and not (MDK_ARM_DIR / FW_B_ALIASES[0]).is_file():
            messagebox.showwarning("提示", f"请指定 Slot B 固件\n（默认 {DEFAULT_FW_B}）")
            return
        self._start("upgrade", (path_a, path_b))

    def _on_abort(self) -> None:
        if not self._upgrade_running:
            return
        self._stop_event.set()
        self._log("请求中止传输（设备约 8s 后 ER 超时，可再点「开始升级」）")

    def _on_cancel_ota(self) -> None:
        if self._worker and self._worker.is_alive():
            if self._upgrade_running:
                messagebox.showinfo("提示", "升级进行中，请点「中止」停止传输")
            else:
                messagebox.showinfo("提示", "任务进行中，请稍候")
            return
        messagebox.showinfo(
            "取消 OTA",
            "新协议没有 RUN_APP。设备若停在 BootLoader，请断电上电回到 APP，"
            "或再点「开始升级」从 IAPn 重来。",
        )

    def _parse_response_timeout(self) -> float:
        try:
            timeout = float(self.var_timeout.get().strip())
        except ValueError as exc:
            raise ValueError("应答超时须为数字（秒）") from exc
        if not MIN_RESPONSE_TIMEOUT <= timeout <= MAX_RESPONSE_TIMEOUT:
            raise ValueError(
                f"应答超时须在 {MIN_RESPONSE_TIMEOUT:g}..{MAX_RESPONSE_TIMEOUT:g} 秒"
            )
        return timeout

    def _start(self, mode: str, firmware=None) -> None:
        if self._connecting:
            messagebox.showinfo("提示", "正在连接 CAN，请稍候")
            return
        if self._worker and self._worker.is_alive():
            if self._upgrade_running and self._stop_event.is_set():
                messagebox.showinfo("提示", "正在中止当前升级，请稍候再试")
            else:
                messagebox.showinfo("提示", "任务进行中")
            return
        production_request = None
        try:
            node = int(self.var_node_id.get())
            if not 0 <= node <= BOOT_NODE_ID_MAX:
                raise ValueError("Node ID 超出范围")
            timeout = self._parse_response_timeout()
            if mode == 'upgrade':
                selected_channel = str(self._bus.channel) if self._bus is not None else self.var_channel.get().strip()
                production_request = production_bridge.begin_attempt(
                    self._production_request_path, node=node, channel=selected_channel,
                    path_a=firmware[0], path_b=firmware[1],
                    expected_request_id=self._loaded_production_request_id)
        except (OSError, ValueError, TypeError, KeyError) as exc:
            messagebox.showerror("参数错误", str(exc))
            return
        self._stop_event.clear()
        self._upgrade_running = mode == "upgrade"
        self._set_busy(True)
        self.progress["value"] = 0
        _start_hints = {
            "query": "查询分区：发送 0x20A…",
            "version": "查询版本：发送 0x20A…",
            "hall_abs": "查询霍尔：发送 0x20B…",
            "enter_boot": "进入 Boot：发送 BOOTn / IAPn…",
            "upgrade": "准备升级…",
        }
        if hint := _start_hints.get(mode):
            self.var_status.set(hint)
            self._log(hint)
        self._worker = threading.Thread(
            target=self._worker_main,
            args=(mode, firmware, node, timeout, production_request),
            daemon=True,
        )
        self._worker.start()
        self.after(0, self._refresh_op_buttons)

    def _worker_main(
        self, mode: str, firmware: Path | None, node: int, timeout: float,
        production_request: dict | None = None,
    ) -> None:
        opened = False
        try:
            if self._connecting:
                raise RuntimeError("正在连接 CAN，请稍候再试")
            if not self._bus:
                self._ui_queue.put(("log", f"未连接，正在打开 CAN 通道 {self._channel}…"))
                if production_request is None:
                    self._sync_channel()
                else:
                    self._channel = production_request['channel']
                params = self._can_params()
                if production_request is None:
                    bus, ch = open_can_with_fallback(self._channel, params)
                else:
                    bus, ch = open_can(self._channel, params), self._channel
                self._channel = ch
                self._bus = bus
                opened = True
            if production_request is not None and str(self._bus.channel) != production_request['channel']:
                raise RuntimeError('实际 CAN 通道与生产请求不符，未进入 Boot 或烧录')
            client = BootOtaClient(self._bus, node, timeout=timeout)
            if mode == "query":
                self._ui_queue.put(
                    (
                        "log",
                        f"Node {node}：0x20A 探测 {PARTITION_QUERY_PROBE_S}s，"
                        "无应答则 IAPn 握手",
                    )
                )
                info = client.query()
                text = format_partition_info(info)
                self._ui_queue.put(("info", text))
                self._ui_queue.put(("log", text))
                self._ui_queue.put(("in_bootloader", bool(info.get("in_bootloader"))))
            elif mode == "version":
                info = client.query_fw_version()
                text = format_partition_info(info)
                self._ui_queue.put(("info", text))
                self._ui_queue.put(("log", text))
                self._ui_queue.put(("in_bootloader", bool(info.get("in_bootloader"))))
            elif mode == "hall_abs":
                info = client.query_hall_abs()
                text = format_hall_abs_info(info)
                self._ui_queue.put(("info", text))
                self._ui_queue.put(("log", text))
            elif mode == "enter_boot":
                info = client.enter_boot()
                text = format_partition_info(info)
                self._ui_queue.put(("log", "BOOTn + IAPn 握手成功，" + text))
                self._ui_queue.put(("info", text))
                self._ui_queue.put(("in_bootloader", True))
            elif mode == "cancel_ota":
                self._ui_queue.put(
                    (
                        "log",
                        "新协议无 RUN_APP。请断电上电回 APP，或再点「开始升级」。",
                    )
                )
                self._ui_queue.put(("in_bootloader", True))
            elif mode == "upgrade":
                assert firmware

                def on_log(m: str) -> None:
                    self._ui_queue.put(("log", m))

                def on_prog(d: int, t: int) -> None:
                    self._ui_queue.put(("progress", 100.0 * d / t if t else 0))

                try:
                    path_a, path_b = firmware
                    info = run_ota(
                        client,
                        path_a,
                        path_b,
                        skip_enter_boot=self.var_skip_enter.get(),
                        on_progress=on_prog,
                        on_log=on_log,
                        should_stop=self._stop_event.is_set,
                        production_request=production_request,
                    )
                    if production_request is not None:
                        if self._stop_event.is_set():
                            raise OtaAbortedError('用户中止升级，未发布生产成功凭据')
                        proof = info.pop('production_proof')
                        release_production_can(self._bus)
                        self._bus = None
                        self._ui_queue.put(('production_released', None))
                        if self._stop_event.is_set():
                            raise OtaAbortedError('用户中止升级，未发布生产成功凭据')
                        production_bridge.publish_receipt(
                            production_request, metadata=proof['metadata'],
                            target_slot=proof['target_slot'], app=info,
                            boot_ok=proof['boot_ok'], can_released=True)
                        self._ui_queue.put(('log', '本轮 OTA CRC、目标 APP 槽位及 CAN 释放已确认；生产上位机将自动检测并重连。'))
                    self._ui_queue.put(("in_bootloader", False))
                    self._ui_queue.put(("info", format_partition_info(info)))
                    self._ui_queue.put(("progress", 100.0))
                except OtaAbortedError:
                    production_bridge.fail_attempt(production_request, '升级已中止，未通过生产检查点')
                    self._ui_queue.put(("log", "升级已中止；可再次点「开始升级」"))
                    self._ui_queue.put(("progress", 0.0))
                    self._ui_queue.put(("status", "已中止"))
                    self._ui_queue.put(("in_bootloader", True))
                    self._stop_event.clear()
                    return
            self._ui_queue.put(("status", "完成"))
        except OSError as exc:
            production_bridge.fail_attempt(production_request, str(exc))
            detail = str(exc)
            if "access violation" in detail.lower():
                if self._bus is not None:
                    try:
                        self._bus.shutdown()
                    except Exception:
                        pass
                    self._bus = None
                    self._in_bootloader = False
                self._ui_queue.put(("force_disconnect", None))
            self._ui_queue.put(("log", f"错误: {detail}"))
            self._ui_queue.put(("error", detail))
        except Exception as exc:
            production_bridge.fail_attempt(production_request, str(exc))
            self._ui_queue.put(("log", f"错误: {exc}"))
            self._ui_queue.put(("error", str(exc)))
        finally:
            self._upgrade_running = False
            self._stop_event.clear()
            if opened and self._bus:
                self._ui_queue.put(("connected", self._bus))
            self._ui_queue.put(("done", None))
            self._worker = None

    def _poll_ui_queue(self) -> None:
        while True:
            try:
                kind, payload = self._ui_queue.get_nowait()
            except queue.Empty:
                break
            if kind == "log":
                self._log(str(payload))
            elif kind == "info":
                self.var_info.set(str(payload))
            elif kind == "progress":
                self.progress["value"] = float(payload)
            elif kind == "status":
                self.var_status.set(str(payload))
            elif kind == "channel":
                ch, reason = payload  # type: ignore[misc]
                self._channel = ch
                self.var_channel.set(ch)
                self.var_hint.set(f"ch{ch} @ {self._can_label()} — {reason}")
                self._log(f"建议通道 {ch}: {reason}")
            elif kind == "connected":
                self._bus = payload  # type: ignore[assignment]
                self.var_channel.set(self._channel)
                self.var_conn.set(f"已连接  ch{self._channel} @ {self._can_label()}")
                self._set_conn(True)
                self._refresh_op_buttons()
            elif kind == "in_bootloader":
                self._in_bootloader = bool(payload)
                self._refresh_op_buttons()
            elif kind == "force_disconnect":
                if self._bus is not None:
                    try:
                        self._bus.shutdown()
                    except Exception:
                        pass
                    self._bus = None
                self._in_bootloader = False
                self.var_conn.set("未连接（驱动异常，请重连）")
                self._set_conn(False)
                self._refresh_op_buttons()
            elif kind == 'production_released':
                self._in_bootloader = False
                self.var_conn.set('已释放 CAN，交还生产上位机')
                self._set_conn(False)
                self._refresh_op_buttons()
            elif kind == "error":
                messagebox.showerror("失败", str(payload))
            elif kind == "connecting_done":
                self._connecting = False
                self._set_busy(False)
            elif kind == "done":
                self._set_busy(False)
        self.after(30, self._poll_ui_queue)



    def _startup_can_hint(self) -> None:
        try:
            self._log(check_can_runtime())
        except Exception as exc:
            self._log(f"CAN 环境检查: {exc}")


def main() -> None:
    import argparse
    parser = argparse.ArgumentParser(description='LinearMotor CAN FD OTA')
    parser.add_argument('--production-request', default=None)
    parser.add_argument('--production-auto', action='store_true',
                        help='仅根据当前有效生产请求执行一次自动 OTA，不打开图形界面')
    arguments = parser.parse_args()
    if arguments.production_auto:
        for stream in (sys.stdout, sys.stderr):
            if stream is not None and hasattr(stream, 'reconfigure'):
                stream.reconfigure(encoding='utf-8', errors='backslashreplace')
        try:
            run_production_auto(arguments.production_request or production_bridge.DEFAULT_REQUEST_PATH,
                                on_log=(print if sys.stdout is not None else None))
            return 0
        except Exception as exc:
            if sys.stderr is not None:
                print('自动烧录失败：' + str(exc), file=sys.stderr)
            return 1
    CanOtaApp(arguments.production_request).mainloop()


if __name__ == "__main__":
    sys.exit(main())
