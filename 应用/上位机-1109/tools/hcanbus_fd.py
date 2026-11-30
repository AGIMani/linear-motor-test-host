"""Shared hcanbus.dll CAN FD backend for LinearMotor PC tools.

Struct layout and init sequence aligned with official HCanbus SDK examples
(Nom 1M / Dat 4M, ISO CANFD, Config=INTREN|OFFWKUP|AUTORTX；Tseg=0 由驱动计算)。
"""

from __future__ import annotations

import os
import sys
import threading
import time
from ctypes import POINTER, Structure, WinDLL, byref, c_int, c_ubyte, c_uint, c_ushort, memmove
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

APP_DIR = Path(__file__).resolve().parent

DEFAULT_BITRATE = 1_000_000
DEFAULT_DAT_BITRATE = 4_000_000
PROBE_CAN_ID = 0x7FF
PROBE_CAN_PAYLOAD = bytes(8)
TELEM_ID_BASE = 0x300
TELEM_ID_MAX = 0x37F
STATUS_OK = 0
FRAME_TYPE_CANFD = 0x04
FRAME_TYPE_CANFD_NO_BRS = 0x04
FRAME_TYPE_CANFD_BRS = 0x0C  # CANFMTYP_CANFD | CANFMTYP_FDBRS
CANCFG_INTREN = 0x01
CANCFG_OFFWKUP = 0x02
CANCFG_AUTORTX = 0x04
CANCFG_DEFAULT = CANCFG_INTREN | CANCFG_OFFWKUP | CANCFG_AUTORTX
CANTYP_ISOCANFD = 1
CAN_CONFIG_DEFAULT = CANCFG_DEFAULT
CANFD_RX_THREAD_BATCH = 200
NOM_BAUD_K_CHOICES = ("125", "250", "500", "800", "1000")
DAT_BAUD_K_CHOICES = ("1000", "2000", "4000", "5000")
SAMPLE_PCT_CHOICES = ("自动", "75", "80", "87.5")
_CAN_CLOCK_HZ = (80_000_000, 60_000_000, 40_000_000, 24_000_000)
CANFD_RX_THREAD_TIMEOUT_MS = 2
CANFD_TX_TIMEOUT_MS = 0
CANFD_TX_RT_CHUNK = 20
POS_BATCH_RT_INTERVAL_US = 1000
CANFMTYP_TMSTA = 0x10
CANFMTYP_TMEND = 0x20
DLC_TO_LEN = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64]
LEN_TO_DLC = {
    0: 0, 1: 1, 2: 2, 3: 3, 4: 4, 5: 5, 6: 6, 7: 7, 8: 8,
    12: 9, 16: 10, 20: 11, 24: 12, 32: 13, 48: 14, 64: 15,
}

CAN_OPEN_HINTS = {
    -1: "通道已被其它程序占用（勿同时开 Ctrl/OTA/NodeID 或原厂 CAN 分析仪）",
}
CAN_INIT_HINTS = {
    -1: "驱动初始化失败",
}


class CanTransmitError(RuntimeError):
    """The adapter did not confirm transmission of this frame."""

    def __init__(self, channel, can_id, payload, timeout_ms, result, status):
        self.can_id = can_id
        self.payload = bytes(payload)
        super().__init__(f"CAN 通道 {channel} 发送 0x{can_id:03X} 失败"
                         f"（驱动返回 {result}，发送超时设置 {timeout_ms} ms）。{status}")


@dataclass
class CanMessage:
    arbitration_id: int
    data: bytes
    is_extended_id: bool = False
    is_fd: bool = True
    bitrate_switch: bool = False


@dataclass(frozen=True)
class CanFdParams:
    """CAN FD 仲裁/数据段波特率与采样点。采样点 0 表示交给驱动自动算 Tseg。"""

    nom_baud: int = DEFAULT_BITRATE
    dat_baud: int = DEFAULT_DAT_BITRATE
    nom_sample_pct: float = 0.0
    dat_sample_pct: float = 0.0

    def short_label(self) -> str:
        return f"{_baud_label(self.nom_baud, self.nom_sample_pct)}/{_baud_label(self.dat_baud, self.dat_sample_pct)}"


class CanFdTimingVars:
    def __init__(self, nom_k, dat_k, nom_sp, dat_sp) -> None:
        self.nom_k = nom_k
        self.dat_k = dat_k
        self.nom_sp = nom_sp
        self.dat_sp = dat_sp

    def params(self) -> CanFdParams:
        return parse_can_fd_params(
            self.nom_k.get(),
            self.dat_k.get(),
            self.nom_sp.get(),
            self.dat_sp.get(),
        )


def _baud_label(baud: int, sample_pct: float) -> str:
    if baud % 1000 == 0:
        text = f"{baud // 1000}k"
    else:
        text = str(int(baud))
    if sample_pct > 0:
        return f"{text}@{sample_pct:g}%"
    return text


def _as_params(value: CanFdParams | int | None = None) -> CanFdParams:
    if value is None:
        return CanFdParams()
    if isinstance(value, CanFdParams):
        return value
    nom = int(value)
    dat = DEFAULT_DAT_BITRATE if nom >= 1_000_000 else nom
    return CanFdParams(nom_baud=nom, dat_baud=dat)


def parse_baud_hz(text: str, *, kind: str) -> int:
    raw = text.strip().lower().replace(" ", "")
    if not raw:
        raise ValueError(f"{kind}波特率不能为空")
    if raw.endswith("mbps"):
        raw = raw[:-4]
    elif raw.endswith("bps"):
        raw = raw[:-3]
    if raw.endswith("m"):
        hz = int(round(float(raw[:-1]) * 1_000_000))
    elif raw.endswith("k"):
        hz = int(round(float(raw[:-1]) * 1_000))
    else:
        value = float(raw)
        hz = int(round(value if value > 10_000 else value * 1_000))
    if hz <= 0:
        raise ValueError(f"{kind}波特率须大于 0")
    return hz


def parse_sample_pct(text: str, *, kind: str) -> float:
    raw = text.strip().replace("%", "")
    if not raw or raw in ("自动", "auto", "AUTO", "0"):
        return 0.0
    value = float(raw)
    if not 50.0 <= value <= 95.0:
        raise ValueError(f"{kind}采样点 {value:g}% 须在 50–95%")
    return value


def parse_can_fd_params(nom_text: str, dat_text: str, nom_sp_text: str, dat_sp_text: str) -> CanFdParams:
    nom = parse_baud_hz(nom_text, kind="仲裁")
    dat_raw = dat_text.strip()
    dat = parse_baud_hz(dat_raw, kind="数据") if dat_raw else (
        DEFAULT_DAT_BITRATE if nom >= 1_000_000 else nom
    )
    return CanFdParams(
        nom_baud=nom,
        dat_baud=dat,
        nom_sample_pct=parse_sample_pct(nom_sp_text, kind="仲裁"),
        dat_sample_pct=parse_sample_pct(dat_sp_text, kind="数据"),
    )


def attach_can_fd_timing_row(
    parent,
    ttk_mod,
    *,
    pady: tuple[int, int] = (8, 0),
    dat_k: str = "4000",
    nom_sp: str = "80",
    dat_sp: str = "80",
) -> CanFdTimingVars:
    """在 CAN 连接栏增加仲裁/数据波特率与采样点一行。默认 1000k/4000k、采样点 80%/80%（对齐 G431）。

    hcanbus USB 适配器的位时序仍由驱动按波特率自动计算（Tseg=0），与 A2 官方 SDK 示例一致。
    """
    import tkinter as tk

    row = ttk_mod.Frame(parent)
    row.pack(fill=tk.X, pady=pady)
    nom_k_var = tk.StringVar(value="1000")
    dat_k_var = tk.StringVar(value=dat_k)
    nom_sp_var = tk.StringVar(value=nom_sp)
    dat_sp_var = tk.StringVar(value=dat_sp)

    def _combo(var: tk.StringVar, values: tuple[str, ...], width: int) -> None:
        ttk_mod.Combobox(row, textvariable=var, values=values, width=width).pack(
            side=tk.LEFT, padx=(4, 12)
        )

    ttk_mod.Label(row, text="仲裁(k)").pack(side=tk.LEFT)
    _combo(nom_k_var, NOM_BAUD_K_CHOICES, 7)
    ttk_mod.Label(row, text="数据(k)").pack(side=tk.LEFT)
    _combo(dat_k_var, DAT_BAUD_K_CHOICES, 7)
    ttk_mod.Label(row, text="仲裁采样点").pack(side=tk.LEFT)
    _combo(nom_sp_var, SAMPLE_PCT_CHOICES, 6)
    ttk_mod.Label(row, text="数据采样点").pack(side=tk.LEFT)
    _combo(dat_sp_var, SAMPLE_PCT_CHOICES, 6)
    return CanFdTimingVars(nom_k_var, dat_k_var, nom_sp_var, dat_sp_var)


def _bit_timing(
    baud: int,
    sample_pct: float,
    *,
    pre_max: int,
    tseg_max: int = 255,
) -> tuple[int, int, int, int]:
    """按时钟/波特率/采样点计算 (Pre, Tseg1, Tseg2, SJW)。要求波特率与时钟整除。"""
    if baud <= 0:
        raise ValueError("波特率须大于 0")
    target = sample_pct / 100.0
    best: tuple[float, int, int, int, int, int] | None = None
    for clock in _CAN_CLOCK_HZ:
        if clock % baud != 0:
            continue
        total_tq = clock // baud
        for nbt in range(5, 41):
            if total_tq % nbt != 0:
                continue
            pre = total_tq // nbt
            if pre < 1 or pre > pre_max:
                continue
            tseg1 = int(round(nbt * target)) - 1
            tseg1 = max(1, min(tseg1, nbt - 2, tseg_max))
            tseg2 = nbt - 1 - tseg1
            if tseg2 < 1 or tseg2 > tseg_max:
                continue
            err = abs((1 + tseg1) / nbt - target)
            sjw = min(4, tseg2)
            cand = (err, -nbt, pre, tseg1, tseg2, sjw)
            if best is None or cand < best:
                best = cand
    if best is None:
        clocks = ", ".join(f"{c // 1_000_000}M" for c in _CAN_CLOCK_HZ)
        raise ValueError(
            f"无法为 {baud} bps @ {sample_pct:g}% 计算位时序（试过时钟 {clocks}）"
        )
    _err, _nbt, pre, tseg1, tseg2, sjw = best
    return pre, tseg1, tseg2, sjw


class CanFD_Config(Structure):
    _fields_ = [
        ("NomBaud", c_uint), ("DatBaud", c_uint), ("NomPre", c_ushort),
        ("NomTseg1", c_ubyte), ("NomTseg2", c_ubyte), ("NomSJW", c_ubyte),
        ("DatPre", c_ubyte), ("DatTseg1", c_ubyte), ("DatTseg2", c_ubyte),
        ("DatSJW", c_ubyte), ("Config", c_ubyte), ("Model", c_ubyte), ("Cantype", c_ubyte),
    ]


class Can_Status(Structure):
    _fields_ = [
        ("BusSatus", c_ubyte), ("ErrSatus", c_ubyte), ("TECounter", c_ubyte),
        ("RECounter", c_ubyte), ("TimeStamp", c_uint),
    ]


class Dev_Info(Structure):
    _fields_ = [
        ("HW_Type", c_ubyte * 32), ("HW_Ser", c_ubyte * 32), ("HW_Ver", c_ubyte * 32),
        ("FW_Ver", c_ubyte * 32), ("MF_Date", c_ubyte * 32),
    ]


class CanFD_Msg(Structure):
    _fields_ = [
        ("ID", c_uint), ("TimeStamp", c_uint), ("FrameType", c_ubyte), ("DLC", c_ubyte),
        ("ExternFlag", c_ubyte), ("RemoteFlag", c_ubyte), ("BusSatus", c_ubyte),
        ("ErrSatus", c_ubyte), ("TECounter", c_ubyte), ("RECounter", c_ubyte),
        ("Data", c_ubyte * 64),
    ]


class Can_Msg(Structure):
    _fields_ = [
        ("ID", c_uint), ("TimeStamp", c_uint), ("FrameType", c_ubyte), ("DataLen", c_ubyte),
        ("ExternFlag", c_ubyte), ("RemoteFlag", c_ubyte), ("BusSatus", c_ubyte),
        ("ErrSatus", c_ubyte), ("TECounter", c_ubyte), ("RECounter", c_ubyte),
        ("Data", c_ubyte * 8),
    ]


_HCANBUS_DLL: WinDLL | None = None
_HCANBUS_DLL_PATH: Path | None = None
_HCANBUS_DLL_LOCK = threading.RLock()
_HCANBUS_OPEN_CHANNELS: set[int] = set()


def fd_msg_data_length(dlc: int, frame_type: int = 0, remote: bool = False) -> int:
    if remote:
        return 0
    if frame_type in (FRAME_TYPE_CANFD_NO_BRS, FRAME_TYPE_CANFD_BRS, 0x04, 0x0C):
        if dlc < len(DLC_TO_LEN):
            n = DLC_TO_LEN[dlc]
            if n > 0:
                return n
        if dlc in LEN_TO_DLC:
            return dlc
        if 1 <= dlc <= 64:
            return dlc
        return 64
    if dlc <= 8:
        return max(dlc, 0)
    if dlc < len(DLC_TO_LEN):
        return DLC_TO_LEN[dlc]
    return 8


def normalize_std_id11(raw_id: int) -> int:
    hi = (raw_id >> 18) & 0x7FF
    lo = raw_id & 0x7FF
    return hi if hi != 0 else lo


def can_id_matches_std11(raw_id: int, ext: bool, target: int) -> bool:
    """匹配标准 11 位 ID（兼容 hcanbus / 分析仪多种 ID 编码）。"""
    target &= 0x7FF
    rid = int(raw_id) & 0xFFFFFFFF
    if ext:
        return (rid & 0x1FFFFFFF) == target
    if (rid & 0x7FF) == target:
        return True
    if ((rid >> 18) & 0x7FF) == target:
        return True
    return normalize_std_id11(rid) == target


def scan_boot_rsp_in_batch(
    batch: list[tuple[int, bool, bytes]],
    rsp_id: int,
    expect_cmd0: int,
    seen_ids: Optional[set[int]] = None,
) -> Optional[bytes]:
    rsp_id &= 0x7FF
    expect_cmd0 &= 0xFF
    for raw_id, ext, data in batch:
        if seen_ids is not None:
            arb = raw_id if ext else normalize_std_id11(raw_id)
            seen_ids.add(arb & 0x7FF)
        if not can_id_matches_std11(raw_id, ext, rsp_id):
            continue
        if len(data) < 2 or (data[0] & 0xFF) != expect_cmd0:
            continue
        return bytes(data)
    return None


def _can_ret_hint(ret: int, hints: dict[int, str], default: str) -> str:
    return hints.get(ret, f"{default}，返回值 {ret}")


def _require_64bit_python() -> None:
    bits = 64 if sys.maxsize > 2**32 else 32
    if bits != 64:
        raise RuntimeError(
            f"当前 Python 为 {bits} 位，需 64 位 Python 加载 tools/x64/hcanbus.dll。\n"
            "建议: py -3.14-64 tools\\LinearMotor_Ctrl.pyw"
        )


def check_can_runtime() -> str:
    _require_64bit_python()
    dll, path = get_hcanbus_dll()
    with _HCANBUS_DLL_LOCK:
        count = int(dll.CAN_ScanDevice())
    bits = 64 if sys.maxsize > 2**32 else 32
    msg = f"Python {bits} 位 | DLL: {path.name} | 扫描 {count} 路 CAN"
    if count <= 0:
        msg += "（未检测到设备，请插入 USB 适配器后再点「连接」）"
    return msg


def resolve_hcanbus_dll() -> Path:
    env = os.environ.get("HCANBUS_DLL", "").strip()
    if env:
        path = Path(env).expanduser()
        if path.is_file():
            return path.resolve()
    for folder in (APP_DIR, APP_DIR / "x64", APP_DIR / "x86"):
        for name in ("hcanbus.dll", "HCanbus.dll"):
            candidate = folder / name
            if candidate.is_file():
                return candidate.resolve()
    raise FileNotFoundError(
        "未找到 hcanbus.dll。\n"
        "请将 DLL 放到 tools/x64/ 目录（CANFD Analyser SDK 自带）。"
    )


def _setup_hcanbus_dll(d: WinDLL) -> None:
    d.CAN_ScanDevice.restype = c_int
    d.CAN_OpenDevice.argtypes = [c_uint]
    d.CAN_OpenDevice.restype = c_int
    d.CAN_CloseDevice.argtypes = [c_uint]
    d.CAN_CloseDevice.restype = c_int
    d.CANFD_Init.argtypes = [c_uint, POINTER(CanFD_Config)]
    d.CANFD_Init.restype = c_int
    d.CAN_SetFilter.argtypes = [c_uint, c_ubyte, c_ubyte, c_uint, c_uint, c_ubyte]
    d.CAN_SetFilter.restype = c_int
    d.CAN_Reset.argtypes = [c_uint]
    d.CAN_Reset.restype = c_int
    d.CAN_GetStatus.argtypes = [c_uint, POINTER(Can_Status)]
    d.CAN_GetStatus.restype = c_int
    d.CAN_ReadDevInfo.argtypes = [c_uint, POINTER(Dev_Info)]
    d.CAN_ReadDevInfo.restype = c_int
    d.CAN_GetReceiveNum.argtypes = [c_uint]
    d.CAN_GetReceiveNum.restype = c_int
    d.CAN_Receive.argtypes = [c_uint, POINTER(Can_Msg), c_ushort, c_uint]
    d.CAN_Receive.restype = c_int
    d.CANFD_GetReceiveNum.argtypes = [c_uint]
    d.CANFD_GetReceiveNum.restype = c_int
    # Match official C# SDK (hcanbus.cs): length=UInt16, timeout=UInt32
    d.CANFD_Transmit.argtypes = [c_uint, POINTER(CanFD_Msg), c_ushort, c_uint]
    d.CANFD_Transmit.restype = c_int
    d.CANFD_TransmitRt.argtypes = [
        c_uint,
        POINTER(CanFD_Msg),
        c_ushort,
        POINTER(c_uint),
        c_int,
    ]
    d.CANFD_TransmitRt.restype = c_int
    d.CANFD_Receive.argtypes = [c_uint, POINTER(CanFD_Msg), c_ushort, c_uint]
    d.CANFD_Receive.restype = c_int


def get_hcanbus_dll() -> tuple[WinDLL, Path]:
    global _HCANBUS_DLL, _HCANBUS_DLL_PATH
    with _HCANBUS_DLL_LOCK:
        if _HCANBUS_DLL is None:
            path = resolve_hcanbus_dll()
            try:
                dll = WinDLL(str(path))
            except OSError as exc:
                if getattr(exc, "winerror", None) == 193:
                    bits = 64 if sys.maxsize > 2**32 else 32
                    raise RuntimeError(
                        f"hcanbus.dll 位数与 Python ({bits}位) 不匹配"
                    ) from exc
                raise
            _setup_hcanbus_dll(dll)
            _HCANBUS_DLL = dll
            _HCANBUS_DLL_PATH = path
        return _HCANBUS_DLL, _HCANBUS_DLL_PATH


def scan_hcanbus_devices() -> tuple[int, Path]:
    _require_64bit_python()
    dll, path = get_hcanbus_dll()
    with _HCANBUS_DLL_LOCK:
        return int(dll.CAN_ScanDevice()), path


def _force_close_channel(dll: WinDLL, channel: int) -> None:
    try:
        dll.CAN_CloseDevice(channel)
    except OSError:
        pass
    _HCANBUS_OPEN_CHANNELS.discard(channel)
    time.sleep(0.05)


def format_dll_oserror(exc: OSError) -> str:
    msg = str(exc)
    if "access violation" in msg.lower():
        return (
            f"{msg}\n"
            "hcanbus 驱动状态已损坏：请完全关闭本程序窗口，"
            "必要时拔掉并重插 USB CAN 适配器，再重新打开工具。"
        )
    return msg


def _make_fd_config(params: CanFdParams | int) -> CanFD_Config:
    """Nom/Dat 波特率写入 Config；Tseg 全 0，交给驱动按波特率自动计算。

    官方 HCanbus 示例与 A2 工具都使用 Tseg=0。PC 侧按假设时钟填 80% Tseg
    会与 USB 适配器实际时钟冲突，表现为连上即异常、断开后再连失败。
    界面上的 80% 采样点对齐 G431；适配器侧由驱动按 1M/4M 查表（通常即约 80%）。
    """
    params = _as_params(params)
    return CanFD_Config(
        params.nom_baud,
        params.dat_baud,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        CANCFG_DEFAULT,
        0,
        CANTYP_ISOCANFD,
    )


MAX_RX_QUEUE = 512
CAN_OPEN_RETRY_ATTEMPTS = 5
CAN_OPEN_RETRY_DELAY_S = 0.15


class HCanBusFd:
    def __init__(self, channel: int, params: CanFdParams | int = DEFAULT_BITRATE) -> None:
        self.dll, self.dll_path = get_hcanbus_dll()
        self.channel = channel
        self.devnum = channel
        self.ui_channel = channel
        self.params = _as_params(params)
        self._rx_buf = (CanFD_Msg * CANFD_RX_THREAD_BATCH)()
        with _HCANBUS_DLL_LOCK:
            if channel in _HCANBUS_OPEN_CHANNELS:
                raise RuntimeError(
                    f"CAN 通道 {channel} 已被占用。"
                    "请关闭其他 CAN 工具或先点「断开」。"
                )
            _force_close_channel(self.dll, channel)
            try:
                if self.dll.CAN_ScanDevice() <= 0:
                    raise RuntimeError("未扫描到 CAN 设备（USB 是否已连接？）")
                if self.dll.CAN_OpenDevice(channel) != STATUS_OK:
                    raise RuntimeError(
                        f"CAN_OpenDevice({channel}) 失败："
                        + _can_ret_hint(-1, CAN_OPEN_HINTS, "无法打开设备")
                    )
                cfg = _make_fd_config(self.params)
                if self.dll.CANFD_Init(channel, byref(cfg)) != STATUS_OK:
                    raise RuntimeError(
                        f"CANFD_Init({channel}) 失败："
                        + _can_ret_hint(-1, CAN_INIT_HINTS, "初始化失败")
                    )
                if self.dll.CAN_SetFilter(channel, 0, 0, 0, 0, 1) != STATUS_OK:
                    raise RuntimeError(f"CAN_SetFilter({channel}) 失败")
            except OSError as exc:
                _force_close_channel(self.dll, channel)
                raise OSError(format_dll_oserror(exc)) from exc
            except Exception:
                _force_close_channel(self.dll, channel)
                raise
            _HCANBUS_OPEN_CHANNELS.add(channel)
            try:
                self.dll.CAN_Reset(channel)
            except OSError:
                pass
            self._recover_after_tx_errors()
        self._tx_msg = CanFD_Msg()
        self._tx_msg.FrameType = FRAME_TYPE_CANFD_NO_BRS
        self._rt_chunk = (CanFD_Msg * CANFD_TX_RT_CHUNK)()
        self._rt_txed = c_uint(0)
        self._batch_tx_id = 0
        self._batch_tx_dlc = LEN_TO_DLC[32]
        for i in range(CANFD_TX_RT_CHUNK):
            m = self._rt_chunk[i]
            m.FrameType = FRAME_TYPE_CANFD_NO_BRS
            m.DLC = self._batch_tx_dlc

    def _recover_after_tx_errors(self) -> None:
        """上次会话或探测 TX 无 ACK 后 TEC 可能≥128，重 Init 以便后续收发。"""
        st = self._read_status()
        if st is None or st.TECounter < 128:
            return
        with _HCANBUS_DLL_LOCK:
            try:
                self.dll.CAN_Reset(self.channel)
                cfg = _make_fd_config(self.params)
                self.dll.CANFD_Init(self.channel, byref(cfg))
                self.dll.CAN_SetFilter(self.channel, 0, 0, 0, 0, 1)
                self.dll.CAN_Reset(self.channel)
            except OSError:
                pass

    def bind_pos_batch_tx(self, can_id: int, payload_len: int = 32) -> None:
        """预置 0x211 批量 TX 模板，热路径只更新 Data。"""
        if payload_len not in LEN_TO_DLC:
            raise ValueError(f"无效 CAN FD 长度: {payload_len}")
        self._batch_tx_id = int(can_id) & 0x7FF
        self._batch_tx_dlc = LEN_TO_DLC[payload_len]
        self._tx_msg.ID = self._batch_tx_id
        self._tx_msg.DLC = self._batch_tx_dlc
        self._tx_msg.FrameType = FRAME_TYPE_CANFD_NO_BRS
        for i in range(CANFD_TX_RT_CHUNK):
            m = self._rt_chunk[i]
            m.ID = self._batch_tx_id
            m.DLC = self._batch_tx_dlc
            m.FrameType = FRAME_TYPE_CANFD_NO_BRS

    def set_rt_chunk_payload(self, index: int, payload: bytearray) -> None:
        msg_len = len(payload)
        memmove(
            self._rt_chunk[index].Data,
            (c_ubyte * msg_len).from_buffer(payload),
            msg_len,
        )

    def transmit_pos_batch(self, payload: bytearray, *, timeout_ms: int = 0) -> bool:
        """已 bind_pos_batch_tx 后：刷新 ID/DLC 再拷贝 payload 并发送。"""
        if self._batch_tx_id == 0:
            raise RuntimeError("须先 bind_pos_batch_tx")
        msg = self._tx_msg
        msg.ID = self._batch_tx_id
        msg.DLC = self._batch_tx_dlc
        msg.FrameType = FRAME_TYPE_CANFD_NO_BRS
        msg_len = len(payload)
        memmove(
            msg.Data,
            (c_ubyte * msg_len).from_buffer(payload),
            msg_len,
        )
        try:
            ok = int(
                self.dll.CANFD_Transmit(
                    self.channel, byref(self._tx_msg), 1, max(0, int(timeout_ms))
                )
            )
        except OSError as exc:
            _force_close_channel(self.dll, self.channel)
            raise OSError(format_dll_oserror(exc)) from exc
        return ok == 1

    def transmit_rt_chunk(
        self,
        count: int,
        *,
        first_chunk: bool,
        interval_us: int = POS_BATCH_RT_INTERVAL_US,
        base_packet_index: int = 0,
        timeout_ms: int = 100,
    ) -> int:
        """硬件定时发送一批 CAN FD（官方 CANFD_TransmitRt）。

        base_packet_index: 本批第 0 帧在整段序列中的包序号，用于绝对 TimeStamp，
        避免续传块时间戳回绕导致突发发送。
        """
        count = max(1, min(int(count), CANFD_TX_RT_CHUNK))
        interval_us = max(1, int(interval_us))
        base_packet_index = max(0, int(base_packet_index))
        for i in range(count):
            self._rt_chunk[i].TimeStamp = (base_packet_index + i) * interval_us
            self._rt_chunk[i].FrameType = FRAME_TYPE_CANFD_NO_BRS
        if first_chunk:
            self._rt_chunk[0].FrameType = FRAME_TYPE_CANFD_NO_BRS | CANFMTYP_TMSTA
        self._rt_txed.value = 0
        try:
            ret = int(
                self.dll.CANFD_TransmitRt(
                    self.channel,
                    self._rt_chunk,
                    count,
                    byref(self._rt_txed),
                    int(timeout_ms),
                )
            )
        except OSError as exc:
            _force_close_channel(self.dll, self.channel)
            raise OSError(format_dll_oserror(exc)) from exc
        if ret < 0:
            return 0
        return int(self._rt_txed.value)

    def stop_rt_transmit(self) -> None:
        """结束硬件定时发送序列（TMEND）。"""
        msg = self._tx_msg
        msg.FrameType = FRAME_TYPE_CANFD_NO_BRS | CANFMTYP_TMEND
        msg.TimeStamp = 0
        try:
            self.dll.CANFD_Transmit(self.channel, byref(msg), 1, 100)
        except OSError:
            pass
        msg.FrameType = FRAME_TYPE_CANFD_NO_BRS

    def _read_status(self) -> Can_Status | None:
        st = Can_Status()
        with _HCANBUS_DLL_LOCK:
            ret = self.dll.CAN_GetStatus(self.channel, byref(st))
        return st if ret == STATUS_OK else None

    def _status_note(self) -> str:
        try:
            st = self._read_status()
        except OSError:
            st = None
        if st is None:
            return " 适配器状态读取失败，错误计数未知"
        return (f" TEC={st.TECounter} REC={st.RECounter}"
                f" BusSatus=0x{st.BusSatus:02X} ErrSatus=0x{st.ErrSatus:02X}")

    def rx_status_note(self) -> str:
        status = self._status_note().strip()
        with _HCANBUS_DLL_LOCK:
            try:
                fd_pending = int(self.dll.CANFD_GetReceiveNum(self.channel))
            except OSError:
                fd_pending = -1
        return f"{status} fd_pending={fd_pending}"

    def receive_once(self, max_msgs: int = 32) -> list[tuple[int, bool, bytes]]:
        """直接 Receive(timeout=0)；勿在热路径调用 GetReceiveNum（空队列时可能阻塞 ~200ms）。"""
        max_msgs = max(1, min(int(max_msgs), len(self._rx_buf)))
        with _HCANBUS_DLL_LOCK:
            try:
                ret = int(
                    self.dll.CANFD_Receive(
                        self.channel, self._rx_buf, max_msgs, 0
                    )
                )
            except OSError as exc:
                _force_close_channel(self.dll, self.channel)
                raise OSError(format_dll_oserror(exc)) from exc
            return self._parse_rx_batch(ret)

    def receive_pending(self, max_msgs: int = 32) -> list[tuple[int, bool, bytes]]:
        """兼容别名：非阻塞收一批。"""
        return self.receive_once(max_msgs)

    def receive_batch(self, max_msgs: int, timeout_ms: int) -> list[tuple[int, bool, bytes]]:
        max_msgs = max(1, min(int(max_msgs), len(self._rx_buf)))
        timeout_ms = max(0, int(timeout_ms))
        with _HCANBUS_DLL_LOCK:
            try:
                ret = int(
                    self.dll.CANFD_Receive(
                        self.channel, self._rx_buf, max_msgs, timeout_ms
                    )
                )
            except OSError as exc:
                _force_close_channel(self.dll, self.channel)
                raise OSError(format_dll_oserror(exc)) from exc
            return self._parse_rx_batch(ret)

    def _parse_rx_batch(self, ret: int) -> list[tuple[int, bool, bytes]]:
        out: list[tuple[int, bool, bytes]] = []
        if ret <= 0:
            return out
        if ret > len(self._rx_buf):
            ret = len(self._rx_buf)
        for i in range(ret):
            msg = self._rx_buf[i]
            length = fd_msg_data_length(
                int(msg.DLC), int(msg.FrameType), msg.RemoteFlag != 0
            )
            if length <= 0:
                continue
            out.append((int(msg.ID), msg.ExternFlag != 0, bytes(msg.Data[:length])))
        return out

    def boot_exchange(
        self,
        tx_id: int,
        tx_payload: bytes | bytearray,
        rsp_id: int,
        expect_cmd0: int,
        timeout: float,
        *,
        preflight: bool = False,
        rx_poll_ms: int = 5,
        tx_timeout_ms: int = 100,
    ) -> bytes:
        """Boot 短命令：阻塞 TX（确保帧上总线）+ 分次 RX，避免长时间持锁。"""
        rsp_id &= 0x7FF
        tx_id &= 0x7FF
        expect_cmd0 &= 0xFF
        if len(tx_payload) not in LEN_TO_DLC:
            raise ValueError(f"无效 CAN FD 长度: {len(tx_payload)}")

        seen_ids: set[int] = set()

        def scan_batch(batch: list[tuple[int, bool, bytes]]) -> Optional[bytes]:
            for raw_id, ext, data in batch:
                arb = raw_id if ext else normalize_std_id11(raw_id)
                seen_ids.add(arb & 0x7FF)
                if not can_id_matches_std11(raw_id, ext, rsp_id):
                    continue
                if len(data) < 2 or (data[0] & 0xFF) != expect_cmd0:
                    continue
                return bytes(data)
            return None

        if preflight:
            dropped = 0
            while dropped < 64:
                batch = self.receive_if_pending(max_msgs=32, max_rounds=1)
                if not batch:
                    break
                dropped += len(batch)

        self.send(tx_id, tx_payload, timeout_ms=max(10, int(tx_timeout_ms)))

        poll_ms = max(1, int(rx_poll_ms))
        deadline = time.perf_counter() + max(0.0, timeout)
        while time.perf_counter() < deadline:
            remain_ms = int((deadline - time.perf_counter()) * 1000)
            if remain_ms <= 0:
                break
            batch = self.receive_thread_batch(32, max(1, min(remain_ms, poll_ms)))
            hit = scan_batch(batch)
            if hit is not None:
                return hit

        if seen_ids:
            sample = ", ".join(f"0x{x:03X}" for x in sorted(seen_ids)[:12])
            hint = f"（本机收到: {sample}）"
        else:
            hint = "（本机未收到任何 CAN 帧，请确认 OTA 工具与分析仪使用同一 USB 通道）"
        raise TimeoutError(
            f"超时({timeout:.1f}s)，未收到 CMD 0x{expect_cmd0:02X} 应答 @ 0x{rsp_id:03X}{hint}"
        )

    def write_exchange(
        self,
        tx_id: int,
        tx_payload: bytes | bytearray,
        rsp_id: int,
        expect_cmd0: int,
        timeout: float,
    ) -> bytes:
        """OTA WRITE 热路径：非阻塞 TX + 分次 RX（每轮短锁），命中 0x92 立即返回。"""
        rsp_id &= 0x7FF
        tx_id &= 0x7FF
        expect_cmd0 &= 0xFF
        if len(tx_payload) not in LEN_TO_DLC:
            raise ValueError(f"无效 CAN FD 长度: {len(tx_payload)}")

        seen_ids: set[int] = set()
        self.send(tx_id, tx_payload, timeout_ms=0)

        deadline = time.perf_counter() + max(0.0, timeout)
        while time.perf_counter() < deadline:
            remain_ms = int((deadline - time.perf_counter()) * 1000)
            if remain_ms <= 0:
                break
            batch = self.receive_thread_batch(32, max(1, min(remain_ms, 3)))
            hit = scan_boot_rsp_in_batch(batch, rsp_id, expect_cmd0, seen_ids)
            if hit is not None:
                return hit

        if seen_ids:
            sample = ", ".join(f"0x{x:03X}" for x in sorted(seen_ids)[:12])
            hint = f"（本机收到: {sample}）"
        else:
            hint = "（本机未收到任何 CAN 帧，请确认 OTA 工具与分析仪使用同一 USB 通道）"
        raise TimeoutError(
            f"超时({timeout:.1f}s)，未收到 CMD 0x{expect_cmd0:02X} 应答 @ 0x{rsp_id:03X}{hint}"
        )

    def receive_if_pending(
        self, *, max_msgs: int = 32, max_rounds: int = 4
    ) -> list[tuple[int, bool, bytes]]:
        """有待收帧才 Receive；空队列时不调用 Receive(0)（该适配器空 Receive 约阻塞 100ms）。"""
        max_msgs = max(1, min(int(max_msgs), len(self._rx_buf)))
        max_rounds = max(1, int(max_rounds))
        out: list[tuple[int, bool, bytes]] = []
        with _HCANBUS_DLL_LOCK:
            for _ in range(max_rounds):
                try:
                    pending = int(self.dll.CANFD_GetReceiveNum(self.channel))
                except OSError as exc:
                    _force_close_channel(self.dll, self.channel)
                    raise OSError(format_dll_oserror(exc)) from exc
                if pending <= 0:
                    break
                try:
                    ret = int(
                        self.dll.CANFD_Receive(
                            self.channel, self._rx_buf, max_msgs, 0
                        )
                    )
                except OSError as exc:
                    _force_close_channel(self.dll, self.channel)
                    raise OSError(format_dll_oserror(exc)) from exc
                batch = self._parse_rx_batch(ret)
                if not batch:
                    break
                out.extend(batch)
        return out

    def drain_all_pending(
        self, *, max_msgs: int = 32, max_rounds: int = 8
    ) -> list[tuple[int, bool, bytes]]:
        """一次持锁收完待处理帧（内部用 receive_if_pending）。"""
        return self.receive_if_pending(max_msgs=max_msgs, max_rounds=max_rounds)

    def rx_pending_count(self) -> int:
        with _HCANBUS_DLL_LOCK:
            try:
                return int(self.dll.CANFD_GetReceiveNum(self.channel))
            except OSError:
                return 0

    def send(
        self,
        logical_id: int,
        payload: bytes | bytearray,
        *,
        timeout_ms: int = 1000,
        bitrate_switch: bool = False,
    ) -> None:
        if len(payload) not in LEN_TO_DLC:
            raise ValueError(f"无效 CAN FD 长度: {len(payload)}")
        msg = self._tx_msg
        msg.ID = logical_id & 0x7FF
        msg.DLC = LEN_TO_DLC[len(payload)]
        msg.FrameType = FRAME_TYPE_CANFD_BRS if bitrate_switch else FRAME_TYPE_CANFD_NO_BRS
        msg.ExternFlag = 0
        msg.RemoteFlag = 0
        msg_len = len(payload)
        if isinstance(payload, bytearray):
            memmove(msg.Data, (c_ubyte * msg_len).from_buffer(payload), msg_len)
        else:
            for i, b in enumerate(payload):
                msg.Data[i] = b
        with _HCANBUS_DLL_LOCK:
            try:
                ok = int(
                    self.dll.CANFD_Transmit(
                        self.channel, byref(msg), 1, max(0, int(timeout_ms))
                    )
                )
            except OSError as exc:
                _force_close_channel(self.dll, self.channel)
                raise OSError(format_dll_oserror(exc)) from exc
            if ok != 1:
                raise CanTransmitError(self.channel, logical_id, payload, timeout_ms, ok, self._status_note())

    def receive_thread_batch(
        self,
        max_msgs: int = CANFD_RX_THREAD_BATCH,
        timeout_ms: int = CANFD_RX_THREAD_TIMEOUT_MS,
    ) -> list[tuple[int, bool, bytes]]:
        """官方 RX 线程用法：CANFD_Receive(…, timeout)，不在 Python 层持锁（与 VC/QT 示例一致）。"""
        max_msgs = max(1, min(int(max_msgs), len(self._rx_buf)))
        timeout_ms = max(0, int(timeout_ms))
        try:
            ret = int(
                self.dll.CANFD_Receive(
                    self.channel, self._rx_buf, max_msgs, timeout_ms
                )
            )
        except OSError as exc:
            _force_close_channel(self.dll, self.channel)
            raise OSError(format_dll_oserror(exc)) from exc
        return self._parse_rx_batch(ret)

    def send_fast(
        self,
        logical_id: int,
        payload: bytes | bytearray,
        *,
        timeout_ms: int = 0,
        bitrate_switch: bool = False,
    ) -> bool:
        """尽量非阻塞发送；timeout=0 时驱动入队即返回，不等待总线 ACK。"""
        if len(payload) not in LEN_TO_DLC:
            raise ValueError(f"无效 CAN FD 长度: {len(payload)}")
        msg = self._tx_msg
        msg.ID = logical_id & 0x7FF
        msg.DLC = LEN_TO_DLC[len(payload)]
        msg.FrameType = FRAME_TYPE_CANFD_BRS if bitrate_switch else FRAME_TYPE_CANFD_NO_BRS
        msg.ExternFlag = 0
        msg.RemoteFlag = 0
        msg_len = len(payload)
        if isinstance(payload, bytearray):
            memmove(msg.Data, (c_ubyte * msg_len).from_buffer(payload), msg_len)
        else:
            for i, b in enumerate(payload):
                msg.Data[i] = b
        with _HCANBUS_DLL_LOCK:
            try:
                ok = int(
                    self.dll.CANFD_Transmit(
                        self.channel, byref(msg), 1, max(0, int(timeout_ms))
                    )
                )
            except OSError as exc:
                _force_close_channel(self.dll, self.channel)
                raise OSError(format_dll_oserror(exc)) from exc
        return ok == 1

    def send_fast_then_rx_once(
        self,
        logical_id: int,
        payload: bytes | bytearray,
        *,
        timeout_ms: int = 0,
        max_rx: int = 32,
    ) -> tuple[bool, list[tuple[int, bool, bytes]]]:
        """一次持锁：TX + 至多一轮 RX（1 kHz 双工热路径，避免多轮 drain 拖慢发送）。"""
        if len(payload) not in LEN_TO_DLC:
            raise ValueError(f"无效 CAN FD 长度: {len(payload)}")
        max_rx = max(1, min(int(max_rx), len(self._rx_buf)))
        msg = self._tx_msg
        msg.ID = logical_id & 0x7FF
        msg.DLC = LEN_TO_DLC[len(payload)]
        msg.FrameType = FRAME_TYPE_CANFD_NO_BRS
        msg.ExternFlag = 0
        msg.RemoteFlag = 0
        msg_len = len(payload)
        if isinstance(payload, bytearray):
            memmove(msg.Data, (c_ubyte * msg_len).from_buffer(payload), msg_len)
        else:
            for i, b in enumerate(payload):
                msg.Data[i] = b
        with _HCANBUS_DLL_LOCK:
            try:
                ok = int(
                    self.dll.CANFD_Transmit(
                        self.channel, byref(msg), 1, max(0, int(timeout_ms))
                    )
                )
            except OSError as exc:
                _force_close_channel(self.dll, self.channel)
                raise OSError(format_dll_oserror(exc)) from exc
            try:
                pending = int(self.dll.CANFD_GetReceiveNum(self.channel))
            except OSError as exc:
                _force_close_channel(self.dll, self.channel)
                raise OSError(format_dll_oserror(exc)) from exc
            if pending <= 0:
                return ok == 1, []
            try:
                ret = int(
                    self.dll.CANFD_Receive(
                        self.channel, self._rx_buf, max_rx, 0
                    )
                )
            except OSError as exc:
                _force_close_channel(self.dll, self.channel)
                raise OSError(format_dll_oserror(exc)) from exc
            return ok == 1, self._parse_rx_batch(ret)

    def send_fast_then_drain_rx(
        self,
        logical_id: int,
        payload: bytes | bytearray,
        *,
        timeout_ms: int = 0,
        max_rx: int = 32,
        max_rounds: int = 4,
    ) -> tuple[bool, list[tuple[int, bool, bytes]]]:
        """一次持锁：非阻塞 TX + 排空 RX，供 1 kHz 批量发送与遥测同线程使用。"""
        if len(payload) not in LEN_TO_DLC:
            raise ValueError(f"无效 CAN FD 长度: {len(payload)}")
        max_rx = max(1, min(int(max_rx), len(self._rx_buf)))
        max_rounds = max(1, int(max_rounds))
        msg = self._tx_msg
        msg.ID = logical_id & 0x7FF
        msg.DLC = LEN_TO_DLC[len(payload)]
        msg.FrameType = FRAME_TYPE_CANFD_NO_BRS
        msg.ExternFlag = 0
        msg.RemoteFlag = 0
        msg_len = len(payload)
        if isinstance(payload, bytearray):
            memmove(msg.Data, (c_ubyte * msg_len).from_buffer(payload), msg_len)
        else:
            for i, b in enumerate(payload):
                msg.Data[i] = b
        out: list[tuple[int, bool, bytes]] = []
        with _HCANBUS_DLL_LOCK:
            try:
                ok = int(
                    self.dll.CANFD_Transmit(
                        self.channel, byref(msg), 1, max(0, int(timeout_ms))
                    )
                )
            except OSError as exc:
                _force_close_channel(self.dll, self.channel)
                raise OSError(format_dll_oserror(exc)) from exc
            for _ in range(max_rounds):
                try:
                    pending = int(self.dll.CANFD_GetReceiveNum(self.channel))
                except OSError as exc:
                    _force_close_channel(self.dll, self.channel)
                    raise OSError(format_dll_oserror(exc)) from exc
                if pending <= 0:
                    break
                try:
                    ret = int(
                        self.dll.CANFD_Receive(
                            self.channel, self._rx_buf, max_rx, 0
                        )
                    )
                except OSError as exc:
                    _force_close_channel(self.dll, self.channel)
                    raise OSError(format_dll_oserror(exc)) from exc
                batch = self._parse_rx_batch(ret)
                if not batch:
                    break
                out.extend(batch)
        return ok == 1, out

    def send_then_receive_pending(
        self,
        logical_id: int,
        payload: bytes | bytearray,
        *,
        timeout_ms: int = 2,
        max_rx: int = 32,
    ) -> list[tuple[int, bool, bytes]]:
        """批量热路径：一次持锁完成 TX + 条件 RX，减少空轮询与重复抢锁。"""
        if len(payload) not in LEN_TO_DLC:
            raise ValueError(f"无效 CAN FD 长度: {len(payload)}")
        max_rx = max(1, min(int(max_rx), len(self._rx_buf)))
        msg = self._tx_msg
        msg.ID = logical_id & 0x7FF
        msg.DLC = LEN_TO_DLC[len(payload)]
        msg.FrameType = FRAME_TYPE_CANFD_NO_BRS
        msg.ExternFlag = 0
        msg.RemoteFlag = 0
        msg_len = len(payload)
        if isinstance(payload, bytearray):
            memmove(msg.Data, (c_ubyte * msg_len).from_buffer(payload), msg_len)
        else:
            for i, b in enumerate(payload):
                msg.Data[i] = b
        with _HCANBUS_DLL_LOCK:
            try:
                ok = self.dll.CANFD_Transmit(self.channel, byref(msg), 1, timeout_ms)
            except OSError as exc:
                _force_close_channel(self.dll, self.channel)
                raise OSError(format_dll_oserror(exc)) from exc
            if ok != 1:
                raise RuntimeError(
                    "CAN 发送失败（无 ACK 或通道错误）。"
                    + self._status_note()
                    + "\n请换通道 0/1，确认板子已上电且 CAN 已接线。"
                )
            try:
                ret = int(
                    self.dll.CANFD_Receive(
                        self.channel, self._rx_buf, max_rx, 0
                    )
                )
            except OSError as exc:
                _force_close_channel(self.dll, self.channel)
                raise OSError(format_dll_oserror(exc)) from exc
            return self._parse_rx_batch(ret)

    def recover(self) -> None:
        with _HCANBUS_DLL_LOCK:
            try:
                cfg = _make_fd_config(self.params)
                for operation, args in (
                    ("CAN_Reset", (self.channel,)),
                    ("CANFD_Init", (self.channel, byref(cfg))),
                    ("CAN_SetFilter", (self.channel, 0, 0, 0, 0, 1)),
                ):
                    ret = getattr(self.dll, operation)(*args)
                    if ret != STATUS_OK:
                        raise RuntimeError(f"CAN 通道 {self.channel} 恢复失败（{operation} 返回 {ret}）")
            except OSError as exc:
                _force_close_channel(self.dll, self.channel)
                raise OSError(format_dll_oserror(exc)) from exc

    def close(self) -> None:
        with _HCANBUS_DLL_LOCK:
            _force_close_channel(self.dll, self.channel)


class HCanBus:
    def __init__(self, channel: int, params: CanFdParams | int = DEFAULT_BITRATE) -> None:
        self.channel = channel
        self.ui_channel = channel
        self.devnum = channel
        self.params = _as_params(params)
        self.channel_note = f"CAN 通道 {channel}"
        self._dev = HCanBusFd(channel, self.params)
        self._rx_queue: list[CanMessage] = []
        self._rx_lock = threading.Lock()
        self._rx_stop = threading.Event()
        self._rx_io_lock = threading.Lock()
        self._closed = False
        self.channel_info = (
            f"hcanbus ch={channel} @ {self.params.short_label()} ({self._dev.dll_path.name})"
        )
        self._rx_thread = threading.Thread(
            target=self._rx_worker,
            daemon=True,
            name=f"can-rx-{channel}",
        )
        self._rx_thread.start()

    def _rx_worker(self) -> None:
        """Receive in parallel with TX, but never while reinitializing this channel."""
        while not self._rx_stop.is_set() and not self._closed:
            with self._rx_io_lock:
                try:
                    batch = self._dev.receive_thread_batch(
                        CANFD_RX_THREAD_BATCH, CANFD_RX_THREAD_TIMEOUT_MS
                    )
                except OSError:
                    break
                if batch:
                    with self._rx_lock:
                        self._rx_queue.extend(self._make_message(*frame) for frame in batch)
                        overflow = len(self._rx_queue) - MAX_RX_QUEUE
                        if overflow > 0:
                            del self._rx_queue[:overflow]

    def _wait_boot_rsp(
        self,
        rsp_id: int,
        expect_cmd0: int,
        timeout: float,
    ) -> bytes:
        rsp_id &= 0x7FF
        expect_cmd0 &= 0xFF
        seen_ids: set[int] = set()
        deadline = time.perf_counter() + max(0.0, timeout)
        while time.perf_counter() < deadline:
            with self._rx_lock:
                for msg in self._rx_queue:
                    arb = msg.arbitration_id & 0x7FF
                    seen_ids.add(arb)
                    if arb != rsp_id:
                        continue
                    if len(msg.data) < 2 or (msg.data[0] & 0xFF) != expect_cmd0:
                        continue
                    return bytes(msg.data)
            time.sleep(0.001)

        if seen_ids:
            sample = ", ".join(f"0x{x:03X}" for x in sorted(seen_ids)[:12])
            hint = f"（本机收到: {sample}）"
        else:
            hint = (
                "（本机未收到任何 CAN 帧；请关闭分析仪/其它工具后只开 OTA，"
                "或确认 USB 适配器已接入总线）"
            )
        raise TimeoutError(
            f"超时({timeout:.1f}s)，未收到 CMD 0x{expect_cmd0:02X} 应答 @ 0x{rsp_id:03X}{hint}"
        )

    def send(self, msg: CanMessage) -> None:
        if self._closed:
            raise RuntimeError("CAN 已断开")
        self._dev.send(
            int(msg.arbitration_id),
            bytes(msg.data),
            bitrate_switch=bool(msg.bitrate_switch),
        )

    def send_fd(
        self,
        arb_id: int,
        payload: bytes,
        *,
        timeout_ms: int = 1000,
        bitrate_switch: bool = False,
    ) -> None:
        """发送 CAN FD；timeout_ms=0 时非阻塞入队，不等待总线 ACK。"""
        if self._closed:
            raise RuntimeError("CAN 已断开")
        if len(payload) not in LEN_TO_DLC:
            raise ValueError(f"无效 CAN FD 长度: {len(payload)}")
        if timeout_ms == 0:
            if not self._dev.send_fast(
                int(arb_id), payload, timeout_ms=0, bitrate_switch=bitrate_switch
            ):
                raise RuntimeError(
                    "CAN 发送失败（通道错误或 TX 队列满）。"
                    + self._dev._status_note()
                )
            return
        self._dev.send(
            int(arb_id), payload, timeout_ms=timeout_ms, bitrate_switch=bitrate_switch
        )

    def _make_message(self, raw_id: int, ext: bool, data: bytes) -> CanMessage:
        arb = raw_id if ext else normalize_std_id11(raw_id)
        return CanMessage(arb, data, ext, True, False)

    def recv(self, timeout: Optional[float] = None) -> Optional[CanMessage]:
        if self._closed:
            return None
        if self._rx_queue:
            with self._rx_lock:
                if self._rx_queue:
                    return self._rx_queue.pop(0)
        if timeout is not None and timeout <= 0:
            with self._rx_lock:
                if self._rx_queue:
                    return self._rx_queue.pop(0)
            return None
        deadline = time.time() + (timeout if timeout is not None else 1.0)
        while time.time() < deadline:
            with self._rx_lock:
                if self._rx_queue:
                    return self._rx_queue.pop(0)
            time.sleep(0.001)
        return None

    def recv_for_id_fast(
        self, arb_id: int, timeout: float, *, rx_batch_ms: int = 2
    ) -> Optional[CanMessage]:
        """OTA 热路径：从后台 RX 队列匹配 ID。"""
        if self._closed:
            return None
        arb_id &= 0x7FF
        deadline = time.time() + max(0.0, timeout)
        while time.time() < deadline:
            with self._rx_lock:
                for i, msg in enumerate(self._rx_queue):
                    if msg.arbitration_id == arb_id:
                        return self._rx_queue.pop(i)
            time.sleep(max(0.001, rx_batch_ms / 1000.0))
        return None

    def _scan_boot_rsp(
        self,
        batch: list[tuple[int, bool, bytes]],
        rsp_id: int,
        expect_cmd0: int,
    ) -> Optional[bytes]:
        for raw_id, ext, data in batch:
            if not can_id_matches_std11(raw_id, ext, rsp_id):
                continue
            if len(data) < 2 or (data[0] & 0xFF) != (expect_cmd0 & 0xFF):
                continue
            return bytes(data)
        return None

    def exchange_boot_cmd(
        self,
        tx_id: int,
        tx_payload: bytes,
        rsp_id: int,
        expect_cmd0: int,
        timeout: float = 2.0,
    ) -> bytes:
        """短 Boot 命令：阻塞 TX + 后台 RX 线程收包（与 Ctrl 相同架构）。"""
        if self._closed:
            raise RuntimeError("CAN 已断开")
        self._dev.send(int(tx_id), tx_payload, timeout_ms=100)
        return self._wait_boot_rsp(rsp_id, expect_cmd0, timeout)

    def exchange_fd_for_rsp(
        self,
        tx_id: int,
        tx_payload: bytes,
        rsp_id: int,
        expect_cmd0: int,
        timeout: float = 0.5,
    ) -> bytes:
        """OTA WRITE 热路径：非阻塞 TX + 后台 RX 线程等 0x92。"""
        if self._closed:
            raise RuntimeError("CAN 已断开")
        self._dev.send(int(tx_id), tx_payload, timeout_ms=0)
        return self._wait_boot_rsp(rsp_id, expect_cmd0, timeout)

    def recv_for_id(self, arb_id: int, timeout: Optional[float] = None) -> Optional[CanMessage]:
        if self._closed:
            return None
        arb_id &= 0x7FF
        deadline = time.time() + (timeout if timeout is not None else 1.0)
        while time.time() < deadline:
            with self._rx_lock:
                for i, msg in enumerate(self._rx_queue):
                    if msg.arbitration_id == arb_id:
                        return self._rx_queue.pop(i)
            time.sleep(0.001)
        return None

    def clear_rx_queue(self) -> None:
        with self._rx_lock:
            self._rx_queue.clear()

    def take_rx_batch(
        self, max_msgs: int = CANFD_RX_THREAD_BATCH
    ) -> list[tuple[int, bool, bytes]]:
        """从后台 RX 线程队列取出一批。

        HCanBus 构造时已启动 _rx_worker 独占 CANFD_Receive；上层不得再对
        _dev.receive_thread_batch 并行读，否则两线程抢帧会导致遥测统计极低。
        """
        if self._closed:
            return []
        max_msgs = max(1, int(max_msgs))
        with self._rx_lock:
            n = min(max_msgs, len(self._rx_queue))
            if n <= 0:
                return []
            out: list[tuple[int, bool, bytes]] = []
            for _ in range(n):
                msg = self._rx_queue.pop(0)
                out.append(
                    (
                        int(msg.arbitration_id),
                        bool(msg.is_extended_id),
                        bytes(msg.data),
                    )
                )
            return out

    def drain_rx(self, limit: int = 128) -> None:
        """排空驱动 RX（仅升级/擦除前）。"""
        with self._rx_lock:
            self._rx_queue.clear()
        drained = 0
        while drained < limit:
            batch = self._dev.receive_if_pending(max_msgs=32, max_rounds=2)
            if not batch:
                break
            drained += len(batch)

    def recover_canfd(self) -> None:
        if not self._rx_io_lock.acquire(timeout=.3):
            raise RuntimeError("CAN 接收仍在占用通道，未执行复位")
        try:
            if self._closed or self._rx_stop.is_set() or not self._rx_thread.is_alive():
                raise RuntimeError("CAN 接收已断开，须重新连接电机")
            self._dev.recover()
            with self._rx_lock:
                self._rx_queue.clear()
        finally:
            self._rx_io_lock.release()

    def _invalidate(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._rx_stop.set()
        if self._rx_thread.is_alive():
            self._rx_thread.join(timeout=1.0)
        with self._rx_lock:
            self._rx_queue.clear()
        try:
            self._dev.close()
        except Exception:
            pass

    def shutdown(self) -> None:
        if self._closed:
            return
        self._invalidate()


def open_can(channel: str, params: CanFdParams | int = DEFAULT_BITRATE) -> HCanBus:
    """打开 CAN；吸收 USB 驱动冷启动时的短暂 Scan/Open 失败。

    hcanbus.dll 在适配器刚插入或上一会话刚关闭后，偶尔需要连续调用几次
    Scan/Open 才会就绪。重试放在共享打开层，避免用户反复点击“连接”。
    """
    selected = int(channel.strip(), 0)
    fd = _as_params(params)
    errors: list[str] = []
    for attempt in range(CAN_OPEN_RETRY_ATTEMPTS):
        try:
            return HCanBus(selected, fd)
        except Exception as exc:
            errors.append(str(exc))
            if attempt + 1 >= CAN_OPEN_RETRY_ATTEMPTS:
                break
            # 构造函数的失败路径已关闭通道；给 USB 驱动一点时间重新枚举。
            time.sleep(CAN_OPEN_RETRY_DELAY_S)
    detail = errors[-1] if errors else "未知错误"
    raise RuntimeError(
        f"CAN 通道 {selected} 连接失败（已自动重试 "
        f"{CAN_OPEN_RETRY_ATTEMPTS} 次）：\n{detail}"
    )


def open_can_with_fallback(
    channel: str, params: CanFdParams | int = DEFAULT_BITRATE
) -> tuple[HCanBus, str]:
    primary = int(channel.strip(), 0)
    fd = _as_params(params)
    order: list[int] = []
    for ch in (primary, 0, 1):
        if 0 <= ch <= 3 and ch not in order:
            order.append(ch)
    errors: list[str] = []
    for ch in order:
        try:
            bus = HCanBus(ch, fd)
            return bus, str(ch)
        except Exception as exc:
            errors.append(f"  通道 {ch}: {exc}")
    raise RuntimeError(
        "无法打开任何 CAN 通道:\n"
        + "\n".join(errors)
        + "\n\n常见原因:\n"
        "  1. 其它程序已占用 USB CAN\n"
        "  2. USB 适配器未连接或驱动异常\n"
        "  3. Python 32/64 位与 tools/x64/hcanbus.dll 不匹配"
    )


def probe_hcanbus_channels(
    params: CanFdParams | int = DEFAULT_BITRATE,
) -> list[tuple[int, bool, str]]:
    fd = _as_params(params)
    count, _ = scan_hcanbus_devices()
    if count <= 0:
        return [(0, False, "未扫描到 CAN 设备")]
    results: list[tuple[int, bool, str]] = []
    for ch in range(min(count, 4)):
        if ch in _HCANBUS_OPEN_CHANNELS:
            results.append((ch, True, "当前已连接"))
            continue
        dev: HCanBusFd | None = None
        try:
            dev = HCanBusFd(ch, fd)
            # 仅验证 Open+Init；入队测试帧，不要求 ACK（单节点/仅监听时官方工具可连、阻塞 TX 会误报失败）
            tx_ok = dev.send_fast(PROBE_CAN_ID, PROBE_CAN_PAYLOAD, timeout_ms=0)
            note = "打开 OK" if tx_ok else "打开 OK（测试帧未入队）"
            results.append((ch, True, note))
        except Exception as exc:
            results.append((ch, False, str(exc).split("\n", 1)[0]))
        finally:
            if dev:
                dev.close()
    return results


def sniff_ui_channels(
    duration_s: float = 2.0, params: CanFdParams | int = DEFAULT_BITRATE
) -> list[tuple[int, int, int]]:
    fd = _as_params(params)
    count, _ = scan_hcanbus_devices()
    results: list[tuple[int, int, int]] = []
    for ch in range(min(max(count, 1), 4)):
        if ch in _HCANBUS_OPEN_CHANNELS:
            results.append((ch, -1, -1))
            continue
        dev: HCanBusFd | None = None
        try:
            dev = HCanBusFd(ch, fd)
            t0 = time.time()
            total = 0
            telem = 0
            while time.time() - t0 < max(0.5, duration_s):
                batch = dev.receive_batch(32, 100)
                for raw_id, ext, _data in batch:
                    total += 1
                    arb = raw_id if ext else normalize_std_id11(raw_id)
                    if TELEM_ID_BASE <= arb <= TELEM_ID_MAX:
                        telem += 1
            results.append((ch, total, telem))
        except Exception:
            results.append((ch, 0, 0))
        finally:
            if dev:
                dev.close()
    return results


def pick_channel(
    probed: list[tuple[int, bool, str]] | None = None,
    sniffed: list[tuple[int, int, int]] | None = None,
    params: CanFdParams | int = DEFAULT_BITRATE,
) -> tuple[str, str]:
    if sniffed:
        best = max(sniffed, key=lambda row: (row[2], row[1]))
        if best[2] > 0:
            return str(best[0]), f"通道 {best[0]} 收到 {best[2]} 帧遥测"
        if best[1] > 0:
            return str(best[0]), f"通道 {best[0]} 收到 {best[1]} 帧"
    if probed is None:
        probed = probe_hcanbus_channels(params)
    for ch, ok, note in probed:
        if ok:
            return str(ch), f"通道 {ch} {note}"
    return "0", "无可用通道"


def build_detection_report(
    params: CanFdParams | int = DEFAULT_BITRATE,
    probed: list[tuple[int, bool, str]] | None = None,
    sniffed: list[tuple[int, int, int]] | None = None,
) -> str:
    fd = _as_params(params)
    lines = ["=== CAN 检测 ===", "", f"时序: {fd.short_label()}", ""]
    try:
        lines.append(check_can_runtime())
        count, dll = scan_hcanbus_devices()
        lines.append(f"路径: {dll}")
    except Exception as exc:
        lines.append(f"错误: {exc}")
        return "\n".join(lines)
    lines.append("")
    if probed is None:
        probed = probe_hcanbus_channels(fd)
    for ch, ok, note in probed:
        status = "OK" if ok else "失败"
        lines.append(f"  通道 {ch}: {status} — {note}")
    if sniffed is None:
        lines.append("")
        lines.append("嗅探总线 2 秒（电机需上电）...")
        sniffed = sniff_ui_channels(2.0, fd)
    lines.append("")
    for ui_ch, total, telem in sniffed:
        if total < 0:
            lines.append(f"  嗅探 ch{ui_ch}: 跳过（已占用）")
        elif telem > 0:
            lines.append(f"  嗅探 ch{ui_ch}: {telem} 遥测 / {total} 总计")
        elif total > 0:
            lines.append(f"  嗅探 ch{ui_ch}: {total} 帧")
        else:
            lines.append(f"  嗅探 ch{ui_ch}: 无流量")
    best, reason = pick_channel(probed, sniffed, fd)
    lines.append("")
    lines.append(f"建议通道: {best} ({reason})")
    return "\n".join(lines)
