"""Local firmware selection and fail-closed identity integration boundary.

The current CAN protocols expose capabilities, not a firmware identity.  A local
binary hash, Hall-Flash reply or PWC1 reply must never release the firmware gate.
This module does not contact a device, program firmware, or enable any output.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
import hashlib
import importlib.util
import json
import math
from pathlib import Path, PureWindowsPath
import struct
import sys
from typing import Any, Mapping


FIRMWARE_DIRECTORIES = {'unified': '统一测试固件', 'original': '原版固件'}
# Bundled baseline, retained for offline fixtures; live acceptance uses the
# exact flashed bytes and the resulting APP readback, not this version list.
UNIFIED_VERSIONS = {False: 0x0100801F, True: 0x0101801F}
OTA_SLOT_BASES = {'A': 0x08005000, 'B': 0x08012800}
OTA_SLOT_BYTES = 0xD800
LEGACY_TEST_KINDS = {'force', 'current', 'alignment', 'angle'}
TASK_FIRMWARE = {
    'hall': 'unified',
    'thrust': 'unified',
    'phase_hall': 'unified',
    'thrust_scan': 'unified',
    'elec_alignment': 'unified',
}
VARIANT_FILENAMES = {
    ('A', False): 'LinearMotorA.bin',
    ('B', False): 'LinearMotorB.bin',
    ('A', True): 'LinearMotorA_S.bin',
    ('B', True): 'LinearMotorB_S.bin',
}
DEFAULT_OTA_APP = Path(__file__).resolve().parent.parent.parent / 'x64' / 'LinearMotor_OTA.pyw'
DEFAULT_REQUEST_PATH = DEFAULT_OTA_APP.parent / 'production_bridge' / 'request.json'


def _ota_bridge():
    name = '_production_ota_bridge'
    if name not in sys.modules:
        path = DEFAULT_OTA_APP.with_name('ota_production_bridge.py')
        spec = importlib.util.spec_from_file_location(name, path)
        if spec is None or spec.loader is None:
            raise RuntimeError('OTA 生产桥接模块不可用：' + str(path))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        sys.modules[name] = module
    return sys.modules[name]


@dataclass(frozen=True)
class OtaReceiptAssessment:
    can_start: bool
    reason: str
    receipt: dict | None
    status: str = 'unidentified'


def current_firmware_images(kind, *, small, catalog=None):
    """Read the current A/B pair; fingerprints always describe the actual files."""
    catalog = catalog or FirmwareCatalog()
    kind = firmware_kind(kind)
    images = {}
    for slot in ('A', 'B'):
        image = catalog.image(kind, small=small, slot=slot)
        if not image.locally_valid:
            raise ValueError(image.error or image.manifest_note)
        images[slot] = dict(path=str(Path(image.path).resolve()), sha256=image.sha256, size=image.size)
    return images


def create_ota_request(kind, *, small, node, channel, serial, request_path=None, catalog=None):
    """Prepare both OTA slots without opening CAN or starting programming."""
    kind = firmware_kind(kind)
    images = current_firmware_images(kind, small=small, catalog=catalog)
    return _ota_bridge().create_request(kind=kind, small=small, node=node, channel=channel,
                                        serial=serial, images=images,
                                        request_path=request_path or DEFAULT_REQUEST_PATH)


def ota_request_images_match(request):
    """Check both slots, including the slot unused by the last OTA operation."""
    try:
        for slot in ('A', 'B'):
            expected = request['images'][slot]
            data = Path(expected['path']).read_bytes()
            if len(data) != expected['size'] or hashlib.sha256(data).hexdigest() != expected['sha256']:
                return False
        return True
    except (OSError, ValueError, TypeError, KeyError):
        return False


def assess_ota_receipt(request, receipt_path=None):
    """Validate this request's actual OTA receipt; caller then checks live APP."""
    try:
        bridge = _ota_bridge()
        result = bridge.assess_receipt(request, receipt_path=receipt_path)
        current = bridge.load_request(request['request_path'])
        # Do not reclassify cancelled/superseded requests or a real failed OTA.
        identity = ('request_id', 'nonce', 'issued_at', 'kind', 'small', 'serial', 'node', 'channel', 'images')
        if (request.get('kind') == 'unified' and current is not None
                and all(current.get(key) == request.get(key) for key in identity)
                and result['status'] != 'failed' and not ota_request_images_match(request)):
            return OtaReceiptAssessment(False, '统一固件目录中的 A/B 文件已更新，正在重新准备本轮烧录',
                                        None, 'files_changed')
        return OtaReceiptAssessment(**result)
    except (OSError, ValueError, TypeError, KeyError, RuntimeError) as exc:
        return OtaReceiptAssessment(False, str(exc), None)


def cancel_ota_request(request, reason='已取消'):
    return _ota_bridge().cancel_request(request, reason=reason)


def firmware_kind(kind: str) -> str:
    value = TASK_FIRMWARE.get(kind, kind)
    if value in LEGACY_TEST_KINDS:
        value = 'unified'
    if value not in FIRMWARE_DIRECTORIES:
        raise ValueError(f'未知固件类别：{kind}')
    return value


@dataclass(frozen=True)
class FirmwareImage:
    kind: str
    slot: str
    small: bool
    path: str
    size: int | None
    sha256: str | None
    manifest_status: str
    manifest_note: str
    error: str = ''

    @property
    def filename(self) -> str:
        return Path(self.path).name

    @property
    def variant(self) -> str:
        return self.slot + ('_S' if self.small else '')

    @property
    def label(self) -> str:
        size = '小电机' if self.small else '大/中电机'
        return f'{FIRMWARE_DIRECTORIES[self.kind]} · {size} · 槽位 {self.slot}'

    @property
    def locally_valid(self) -> bool:
        """File usability only; this is never evidence of the connected board."""
        return (not self.error and self.sha256 is not None and self.size is not None
                and self.size > 0 and self.manifest_status not in ('mismatch', 'invalid'))

    def as_dict(self) -> dict:
        return asdict(self)


class FirmwareCatalog:
    """Select A/B explicitly; these are firmware slots, never CAN node numbers."""
    def __init__(self, root=None):
        self.root = Path(root) if root is not None else Path(__file__).resolve().parent.parent

    def image(self, kind: str, small: bool = False, slot: str = 'A') -> FirmwareImage:
        kind = firmware_kind(kind)
        slot = str(slot).strip().upper()
        if slot not in ('A', 'B'):
            raise ValueError('烧录槽位必须明确选择 A 或 B；不能按 CAN 节点号推断')
        if not isinstance(small, bool):
            raise ValueError('small 必须是布尔值；True 对应 _S 小电机固件')
        path = self.root / FIRMWARE_DIRECTORIES[kind] / VARIANT_FILENAMES[slot, small]
        try:
            before = path.stat()
            data = path.read_bytes()
            after = path.stat()
            if (before.st_size, before.st_mtime_ns) != (after.st_size, after.st_mtime_ns) or len(data) != after.st_size:
                raise ValueError('固件文件正在复制或更新，请等待文件写入完成')
            if not data:
                raise ValueError('固件文件为空')
            if kind == 'unified':
                if not 8 <= len(data) <= OTA_SLOT_BYTES:
                    raise ValueError(f'统一固件大小须为 8..{OTA_SLOT_BYTES} 字节')
                reset = struct.unpack_from('<I', data, 4)[0]
                base = OTA_SLOT_BASES[slot]
                if not base <= reset < base+OTA_SLOT_BYTES or not reset & 1:
                    raise ValueError(f'{path.name} 的复位向量与 {slot} 分区不一致，请使用对应 A/B 编译产物')
            digest = hashlib.sha256(data).hexdigest()
        except (OSError, ValueError) as exc:
            return FirmwareImage(kind, slot, small, str(path), None, None, 'unavailable',
                                 '未能检查本地固件文件', str(exc))
        if kind == 'unified':
            # Users update the compiled files in this directory. The build
            # manifest describes a historical build and is not an update lock.
            status, note = 'current', '按当前固件文件自动计算长度及 SHA-256，无需维护构建清单；板端仍须完成 OTA 与 APP 校验'
        else:
            status, note = self._manifest(path, len(data), digest)
        return FirmwareImage(kind, slot, small, str(path), len(data), digest, status, note)

    def images(self, kind: str) -> tuple[FirmwareImage, ...]:
        return tuple(self.image(kind, small, slot)
                     for small in (False, True) for slot in ('A', 'B'))

    @staticmethod
    def _manifest(path: Path, size: int, digest: str) -> tuple[str, str]:
        manifest_path = path.parent / 'build_manifest.json'
        if not manifest_path.exists():
            return 'missing', '无本地构建清单；已计算文件 SHA-256，尚未识别板端固件'
        try:
            document = json.loads(manifest_path.read_text(encoding='utf-8-sig'))
            targets = document['targets']
            if not isinstance(targets, list):
                raise ValueError('targets 须为列表')
            matches = [item for item in targets if isinstance(item, dict)
                       and PureWindowsPath(str(item.get('binary', item.get('file', '')))).name == path.name]
            if not matches:
                return 'unlisted', '构建清单未列出该文件；尚未识别板端固件'
            if len(matches) != 1:
                raise ValueError('构建清单重复列出同名固件')
            entry = matches[0]
            if str(entry['sha256']).lower() != digest or int(entry.get('size', entry.get('bytes', -1))) != size:
                return 'mismatch', '本地文件与构建清单的 SHA-256 或长度不一致'
            if int(entry.get('errors', 0)) != 0:
                return 'invalid', '构建清单记录了编译错误'
            built = str(document.get('built_utc', '未记录'))
            return 'matched', f'本地文件与构建清单一致（{built}）；尚未识别板端固件'
        except (OSError, ValueError, TypeError, KeyError) as exc:
            return 'invalid', '无法核对本地构建清单：' + str(exc)


@dataclass(frozen=True)
class FirmwareEvidence:
    """Reserved data contract for a future board-identity/programmer adapter.

    Construction is not verification.  In particular, a caller-provided hash or
    log cannot prove which board is connected.  The future adapter must bind its
    verified result to this CAN node and connection session, and invalidate it
    after flashing, reset, node/board change or disconnect.
    """
    source: str
    kind: str
    small: bool
    slot: str
    sha256: str
    node: int
    connection_token: str
    observed_at: float
    target_uid: str = ''
    detail: str = ''


@dataclass(frozen=True)
class FirmwareAssessment:
    status: str
    reason: str
    expected: FirmwareImage

    @property
    def can_start(self) -> bool:
        # No trusted identity/programmer adapter is connected in this version.
        # Keep this explicit: matching local metadata is not an automatic gate.
        return False

    def as_dict(self) -> dict:
        result = asdict(self)
        result['can_start'] = self.can_start
        return result


def assess_firmware(expected: FirmwareImage, evidence: FirmwareEvidence | None = None,
                    *, node: int | None = None,
                    connection_token: str | None = None) -> FirmwareAssessment:
    """Describe the unresolved gate without accepting self-asserted evidence."""
    if not expected.locally_valid:
        return FirmwareAssessment('unavailable',
                                  expected.error or expected.manifest_note, expected)
    if evidence is not None:
        mismatches = []
        if evidence.kind != expected.kind:
            mismatches.append('固件类别')
        if evidence.small != expected.small:
            mismatches.append('电机规格')
        if evidence.slot != expected.slot:
            mismatches.append('烧录槽位')
        if evidence.sha256.lower() != expected.sha256:
            mismatches.append('文件 SHA-256')
        if node is not None and evidence.node != node:
            mismatches.append('CAN 节点')
        if connection_token is not None and evidence.connection_token != connection_token:
            mismatches.append('连接会话')
        if mismatches:
            return FirmwareAssessment('mismatch',
                                      '待验证信息与当前选择不符：' + '、'.join(mismatches), expected)
    return FirmwareAssessment(
        'unidentified',
        '尚未接入当前电机的固件身份或烧录器校验来源；CAN 通信、PWC1、霍尔 Flash 回读'
        '及本地文件 SHA-256 均不能单独证明所需固件已烧录成功', expected)


def capability_report(*, telemetry: Mapping[str, Any] | None = None,
                      hall_params=None, pwm_snapshot=None) -> dict:
    """Summarize already-read capabilities, never infer firmware identity.

    telemetry is the packet from decode_telemetry(); hall_params is the
    (values, source) response from CanLink.read_hall_parameters(); pwm_snapshot
    is the decoded PwmSample from CanLink.latest_pwm_snapshot().  Freshness and
    connection ownership remain the responsibility of the read-only caller.
    """
    packet = telemetry or {}
    result = dict(telemetry_format=packet.get('telemetry_format'),
                  hall_flash_readable=False, hall_uses_flash=False,
                  pwm_readback=False, firmware_identity='unidentified',
                  can_identify_firmware=False)
    if hall_params is not None:
        try:
            values, source = hall_params
            values = tuple(float(v) for v in values)
            valid = (len(values) == 4 and all(math.isfinite(v) for v in values)
                     and all(0 <= v <= 4095 for v in values[:2])
                     and all(1 <= v <= 4095 for v in values[2:]) and source in (0, 1))
            result['hall_flash_readable'] = valid
            result['hall_uses_flash'] = valid and source == 1
        except (TypeError, ValueError, OverflowError):
            pass
    if pwm_snapshot is not None:
        def field(name, default=None):
            return (pwm_snapshot.get(name, default) if isinstance(pwm_snapshot, Mapping)
                    else getattr(pwm_snapshot, name, default))
        result['pwm_readback'] = (field('period') == 4199
                                  and field('sample_seq') is not None
                                  and field('command_seq') is not None)
    return result
