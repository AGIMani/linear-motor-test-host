"""File bridge for one explicitly requested OTA operation.

No hardware imports or actions. A receipt is published only after the OTA caller
has received Boot OK, checked the running APP and successfully released CAN.
"""
from __future__ import annotations

from contextlib import contextmanager
import hashlib
import json
import math
import os
from pathlib import Path
import time
import uuid
import zlib

DEFAULT_REQUEST_PATH = Path(__file__).resolve().parent / 'production_bridge' / 'request.json'
SCHEMA = 1
KINDS = ('force', 'current', 'alignment', 'unified', 'original')


def atomic_json(path, document):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + '.' + uuid.uuid4().hex + '.tmp')
    try:
        with temporary.open('w', encoding='utf-8') as stream:
            json.dump(document, stream, ensure_ascii=False, indent=2, allow_nan=False)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if temporary.exists():
            temporary.unlink()


@contextmanager
def bridge_lock(request_path):
    path = Path(request_path).with_suffix('.lock')
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('a+b') as stream:
        if path.stat().st_size == 0:
            stream.write(b'0')
            stream.flush()
        stream.seek(0)
        if os.name == 'nt':
            import msvcrt
            msvcrt.locking(stream.fileno(), msvcrt.LK_LOCK, 1)
        else:
            import fcntl
            fcntl.flock(stream.fileno(), fcntl.LOCK_EX)
        try:
            yield
        finally:
            stream.seek(0)
            if os.name == 'nt':
                msvcrt.locking(stream.fileno(), msvcrt.LK_UNLCK, 1)
            else:
                fcntl.flock(stream.fileno(), fcntl.LOCK_UN)


def read_json(path):
    result = json.loads(Path(path).read_text(encoding='utf-8-sig'))
    if not isinstance(result, dict):
        raise ValueError('桥接文件必须是 JSON 对象')
    return result


def validate_request(request, request_path=None, *, now=None):
    now = time.time() if now is None else now
    if request.get('schema') != SCHEMA or request.get('status') not in ('pending', 'programming'):
        raise ValueError('生产烧录请求无效或已取消')
    nonce = request.get('request_id')
    if not isinstance(nonce, str) or len(nonce) < 16 or request.get('nonce') != nonce:
        raise ValueError('生产烧录请求缺少有效的本轮编号')
    if request.get('kind') not in KINDS or not isinstance(request.get('small'), bool):
        raise ValueError('生产烧录请求的固件类别或电机规格无效')
    node = request.get('node')
    if not isinstance(node, int) or isinstance(node, bool) or not 1 <= node <= 127:
        raise ValueError('生产烧录必须使用具体节点 1..127')
    if not isinstance(request.get('channel'), str) or not request['channel'].strip():
        raise ValueError('生产烧录请求缺少 CAN 通道')
    issued, expires = request.get('issued_at'), request.get('expires_at')
    if (not isinstance(issued, (int, float)) or not isinstance(expires, (int, float))
            or not math.isfinite(issued) or not math.isfinite(expires)
            or issued > now + 5 or expires <= now or expires <= issued):
        raise ValueError('生产烧录请求已过期或时间无效，请在上位机重新准备')
    if not isinstance(request.get('serial'), str) or not request['serial'].strip():
        raise ValueError('生产烧录请求缺少工件号')
    path = Path(request['request_path']).resolve()
    if request_path is not None and path != Path(request_path).resolve():
        raise ValueError('生产烧录请求路径不匹配')
    receipt_path = Path(request['receipt_path']).resolve()
    if receipt_path.parent != path.parent or receipt_path == path:
        raise ValueError('成功凭据必须位于当前请求目录中，并使用独立文件')
    for slot in ('A', 'B'):
        image = request['images'][slot]
        digest = image['sha256']
        if (not isinstance(digest, str) or len(digest) != 64
                or any(c not in '0123456789abcdef' for c in digest)
                or not isinstance(image['size'], int) or not 0 < image['size'] <= 0xD800
                or not Path(image['path']).is_absolute()):
            raise ValueError('生产烧录请求中的固件文件信息无效')
    return request


def load_request(request_path=DEFAULT_REQUEST_PATH):
    path = Path(request_path)
    if not path.is_file():
        return None
    request = read_json(path)
    if request.get('status') == 'cancelled':
        return None
    expires = request.get('expires_at')
    if isinstance(expires, (int, float)) and math.isfinite(expires) and expires <= time.time():
        return None
    return validate_request(request, path)


def create_request(*, kind, small, node, channel, serial, images,
                   request_path=DEFAULT_REQUEST_PATH, lifetime_s=8 * 3600):
    path = Path(request_path).resolve()
    now = time.time()
    nonce = uuid.uuid4().hex
    request = dict(schema=SCHEMA, status='pending', request_id=nonce, nonce=nonce,
                   issued_at=now, expires_at=now + lifetime_s,
                   request_path=str(path), receipt_path=str(path.with_name('receipt.json')),
                   kind=kind, small=small, node=node, channel=str(channel), serial=str(serial),
                   images=images)
    validate_request(request, path)
    with bridge_lock(path):
        atomic_json(path, request)
        atomic_json(request['receipt_path'], dict(schema=SCHEMA, status='pending',
                    request_id=nonce, reason='等待人工通过 OTA 工具烧录并校验'))
    return request


def cancel_request(request, reason='已取消'):
    path = Path(request['request_path'])
    with bridge_lock(path):
        if not path.exists():
            return False
        current = read_json(path)
        if current.get('request_id') != request.get('request_id'):
            return False
        current.update(status='cancelled', cancelled_at=time.time(), reason=str(reason))
        atomic_json(path, current)
        atomic_json(current['receipt_path'], dict(schema=SCHEMA, status='cancelled',
                    request_id=current['request_id'], reason=str(reason)))
        return True


def begin_attempt(request_path, *, node, channel, path_a, path_b, expected_request_id=None):
    """Capture and invalidate this request before any Boot/programming command."""
    path = Path(request_path)
    with bridge_lock(path):
        request = load_request(path)
        if request is None:
            return None
        if expected_request_id is not None and request['request_id'] != expected_request_id:
            raise ValueError('生产请求已被替换，请重新打开烧录工具')
        if node != request['node'] or str(channel) != request['channel']:
            raise ValueError('OTA 节点或通道与当前生产请求不一致，请重新打开工具或核对设置')
        for slot, selected in (('A', path_a), ('B', path_b)):
            expected = request['images'][slot]
            if Path(selected).resolve() != Path(expected['path']).resolve():
                raise ValueError(f'Slot {slot} 文件与当前生产请求不一致，请使用该实验指定固件')
            data = Path(selected).read_bytes()
            if len(data) != expected['size'] or hashlib.sha256(data).hexdigest() != expected['sha256']:
                raise ValueError(f'Slot {slot} 固件在准备后发生变化，请重新准备烧录')
        request.update(status='programming', attempt_id=uuid.uuid4().hex,
                       attempt_started_at=time.time())
        atomic_json(path, request)
        atomic_json(request['receipt_path'], dict(schema=SCHEMA, status='programming',
                    request_id=request['request_id'], attempt_id=request['attempt_id'],
                    reason='正在人工烧录，旧成功凭据已失效'))
        return request


def attempt_is_current(request):
    try:
        current = load_request(request['request_path'])
        return (current is not None and current['request_id'] == request['request_id']
                and current.get('attempt_id') == request.get('attempt_id')
                and current.get('status') == 'programming')
    except (OSError, ValueError, TypeError, KeyError):
        return False


def verify_selected_image(request, *, slot, path, image):
    """Check the exact in-memory bytes which run_ota will transmit."""
    expected = request['images'][slot]
    digest = hashlib.sha256(image).hexdigest()
    if (Path(path).resolve() != Path(expected['path']).resolve()
            or len(image) != expected['size'] or digest != expected['sha256']):
        raise ValueError('实际烧录文件与本轮生产请求不一致，未发送镜像')
    return dict(image_path=str(Path(path).resolve()), sha256=digest, size=len(image),
                crc32=zlib.crc32(image) & 0xFFFFFFFF)


def checked_app(app, *, node, target_slot):
    if (not isinstance(app, dict) or type(app.get('node_id')) is not int or app.get('node_id') != node
            or app.get('in_bootloader') is not False
            or type(app.get('active_slot')) is not int
            or app.get('active_slot') != {'A': 0, 'B': 1}[target_slot]
            or type(app.get('version')) is not int or not 0 <= app['version'] <= 0xFFFFFFFF):
        raise ValueError('未确认同一节点已运行刚写入槽位的 APP；生产检查点不通过')
    return app


def publish_receipt(request, *, metadata, target_slot, app, boot_ok, can_released):
    """Called exclusively after run_ota OK/APP confirmation and bus.shutdown()."""
    if boot_ok is not True or can_released is not True:
        raise ValueError('尚未确认 Boot OK 或 CAN 释放，禁止发布成功凭据')
    checked_app(app, node=request['node'], target_slot=target_slot)
    expected = request['images'][target_slot]
    if (metadata['sha256'] != expected['sha256'] or metadata['size'] != expected['size']
            or Path(metadata['image_path']).resolve() != Path(expected['path']).resolve()):
        raise ValueError('烧录字节证据与生产请求不匹配')
    path = Path(request['request_path'])
    with bridge_lock(path):
        current = load_request(path)
        if (current is None or current['request_id'] != request['request_id']
                or current.get('attempt_id') != request.get('attempt_id')):
            raise ValueError('生产请求已取消或被新请求替换，本次烧录不再放行生产流程')
        receipt = dict(schema=SCHEMA, status='verified', request_id=request['request_id'],
                       nonce=request['nonce'], attempt_id=request['attempt_id'],
                       issued_at=request['issued_at'], completed_at=time.time(),
                       serial=request['serial'], kind=request['kind'], small=request['small'],
                       node=request['node'], channel=request['channel'], target_slot=target_slot,
                       boot_ok=True, can_released=True, app=dict(app), **metadata)
        atomic_json(request['receipt_path'], receipt)
        return receipt


def fail_attempt(request, reason):
    if request is None:
        return
    try:
        path = Path(request['request_path'])
        with bridge_lock(path):
            current = read_json(path)
            if (current.get('status') == 'programming'
                    and current.get('request_id') == request.get('request_id')
                    and current.get('attempt_id') == request.get('attempt_id')):
                atomic_json(current['receipt_path'], dict(schema=SCHEMA, status='failed',
                            request_id=request['request_id'], attempt_id=request['attempt_id'],
                            reason=str(reason)))
    except (OSError, ValueError, TypeError, KeyError):
        pass  # A missing/replaced/malformed request already prevents acceptance.


def assess_receipt(request, receipt_path=None):
    """Returns a dictionary; no caller-supplied verified boolean can release it."""
    try:
        path = Path(request['request_path'])
        with bridge_lock(path):
            current = load_request(path)
            if current is None or current['request_id'] != request['request_id']:
                raise ValueError('本轮烧录请求已取消或被替换')
            for field in ('nonce', 'issued_at', 'kind', 'small', 'serial', 'node', 'channel', 'images'):
                if current[field] != request[field]:
                    raise ValueError('当前烧录请求内容已改变：' + field)
            target_path = Path(receipt_path or request['receipt_path']).resolve()
            if target_path != Path(current['receipt_path']).resolve():
                raise ValueError('烧录凭据路径与本轮请求不一致')
            receipt = read_json(target_path)
            if receipt.get('status') != 'verified':
                return dict(can_start=False, status=receipt.get('status', 'unidentified'),
                            reason=str(receipt.get('reason', '尚未收到 OTA 校验成功凭据')), receipt=receipt)
            if receipt.get('schema') != SCHEMA:
                raise ValueError('烧录凭据版本无效')
            if type(receipt.get('small')) is not bool:
                raise ValueError('烧录凭据电机规格无效')
            for field in ('request_id', 'nonce', 'issued_at', 'kind', 'small', 'serial', 'node', 'channel', 'attempt_id'):
                if receipt.get(field) != current.get(field):
                    raise ValueError('烧录凭据与本轮请求不匹配：' + field)
            slot = receipt['target_slot']
            if slot not in ('A', 'B'):
                raise ValueError('烧录凭据槽位无效')
            checked_app(receipt.get('app'), node=current['node'], target_slot=slot)
            if receipt.get('boot_ok') is not True or receipt.get('can_released') is not True:
                raise ValueError('烧录凭据缺少 Boot OK 或 CAN 已释放证明')
            completed = receipt['completed_at']
            if (not isinstance(completed, (int, float)) or not math.isfinite(completed)
                    or completed < current['attempt_started_at'] or completed > time.time() + 5
                    or completed >= current['expires_at']):
                raise ValueError('烧录凭据时间不属于本轮请求')
            expected = current['images'][slot]
            data = Path(expected['path']).read_bytes()
            if (receipt.get('sha256') != expected['sha256']
                    or receipt.get('size') != expected['size']
                    or Path(receipt['image_path']).resolve() != Path(expected['path']).resolve()
                    or hashlib.sha256(data).hexdigest() != expected['sha256']
                    or len(data) != expected['size']
                    or receipt.get('crc32') != zlib.crc32(data) & 0xFFFFFFFF):
                raise ValueError('烧录文件、SHA-256 或 CRC32 与本轮指定固件不一致')
            return dict(can_start=True, status='verified', reason='OTA CRC 成功、目标 APP 槽位已确认、CAN 已释放',
                        receipt=receipt)
    except (OSError, ValueError, TypeError, KeyError, OverflowError) as exc:
        return dict(can_start=False, status='unidentified', reason=str(exc), receipt=None)
