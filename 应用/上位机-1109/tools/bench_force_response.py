"""Read and record the SBT9040's current filter and rate on the force COM owner."""
from concurrent.futures import Future, TimeoutError
from contextlib import contextmanager
import math
import threading
import time

from bench_rs485 import ProtocolError, read_payload, read_request


FILTER_REGISTER = 0xF01F
RATE_REGISTER = 0xF03C
FILTER_DEPTHS = range(1, 51)
KNOWN_RATES = (10, 20, 40, 80, 160, 320, 640, 1280)


def _endpoint(service):
    matches = [e for e in service.endpoints if e.role == 'force']
    if len(matches) != 1:
        raise RuntimeError('动态测力响应检查需要唯一的测力设备')
    return matches[0]


class _StepperFeedbackPending(RuntimeError):
    """The stationary drive's polling thread has not published a usable sample yet."""

def _idle(service):
    samples, errors = service.snapshot()
    motor = samples.get('stepper')
    requirement = '测力响应设置仅允许在步进已确认停稳、采集已结束且台架连接正常时进行'
    if not service.running or service.stop.is_set():
        raise RuntimeError(requirement + '：台架已断开')
    if service.motion_active or not service.motion_inhibit.is_set() or service.stop_unconfirmed:
        raise RuntimeError(requirement + '：步进仍允许运动或关停尚未确认')
    if getattr(service, '_position_trigger', None) is not None:
        raise RuntimeError(requirement + '：位置触发采集尚未结束')
    if motor is not None and motor.alarm:
        raise RuntimeError(f'{requirement}：步进报警 {motor.alarm}')
    if 'stepper' in errors or motor is None:
        raise _StepperFeedbackPending(requirement + '：' + str(errors.get('stepper', '尚无步进反馈')))
    age = time.monotonic() - motor.t
    if not 0 <= age <= 1.:
        raise _StepperFeedbackPending(f'{requirement}：步进反馈年龄 {age:.3f} s')
    if motor.state != 2 or not math.isfinite(motor.speed_rps) or abs(motor.speed_rps) > .01:
        raise RuntimeError(f'{requirement}：步进状态 {motor.state}，转速 {motor.speed_rps:g} r/s')


def _owner_call(service, operation, check, timeout):
    """Cancel queued work, or drain an in-flight bounded query before exit."""
    if check is not None:
        check()
    _idle(service)
    endpoint = _endpoint(service)
    deadline = time.monotonic()+timeout
    abandoned = threading.Event()
    future = Future()
    future.read_only_diagnostic = True  # This task never commands motor motion.

    def guard():
        if abandoned.is_set() or time.monotonic() >= deadline:
            raise TimeoutError('测力响应设置任务已取消或超时，未继续发送请求')
        if check is not None:
            check()
        _idle(service)

    def execute(port):
        guard()
        return operation(port, endpoint, guard)

    service.port_jobs[endpoint.port.strip().upper()].put(
        (20, next(service.job_seq), future, execute))
    try:
        while True:
            if check is not None:
                check()
            remaining = deadline-time.monotonic()
            if remaining <= 0:
                raise TimeoutError('测力响应设置等待超时')
            try:
                return future.result(min(.025, remaining))
            except TimeoutError:
                if future.done():
                    raise
    except BaseException:
        abandoned.set()
        if not future.cancel():
            # No late query can survive this call and contend with a new run.
            try:
                future.result()
            except BaseException:
                pass
        raise


def _read_u16(service, port, endpoint, guard, register, phase, report):
    guard()
    item = dict(phase=phase, role='force', operation='read', register=register,
                count=1, request_host_s=time.time(), request_mono_s=time.monotonic(),
                request_hex=read_request(endpoint.address, register, 1).hex(), response_hex='')
    report['transactions'].append(item)
    try:
        request, frame = service._read(port, endpoint, register, 1)
        value = int.from_bytes(read_payload(frame, endpoint.address, 1), 'big')
        item.update(request_hex=request.hex(), response_hex=frame.hex(), value=value, status='ok')
        return value
    except BaseException as exc:
        item.update(status='error', error=str(exc))
        with service.lock:
            failure = next((row for row in reversed(service.io_errors)
                            if row['request_hex'] == item['request_hex']
                            and row['mono_s'] >= item['request_mono_s']), None)
            if failure is not None:
                item['response_hex'] = failure.get('received_hex', '')
        raise
    finally:
        item.update(receive_host_s=time.time(), receive_mono_s=time.monotonic())


def _new_report(service):
    endpoint = _endpoint(service)
    return dict(version=1, mode='unknown', filter_before=None, filter_active=None,
                rate_raw=None, status='checking', read_only=True, automatically_configured=False,
                port=endpoint.port, address=endpoint.address,
                baud=endpoint.baud, transactions=[], started_host_s=time.time(),
                timing_note='主机请求与应答时刻；没有设备采样时间戳，不推算内部滤波延时')


def _inspect(service, check, report, timeout, phase='before'):
    def operation(port, endpoint, guard):
        depth = _read_u16(service, port, endpoint, guard, FILTER_REGISTER, phase, report)
        if depth not in FILTER_DEPTHS:
            raise ProtocolError(f'测力滤波深度 {depth} 超出已知范围 1～50')
        report['filter_'+phase] = depth
        if phase == 'before':
            report['mode'] = 'unfiltered' if depth == 1 else 'filtered'
        rate = _read_u16(service, port, endpoint, guard, RATE_REGISTER, phase, report)
        if rate not in KNOWN_RATES:
            raise ProtocolError(f'测力内部采样档位 {rate} 未知，不能确认动态响应设置')
        report['rate_raw' if phase == 'before' else 'rate_after_raw'] = rate
        return depth
    if phase != 'after':
        return _owner_call(service, operation, check, timeout)
    # The motion worker has already confirmed standstill. Its next periodic
    # stepper read can transiently fail while the force port is being acquired.
    # Wait outside the COM owner so a shared port can publish a fresh sample.
    deadline = time.monotonic() + timeout
    while True:
        try:
            return _owner_call(service, operation, check, deadline - time.monotonic())
        except _StepperFeedbackPending as exc:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise RuntimeError(f'测后等待有效步进停稳反馈超时：{exc}') from exc
            service.stop.wait(min(.025, remaining))


def assess_force_response(service, check, *, timeout=2.):
    """Read a filter/rate snapshot without changing any device setting."""
    report = _new_report(service)
    before = _inspect(service, check, report, timeout)
    report.update(status='verified' if before == 1 else 'filtered', filter_active=before)
    return report


@contextmanager
def capture_force_response(service, check, log, record, *, timeout=2.):
    """Capture with the current filter depth and verify the same settings at exit.

    The exit read intentionally ignores the capture's cancellation check; it
    still requires connected, confirmed standstill.  Exit-read failures never
    replace an exception already raised by the capture.
    """
    report = _new_report(service)
    def verify_after():
        after = _inspect(service, None, report, timeout, phase='after')
        if after != report['filter_active'] or report['rate_after_raw'] != report['rate_raw']:
            raise RuntimeError('测量前后测力滤波或内部采样档位改变，本次动态力结果不能作为已验证结果')
        report['postcheck_status'] = 'verified'

    try:
        record(report)
        before = _inspect(service, check, report, timeout)
        report.update(filter_active=before, status='active')
        record(report)
        log(f"按当前测力滤波深度 {before}、内部采样档位 {report['rate_raw']} 采集")
        try:
            yield report
        except BaseException:
            try:
                verify_after()
            except BaseException as post_error:
                report.update(postcheck_status='failed', postcheck_error=str(post_error))
            raise
        else:
            try:
                verify_after()
            except BaseException as post_error:
                report.update(postcheck_status='failed', postcheck_error=str(post_error))
                raise
            report['status'] = 'completed'
    except BaseException as exc:
        report.update(status='failed', error=str(exc), finished_host_s=time.time())
        try:
            record(report)
        except BaseException as record_error:
            if hasattr(exc, 'add_note'):
                exc.add_note('测力响应检查记录保存失败：'+str(record_error))
        raise
    else:
        report['finished_host_s'] = time.time()
        record(report)
