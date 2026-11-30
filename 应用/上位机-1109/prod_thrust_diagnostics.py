"""Control-parameter parser and optional IQW1 diagnostic helper.

Production test 2 now uses legacy latched Iq and does not create this helper.
"""
from dataclasses import asdict
import json
import math
from pathlib import Path
import struct
import time

from bench_phase_pwm import PwmReceiver, command_payload

THRUST_STATUS_TIMEOUT_S = 5.0


FAULT_NAMES = ((1, '过流保护'), (2, '过温保护'), (4, '指令续期超时'),
               (8, '驱动故障/关闭'), (16, '非法或超限给定'),
               (32, 'CAN bus-off 持续未恢复'), (64, 'ADC 采样过期'))


class ThrustDiagnosticError(RuntimeError):
    retryable = False


def fault_description(flags):
    return '、'.join(name for bit, name in FAULT_NAMES if flags & bit) or '未知故障'


def parse_control_parameters(reply, node):
    if len(reply) != 48 or reply[:4] != bytes((node, 2, 0, 0)):
        raise ValueError('控制参数应答节点、操作、组号或长度错误')
    if reply[4]:
        raise ValueError(f'板端读取控制参数失败，状态 {reply[4]}')
    if reply[5] != 5 or reply[6] not in (0, 1) or reply[7] != 2:
        raise ValueError('控制参数数量、来源或格式无效')
    limit, off_temp, recover_temp, off_ms, recover_ms = struct.unpack_from('<3f2I', reply, 8)
    if not all(math.isfinite(v) for v in (limit, off_temp, recover_temp)) or limit <= 0 or recover_temp >= off_temp:
        raise ValueError('板端电流上限或温度参数无效')
    return dict(node_id=node, current_limit_A=limit, source='Flash' if reply[6] else '固件默认',
                power_off_temp_C=off_temp, recover_temp_C=recover_temp,
                power_off_confirm_ms=off_ms, recover_confirm_ms=recover_ms, raw_hex=reply.hex())


class ThrustDiagnostics:
    """Poll PWC1 at 10 Hz; retain evidence even when OFF acknowledges a trip.

    No background heartbeat and no output command is issued here. A query uses
    command 2 only. Fault history is compared with the baseline of this level,
    so a previously acknowledged incident cannot be mistaken for a new trip.
    """
    def __init__(self, can, folder, cancel):
        self.can, self.folder, self.cancel = can, Path(folder), cancel
        self.client, self.node = can.client, can.motor_id
        self.receiver = PwmReceiver()
        self.handle = None
        self.attached = False
        self.parameters = None
        self.last = None
        self.last_seen_t = -1.
        self.next_query = 0.
        self.sequence = 0
        self.pending = {}
        self.armed = False
        self.level_A = 0.
        self.level_started = 0.
        self.baseline_fault_sequence = None
        self.adc_sequence = None
        self.adc_advanced_at = 0.
        self.failure = None

    def record(self, kind, **fields):
        if self.handle is not None:
            self.handle.write(json.dumps(dict(kind=kind, host_s=time.time(), mono_s=time.monotonic(),
                                             **fields), ensure_ascii=False, allow_nan=False)+'\n')
            self.handle.flush()

    def fail(self, message):
        if self.failure is None:
            self.failure = ThrustDiagnosticError(message)
            tlm = self.can.latest_sample()
            self.record('fault', message=message, expected_A=self.level_A,
                        last_tlm_raw_hex=tlm.raw_hex if tlm else None,
                        last_tlm_host_s=tlm.host_s if tlm else None)
        raise self.failure

    def start(self, levels):
        self.handle = (self.folder/'诊断记录.jsonl').open('w', encoding='utf-8')
        self.can.attach_pwm_receiver(self.receiver)
        self.attached = True
        self.record('start', node=self.node, channel=str(self.can.channel))
        self.parameters = self.can.read_control_parameters(cancel=self.cancel)
        self.record('control_parameters', **self.parameters)
        limit = self.parameters['current_limit_A']
        excessive = [float(v) for v in levels if not math.isfinite(v) or abs(v) > limit+1e-6]
        if excessive:
            self.fail(f'推力档位 {excessive} A 超过板端电流上限 {limit:g} A'
                      f'（{self.parameters["source"]}）；尚未励磁，请核对档位和板端参数')
        self.wait_passive()

    def collect(self):
        for sample in self.receiver.history():
            if sample.t <= self.last_seen_t:
                continue
            self.last_seen_t = sample.t
            self.last = sample
            if sample.sample_seq != self.adc_sequence:
                self.adc_sequence, self.adc_advanced_at = sample.sample_seq, sample.t
            self.record('pwc1', query_sent_mono_s=self.pending.get(sample.command_seq),
                        sample=asdict(sample), expected_A=self.level_A, armed=self.armed)
            if self.armed:
                flags = sample.fault_flags
                if sample.fault_history_present and sample.fault_sequence != self.baseline_fault_sequence:
                    flags |= sample.last_fault_flags
                    if not flags and self.failure is None:
                        self.failure = ThrustDiagnosticError('推力测量期间板端故障序号复位，可能发生重启；本档无效')
                if flags and self.failure is None:
                    self.failure = ThrustDiagnosticError(
                        f'{self.level_A:g} A 档：板端故障 0x{flags:02X}（{fault_description(flags)}）；'
                        '本档无效，已暂停自动续测，请检查后手动继续')
                if self.failure is not None:
                    self.record('fault_evidence', message=str(self.failure), sample=asdict(sample))

    def poll(self):
        if self.can.client is not self.client or self.can.motor_id != self.node:
            self.fail('推力诊断期间 CAN 连接或节点改变')
        self.collect()
        now = time.monotonic()
        if now >= self.next_query and not self.cancel.is_set():
            self.sequence = self.sequence % 65535 + 1
            self.pending[self.sequence] = now
            if len(self.pending) > 64:
                del self.pending[next(iter(self.pending))]
            self.client._send(0x206, command_payload(self.node, 2, sequence=self.sequence))
            self.next_query = now+.1
            self.record('pwc1_query', sequence=self.sequence)
        self.collect()

    def wait_passive(self):
        requested = time.monotonic()
        self.next_query = 0.
        while time.monotonic()-requested < 1.:
            if self.cancel.is_set():
                raise RuntimeError('推力诊断准备已取消，未发送励磁指令')
            self.can.check()
            self.poll()
            sample = self.last
            if sample is not None and self.pending.get(sample.command_seq, -1.) >= requested:
                if not sample.fault_history_present:
                    self.fail('固件未提供停止后保留的故障信息，请使用配套统一测试版 128.5')
                if sample.fault_flags:
                    self.fail(f'准备推力测试时板端仍有故障 0x{sample.fault_flags:02X}'
                              f'（{fault_description(sample.fault_flags)}）')
                if sample.active or sample.current_loop or sample.position_loop or sample.off_mask != 3 or any(sample.ccr):
                    self.fail('准备推力测试时板端尚未确认无励磁状态')
                return sample
            time.sleep(.01)
        self.fail('未收到本次请求的新鲜 PWC1 状态，未发送励磁指令')

    def arm(self, current_A):
        sample = self.wait_passive()
        self.level_A = float(current_A)
        self.baseline_fault_sequence = sample.fault_sequence
        self.level_started = time.monotonic()
        self.armed = True
        self.record('level_start', expected_A=self.level_A,
                    baseline_fault_sequence=self.baseline_fault_sequence)

    def check(self, active):
        self.poll()
        if self.failure is not None:
            raise self.failure
        if not active or not self.armed:
            return
        now = time.monotonic()
        sample = self.last
        if sample is None or not 0 <= now-sample.t < THRUST_STATUS_TIMEOUT_S:
            self.fail(f'{self.level_A:g} A 档：PWC1 状态超过 {THRUST_STATUS_TIMEOUT_S:g} s 未更新，无法确认输出状态')
        if now-self.adc_advanced_at >= THRUST_STATUS_TIMEOUT_S:
            self.fail(f'{self.level_A:g} A 档：PWC1 的 ADC 样本序号超过 {THRUST_STATUS_TIMEOUT_S:g} s 未更新')
        # Allow command delivery/startup; a query queued before ON is not proof
        # of failure. Current and position loops have different intended states.
        if (now-self.level_started >= .3
                and self.pending.get(sample.command_seq, -1.) >= self.level_started+.1
                and (sample.active or sample.position_loop or not sample.current_loop or sample.off_mask)):
            self.fail(f'{self.level_A:g} A 档：板端未保持 Iq 模式'
                      f'（电流环={sample.current_loop}，位置环={sample.position_loop}，'
                      f'驱动关闭掩码={sample.off_mask}），本档无效')

    def after_off(self, *, verified=True, evidence=None):
        """Called after OFF/verification; never delay an emergency OFF to query."""
        was_armed = self.armed
        self.collect()
        # An unsuccessful confirmation is not the end of this level. A delayed
        # watchdog report must still invalidate it when communication recovers.
        if verified:
            self.armed = False
        self.record('output_off' if verified else 'output_off_unconfirmed',
                    expected_A=self.level_A, verified=verified, evidence=evidence,
                    failure=str(self.failure) if self.failure else None)
        if was_armed and self.failure is not None:
            raise self.failure

    def close(self):
        try:
            self.collect()
            summary = dict(control_parameters=self.parameters,
                           error=str(self.failure) if self.failure else '',
                           last_snapshot=asdict(self.last) if self.last else None,
                           history_note='历史故障保留至板端重启；仅本档基线之后的新故障使当前档位无效')
            (self.folder/'诊断汇总.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
        finally:
            if self.attached:
                self.can.detach_pwm_receiver(self.receiver)
                self.attached = False
            if self.handle is not None:
                self.handle.close()
                self.handle = None
