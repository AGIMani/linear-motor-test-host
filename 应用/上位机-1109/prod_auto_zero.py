"""Prepare unified test firmware, then perform one operator-requested automatic zero."""
import copy
import math
import time
from tkinter import messagebox

AUTO_ZERO_PREPARATION_TIMEOUT_S = 180.


class AutoZeroPreparation:
    def _auto_zero_preparing(self):
        return getattr(self, 'auto_zero_preparation', None) is not None

    def _firmware_operation_active(self):
        return self._auto_zero_preparing() or self.sequence.active

    def _firmware_operation_authorized(self):
        # The zero button authorizes only this firmware preparation and zero
        # operation, never the experiment workflow's power checkbox.
        return self._auto_zero_preparing() or self.sequence_power.get()

    def _auto_zero_origin(self):
        owner = self.positioning if self.simulate else self.bench
        return (owner.reference_mm, owner.axis_sign,
                id(self.positioning) if self.simulate else id(self.bench.service),
                None if self.simulate else self.auto_zero_reference_mm)

    def _prepare_auto_zero_firmware(self, recipe):
        if self._auto_zero_preparing():return
        if self.fault_latched:raise ValueError(self._stop_status_message())
        if self.sequence.active and not (self.sequence.current == 'hall'
                and self.sequence.phase in ('waiting', 'retry')):
            raise ValueError('请先停止当前实验流程，再自动设置零点')
        if self.sequence_ota_process is not None:
            raise ValueError('上一次烧录尚未结束，请等待 CAN 通道释放')
        channel = self.channel.get().strip()
        if not channel:raise ValueError('请填写 CAN 通道')
        origin = self._auto_zero_origin()
        if (origin[0] is not None and not math.isfinite(origin[0])) or origin[1] not in (-1, 1):
            raise ValueError('当前磁栅坐标无效，请检查台架连接')
        expected = dict(kind='unified', node=recipe['motor_id'], small=recipe['profile']=='small',
                        serial=recipe['serial'], channel=channel)
        request = self.sequence_ota_request
        reusable = None
        replace_request = bool(request and any(request.get(key) != value for key, value in expected.items()))
        if request and not replace_request and not self.simulate:
            from prod_firmware import assess_ota_receipt
            assessment = assess_ota_receipt(request)
            if assessment.can_start:
                reusable = request['request_id']
            elif assessment.status != 'pending' or self.sequence_ota_attempt_id == request['request_id']:
                replace_request = True
        if replace_request:
            self._sequence_revoke_ota()
        else:
            self._sequence_invalidate_firmware_check()
        self.auto_zero_preparation = dict(recipe=copy.deepcopy(recipe), channel=channel,
            simulated=self.simulate, origin=origin, reusable_request_id=reusable,
            deadline=time.monotonic()+AUTO_ZERO_PREPARATION_TIMEOUT_S)
        self.move_status.set('自动设零准备：正在确认统一测试固件，必要时自动烧录并校验…')
        self.notify(self.move_status.get())
        self.lock(False)
        self._sequence_render()
        self._auto_zero_preparation_tick()

    def _auto_zero_replace_stale_firmware(self, request, actual):
        """A previously verified test image may have been replaced externally."""
        pending = self.auto_zero_preparation
        if (pending is None or pending['reusable_request_id'] != request['request_id']
                or actual['node_id'] != request['node'] or actual['in_bootloader']):
            return False
        pending['reusable_request_id'] = None
        self._sequence_revoke_ota(preserve_auto_zero=True)
        self.log('自动设零：板端 APP 已与原统一测试固件凭据不同，将自动重新烧录统一测试固件。')
        return True

    def _cancel_auto_zero_preparation(self, reason):
        if not self._auto_zero_preparing():return
        self.auto_zero_preparation = None
        self.move_status.set('自动设零准备已停止：'+str(reason))
        self.lock(self.busy)

    def _fail_auto_zero_preparation(self, error):
        message = '自动设零未启动：'+str(error)
        self._sequence_cancel(message)
        self._sequence_revoke_ota()
        self.move_status.set(message)
        self.notify(message)
        if not self.closing and not self.destroyed:
            messagebox.showerror('自动设零准备失败', message, parent=self)

    def _auto_zero_preparation_tick(self):
        pending = self.auto_zero_preparation
        if pending is None or self.closing or self.destroyed:return
        try:
            if (pending['recipe'] != self.recipe() or pending['channel'] != self.channel.get().strip()
                    or pending['simulated'] != self.simulate or pending['origin'] != self._auto_zero_origin()
                    or not self.workpiece_ready.get() or not self.bench_connected()):
                raise ValueError('工件参数、台架连接或工件零点已改变，请核对后重新点击自动设零')
            if self.fault_latched:raise ValueError(self._stop_status_message())
            if time.monotonic() >= pending['deadline']:
                raise TimeoutError('统一测试固件准备超时，请检查 CAN 连接和烧录记录后重试')
            if self.busy:return
            if self.simulate and not self.motor_connected():
                self.connect_motor(ota_handoff=True)
                return
            ready, reason = self._sequence_firmware_ready('hall')
            if self.auto_zero_preparation is not pending:return
            self.move_status.set('自动设零准备：'+reason)
            if not ready:
                if self.sequence_ota_request and not self.simulate:
                    from prod_firmware import assess_ota_receipt
                    assessment = assess_ota_receipt(self.sequence_ota_request)
                    if not assessment.can_start and assessment.status != 'pending':
                        raise ValueError('统一测试固件烧录校验未通过：'+assessment.reason)
                return
            if not self._sequence_firmware_permit_valid('hall'):
                self._sequence_invalidate_firmware_check()
                return
            # This also checks fresh, correct-node TLM3 raw ADC on real hardware.
            # A protocol reply alone never substitutes for the OTA identity gate.
            if not self.simulate:
                from prod_hall_setup import check_stroke_adc_source
                check_stroke_adc_source(self.can, pending['recipe']['motor_id'])
            self.auto_zero_preparation = None
            self.lock(False)
            self._run_verified_auto_zero()
            if not self.busy and not self.zero_ready:
                raise RuntimeError(self.move_status.get())
            self._sequence_render()
        except Exception as exc:
            self._fail_auto_zero_preparation(exc)
