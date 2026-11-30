"""生产台架的有限定位；工件设零独立于移动，不自动修改工件零点。"""
from __future__ import annotations
from datetime import datetime
import math
from pathlib import Path
import threading
import time

from prod_report import save_json


class PositioningStopped(RuntimeError):
    pass


class MoveJob(threading.Thread):
    def __init__(self, controller, value, mode, speed, folder, emit, verify_current=False):
        super().__init__(daemon=True, name='bench-positioning')
        self.controller = controller
        self.value, self.mode, self.speed = float(value), mode, float(speed)
        if mode not in ('absolute', 'relative', 'delta'):
            raise ValueError('未知定位坐标')
        if not math.isfinite(self.value) or not math.isfinite(self.speed) or self.speed <= 0:
            raise ValueError('位置和速度必须是有限数，速度必须大于 0')
        self.folder = Path(folder)/('定位_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
        self.emit = emit
        self.verify_current = verify_current
        self.cancel = threading.Event()
        self.state, self.error, self.result = 'pending', '', None
        self.stop_worker = None
        self.stop_errors = []
        self.started_at = None
        self.ui_finished = False
        self.watchdog_s = 45.0

    def check(self):
        if self.cancel.is_set():
            raise PositioningStopped('定位已停止')
        capture=getattr(self,'hall_capture',None)
        if capture is not None:capture.check_live()

    def request_stop(self):
        self.cancel.set()
        if self.stop_worker is None:
            self.stop_worker = threading.Thread(target=self._stop_hardware, daemon=True, name='positioning-stop')
            self.stop_worker.start()

    def _stop_hardware(self):
        try:
            if getattr(self, "bench_only", False):
                self.controller.stop_bench()
            else:
                self.controller.stop()
        except Exception as exc:
            self.stop_errors.append(str(exc))

    def run(self):
        self.state = 'running'
        self.started_at = __import__('time').monotonic()
        try:
            self.check()
            save_json(self.folder/'定位请求.json', dict(mode=self.mode, value_mm=self.value,
                      speed_mm_s=self.speed, simulated=self.controller.simulated))
            self.result = self.controller.move(self)
            self.check()
            self.state = 'completed'
        except PositioningStopped as exc:
            self.state, self.error = 'stopped', str(exc)
        except Exception as exc:
            self.state, self.error = 'failed', str(exc)
        finally:
            if self.stop_worker:
                self.stop_worker.join(5)
                if self.stop_worker.is_alive():
                    self.stop_errors.append('停止线程尚未退出')
            if self.stop_errors:
                self.state = 'failed'
                self.error += ('；' if self.error else '')+'；'.join(self.stop_errors)
            try:
                save_json(self.folder/'定位结果.json', dict(state=self.state,error=self.error,result=self.result,
                          simulated=self.controller.simulated))
            except Exception as exc:
                self.state = 'failed'; self.error += '；定位记录保存失败：'+str(exc)
            self.emit('move_finished', self)


def relative_target(value, mode, reference, sign, current, mechanics):
    """绝对磁栅读数换算为既定参考坐标，再严格核对目标及当前位置限位。"""
    if reference is None or sign not in (-1, 1):
        raise ValueError('台架定位参考尚未建立')
    if not all(math.isfinite(v) for v in (value, reference, current)):
        raise ValueError('位置读数必须是有限数')
    target = (value-reference)*sign if mode=='absolute' else current+value if mode=='delta' else value
    mechanics.check_position(current)
    mechanics.check_position(target)
    return target


class BenchPositioning:
    simulated = False

    def __init__(self, config, bench, can, log):
        self.config, self.bench, self.can, self.log = config, bench, can, log

    def stop(self):
        errors=[]
        if self.can.client:
            self.can.client.end_power_session()
            try:self.can.disable_dut()
            except Exception as exc:errors.append(str(exc))
        if self.bench.running:
            try:
                self.bench.service.stop_motion().result(2)
                from bench_stepper import wait_stopped
                wait_stopped(self.bench.service, allow_disabled=True)
            except Exception as exc:errors.append(str(exc))
        if errors:raise RuntimeError('；'.join(errors))

    def stop_bench(self):
        from bench_stepper import wait_stopped
        if self.bench.running:
            self.bench.service.stop_motion().result(2)
            wait_stopped(self.bench.service, allow_disabled=True)

    def jog(self, job):
        from bench_stepper import wait_stopped
        if not self.bench.running:
            raise RuntimeError('请先连接台架')
        if job.mode != 'delta':
            raise ValueError('独立步进点动只接受相对步长')
        service = self.bench.service
        job.check()
        expected = None
        try:
            mechanics, actual_speed = self.bench.prepare_motion(job.speed, jog_only=True)
            job.check()
            pulses = mechanics.pulses(job.value)
            started = time.monotonic()
            expected = service.jog_pulses(pulses, job.cancel)
            self.log(f'独立步进点动：{job.value:+g} mm，{pulses:+d} pulse')
            deadline = started+float(self.config['force_test']['point_timeout_s'])
            previous = None
            while time.monotonic() < deadline:
                job.check()
                if service.motion_inhibit.is_set():
                    raise RuntimeError('步进点动已停止 / 驱动保护触发')
                motor = service._jog_guard_check()['stepper']
                if motor.t > started+.1 and motor.state == 2 and abs(motor.speed_rps) <= .01:
                    if previous is not None and motor.seq > previous.seq and abs(motor.position-previous.position) <= 1:
                        if abs(motor.position-expected) > 1 or abs(motor.target-expected) > 1:
                            raise RuntimeError(f'步进点动回读不符：目标{expected} pulse，实际{motor.position} pulse')
                        samples, _ = service.snapshot()
                        scale = samples.get('scale')
                        absolute = getattr(scale, 'absolute_mm', None)
                        return dict(bench_only=True, commanded_delta_mm=job.value, pulses=pulses,
                                    driver_target_pulse=expected, driver_position_pulse=motor.position,
                                    position_absolute_mm=absolute, speed_mm_s=actual_speed)
                    if previous is None or motor.seq > previous.seq: previous = motor
                else:
                    previous = None
                job.cancel.wait(.01)
            raise RuntimeError('步进点动反馈超时')
        finally:
            try:
                service.stop_motion().result(2)
                wait_stopped(service, allow_disabled=True)
            except Exception:
                service.stop_unconfirmed = True
                raise
            finally:
                service.disarm_jog()
                save_json(job.folder/'步进点动指令.json', dict(expected_driver_pulse=expected,
                          commands=list(service.command_log)))

    def move(self, job):
        if getattr(job, 'bench_only', False):
            return self.jog(job)
        from bench_travel import ManualMove, stable_scale
        from bench_stepper import wait_stopped
        if not self.bench.running:
            raise RuntimeError('请先连接台架三设备（步进、磁栅尺、测力计）')
        job.check()
        capture=getattr(job,'hall_capture',None)
        if capture is not None:
            # Recheck at the worker boundary: firmware/feedback may have changed
            # since the UI preflight. Reject before output or motion commands.
            from prod_hall_setup import check_stroke_adc_source
            try:check_stroke_adc_source(self.can,capture.node)
            except Exception as exc:
                capture.fail(str(exc))
                raise
        if self.can.client:
            if job.verify_current:
                self.can.disable_and_verify(limit_A=self.config.get('production',{}).get('current_zero_limit_A',.05))
            else:
                self.can.client.end_power_session()
                self.can.disable_dut()
        wait_stopped(self.bench.service)
        if capture is not None:capture.arm()
        job.check()
        if self.bench.reference_mm is None:
            # 只建立定位换算参考，界面的工件零点仍为“未设置”。
            self.bench.set_zero_here()
            self.log('已建立临时定位参考；到达测试起点后请单独点击设置工件零点')
        scale=stable_scale(self.bench.service, check=lambda:(job.check() or self.bench.snapshot()))
        mechanics=self.bench.mechanics()
        target=relative_target(job.value,job.mode,self.bench.reference_mm,self.bench.axis_sign,scale.value,mechanics)
        manual_arrival = float(self.config['bench'].get(
            'manual_arrival_mm', self.config['force_test']['arrival_mm']))
        # Automatic zeroing commonly starts while the scale is already at the
        # built-in reference (within the configured arrival tolerance).  Do
        # not read driver motion parameters or send a zero-pulse move in that
        # case: those operations can wait on a serial reply even though no
        # movement is needed, leaving the UI locked for the whole timeout.
        if abs(scale.value-target) <= manual_arrival + 1e-9:
            job.check()
            return dict(target_relative_mm=target,position_relative_mm=scale.value,
                        position_absolute_mm=scale.absolute_mm,reference_mm=self.bench.reference_mm,
                        already_at_target=True)
        mechanics,actual=self.bench.prepare_motion(job.speed)
        job.check()
        if not math.isfinite(manual_arrival) or manual_arrival <= 0:
            raise ValueError('人工定位到位容差必须为有限正数')
        config=dict(self.config['force_test'],speed_mm_s=actual,arrival_mm=manual_arrival,
                    allow_arrival_correction=True,
                    force_limit_N=self.config['bench'].get('force_limit_N'))
        move=ManualMove(self.bench.service,mechanics,config,job.folder/'运动记录',self.log)
        move.cancel=job.cancel
        if getattr(job,'hall_capture',None) is not None:
            original_check=move.check
            def check_capture():
                job.check()
                return original_check()
            move.check=check_capture
        move.execute(target)
        job.check()
        if move.state!='completed':
            raise RuntimeError(move.error or '步进定位未完成')
        scale=stable_scale(self.bench.service, check=lambda:(job.check() or self.bench.snapshot()))
        if abs(scale.value-target) > manual_arrival+1e-9:
            raise RuntimeError(f'定位结束后磁栅位置漂移，仍差 {target-scale.value:+.6f} mm；未确认到位')
        return dict(target_relative_mm=target,position_relative_mm=scale.value,
                    position_absolute_mm=scale.absolute_mm,reference_mm=self.bench.reference_mm,
                    arrival_corrections=move.config.get('arrival_corrections', []))


class SimPositioning:
    simulated = True

    def __init__(self, config, engine):
        self.config, self.engine = config, engine
        self.connected = False
        self.reference_mm = None
        self.axis_sign = 1
        self.absolute_mm = 1535.539

    def position(self):
        return ((self.absolute_mm-self.reference_mm)*self.axis_sign if self.reference_mm is not None else None)

    def set_zero(self, sign=1):
        if not self.connected:raise RuntimeError('请先连接模拟台架')
        self.reference_mm=self.absolute_mm;self.axis_sign=sign;self.engine.position=0.
        return self.reference_mm

    def stop(self):
        pass

    def stop_bench(self):
        self.stop()

    def move(self,job):
        from bench_stepper import Mechanics
        if not self.connected:raise RuntimeError('台架未连接')
        job.check()
        if getattr(job, 'bench_only', False):
            mechanics=Mechanics(**self.config['bench']['mechanics'])
            mechanics.speed(job.speed)
            pulses=mechanics.pulses(job.value)
            if not pulses: raise ValueError('点动步长不足一个脉冲')
            delta=pulses*mechanics.mm_per_rev/mechanics.pulses_per_rev*mechanics.direction
            start=self.absolute_mm
            for step in range(1,16):
                job.cancel.wait(.01);job.check()
                self.absolute_mm=start+delta*self.axis_sign*step/15
            self.engine.position=self.position() if self.reference_mm is not None else self.engine.position+delta
            return dict(bench_only=True,commanded_delta_mm=job.value,pulses=pulses,
                        position_absolute_mm=self.absolute_mm)
        if self.reference_mm is None:self.set_zero()
        mechanics=Mechanics(**self.config['bench']['mechanics'])
        mechanics.speed(job.speed)
        target=relative_target(job.value,job.mode,self.reference_mm,self.axis_sign,self.position(),mechanics)
        start=self.position()
        for step in range(1,16):
            job.cancel.wait(.01);job.check()
            self.engine.position=start+(target-start)*step/15
            self.absolute_mm=self.reference_mm+self.engine.position*self.axis_sign
        return dict(target_relative_mm=target,position_relative_mm=self.position(),
                    position_absolute_mm=self.absolute_mm,reference_mm=self.reference_mm)
