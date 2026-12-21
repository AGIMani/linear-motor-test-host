"""Continuous round trip: ruler crossings request fresh, single force readings.

The serial owner calls the short trigger callback; disk I/O, Hall decoding and
time alignment happen on the acquisition thread. No sample waits stop a leg.
Host timestamps estimate position at the force read; this is not a hardware
position latch. Fresh readings at verified positions can be paired independently of cruise status.
"""
from collections import deque
from dataclasses import asdict
import json
import math
import threading
import time

from bench_force_sweep import bracket, validate_sweep_config
from bench_hall_steps import HallStepCapture, POINT_FIELDS
from bench_static_capture import StaticCapture, Stopped
from bench_telemetry import PASSIVE_CURRENT_FIELDS, PassiveCurrentExceeded, passive_current_complete
from bench_stepper import wait_stopped
from bench_rs485 import force_before_zero
from bench_travel import ManualMove, stable_scale
from prod_analysis import located_force
from prod_calibration import PositionNodeError
from prod_dynamic_route import measuring_legs, require_start

MODE = 'continuous_position_trigger'
STEP_MM = .3
# Smooth host-timestamp jitter when qualifying motion, never the force values.
SPEED_WINDOW_S = .15
SPEED_METHOD = 'scale_position_regression_150ms'
MAX_SPEED_WINDOW_S = .32
FORCE_FIELDS = ('point_index', 'cycle', 'direction', 'target_stroke_mm',
    'position_mm', 'force_N', 'force_std_N', 'force_samples', 'force_unit',
    'force_raw', 'valid_pair', 'stationary', 'error_reason', 'start_mono_s',
    'end_mono_s', 'acquisition_mode', 'step_mm', 'trigger_position_mm',
    'trigger_scale_seq', 'trigger_mono_s', 'request_mono_s', 'force_seq',
    'force_mono_s', 'force_request_host_s', 'force_receive_host_s',
    'trigger_to_force_ms', 'scale_velocity_mm_s', 'motor_speed_mm_s',
    'cruise', 'fresh_force', 'hall_error', 'scale_cruise_velocity_mm_s',
    'speed_validation_method', 'force_unzeroed_N', 'force_zero_offset_N', 'capture_segment', 'position_verified',
    'missing_current_seq', 'replacement_current_seq')
DYNAMIC_POINT_FIELDS = POINT_FIELDS + ('acquisition_mode', 'step_mm', 'capture_segment')


def cruise_window_s(expected_speed):
    """Estimate nominal speed over up to half a grid interval at low speed."""
    return max(SPEED_WINDOW_S, min(MAX_SPEED_WINDOW_S, STEP_MM / (2 * expected_speed)))


def cruise_speed_method(expected_speed):
    return f'scale_position_regression_{1000 * cruise_window_s(expected_speed):g}ms'


def cruise_velocity(scales, timestamp, sign, config):
    """Local ruler displacement rate; force remains a single untouched read."""
    half = cruise_window_s(config['actual_speed_mm_s']) / 2
    if not scales or scales[-1].t < timestamp+half-1e-9:
        raise ValueError('磁栅速度窗口未收齐，无法确认匀速')
    samples = [s for s in scales if timestamp-half-1e-9 <= s.t <= timestamp+half+1e-9]
    if (len(samples) < 3 or not samples[0].t < timestamp < samples[-1].t
            or samples[-1].t-samples[0].t < half-1e-9):
        raise ValueError('磁栅速度窗口不足，无法确认匀速')
    frame = (config['scale_reference_mm'], config['coordinate_sign'])
    for s in samples:
        if ((s.reference_mm, s.coordinate_sign) != frame or not s.accepted
                or getattr(s, 'filter_state', '') not in ('', 'accepted', 'unchecked')
                or not math.isfinite(s.value)):
            raise ValueError('磁栅速度窗口含无效读数或零点改变')
    for a, b in zip(samples, samples[1:]):
        if b.seq != a.seq+1 or not 0 < b.t-a.t <= config['pair_gap_s']:
            raise ValueError('磁栅速度窗口跨无效或丢失读数')
        if (b.value-a.value)*sign <= 0:
            raise ValueError('磁栅速度窗口包含停稳或换向')
    # Subtract the query time first to avoid cancellation for long uptime.
    times = [s.t-timestamp for s in samples]
    mean_t = sum(times)/len(times)
    mean_x = sum(s.value for s in samples)/len(samples)
    return sum((t-mean_t)*(s.value-mean_x) for t,s in zip(times,samples))/sum((t-mean_t)**2 for t in times)


def dynamic_targets(config):
    start, end = float(config['start_mm']), float(config['end_mm'])
    if not all(math.isfinite(v) for v in (start, end)):
        raise ValueError('连续采集起止位置须为有限数')
    if config.get('cycles', 1) != 1:
        raise ValueError('连续动摩擦实验固定一次往返')
    if abs(float(config.get('step_mm', STEP_MM))-STEP_MM) > 1e-9:
        raise ValueError('连续动摩擦磁栅触发间距固定为 0.3 mm')
    length = abs(end-start)
    count = math.ceil(length/STEP_MM-1e-9)-1
    if count < 2 or count > 5000:
        raise ValueError('连续采集须有至少两个内部 0.3 mm 测点，且最多 10000 个往返测点')
    sign = 1 if end > start else -1
    grid = [round(start+sign*i*STEP_MM, 9) for i in range(1, count+1)]
    return [(1, direction, x) for direction, _target in measuring_legs(config)
            for x in (grid if direction == 'outbound' else reversed(grid))]


def validate_dynamic_config(config, mechanics):
    raw, actual = validate_sweep_config(config, mechanics)
    targets = dynamic_targets(config)
    if config.get('plot_scale_sign', 1) != 1:
        raise ValueError('连续采集使用工件磁栅坐标，不另行翻转绘图方向')
    config.update(acquisition_mode=MODE, step_mm=STEP_MM, planned_points=len(targets),
                  planned_end_mm=config['end_mm'], actual_speed_mm_s=actual,
                  step_settle_s=0., step_sample_s=0., dwell_s=0.,
                  allow_arrival_correction=True)
    return raw, actual


class CrossingGrid:
    """One-shot directional thresholds; a late sample never fills past grids."""
    def __init__(self, targets, travel_sign, initial, max_gap_s):
        self.targets = deque(targets)  # (point_index, cycle, direction, target)
        self.sign, self.previous, self.max_gap_s = travel_sign, initial, max_gap_s

    def feed(self, sample):
        previous = self.previous
        if sample.seq <= previous.seq:
            return []
        if (sample.reference_mm, sample.coordinate_sign) != (previous.reference_mm, previous.coordinate_sign):
            raise RuntimeError('连续采集期间磁栅零点或方向改变')
        if not math.isfinite(sample.value) or sample.t <= previous.t:
            raise RuntimeError('连续采集磁栅位置或时间无效')
        self.previous = sample
        if (sample.value-previous.value)*self.sign <= 0:
            return []
        crossed = []
        while self.targets and (sample.value-self.targets[0][3])*self.sign >= -1e-9:
            crossed.append(self.targets.popleft())
        result = []
        for n, target in enumerate(crossed):
            reason = ''
            if n < len(crossed)-1 or (sample.value-target[3])*self.sign >= STEP_MM-1e-9:
                reason = '磁栅一次跨过多个测点，不能用当前力值补填已过测点'
            elif sample.t-previous.t > self.max_gap_s:
                reason = '磁栅读取间隔过大，测点触发已过期'
            result.append((target, sample, reason))
        return result


class MissingPassiveCurrent(ValueError):
    pass


class DynamicCombinedCapture(HallStepCapture):
    def __init__(self, *args, check_hall_nodes=False, **kwargs):
        super().__init__(*args, **kwargs)
        self.check_hall_nodes = check_hall_nodes
        self.force_rows = [dict(row) for row in self.resume.force_rows] if self.resume is not None else []
        self.preview_samples = []
        self.capture_segment = self.resume.segment if self.resume is not None else 0
        self._trigger_lock = threading.Lock()
        self._grid = None
        self._events = deque()
        self._inflight = None
        self._trigger_error = None
        self._used_force_sequences = set()
        self._used_hall_keys = set()
        self._last_current_seq = None
        self.retryable = False
        self.segments = []

    @property
    def current_retests(self):
        # Resumed captures restore the same force rows from CSV.
        retests = []
        for row in self.force_rows:
            original = row.get('missing_current_seq')
            if original in (None, ''):
                continue
            replacement = row.get('replacement_current_seq')
            recovered = replacement not in (None, '')
            retests.append(dict(point_index=int(row['point_index']), original_seq=int(original),
                                source_seq=int(replacement) if recovered else None,
                                status='已补测' if recovered else '待补测'))
        return retests

    def check(self):
        # No stationary-window wait and no inferred ruler correction in motion.
        data = StaticCapture.check(self)
        if self.service.motion_inhibit.is_set():
            raise Stopped('运动已停止 / 台架保护触发')
        s = data['scale']
        if (s.reference_mm, s.coordinate_sign) != (self.config['scale_reference_mm'], self.config['coordinate_sign']):
            raise RuntimeError('连续采集期间磁栅零点或方向改变')
        if self._trigger_error is not None:
            raise RuntimeError('位置触发失败：'+str(self._trigger_error))
        return data

    def _guard_data(self):
        return self.service._guard_check()

    def _scale_trigger(self, sample):
        # Called outside the serial service lock. Never block for a response.
        if self.cancel.is_set() or self.service.motion_inhibit.is_set():
            return
        try:
            with self._trigger_lock:
                if self._grid is None:
                    return
                for target, scale, reason in self._grid.feed(sample):
                    event = dict(target=target, scale=scale, reason=reason,
                                 request_mono_s=time.monotonic(), request_host_s=time.time(), future=None)
                    if not reason and self._inflight is not None and not self._inflight.done():
                        event['reason'] = '上一测点力查询尚未结束；本点漏采，请降低连续速度'
                    if not event['reason']:
                        self._inflight = self.service.read_force_now()
                        event['future'] = self._inflight
                    self._events.append(event)
        except Exception as exc:
            self._trigger_error = exc

    def _feedback_near(self, role, timestamp):
        window_reader = getattr(self.service, 'raw_readings_window', None)
        if window_reader is not None:
            margin = 2*self.config['pair_gap_s'] + cruise_window_s(self.config['actual_speed_mm_s'])
            return window_reader(role, timestamp-margin, timestamp+margin)
        reader = getattr(self.service, 'raw_readings_since', self.service.readings_since)
        return reader(role, None)

    def _scales(self, timestamp=None):
        reader = getattr(self.service, 'raw_readings_since', self.service.readings_since)
        samples = reader('scale', None) if timestamp is None else self._feedback_near('scale', timestamp)
        return [s for s in samples
                if getattr(s, 'accepted', True) and getattr(s, 'filter_state', '') in ('', 'accepted', 'unchecked')]

    def _position(self, scales, timestamp):
        a, b, fraction = bracket(scales, timestamp, self.config['pair_gap_s'])
        frame = (self.config['scale_reference_mm'], self.config['coordinate_sign'])
        if (a.reference_mm, a.coordinate_sign) != frame or (b.reference_mm, b.coordinate_sign) != frame:
            raise ValueError('磁栅配对跨零点或方向')
        if a.seq != b.seq and b.seq != a.seq+1:
            raise ValueError('磁栅配对跨无效或丢失读数')
        position = a.value+(b.value-a.value)*fraction
        absolute = a.absolute_mm+(b.absolute_mm-a.absolute_mm)*fraction
        velocity = (b.value-a.value)/(b.t-a.t) if b.t > a.t else 0.
        return position, absolute, velocity

    def _force_row(self, event, force, scales):
        index, cycle, direction, target = event['target']
        scale = event['scale']
        row = dict.fromkeys(FORCE_FIELDS, '')
        row.update(point_index=index, cycle=cycle, direction=direction, target_stroke_mm=target,
                   force_samples=0, valid_pair=False, stationary=False, cruise=False, fresh_force=False, position_verified=False,
                   acquisition_mode=MODE, step_mm=STEP_MM, trigger_position_mm=scale.value,
                   trigger_scale_seq=scale.seq, trigger_mono_s=scale.t,
                   request_mono_s=event['request_mono_s'], start_mono_s=scale.t,
                   end_mono_s=scale.t, error_reason=event['reason'], capture_segment=self.capture_segment)
        if force is None:
            return row
        row.update(force_N=force.value, force_raw=force.raw, force_unit=force.unit,
                   force_unzeroed_N=force_before_zero(force), force_zero_offset_N=getattr(force, 'force_zero_offset_N', 0.),
                   force_samples=1, force_seq=force.seq, force_mono_s=force.t,
                   force_request_host_s=force.request_host_s, force_receive_host_s=force.receive_host_s,
                   trigger_to_force_ms=(force.t-scale.t)*1000, end_mono_s=force.t)
        try:
            if force.seq in self._used_force_sequences or force.request_host_s < event['request_host_s']:
                raise ValueError('力数据不是本测点触发后独立读取的新样本')
            self._used_force_sequences.add(force.seq)
            if not all(math.isfinite(v) for v in (force.value, force.raw, force.t)):
                raise ValueError('力读数无效')
            row['fresh_force'] = True
            limit = self.config.get('force_limit_N')
            if limit is not None and abs(force_before_zero(force)) > limit:
                raise ValueError('力读数超限')
            p, _, velocity = self._position(scales, force.t)
            row.update(position_mm=p, scale_velocity_mm_s=velocity)
            sign = (1 if self.config['end_mm'] > self.config['start_mm'] else -1)*(1 if direction == 'outbound' else -1)
            if force.t < scale.t or force.t-scale.t > self.config['pair_gap_s']:
                raise ValueError('即时力读取超时或时间顺序异常')
            if (p-target)*sign < -1e-6 or abs(p-target) >= STEP_MM:
                raise ValueError('读力位置已越过下一测点；保留原始值，本点不参与计算')
            row['position_verified'] = True
            if velocity*sign <= 0:
                raise ValueError('力采样时磁栅未沿本程方向运动')
            motors = self._feedback_near('stepper', force.t)
            a, b, _ = bracket(motors, force.t, self.config['pair_gap_s'])
            row['motor_speed_mm_s'] = abs((a.speed_rps+b.speed_rps)/2)*self.mechanics.mm_per_rev
            if not all(m.state == 3 and not m.alarm and math.isfinite(m.speed_rps) for m in (a, b)):
                raise ValueError('力采样处于起停/换向或驱动报警段，不作为匀速动摩擦')
            # Register 119 can report zero/quantized speed during steady motion.
            # Keep it as diagnostics; qualify actual mover speed using the ruler.
            expected = self.config['actual_speed_mm_s']
            row['speed_validation_method'] = cruise_speed_method(expected)
            velocity = cruise_velocity(scales, force.t, sign, self.config)
            row['scale_cruise_velocity_mm_s'] = velocity
            if abs(velocity*sign-expected) > expected*self.config['speed_tolerance']+1e-9:
                raise ValueError('磁栅实测速度偏离设定速度，非确认匀速段')
            row.update(valid_pair=True, cruise=True)
        except (ValueError, TypeError, KeyError) as exc:
            row['error_reason'] = str(exc)
        return row

    def _complete_current(self, hall):
        currents = (getattr(hall, key, None) for key in PASSIVE_CURRENT_FIELDS)
        return passive_current_complete(currents, self.config.get('passive_current_limit_counts', 30.))

    def _hall_row(self, event, timestamp, scales):
        index, cycle, direction, target = event['target']
        if not self.calculated:
            raise ValueError('缺少本次运动的霍尔帧')
        limit = min(self.config['pair_gap_s'], STEP_MM / self.config['actual_speed_mm_s'] / 2)
        original = event.get('missing_current_frame')
        if original is None:
            original = min(self.calculated, key=lambda pair: abs(pair[0].t - timestamp))
        hall, derived = original
        if (hall.t, hall.seq) in self._used_hall_keys:
            raise ValueError('最近霍尔帧已用于另一测点，不重复填充')
        if abs(hall.t - timestamp) > limit:
            raise ValueError('霍尔帧与即时力读数间隔过大')
        if not self._complete_current(hall):
            event['missing_current_frame'] = original
            candidates = (pair for pair in self.calculated
                          if pair[0].t > hall.t and abs(pair[0].t - timestamp) <= limit
                          and (pair[0].t, pair[0].seq) not in self._used_hall_keys
                          and self._complete_current(pair[0]))
            force_position = self._position(scales, timestamp)[0]
            for candidate, data in sorted(candidates, key=lambda pair: abs(pair[0].t - timestamp)):
                try:
                    position = self._position(scales, candidate.t)[0]
                except ValueError:
                    continue
                if abs(position - force_position) <= STEP_MM / 2 + 1e-9:
                    hall, derived = candidate, data
                    break
            else:
                raise MissingPassiveCurrent('缺少同一位置时间窗内的完整断电电流帧')
        p, absolute, _ = self._position(scales, hall.t)
        native = derived['source_hall_position_mm']
        row = dict.fromkeys(DYNAMIC_POINT_FIELDS, '')
        row.update(point_index=index, cycle=cycle, direction=direction, target_mm=target,
            magnetic_relative_mm=p, magnetic_absolute_mm=absolute, comparison_magnetic_mm=p,
            magnetic_reference_mm=self.config['scale_reference_mm'], magnetic_coordinate_sign=self.config['coordinate_sign'],
            plot_scale_sign=1, actual_step_mm=p-self.rows[-1]['magnetic_relative_mm'] if self.rows else '',
            target_error_mm=p-target, magnetic_range_mm=0.,
            hall_sin_raw_mean=hall.sin_raw, hall_cos_raw_mean=hall.cos_raw,
            hall_sin_raw_std=0., hall_cos_raw_std=0., source_hall_position_mm=native,
            source_hall_position_std_mm=0., reported_position_mm=hall.hall_mm, reported_position_std_mm=0.,
            comparison_position_source='source', comparison_hall_position_mm=native, comparison_hall_position_std_mm=0.,
            source_position_error_mm=native-p, reported_position_error_mm=hall.hall_mm-p, position_error_mm=native-p,
            hall_count=1, scale_count=2, motor_count=0, first_hall_seq=hall.seq, last_hall_seq=hall.seq,
            start_mono_s=hall.t, end_mono_s=hall.t, motor_id=self.config['can_motor_id'],
            motor_size=self.config['source_motor_size'], acquisition_mode=MODE, step_mm=STEP_MM,
            capture_segment=self.capture_segment)
        frame = dict(point_index=index, cycle=cycle, direction=direction, target_mm=target,
                     magnetic_relative_mm=p, magnetic_absolute_mm=absolute, comparison_magnetic_mm=p,
                     capture_segment=self.capture_segment, **asdict(hall), **derived)
        if 'position_datum' in self.config:
            from bench_telemetry import decode_telemetry
            raw = decode_telemetry(bytes.fromhex(hall.raw_hex)).get('hall_raw_position_mm')
            if raw is None: raise ValueError('缺少配套固件的未补偿霍尔位置')
            frame['board_raw_position_mm'] = raw
        return row, frame

    def _process_events(self, final=False):
        # Check every newly received frame, including those between force triggers.
        for hall, _ in reversed(self.calculated):
            if self._last_current_seq is not None and hall.seq <= self._last_current_seq:
                break
            self._complete_current(hall)
        if self.calculated:
            self._last_current_seq = self.calculated[-1][0].seq
        while True:
            with self._trigger_lock:
                event = self._events[0] if self._events else None
            if event is None:
                return
            future, force = event['future'], None
            if future is not None:
                if not future.done() and not final:
                    return
                try:
                    if not future.done():
                        future.cancel()
                        raise ValueError('测量结束时即时力读取仍未完成')
                    force = future.result()
                except Exception as exc:
                    event['reason'] = '即时力读取失败：'+str(exc)
            timestamp = force.t if force is not None else event['scale'].t
            scales = self._scales(timestamp)
            motor = self.service.snapshot()[0].get('stepper')
            # Wait only to align already-acquired data, while the motor keeps
            # moving. The force query was sent at crossing, not after this wait.
            half_window = cruise_window_s(self.config['actual_speed_mm_s']) / 2
            ready = (scales and scales[-1].t >= timestamp+half_window and motor is not None and motor.t >= timestamp
                     and self.calculated and self.calculated[-1][0].t >= timestamp)
            expired = time.monotonic()-timestamp > max(self.config['pair_gap_s'], half_window)+.1
            if not (ready or expired or final):
                return
            row = event.get('measured_force')
            if row is None:
                row = self._force_row(event, force, scales)
            point = frame = None
            try:
                if force is None or not row['fresh_force']:
                    raise ValueError('该测点未取得独立即时力值，不补填霍尔测点')
                point, frame = self._hall_row(event, timestamp, scales)
            except PassiveCurrentExceeded:
                raise
            except MissingPassiveCurrent as exc:
                if not (expired or final):
                    event['measured_force'] = row
                    return
                row['hall_error'] = str(exc)
            except (ValueError, TypeError, KeyError) as exc:
                row['hall_error'] = str(exc)
            if 'missing_current_frame' in event:
                row['missing_current_seq'] = event['missing_current_frame'][0].seq
                row['replacement_current_seq'] = frame['seq'] if frame else ''
            StaticCapture._row(self, 'force_points', row, FORCE_FIELDS)
            self.force_rows.append(row)
            if point is not None:
                StaticCapture._row(self, 'point_hall_samples', frame)
                StaticCapture._row(self, 'hall_step_points', point, DYNAMIC_POINT_FIELDS)
                self.rows.append(point)
                self._used_hall_keys.add((frame['t'], frame['seq']))
                self.preview_samples = [frame]
                self.on_point(point)
            else:
                # A display-only force event keeps gaps visible without
                # creating a fictitious Hall frame or calibration point.
                self.preview_samples = []
                position = row['position_mm'] if row['position_mm'] != '' else row['trigger_position_mm']
                self.on_point(dict(point_index=row['point_index'], cycle=row['cycle'],
                    direction=row['direction'], magnetic_relative_mm=position,
                    acquisition_mode=MODE, step_mm=STEP_MM))
            if row['error_reason']:
                self.log(f"第 {row['point_index']} 点 {row['target_stroke_mm']:g} mm：{row['error_reason']}")
            with self._trigger_lock:
                self._events.popleft()

    def drain_raw(self):
        super().drain_raw()
        self._process_events()

    def _finish_leg_triggers(self):
        # A correction begins from standstill and may reverse. Keep missed grids
        # explicit; neither correction force nor later stationary force fills them.
        with self._trigger_lock:
            grid, self._grid = self._grid, None
            if grid is not None:
                for item in grid.targets:
                    self._events.append(dict(target=item, scale=grid.previous,
                        reason='本程未到达该磁栅测点', request_mono_s=time.monotonic(),
                        request_host_s=time.time(), future=None))

    def _leg(self, direction, target, plan):
        start = stable_scale(self.service, check=self.check, drain=self.drain_raw,
                             timeout=self.config['point_timeout_s'])
        sign = 1 if target > start.value else -1
        with self._trigger_lock:
            self._grid = CrossingGrid(plan, sign, start, self.config['pair_gap_s'])
        segment = dict(direction=direction, start_mm=start.value, target_mm=target,
                       start_mono_s=time.monotonic(), end_mono_s=None)
        self.segments.append(segment)
        self.log(f"连续{'去程' if direction == 'outbound' else '回程'} → {target:g} mm；"
                 f"{self.config['actual_speed_mm_s']:g} mm/s，每 0.3 mm 立即单次读力")
        def stopped_short(exc):
            segment.setdefault('continuous_end_mono_s', time.monotonic())
            self._finish_leg_triggers()
            self.log(f'本程停稳后到位误差 {exc.end.value-target:+.6f} mm；'
                     '按磁栅反馈补走，补走过程不计入动摩擦测点')
        try:
            # One uninterrupted measuring move per leg. Only verified stopped
            # shortfalls enter bounded correction with the trigger grid disarmed.
            end = ManualMove.arrive(self, target, start=start, on_shortfall=stopped_short)
            segment.update(final_position_mm=end.value, arrival_error_mm=end.value-target)
        finally:
            self._finish_leg_triggers()
            segment.setdefault('continuous_end_mono_s', time.monotonic())
            segment['arrival_corrections'] = [dict(row) for row in self.config.get('arrival_corrections', [])]
            segment['end_mono_s'] = time.monotonic()
        deadline = time.monotonic()+self.config['pair_gap_s']+.5
        while self._events and time.monotonic() < deadline:
            self.check()
            self.drain_raw()
            self.cancel.wait(.005)
        self._process_events(final=True)

    def _check_outbound_nodes(self):
        from prod_position_lut import center_repair_note, check_outbound_nodes
        # Wait for the right-hand ruler sample of the final Hall frames. The
        # measuring move has already stopped, and the position trigger is disarmed.
        if self.segments:
            deadline = self.segments[-1]['continuous_end_mono_s'] + self.config['pair_gap_s']
            while time.monotonic() < deadline:
                self.check()
                self.drain_raw()
                self.cancel.wait(.01)
            self.drain_raw()
        try:
            repaired = check_outbound_nodes(self.folder, self.config, self.config['passive_current_limit_counts'],
                                            segments=self.segments, log=self.log)
            if repaired:
                self.log(center_repair_note(repaired))
        except PositionNodeError:
            raise
        except (ValueError, OSError, KeyError, TypeError) as exc:
            # Leave ordinary capture/fit diagnostics to the regular round-trip analysis.
            self.log('去程节点暂无法核验，制表时复核：' + str(exc))

    def execute(self):
        c = self.config
        validate_dynamic_config(c, self.mechanics)
        targets = dynamic_targets(c)
        if self.resume is None:
            self.folder.mkdir(parents=True, exist_ok=False)
        else:
            from prod_dynamic_resume import prepare_files
            prepare_files(self.resume)
        self.state = 'running'
        speed_window = cruise_window_s(c['actual_speed_mm_s'])
        metadata = dict(config=c, mechanics=asdict(self.mechanics), bus=self.service.metadata(),
            resume_version=1, simulated=False, capture_segment=self.capture_segment,
            retained_points=self.resume.completed if self.resume is not None else 0,
            hall_position=self.decoder.metadata(), acquisition_mode=MODE,
            motion='one uninterrupted measuring move per leg; bounded stopped-endpoint correction without sampling',
            arrival_correction=dict(enabled=True, tolerance_mm=c['arrival_mm'],
                maximum_corrections=10, maximum_total_mm=2., timeout_s=c['point_timeout_s'],
                scope='stopped endpoints and resume lead-in; never per sampling point'),
            sampling='ruler crossing -> fresh force request; one force reading, no settling or averaging',
            alignment='host timestamps, bracketing measured ruler positions; no extrapolation',
            speed_validation=dict(method=cruise_speed_method(c['actual_speed_mm_s']), window_s=speed_window,
                minimum_samples=3, minimum_span_s=speed_window/2,
                relative_tolerance=c['speed_tolerance'],
                motor_register_119='diagnostic only; running state and alarms still checked'),
            endpoint='force paired at verified ruler positions; cruise qualification recorded separately')
        (self.folder/'config.json').write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding='utf8')
        self.last_seq = {role:s.seq for role,s in self.service.snapshot()[0].items()}
        node_error = None
        try:
            if self.resume is not None:
                from prod_dynamic_resume import append_points
                append_points(self)
            self.check()
            require_start(self.check()['scale'], c)
            self.drain_raw()
            # Keep the existing moving/stopped magnetic plausibility filter.
            with self.service.scale_jump_filter(self.mechanics):
                with self.service.scale_position_trigger(self._scale_trigger):
                    completed = self.resume.completed if self.resume is not None else 0
                    if self.resume is not None and completed < len(targets):
                        from prod_dynamic_resume import resume_lead_in
                        lead = resume_lead_in(c, completed)
                        self.log(f'保留前 {completed} 个完整测点；先定位 {lead:g} mm，从第 {completed+1} 点恢复连续采集')
                        # Trigger is inactive during positioning. No stationary
                        # or repositioning force is committed as a test point.
                        ManualMove.arrive(self, lead)
                    for direction, target in measuring_legs(c):
                        plan = [(i, cycle, d, x) for i, (cycle, d, x) in enumerate(targets, 1)
                                if d == direction and i > completed]
                        if plan:
                            self._leg(direction, target, plan)
                    # Either leg can set the shorter Group 10 range, even on a zero-first run.
                    if self.check_hall_nodes:
                        self._check_outbound_nodes()
            self.state = 'completed'
        except Stopped as exc:
            self.state, self.error = 'stopped', str(exc)
        except PositionNodeError as exc:
            node_error = exc
            self.state, self.error = 'failed', str(exc)
        except Exception as exc:
            self.state, self.error = 'failed', str(exc)
        finally:
            with self._trigger_lock:
                self._grid = None
            try:
                self.service.stop_motion().result(2)
                wait_stopped(self.service, allow_disabled=True)
            except Exception as exc:
                self.service.stop_unconfirmed = True
                node_error = None
                self.state = 'failed'
                self.error += '；步进停止未确认：'+str(exc)
            try:
                self.release_dut()
            except Exception as exc:
                node_error = None
                self.state = 'failed'
                self.error += '；关闭驱动失败：'+str(exc)
            try:
                super().drain_raw()
                self._process_events(final=True)
            except Exception as exc:
                node_error = None
                self.state = 'failed'
                self.error += '；原始记录保存失败：'+str(exc)
            finally:
                for handle in self.files.values():
                    handle.close()
            for name, value in (('commands', self.service.command_log), ('segments', self.segments),
                    ('result', dict(state=self.state, error=self.error, acquisition_mode=MODE,
                        planned_points=len(targets), points=len(self.rows), force_points=len(self.force_rows),
                        invalid_force_points=sum(not located_force(r) for r in self.force_rows),
                        current_retests=self.current_retests,
                        arrival_correction_history=c.get('arrival_correction_history', []),
                        processed_points=len(self.force_rows), skipped_count=0, skipped_points=[]))):
                (self.folder/(name+'.json')).write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding='utf8')
        if node_error is not None:
            raise node_error
        return self.rows
