"""独立测试任务：采集、计算、导出；所有 Tk 操作通过事件回到主线程。"""
from __future__ import annotations
import copy
from dataclasses import asdict
import json
import math
from pathlib import Path
import threading
import time

from prod_motion_origin import within_zero_tolerance
from prod_analysis import roundtrip_pairs, pair_summary, fit_thrust, write_csv, PAIR_FIELDS, STATUS_OUTSIDE_COMMON
from prod_calibration import (PositionNodeError, WeakHallSignalError, analyze_capture,
                              check_medium_hall_amplitudes, medium_hall_return_note)
from prod_hall_preview import preview_point, restore_preview
from prod_recipes import TASKS, validate_task
from prod_vector_scan import simulated_passive_force
from prod_report import archive_category, save_json, csv_rows, export_measurement, record_layout
from prod_checkpoint import ThrustCheckpoint, thrust_result


NODE_RETEST_SPEEDS = (.5, .1)
NODE_FAILURE_FILE = '节点检查失败.json'


def hall_node_attempt(recipe, setup):
    from prod_force_sweep import KEY
    initial = setup.get('position_node_initial_speed_mm_s', recipe['settings'][KEY])
    if type(initial) not in (int, float) or not math.isfinite(initial) or initial <= 0:
        raise ValueError('实验 1 节点重测的起始速度记录无效')
    speeds = (initial, *(speed for speed in NODE_RETEST_SPEEDS if speed < initial))
    retries = setup.get('position_node_retests', 0)
    if type(retries) is not int:
        raise ValueError('实验 1 自动重测次数记录无效')
    if 'position_node_initial_speed_mm_s' not in setup:
        # Older checkpoints counted up to three repeats, all at the original speed.
        if not 0 <= retries <= 3:
            raise ValueError('实验 1 自动重测次数记录无效')
        return speeds, 0
    if not 1 <= retries < len(speeds) or setup['recipe']['settings'][KEY] != speeds[retries]:
        raise ValueError('实验 1 节点重测的档次与保存的采集速度不一致')
    return speeds, retries


def pending_hall_node_retry(folder):
    """A scheduled lower-speed attempt can be stopped before its raw capture starts."""
    raw = Path(folder)/'原始数据'
    setup_file = Path(folder)/'测试配置.json'
    if raw.exists() or not setup_file.is_file():
        return False
    setup = json.loads(setup_file.read_text(encoding='utf-8-sig'))
    if 'position_node_initial_speed_mm_s' not in setup:
        return False
    check_hall_node_resume(folder)
    hall_node_attempt(setup['recipe'], setup)
    return True


def check_hall_node_resume(folder):
    failure = Path(folder)/NODE_FAILURE_FILE
    if failure.is_file():
        reason = json.loads(failure.read_text(encoding='utf-8-sig'))['reason']
        raise ValueError(f'{reason}。本轮去程节点已判失败，请重新开始实验 1。')


class Cancelled(RuntimeError):
    pass


class ForceZeroMismatch(ValueError):
    retryable = False


def validate_force_zero_resume(folder, current, *, task=None):
    """Legacy captures used offset 0; never join different force frames."""
    folder = Path(folder)
    setup = folder/'测试配置.json'
    if not setup.is_file():
        if task == 'thrust_scan':
            from prod_vector_resume import ATTEMPTS, RAW
            if not (folder/RAW).exists() and not any((folder/ATTEMPTS).glob('[0-9]*')):
                return False  # Stopped before the worker created its first capture.
        raise ForceZeroMismatch('缺少原测量的测试配置，无法核对断点的力置零基准')
    saved = json.loads(setup.read_text(encoding='utf-8-sig'))
    previous = saved.get('force_zero', {}).get('offset_N', 0.0)
    offset = current['offset_N']
    if (not isinstance(previous, (int, float)) or not math.isfinite(previous)
            or not math.isfinite(offset) or previous != offset):
        raise ForceZeroMismatch('力置零基准与上次记录不一致，不能混合断点数据；请重新开始本项测量，已有记录保留')
    return True


def uses_position_table(job):
    """New workpieces use the table. A resumed legacy sweep keeps its original model."""
    folder = Path(job.folder)
    task_folder = folder.parent.parent if folder.parent.name == '分速度测量' else folder
    if task_folder.name != '六参数数据' or (folder == task_folder and not job.resume):
        return True
    metadata = folder/'原始数据/config.json'
    if metadata.is_file():
        saved = json.loads(metadata.read_text(encoding='utf-8-sig'))['config']
        return 'position_datum' in saved or 'position_zero_rad' in saved
    return False


class TestJob(threading.Thread):
    def __init__(self, engine, task, recipe, folder, emit, resume=False, *, speed_sweep=False, vector_config=None, angle_checkpoint=None, fixed_hall_speed=False, current_only=False):
        super().__init__(daemon=True, name='production-'+task)
        validate_task(recipe, task)
        self.engine, self.task = engine, task
        self.recipe, self.folder = copy.deepcopy(recipe), Path(folder)
        self.emit = emit
        self.resume = resume
        self.current_only = current_only
        if current_only and task != 'thrust_scan':
            raise ValueError('仅推力系数测量支持按原位置补测力和电流')
        self.fixed_hall_speed = fixed_hall_speed
        self.angle_checkpoint = angle_checkpoint
        self.checkpoint_pause = False
        self.vector_config = copy.deepcopy(vector_config)
        self.speed_sweep = speed_sweep and task == 'hall'
        self.cancel = threading.Event()
        self.state, self.error, self.result = 'pending', '', None
        self.active_run = None
        self.stop_worker = None
        self.stop_errors = []
        self.retryable = task not in ('hall', 'elec_alignment', 'thrust_scan')
        self.node_retests = 0
        self.node_speeds = ()
        self.node_retests_exhausted = False

    def log(self, message):
        self.emit('log', str(message))

    def status(self, message, current=0, total=0):
        if self.node_retests:
            speed = self.node_speeds[self.node_retests]
            message = f'实验 1 自动重测 {self.node_retests}/{len(self.node_speeds)-1} · {speed:g} mm/s · {message}'
        self.emit('progress', dict(task=self.task, message=message, current=current, total=total))

    def check(self):
        if self.cancel.is_set():
            raise Cancelled('操作者停止；已采集的原始记录保留')

    def request_stop(self):
        self.cancel.set()
        if self.task in ('elec_alignment', 'thrust_scan'):
            # The capture owner stops the stepper, verifies PWM/Iq shutdown and releases CAN.
            return
        if self.stop_worker is None:
            self.stop_worker = threading.Thread(target=self._stop_hardware, daemon=True, name='production-stop')
            self.stop_worker.start()

    def _stop_hardware(self):
        try:
            self.engine.stop(self)
        except Exception as exc:
            self.stop_errors.append(str(exc))
            self.log('停止请求异常：'+str(exc))

    def _thrust_scan(self):
        from prod_vector_scan import THRUST_ANGLES, capture_vectors, vector_scan_config
        from prod_thrust_scan import analyze_thrust_scan, save_thrust_analysis

        cfg = self.vector_config or vector_scan_config(self.recipe, self.engine.config['bench'], task=self.task)
        if tuple(cfg.get('angles_deg') or ()) != THRUST_ANGLES:
            raise ValueError('推力系数测量须依次使用 0°、30°、60°、90°')
        cfg = dict(cfg, experiment=self.task, motor_profile=self.recipe['profile'])
        raw = self.folder/'自动往返原始数据'
        from prod_vector_compensation import read_vector_capture

        def capture(parameters, destination, reference_rows=()):
            return capture_vectors(getattr(self.engine, 'bench', None), getattr(self.engine, 'can', None),
                parameters, destination, self.cancel, simulate=self.engine.simulated,
                simulated_origin=getattr(self.engine, 'origin_context', None), on_status=self.status,
                on_point=lambda row: self.emit('point', dict(task=self.task, row=row)), retest_rows=reference_rows)

        def origin():
            if self.engine.simulated:
                return tuple(getattr(self.engine, 'origin_context', None) or (0., 1))
            return self.engine.bench.reference_mm, self.engine.bench.axis_sign

        def analyze(rows, config, completed):
            self.check()
            config = dict(config, experiment=self.task, motor_profile=self.recipe['profile'])
            result, pairs = analyze_thrust_scan(rows, config, completed)
            result.update(raw_folder=raw.name, simulated=self.engine.simulated, scan_config=config)
            self.result = result
            return result, pairs

        if self.current_only:
            rows, config, completed = read_vector_capture(self.folder, thrust_scan=True, effective=False)
        elif self.resume:
            from prod_vector_resume import resume_vector_capture
            rows, completed, config = resume_vector_capture(self.folder, cfg, origin(), self.engine.simulated,
                capture, self.status, on_retained=lambda rows: self.emit('vector_resume_points', dict(task=self.task, rows=rows)))
        else:
            rows, completed, config = capture(cfg, raw)
        self.status('正在检查四角度去回程力的水平错位，自动对齐并核对缺失的力和电流…')
        result, pairs = analyze(rows, config, completed)
        wanted = sorted(set(result['force_retest_angles']) |
                        {p['command_deg'] for p in result['current_retest']['points'] if p['status'] == '待补测'})
        if self.current_only or wanted:
            if self.current_only or self.resume:
                from prod_vector_resume import thrust_continuation_config
                cfg = thrust_continuation_config(cfg, config)
            validate_force_zero_resume(self.folder, self.engine.force_zero_metadata(), task=self.task)
            if any(config.get(k) != cfg.get(k) for k in ('angles_deg', 'node', 'pwm', 'speed_mm_s', 'start_mm', 'end_mm')):
                raise ValueError('补测角度、节点、PWM、速度或行程与原测量不一致')
            if origin() != (config['scale_zero_absolute_mm'], config['scale_coordinate_sign']):
                raise ValueError('往返补测须使用原测量磁栅零点及方向')
        if wanted:
            from datetime import datetime
            from bench_current_retest import attempt
            result.update(measurement_complete=False, quality_valid=False)
            save_json(self.folder/'结果.json', result)
            self.check()
            self.status(f"以 {cfg['speed_mm_s']:g} mm/s 自动补测缺失力或电流："+'、'.join(f'{angle:g}°' for angle in wanted))
            supplement = dict(cfg, retest_angles=wanted, current_attempt_base=1+max((attempt(r) for r in rows), default=0))
            capture(supplement, raw/('电流补测_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')), rows)
            self.check()
            rows, config, completed = read_vector_capture(self.folder, thrust_scan=True, effective=False)
            result, pairs = analyze(rows, config, completed)
        if result['force_retest_angles'] or result['current_retest']['pending']:
            angles = '、'.join(f'{a:g}°' for a in result['force_retest_angles'])
            issues = ([angles+' 往返数据仍缺失'] if angles else [])
            if result['current_retest']['pending']:
                issues.append(f"{result['current_retest']['pending']} 个原测位置仍缺电流")
            result.update(measurement_complete=False, quality_valid=False,
                          error='自动补测后'+'，'.join(issues)+'。已保留测点，可点击本项“继续”再次补测。')
        self.log(result['summary'])
        save_thrust_analysis(self.folder, result, pairs)
        if not result['measurement_complete']:
            save_json(self.folder/'结果.json', result)
            raise ValueError(result['error'])
        return result

    def _vector_scan(self):
        cfg_in = self.vector_config or {}
        if not cfg_in or cfg_in.get('calibration_schema') == 'kb_b_sweep_v1' or 'angles_deg' in cfg_in:
            from prod_kb_sweep import kb_sweep_config, resume_sweep_options, run_kb_b_sweep
            cfg = (cfg_in if 'angles_deg' in cfg_in
                   else kb_sweep_config(self.recipe, self.engine.config['bench'],
                                        thrust_cfg=self.engine.config.get('thrust_test'),
                                        **(resume_sweep_options(self.folder) if self.resume else {})))
            result = run_kb_b_sweep(
                getattr(self.engine, 'bench', None),
                getattr(self.engine, 'can', None),
                self.recipe,
                cfg,
                self.folder,
                self.cancel,
                resume=self.resume,
                simulate=self.engine.simulated,
                simulated_origin=getattr(self.engine, 'origin_context', None),
                on_status=self.status,
                on_point=lambda row: self.emit('point', dict(task=self.task, row=row)),
                on_curve=lambda curve: self.emit('kb_curve', curve),
            )
            if self.engine.simulated:
                receipt = result['kb_flash_receipt']
                node = self.recipe['motor_id']
                self.engine.simulated_flash['group9_kb', node] = receipt
                self.engine.simulated_flash['group11_lut', node] = receipt.get('elec_lut') or {'enabled': False}
            self.check()
            self.result = result
            return result
        from collections import defaultdict
        from prod_vector_scan import capture_vectors, vector_scan_config
        from prod_vector_analysis import ANGLES, LEGS, analyze_vector_scan, save_vector_analysis
        from prod_vector_reprocess import pending_vector_result
        cfg = self.vector_config or vector_scan_config(self.recipe, self.engine.config['bench'])
        from prod_fixed_angle import apply_fit, read_fit
        if 'fixed_angle' not in cfg:
            raise ValueError('本工件尚未选定用于电角度标定的霍尔位置补偿表')
        raw = self.folder / '自动往返原始数据'
        checkpoint = self.angle_checkpoint
        if self.resume:
            from prod_angle_resume import begin_attempt, inspect_checkpoint
            origin = ((getattr(self.engine, 'origin_context', None) or (0.,1)) if self.engine.simulated
                      else (self.engine.bench.reference_mm,self.engine.bench.axis_sign))
            checkpoint = checkpoint or inspect_checkpoint(self.folder,cfg,origin,self.engine.simulated)
            self.status(checkpoint.describe(cfg))
            raw = begin_attempt(self.folder,checkpoint,cfg,origin,self.engine.simulated)
        rows, completed, config = capture_vectors(getattr(self.engine, 'bench', None),
            getattr(self.engine, 'can', None), cfg, raw, self.cancel,
            simulate=self.engine.simulated, simulated_origin=getattr(self.engine, 'origin_context', None),
            on_status=self.status, checkpoint=checkpoint,
            on_point=lambda row: self.emit('point', dict(task=self.task, row=row)))
        self.check()
        self.status('正在校验八矢量往返采样并准备齿槽力和摩擦力校正…')
        result = analyze_vector_scan(rows, config, completed)
        qualified = defaultdict(set)
        for row in rows:
            if (row.get('scan_id') in completed and row.get('kind') == 'excited'
                    and row.get('valid') is True and row.get('cruise') is True
                    and row.get('current_A', 0.) >= config['min_current_A']):
                qualified[row['command_deg'], row['leg']].add(row['absolute_position_mm'])
        result['measurement_complete'] = (set(completed) == set(range(1, 17)) and all(
            len(qualified[angle, leg]) >= 7 for angle in ANGLES for leg in LEGS))
        result = apply_fit(pending_vector_result(result), read_fit(raw, config))
        self.result = result
        result['raw_folder'] = raw.relative_to(self.folder).as_posix()
        result['simulated'] = self.engine.simulated
        result['scan_config'] = config
        by_leg = defaultdict(list)
        for row in rows:
            if row.get('valid_pair', True) and row.get('kind') != 'baseline':
                by_leg[row['scan_id']].append(row)
        result['force_preview'] = [
            {key: row.get(key) for key in ('command_deg', 'leg', 'position_mm', 'net_force_N')}
            for leg in by_leg.values() for row in leg[::max(1, (len(leg)+95)//96)]]
        save_vector_analysis(self.folder, result, simulated=self.engine.simulated, rows=rows)
        if not result['fit']['valid']:
            save_json(self.folder/'结果.json', result)
            raise ValueError(result['fit']['reason'])
        if not result.get('measurement_complete'):
            save_json(self.folder/'结果.json', result)
            raise ValueError('八矢量往返采样不完整，每个角度去、回程均需至少七个有效匀速位置')
        return result

    def _measure_hall(self):
        from prod_force_sweep import pass_recipe, run_sweep
        setup_path = self.folder/'测试配置.json'
        setup = json.loads(setup_path.read_text(encoding='utf-8-sig'))
        self.node_speeds, self.node_retests = hall_node_attempt(self.recipe, setup)
        if self.resume:
            check_hall_node_resume(self.folder)
            if self.node_retests:
                self.recipe = pass_recipe(self.recipe, self.node_speeds[self.node_retests])
                if pending_hall_node_retry(self.folder):
                    self.resume = False
        while True:
            self.check()
            speed = self.node_speeds[self.node_retests]
            try:
                result = run_sweep(self) if self.speed_sweep else self.engine.measure(self)
            except PositionNodeError as exc:
                reason = str(exc)
                attempt = self.node_retests + 1
                save_json(self.folder/NODE_FAILURE_FILE, dict(attempt=attempt, speed_mm_s=speed, reason=reason))
                self.log(f'实验 1 第 {attempt} 轮（{speed:g} mm/s）节点检查失败。{reason}')
                self.check()
                if attempt == len(self.node_speeds):
                    self.node_retests_exhausted = True
                    raise ValueError(f'实验 1 第 {attempt} 轮（{speed:g} mm/s）节点检查仍失败，停止实验。{reason}') from exc
            else:
                if self.node_retests:
                    result.update(position_node_retests=self.node_retests,
                                  position_node_initial_speed_mm_s=self.node_speeds[0], recipe=self.recipe)
                return result

            # Reject the entire capture (including all passes of a resumed legacy sweep).
            archived = archive_category(self.folder)
            self.folder.mkdir()
            self.node_retests += 1
            next_speed = self.node_speeds[self.node_retests]
            self.recipe = pass_recipe(self.recipe, next_speed)
            setup.pop('force_speeds_mm_s', None)
            setup.pop('hall_reference_speed_mm_s', None)
            setup.update(recipe=self.recipe, position_node_initial_speed_mm_s=self.node_speeds[0],
                         position_node_retests=self.node_retests)
            save_json(setup_path, setup)
            self.speed_sweep = False
            self.resume = False
            self.active_run = None
            message = f'{reason}。实验 1 从 {speed:g} 降至 {next_speed:g} mm/s，重新定位并测量（重测 {self.node_retests}/{len(self.node_speeds)-1}）。'
            self.log(f'{message} 上一轮记录已保存至 {archived}')
            self.emit('hall_node_retry', dict(message=message, speed=next_speed))

    def run(self):
        self.measurement_started = time.monotonic()
        self.state = 'running'
        try:
            self.check()
            force_zero = self.engine.force_zero_metadata()
            reuse_setup = self.resume or self.current_only
            if reuse_setup:
                if self.task == 'thrust_scan':
                    result_file = self.folder/'结果.json'
                    if self.current_only and result_file.is_file():
                        self.result = json.loads(result_file.read_text(encoding='utf-8-sig'))
                    reuse_setup = validate_force_zero_resume(self.folder, force_zero, task=self.task)
                    if self.current_only and not reuse_setup:
                        raise ForceZeroMismatch('缺少原推力测量的配置，无法按原测点补测')
                else:
                    empty_angle = (self.task == 'elec_alignment' and not (self.folder/'测试配置.json').exists()
                                   and not (self.folder/'自动往返原始数据').exists()
                                   and not (self.folder/'电角度续测.json').exists())
                    reuse_setup = not empty_angle
                    if reuse_setup:
                        validate_force_zero_resume(self.folder, force_zero)
            plan_settings = {}
            if self.speed_sweep:
                from prod_force_sweep import SPEEDS, REFERENCE, pass_recipe
                self.recipe = pass_recipe(self.recipe, REFERENCE)
                plan_settings = dict(force_speeds_mm_s=list(SPEEDS), hall_reference_speed_mm_s=REFERENCE)
            if not reuse_setup:
                save_json(self.folder/'测试配置.json', dict(recipe=self.recipe,task=self.task,
                          simulated=self.engine.simulated,force_zero=force_zero,**plan_settings))
            if self.task == 'elec_alignment':
                self.result = self._vector_scan()
            elif self.task == 'thrust_scan':
                self.result = self._thrust_scan()
            elif self.task == 'hall':
                if getattr(self, 'board_check', None):
                    from prod_board_position import run_validation
                    self.result = run_validation(self)
                else:
                    self.result = self._measure_hall()
            else:
                self.result = self.engine.measure(self)
            self.result['force_zero'] = force_zero
            self.check()
            self.status('正在保存曲线与结果…')
            if self.task in ('elec_alignment', 'thrust_scan') or getattr(self,'board_check', None):
                save_json(self.folder/'结果.json', self.result)
            else:
                export_measurement(self.folder,self.task,self.result,self.recipe,self.engine.simulated)
            self.check()
            if self.speed_sweep:
                from prod_sequence import result_ready
                ready, reason = result_ready('hall', self.result, self.folder)
                if not ready:
                    raise ValueError('三档结果未完整保存：'+reason)
            self.state = 'completed'
        except (Cancelled, InterruptedError) as exc:
            from prod_fixed_angle import AnglePaused
            self.checkpoint_pause = isinstance(exc,AnglePaused)
            self.state, self.error = 'stopped', str(exc)
        except Exception as exc:
            self.state, self.error = 'failed', str(exc)
            self.stop_errors.extend(getattr(exc, 'stop_errors', ()))
            self.unconfirmed_pwm_target = getattr(exc, 'unconfirmed_pwm_target', None)
            self.retryable = self.retryable and getattr(exc, 'retryable', True)
            import traceback
            self.log(traceback.format_exc(limit=5))
        finally:
            if self.stop_worker:
                self.stop_worker.join(timeout=5)
                if self.stop_worker.is_alive():
                    self.stop_errors.append('停止线程尚未退出，不能开始下一项')
            if self.stop_errors:
                self.state = 'failed'
                for reason in dict.fromkeys(self.stop_errors):
                    if reason and reason not in self.error:
                        self.error += ('；' if self.error else '') + reason
            try:
                save_json(self.folder/'运行状态.json', dict(state=self.state,error=self.error,task=self.task,
                          simulated=self.engine.simulated,raw_data_preserved=True,retryable=self.retryable))
            except Exception as exc:
                self.state = 'failed';self.error += '；运行状态保存失败：'+str(exc)
            self.measurement_finished = time.monotonic()
            self.emit('finished', self)


def force_result(rows, expected=None, tolerance=.03, *, align=True):
    dynamic = any(row.get('acquisition_mode') == 'continuous_position_trigger' for row in rows)
    alignment = None
    if dynamic and align:
        from prod_force_alignment import auto_align_force
        alignment = auto_align_force(rows)
        pairs = alignment['pairs']
    else:
        pairs = roundtrip_pairs(rows, position_tolerance_mm=tolerance)
    return _force_result_from_pairs(pairs, expected, dynamic, alignment)


def _force_result_from_pairs(pairs, expected, dynamic, alignment=None):
    summary = pair_summary(pairs)
    good = [p for p in pairs if p['status']=='已配对']
    if not good:
        raise ValueError('没有可配对的有效去程/回程力数据；原始记录已保留')
    cog = [p['cogging_force_N'] for p in good]
    friction = [p['friction_force_N'] for p in good]
    boundary_count = sum(pair['status']==STATUS_OUTSIDE_COMMON for pair in pairs) if dynamic else 0
    valid = summary['paired']+boundary_count==summary['total'] and (expected is None or summary['total']==expected)
    effective_range = [min(p['target_stroke_mm'] for p in good), max(p['target_stroke_mm'] for p in good)]
    notes = []
    if boundary_count:
        notes.append(f'首末 {boundary_count} 个网格超出往返共同实测范围，不外推，仅计算有效范围 {effective_range[0]:g}～{effective_range[1]:g} mm')
    if not valid:
        notes.append('部分测点缺失或无效，全行程结果需复测')
    alignment_note = ''
    if alignment is not None:
        if alignment['status'] == 'applied':
            alignment_note = (f"自动水平对齐：去程 {alignment['outbound_shift_mm']:+.4f} mm，"
                              f"回程 {alignment['return_shift_mm']:+.4f} mm；按对齐后的共同位置计算")
        elif alignment['status'] == 'unreliable':
            valid = False
            alignment_note = '自动对齐未通过：'+alignment['reason']+'；当前保留未对齐参考结果，需复核'
        else:
            alignment_note = '自动对齐检查：'+alignment['reason']
        notes.append(alignment_note)
    result = dict(pairs=pairs, quality_valid=valid, counts=summary,
                acquisition_mode='continuous_position_trigger' if dynamic else 'stationary',
                effective_range_mm=effective_range,boundary_excluded_points=boundary_count,
                cogging_peak_to_peak_N=max(cog)-min(cog),
                friction_mean_abs_N=sum(abs(v) for v in friction)/len(friction),
                notes=notes,
                method=('连续往返，磁栅每 0.3 mm 触发一次独立读力。核实磁栅位置的新读数参与配对，匀速状态另行记录；按两程实际位置插值到共同测点，仅在相邻有效样本之间计算，不外推或跨漏点；齿槽力=(去程+回程)/2，动摩擦力=(去程-回程)/2；保留有符号原始力' if dynamic else
                        '每点停稳测量；相同实测位置配对；齿槽力=(去程+回程)/2，摩擦力=(去程-回程)/2；保留有符号原始力'),
                summary=f"有效配对 {summary['paired']}/{summary['total']} 点；齿槽力峰峰值 {max(cog)-min(cog):.4f} N；"
                        f"平均摩擦力幅值 {sum(abs(v) for v in friction)/len(friction):.4f} N"+
                        (f"；边界 {boundary_count} 点不外推，有效范围 {effective_range[0]:g}～{effective_range[1]:g} mm" if boundary_count else ''))
    if alignment is not None:
        result['raw_pairs'] = alignment['raw_pairs']
        result['alignment'] = {key:value for key,value in alignment.items() if key not in ('pairs', 'raw_pairs')}
        if alignment['status'] == 'measured_position':
            result['method'] += '；两段行程均支持按磁栅实测位置配对，水平平移量为 0 mm'
        else:
            result['method'] += '；按力曲线估计位置差，去回程各向中间移动 50%，在共同有效位置重新插值配对'
        result['summary'] += '\n'+alignment_note
    return result


def unaligned_hall_result(result, folder=None):
    """Restore the original force calculation for viewing, without saving files."""
    result = copy.deepcopy(result)
    previous = result.get('force') or {}
    if not previous.get('alignment'):
        return result
    expected = previous.get('counts', {}).get('total')
    rows = None
    path = Path(folder)/'原始数据/force_points.csv' if folder is not None else None
    if path is not None and path.is_file():
        from prod_dynamic_sampling import read_analysis_force_rows
        rows = read_analysis_force_rows(path)
        force = force_result(rows, expected, align=False)
    elif isinstance(previous.get('raw_pairs'), list) and previous['raw_pairs']:
        force = _force_result_from_pairs(previous['raw_pairs'], expected, True)
    else:
        raise ValueError('该记录没有可恢复的原始力数据，无法显示未对齐计算结果')
    return _with_hall_force(result, previous, force, expected, rows)


def spatial_hall_result(result, folder, *, recalculate=False, only_if_coverage_stale=False):
    """Use the completed capture's position-aligned force pairs for historical views."""
    from prod_force_alignment import ALGORITHM, ALIGNMENT_REVISION, MODE
    reviewed = review_saved_hall_coverage(folder, result)
    if only_if_coverage_stale and reviewed is result:
        return result
    result = reviewed
    previous = result.get('force') or {}
    if not previous:
        return result
    mode = previous.get('acquisition_mode') or result.get('acquisition_mode')
    if mode and mode != MODE:
        return result
    path = Path(folder)/'原始数据/force_points.csv'
    if not path.is_file():
        return result
    from hashlib import sha256
    digest = sha256(path.read_bytes())
    review = Path(folder)/'力测点速度复核.json'
    if review.is_file():
        digest.update(review.read_bytes())
        digest.update((path.parent/'raw_scale.csv').read_bytes())
        digest.update((path.parent/'config.json').read_bytes())
    fingerprint = digest.hexdigest()
    cached = previous.get('alignment') or {}
    if (not recalculate and cached.get('revision') == ALIGNMENT_REVISION and cached.get('algorithm') == ALGORITHM
            and cached.get('input_sha256') == fingerprint):
        return result
    from prod_dynamic_sampling import read_analysis_force_rows
    expected = (previous.get('counts', {}).get('total')
                or (result.get('sampling_coverage') or {}).get('planned_per_leg'))
    rows = read_analysis_force_rows(path)
    if not any(row.get('acquisition_mode') == MODE for row in rows):
        return result
    force = force_result(rows, expected)
    force['alignment']['input_sha256'] = fingerprint
    return _with_hall_force(copy.deepcopy(result), previous, force, expected, rows)


_COVERAGE_WARNING = '采样数据不足：有效力值、去回配对及霍尔覆盖均须达到 90%；请降低速度后重测本项'


def _show_sampling_coverage(result):
    warning = _COVERAGE_WARNING
    result['summary'] = (result.get('summary') or '').removeprefix(warning+'\n')
    result['notes'] = [note for note in (result.get('notes') or []) if note != warning]
    if not result['sampling_coverage']['sufficient']:
        result['quality_valid'] = False
        result['notes'].append(warning)
        result['summary'] = warning+'\n'+result['summary']


def review_saved_hall_coverage(folder, result):
    """Repair old summaries that counted continuous telemetry frames as Hall triggers."""
    saved = result.get('sampling_coverage') or {}
    force = result.get('force') or {}
    mode = result.get('acquisition_mode') or force.get('acquisition_mode')
    expected = saved.get('planned_per_leg')
    if not isinstance(expected, int) or expected <= 0:
        if saved or mode != 'continuous_position_trigger':
            return result
        planned_triggers = result.get('hall_planned_points')
        expected = (planned_triggers // 2 if isinstance(planned_triggers, int) and planned_triggers % 2 == 0
                    else (force.get('counts') or {}).get('total'))
        if not isinstance(expected, int) or expected <= 0:
            updated = dict(result, sampling_coverage={'sufficient': False})
            _show_sampling_coverage(updated)
            return updated
    planned = expected * 2
    cached = saved.get('hall_recorded')
    count = result.get('hall_recorded_points')
    if isinstance(cached, int) and 0 <= cached <= planned and count in (None, cached):
        return result
    raw = Path(folder)/'原始数据'
    if not isinstance(count, int) or not 0 <= count <= planned:
        import csv
        try:
            with (raw/'hall_step_points.csv').open(encoding='utf-8-sig', newline='') as handle:
                ids = {int(row['point_index']) for row in csv.DictReader(handle)}
            count = len(ids) if all(1 <= point <= planned for point in ids) else 0
        except (OSError, ValueError, KeyError, csv.Error):
            count = 0
    updated = dict(result, hall_recorded_points=count)
    from prod_dynamic_sampling import coverage, coverage_from_counts, read_analysis_force_rows
    csv_path = raw/'force_points.csv'
    if csv_path.is_file() and 'paired' in (force.get('counts') or {}):
        updated['sampling_coverage'] = coverage(read_analysis_force_rows(csv_path), expected, force, updated)
    else:
        counts = saved.get('force_valid_per_leg') or {}
        updated['sampling_coverage'] = coverage_from_counts(
            {leg: counts.get(leg, 0) for leg in ('outbound', 'return')}, expected,
            saved.get('valid_pairs', 0), max(1, saved.get('pair_denominator', expected)), count)
    if saved.get('sufficient') is False and updated['sampling_coverage']['sufficient']:
        updated['quality_valid'] = bool(result.get('hall_quality_valid') and force.get('quality_valid'))
    else:
        updated['quality_valid'] = bool(result.get('quality_valid'))
    _show_sampling_coverage(updated)
    return updated


def _with_hall_force(result, previous, force, expected, rows):
    result['force'] = force
    summary = result.get('summary', '')
    old_summary = previous.get('summary', '')
    result['summary'] = (summary.replace(old_summary, force['summary'], 1) if old_summary and old_summary in summary
                         else force['summary'])
    result['notes'] = [note for note in result.get('notes', []) if not note.startswith('力测量：')]
    result['notes'] += ['力测量：'+note for note in force.get('notes', [])]
    result['quality_valid'] = bool(result.get('hall_quality_valid', result.get('quality_valid', False))
                                  and force['quality_valid'])
    coverage = result.get('sampling_coverage')
    if coverage and expected and rows is not None:
        from prod_dynamic_sampling import coverage as measure_coverage
        result['sampling_coverage'] = measure_coverage(rows, expected, force, result)
        _show_sampling_coverage(result)
    elif coverage and expected and all(key in coverage for key in
            ('force_valid_per_leg', 'hall_recorded', 'hall_planned')):
        coverage['valid_pairs'] = force['counts']['paired']
        coverage['pair_denominator'] = max(1, expected-force['boundary_excluded_points'])
        minimum = coverage.get('minimum_fraction', .9)
        coverage['sufficient'] = (all(v/expected >= minimum for v in coverage['force_valid_per_leg'].values())
            and coverage['valid_pairs']/coverage['pair_denominator'] >= minimum
            and minimum <= coverage['hall_recorded']/max(1, coverage['hall_planned']) <= 1)
        _show_sampling_coverage(result)
    return result


def finish_result(task, result):
    if task == 'hall':
        out, back = result['metrics']['outbound'], result['metrics']['return_validation']
        result['summary'] = (f"同工件坐标 · 去程拟合 RMSE {out['before']['rmse_mm']:.4f} → {out['after']['rmse_mm']:.4f} mm\n"
                             f"回程独立验证 RMSE {back['before']['rmse_mm']:.4f} → {back['after']['rmse_mm']:.4f} mm")
        if result.get('position_lut'):
            table = result['position_lut']
            nodes = f"{len(table['offset_um'])} 个节点"
            if full_table := result.get('full_position_lut'):
                nodes = f"本地 {full_table['count']} 点，组 10 下发前 {table['count']} 点"
            result['summary'] = f"组 10 位置表 · {nodes} · 步距 0.1 mm"
        board_table = result.get('alignment_position_lut') or result.get('position_lut') or {}
        if limited := board_table.get('alignment_range'):
            start, end = limited['stroke_mm']
            result['summary'] += f"\n板端组 10 使用回折前的 {board_table['count']} 点一维表，实验三有效行程 {start:g} 至 {end:g} mm。"
        if result.get('hall_partial_fit'):
            coverage = result.get('phase_coverage_cycles', {})
            result['summary'] += (
                f"\n实际霍尔覆盖 去程 {coverage.get('outbound', 0):.3f} 周期、"
                f"回程 {coverage.get('return', 0):.3f} 周期：已按有效测点完成局部拟合")
        if not result.get('position_lut') and (note := medium_hall_return_note(result)):
            result['summary'] += '\n'+note
        elif not result['limits_configured']:
            result['notes'].append('未配置产品误差公差，不判定产品合格')
        if result.get('skipped_count'):
            result['summary'] += f"\n已跳过 {result['skipped_count']} 个测点；曲线与拟合仅使用有效采样"
        if result.get('hall_missing_count'):
            result['summary'] += (f"\n霍尔按 {result['hall_recorded_points']}/{result['hall_planned_points']} "
                                  f"个真实测点拟合，缺少 {result['hall_missing_count']} 点；未补值，完整性需复核")
    return result


def refresh_hall_result(folder,result,settings):
    """Recompute derived views of a saved result read-only; never rewrite captured ADC."""
    from prod_position_lut import recorded_lut_point_limit, recorded_review_options
    result=copy.deepcopy(spatial_hall_result(result, folder))
    try:
        saved_fit = any(result.get(k) for k in ('position_lut', 'alignment_position_lut', 'host_adc_path'))
        fresh = analyze_capture(Path(folder)/'原始数据', 'hall', settings, lut_point_limit=recorded_lut_point_limit(result),
                                size_by_stroke='lut_requested_points' in result or not saved_fit,
                                **(recorded_review_options(result) if saved_fit else {}))
        fresh = finish_result('hall', fresh)
        for key in ('position_lut', 'host_adc_path', 'alignment_position_lut', 'lut_point_limit', 'lut_requested_points',
                    'full_position_lut', 'lut_hall_points', 'group10_review', 'firmware_lut_metrics', 'rail_end_truncation',
                    'validation_stroke_mm', 'coefficients', 'firmware_coefficients', 'board_coefficients',
                    'board_firmware_coefficients', 'parameter_reference', 'board_replay_max_difference_mm',
                    'metrics_absolute', 'phase_coverage_cycles', 'hall_partial_fit', 'fit_scope', 'hall_fit_error', 'hall_node_error'):
            if key not in fresh:
                result.pop(key, None)
        result.update(fresh)
        result['hall_fitted']=True;result['hall_quality_valid']=fresh['quality_valid']
    except (PositionNodeError, WeakHallSignalError) as exc:
        # Keep the independent force measurement and capture identity when reopening history.
        for key in ('position_lut', 'alignment_position_lut', 'host_adc_path', 'lut_point_limit', 'lut_requested_points',
                    'full_position_lut', 'lut_hall_points', 'group10_review', 'metrics', 'series',
                    'firmware_lut_metrics', 'rail_end_truncation', 'validation_stroke_mm',
                    'coefficients', 'firmware_coefficients', 'board_coefficients', 'board_firmware_coefficients'):
            result.pop(key, None)
        result.update(exc.capture, hall_fitted=False, hall_quality_valid=False, quality_valid=False,
                      hall_fit_error=str(exc), notes=[str(exc)], summary=str(exc))
        if isinstance(exc, PositionNodeError):
            result['hall_node_error'] = True
        else:
            result.pop('hall_node_error', None)
    except (OSError,ValueError,KeyError,TypeError) as exc:
        from prod_calibration import reference_hall_result
        if result.get('metrics'):
            result=finish_result('hall',reference_hall_result(result))
        else:
            result.update(getattr(exc, 'capture', {}))
            result.update(hall_fitted=False, hall_fit_error=str(exc), notes=[],
                          summary='霍尔位置标定失败：'+str(exc))
        result['quality_valid']=False;result['hall_quality_valid']=False
        result.setdefault('notes',[]).append('历史原始 ADC 无法重新核验：'+str(exc))
    if result.get('force'):
        result['summary']=result['force']['summary']+'\n'+result['summary']
        result['quality_valid']=result['hall_quality_valid'] and result['force']['quality_valid']
    cover = result.get('sampling_coverage')
    if cover and result.get('hall_recorded_points') is not None and result.get('force'):
        from prod_dynamic_sampling import coverage, read_analysis_force_rows
        path = Path(folder)/'原始数据/force_points.csv'
        if path.is_file():
            rows = read_analysis_force_rows(path)
            result['sampling_coverage'] = coverage(rows, cover['planned_per_leg'], result['force'], result)
            _show_sampling_coverage(result)
    if result.get('speed_sweep'):
        from prod_force_sweep import CAPTION
        result['summary']='已完成三档往返：'+CAPTION+'。\n'+result['summary']
    return result


def combined_result(folder,settings,force_rows,expected,tolerance,*,fit_hall=True):
    from bench_hall_resume import read_skipped_points
    skipped = read_skipped_points(folder)
    try:force=force_result(force_rows,expected,tolerance)
    except ValueError as exc:
        pairs=roundtrip_pairs(force_rows,position_tolerance_mm=tolerance)
        force=dict(pairs=pairs,counts=pair_summary(pairs),quality_valid=False,
                   notes=[str(exc)],summary='齿槽力 / 摩擦力无法计算：'+str(exc))
    raw_points = Path(folder)/'force_points.csv'
    if force.get('alignment') and raw_points.is_file() and not (raw_points.parent.parent/'力测点速度复核.json').exists():
        # Opening a freshly saved capture should reuse the exact official force pairs.
        from hashlib import sha256
        try:
            force['alignment']['input_sha256'] = sha256(raw_points.read_bytes()).hexdigest()
        except OSError:
            pass  # The display cache is optional for a completed measurement.
    receipt_path = Path(folder)/'result.json'
    retests = json.loads(receipt_path.read_text(encoding='utf-8-sig')).get('current_retests', []) if receipt_path.is_file() else []
    if not fit_hall:
        from prod_dynamic_sampling import coverage
        return dict(force=force, sampling_coverage=coverage(force_rows, expected, force, {}),
                    passive_current_retests=retests)
    try:
        result=finish_result('hall',analyze_capture(folder,'hall',settings))
        result['hall_fitted']=True
        result['hall_quality_valid']=result['quality_valid']
    except PositionNodeError:
        raise
    except (OSError, ValueError, KeyError, TypeError) as exc:
        result=dict(getattr(exc, 'capture', {}), hall_fitted=False, hall_quality_valid=False,
                    hall_fit_error=str(exc), notes=['霍尔位置标定失败：'+str(exc)],
                    summary='霍尔位置标定失败：'+str(exc))
        if skipped:
            result['summary'] += f'\n已跳过 {len(skipped)} 个测点；缺失点不参与拟合'
    result.update(skipped_count=len(skipped), skipped_points=skipped)
    if retests:
        result['passive_current_retests'] = retests
        recovered = sum(item['status'] == '已补测' for item in retests)
        result['notes'].append(f'断电电流缺测 {len(retests)} 点，在原位置时间窗内已补测 {recovered} 点。')
    result['force']=force
    result['quality_valid']=result['hall_quality_valid'] and force['quality_valid']
    result['notes']+=['力测量：'+note for note in force.get('notes',[])]
    result['summary']=force['summary']+'\n'+result['summary']
    dynamic = any(row.get('acquisition_mode') == 'continuous_position_trigger' for row in force_rows)
    result['acquisition_mode']='continuous_position_trigger' if dynamic else 'stationary'
    if dynamic:
        from prod_dynamic_sampling import coverage
        from prod_dynamic_route import KEY, start_endpoint, route_label
        result[KEY] = start_endpoint(settings)
        result['measurement_route'] = route_label(settings)
        result['summary'] = result['measurement_route']+'\n'+result['summary']
        result['sampling_coverage'] = coverage(force_rows, expected, force, result)
        _show_sampling_coverage(result)
    result['measurement_mode']=('连续一去一回；磁栅每 0.3 mm 即时读取单个力值，同步记录霍尔原始帧；端点静止样本不计入动摩擦；供电接通、驱动输出关闭并校验电流' if dynamic else
                                '同一往返、同一停稳窗口采集力和霍尔；供电接通、驱动输出关闭并校验电流')
    return result


class RealMeasurements:
    simulated = False
    def __init__(self, config, bench, can):
        self.config, self.bench, self.can = config, bench, can

    def force_zero_metadata(self):
        return self.bench.service.force_zero_metadata()

    def stop(self, job):
        errors = []
        if self.can and self.can.client:
            self.can.client.end_power_session()
            try: self.can.disable_dut()
            except Exception as exc: errors.append(str(exc))
        if self.bench.running:
            try: self.bench.service.stop_motion().result(2)
            except Exception as exc: errors.append(str(exc))
        if errors: raise RuntimeError('；'.join(errors))

    def _config(self, recipe, kind='force_test'):
        cfg = dict(self.config[kind])
        cfg.update(start_mm=0., end_mm=recipe['end_mm'], cycles=1, allow_arrival_correction=True,
                   speed_mm_s=float(self.config['bench']['move_speed_mm_s']),
                   force_limit_N=self.config['bench'].get('force_limit_N'))
        return cfg

    def _complete(self, job, run):
        if run.state == 'failed':
            job.retryable = job.retryable and getattr(run, 'retryable', True)
            raise RuntimeError(run.error or '采集失败')
        job.check()
        if run.state != 'completed':
            raise Cancelled(run.error or '采集已停止')

    def _move(self, job, target, label='定位', check_can=None):
        from datetime import datetime
        from bench_travel import ManualMove
        job.check()
        cfg=self._config(job.recipe)
        if job.task == 'hall':
            cfg['arrival_mm'] = float(job.recipe['settings']['hall_arrival_mm'])
        self.bench.mechanics().check_position(target)
        mechanics,_ = self.bench.prepare_motion(cfg['speed_mm_s'])
        job.status(f'正在定位到 {target:g} mm')
        repeated = getattr(job, 'speed', None) is not None or getattr(job, 'node_retests', 0)
        if job.resume or (repeated and (job.folder/label).exists()):
            # A pending retry may already have positioning logs but no raw capture yet.
            label=f"{label}_续测{datetime.now().strftime('%H%M%S_%f')}"
        class CheckedMove(ManualMove):
            def check(inner):
                if check_can:check_can()
                return super().check()
        run=CheckedMove(self.bench.service,mechanics,cfg,job.folder/label,job.log)
        run.cancel=job.cancel;job.active_run=run
        run.execute(target)
        self._complete(job,run)

    def measure(self, job):
        if job.task == 'hall':
            job.retryable = False
        if not self.bench.running or self.bench.reference_mm is None:
            raise RuntimeError('请先连接台架并设置当前工件的相对零点')
        self.bench.mechanics().check_position(job.recipe['end_mm'])
        job.check()
        if job.task == 'thrust':
            self.can.check()
            return self._thrust(job)
        if job.task=='hall':
            self.can.disable_and_verify(limit_A=float(job.recipe['settings']['current_zero_limit_A']))
            return self._hall(job)
        if self.can and self.can.running:
            self.can.client.end_power_session()
            self.can.disable_dut()
        if job.task == 'force':
            return self._force(job)
        raise ValueError('未知测量项目')

    def _hall(self, job):
        from bench_force_response import capture_force_response
        from prod_dynamic_resume import require_force_response_checkpoint
        raw = job.folder/'原始数据'
        if job.resume:
            # Check the previous attempt before the new report can overwrite it.
            require_force_response_checkpoint(raw)
        def record_response(report):
            save_json(job.folder/'测力响应设置.json', report)
            if (report.get('capture_started') and (raw/'config.json').is_file()
                    and (report['status'] == 'active' or report.get('postcheck_status'))):
                save_json(raw/'force_response_check.json', report)
                if report.get('postcheck_status') == 'failed' and not (raw/'force_response_invalid.json').exists():
                    save_json(raw/'force_response_invalid.json', report)
        job.status('读取测力变送器当前滤波和采样档位…')
        with capture_force_response(self.bench.service, job.check, job.log,
                record=record_response) as response:
            try:
                return self._hall_capture(job, response)
            except PositionNodeError as exc:
                # Finish the normal force-response postcheck before permitting new motion.
                node_error = exc
        raise node_error

    def _hall_capture(self, job, response):
        from prod_dynamic_capture import DynamicCombinedCapture, validate_dynamic_config, MODE
        from bench_hall_position import SourceHallPosition, source_profile, profile_with_params
        from bench_travel import stable_scale
        job.retryable = False
        recipe=job.recipe; settings=recipe['settings']
        limit=float(settings['passive_current_limit_counts'])
        check=lambda:self.can.check_passive_hall(limit)
        check()
        small_hall_firmware = bool(recipe['small_firmware'] or
                                   (recipe['profile'] == 'small' and recipe['motor_id'] == 2))
        profile=source_profile(recipe['motor_id'],small_hall_firmware)
        board_check = getattr(job, 'board_check', None)
        if isinstance(board_check, dict):
            if 'verified_hall' not in board_check:
                raise RuntimeError('本轮复测缺少已核对的组 6 参数，请重新复测')
            board_values = board_check['verified_hall']()
        else:
            board_values, board_source = self.can.read_hall_parameters()
            if board_source != 1:
                raise RuntimeError('板端尚未使用 Flash 霍尔参数；请先走完整行程采 ADC，再下发保存到 Flash 并校验')
        check_medium_hall_amplitudes(board_values[2:], recipe['profile'])
        profile=profile_with_params(profile,board_values)
        # The production fit consumes raw Sin/Cos.  Do not reject it merely
        # because the board-reported angle includes its existing nonlinear
        # calibration (the small-motor board exceeds the legacy 0.03 rad gate).
        hall_history = getattr(self.can, 'passive_hall_history', self.can.hall_history)
        SourceHallPosition(profile, verify_board_angle=False).update(hall_history()[-1])
        cfg=self._config(recipe)
        proof = None
        if uses_position_table(job):
            proof = getattr(self.bench, 'position_datum', None)
            info = self.can.position_info()
            if (not proof or proof['node'] != recipe['motor_id'] or proof['reference_mm'] != self.bench.reference_mm
                    or proof['axis_sign'] != self.bench.axis_sign or info['datum'] != proof['datum']
                    or info['zero_rad'] != proof['zero_rad']):
                raise ValueError('请移动到工件起点，重新设置并保存板端霍尔零点后再采集位置表')
            cfg.update(position_datum=info['datum'], position_zero_rad=info['zero_rad'])
        # Keep the actual sensor settings for resumption and multi-speed comparisons.
        cfg['force_response'] = dict(version=1, filter=response['filter_active'],
                                     rate_raw=response['rate_raw'],
                                     timestamp_policy='continuous_wire_midpoint_v1')
        from prod_dynamic_route import KEY, start_endpoint, starting_position, require_start, route_label
        cfg[KEY] = start_endpoint(settings)
        cfg.update(hall_parameters=list(board_values),hall_parameters_source='Flash',step_mm=.3,acquisition_mode=MODE,
                   speed_mm_s=float(settings.get('dynamic_force_speed_mm_s',1.)),dwell_s=0.,pair_gap_s=float(settings['pair_gap_s']),speed_tolerance=.2,stale_s=1.,
                   physical_power_off_confirmed=False,power_supply_on_confirmed=True,drive_output_disabled_verified=True,
                   combined_force_hall=True,can_motor_id=recipe['motor_id'],motor_size=recipe['motor_size'],
                    small_firmware=small_hall_firmware,plot_scale_sign=1,comparison_position_source='source',
                   verify_board_angle=False,
                   step_settle_s=0.,step_sample_s=0.,settle_s=0.,sample_s=0.,
                    step_stability_mm=.02,arrival_mm=float(settings['hall_arrival_mm']),
                    scale_block_recovery=False,skip_no_progress_point=False,
                    board_hall_zero_angle_rad=getattr(hall_history()[-1], 'hall_zero_angle_rad', None))
        # Include the current coordinate frame in preflight, before returning to zero.
        cfg.update(scale_reference_mm=self.bench.reference_mm,coordinate_sign=self.bench.axis_sign,
                   passive_current_limit_counts=limit)
        from prod_motion_origin import motion_origin
        cfg['motion_origin']=motion_origin(self.bench.service,self.bench.mechanics())
        if cfg['motion_origin'] is None:
            raise RuntimeError('缺少工件零点的步进交叉参考，请核对并设置工件零点后开始测量')
        validate_dynamic_config(cfg,self.bench.mechanics())
        from prod_dynamic_sampling import measure_capacity, available_speed, require_speed, save_report
        from prod_dynamic_speed import resolve_speed
        job.status('静止检测磁栅与测力采样能力…')
        def sampling_check():
            job.check(); check()
        capacity = measure_capacity(self.bench.service, sampling_check)
        save_report(capacity)
        save_json(job.folder/'采样能力检测.json', capacity)
        maximum = available_speed(asdict(self.bench.mechanics()),
                                  [asdict(e) for e in self.bench.service.endpoints], capacity)
        if job.fixed_hall_speed:
            require_speed(resolve_speed(cfg['speed_mm_s'], asdict(self.bench.mechanics())), maximum)
        if proof is not None and not within_zero_tolerance(proof.get('adc_rebase_at_mm', 0.)):
            if getattr(job, 'board_check', None):
                raise ValueError('复测不能重算板端零点，请恢复制表时的基准后再试')
            from prod_hall_setup import align_workpiece_zero_after_adc
            proof = align_workpiece_zero_after_adc(self, job, proof, check)
            info = self.can.position_info()
            if info['datum'] != proof['datum'] or info['zero_rad'] != proof['zero_rad']:
                raise ValueError('工件零点重算后，板端位置基准回读不一致')
            cfg.update(position_datum=info['datum'], position_zero_rad=info['zero_rad'],
                       board_hall_zero_angle_rad=info['zero_rad'])
        cfg['sampling_capacity'] = capacity
        job.log(f"每 0.3 mm 采样的估算速度为 {maximum:g} mm/s，本轮运动指令为 {cfg['actual_speed_mm_s']:g} mm/s")
        from prod_dynamic_speed import position_timeout_s
        cfg['point_timeout_s'] = position_timeout_s(
            cfg['end_mm']-cfg['start_mm'], cfg['actual_speed_mm_s'], cfg['point_timeout_s'])
        resume = None
        if job.resume:
            from prod_dynamic_resume import load_resume
            resume = load_resume(job.folder/'原始数据', config=cfg, mechanics=self.bench.mechanics(),
                                 profile=profile, force_zero=self.force_zero_metadata(), simulated=False)
            from prod_motion_origin import restore_motion_origin
            restore_motion_origin(self.bench.service, self.bench.mechanics(),
                                  resume.saved_config['config'].get('motion_origin'))
            for row in restore_preview(resume.rows, resume.samples, asdict(profile), resume.force_rows,
                                       current_limit=limit, require_raw_frames=True):
                job.emit('point',dict(task=job.task,row=row))
        job.status(route_label(cfg)+'；先定位到测量起点')
        self._move(job,starting_position(cfg),check_can=check)
        job.check();check()
        def origin_check():
            job.check();check()
            return self.bench.snapshot()
        cfg.update(require_start(stable_scale(self.bench.service,check=origin_check),cfg))
        validate_dynamic_config(cfg,self.bench.mechanics())
        mechanics,actual=self.bench.prepare_motion(cfg['speed_mm_s'],allow_lower_start_stop=True)
        cfg['start_stop_adjustment']=copy.deepcopy(self.bench.last_start_stop_adjustment)
        cfg['actual_speed_mm_s']=actual
        cfg['nominal_trigger_period_s']=.3/actual
        def point(row):
            job.status(f"{'去程' if row['direction']=='outbound' else '回程'}连续采集 · {row['magnetic_relative_mm']:.3f} mm",row['point_index'],cfg['planned_points'])
            if getattr(job, 'board_check', None):
                return
            job.emit('point',dict(task=job.task,row=preview_point(row,run.preview_samples,
                asdict(profile),run.force_rows[-1],current_limit=limit,require_raw_frames=True)))
        run=DynamicCombinedCapture(self.bench.service,mechanics,cfg,job.folder/'原始数据',
                            hall_history,check,self.can.disable_dut,job.log,point,resume=resume,
                             check_hall_nodes='position_datum' in cfg and getattr(job, 'fit_hall', True))
        run.cancel=job.cancel;job.active_run=run
        # A rejected preflight must not overwrite the previous segment's proof.
        # Mark an actual capture attempt before any resumed files can be changed.
        response['capture_started'] = True
        if (job.folder/'原始数据/config.json').is_file():
            save_json(job.folder/'原始数据/force_response_check.json', response)
        if getattr(job, 'board_check', None) and recipe['profile'] == 'medium':
            with self.can.position_comparison(job, limit) as (fmt, check_position):
                run.can_check = check_position
                run.config['position_feedback_format'] = fmt
                run.execute()
        else:
            run.execute()
        self._complete(job,run)
        if getattr(job, 'board_check', None):
            job.status('复测完成，正在核对板端表并同步磁栅位置…')
            return {}
        job.status('采集完成，正在计算…')
        return combined_result(job.folder/'原始数据',settings,run.force_rows,cfg['planned_points']//2,cfg['arrival_mm'],
                               fit_hall=getattr(job,'fit_hall',True))

    def _force(self, job):
        from bench_force_static import ForceStatic, validate_static_force_config, pulse_plan
        cfg=self._config(job.recipe);cfg['physical_power_off_confirmed']=True
        validate_static_force_config(cfg,self.bench.mechanics())
        mechanics,actual=self.bench.prepare_motion(cfg['speed_mm_s']);cfg['actual_speed_mm_s']=actual
        total=2*(len(pulse_plan(0.,cfg['end_mm'],mechanics))+1)
        def point(row):
            job.status(f"{'去程' if row['direction']=='outbound' else '回程'}测力 · {row['target_stroke_mm']:.3f} mm",row['point_index'],total)
            job.emit('point',dict(task='force',row=row))
        run=ForceStatic(self.bench.service,mechanics,cfg,job.folder/'原始数据',job.log,point)
        run.cancel=job.cancel;job.active_run=run
        rows=run.execute()
        pairs=roundtrip_pairs(rows,position_tolerance_mm=cfg['arrival_mm'])
        write_csv(job.folder/'齿槽力_摩擦力.csv',pairs,PAIR_FIELDS)
        self._complete(job,run)
        result=force_result(rows,run.total_points//2,cfg['arrival_mm'])
        result['actual_range_mm']=[min(r['position_mm'] for r in rows if r.get('valid_pair')),
                                   max(r['position_mm'] for r in rows if r.get('valid_pair'))]
        return result

    def _thrust(self, job):
        from datetime import datetime
        from prod_thrust import ThrustRun
        from bench_rated_thrust import iq_counts, validate_config
        recipe=job.recipe;cfg=self._config(recipe,'thrust_test')
        cfg['current_zero_limit_A']=float(recipe['settings']['current_zero_limit_A'])
        for current in recipe['iq_levels_A']:iq_counts(current,cfg['a_per_count'])
        validate_config(cfg,self.bench.mechanics(),moving=True)
        context=dict(reference_mm=self.bench.reference_mm,axis_sign=self.bench.axis_sign,
                     mechanics=asdict(self.bench.mechanics()),config=cfg)
        checkpoint=ThrustCheckpoint(job.folder,recipe,context,job.resume)
        job.result=checkpoint.partial_result()
        try:
            for index,(name,target) in enumerate(checkpoint.plan):
                saved=checkpoint.position(index)
                if saved['completed']:continue
                job.check();self.can.check();self.can.disable_dut()
                mechanics,_=self.bench.prepare_motion(cfg['speed_mm_s'])
                job.check();self.can.client.begin_power_session(job.cancel)
                done=[len(saved['levels'])]
                def row_event(row):
                    done[0]+=1
                    job.emit('point',dict(task='thrust',row=dict(row,position_name=name)))
                    status = (f"已跳过 {row['iq_set_A']:g} A：{row['note']}；继续下一档"
                              if row.get('skipped') else f"已采 {row['iq_set_A']:g} A")
                    job.status(f"{name} · {status}",index*len(recipe['iq_levels_A'])+done[0],len(checkpoint.plan)*len(recipe['iq_levels_A']))
                def level_event(levels,position,off):
                    checkpoint.commit(index,levels,position,off)
                    job.result=checkpoint.partial_result()
                if record_layout(job.folder) == 2:
                    folder=job.folder/f'位置{index+1}'/('原始数据_'+datetime.now().strftime('%H%M%S_%f'))
                else:
                    folder=job.folder/('位置_'+name+'_'+datetime.now().strftime('%H%M%S_%f'))
                run=ThrustRun(self.bench.service,mechanics,dict(cfg),folder,
                             client=self.can.client,hall_history=self.can.history,
                              can_check=self.can.check,
                             log=job.log,on_row=row_event,on_level=level_event,on_status=lambda s:job.status(name+' · '+s))
                run.cancel=job.cancel;job.active_run=run
                try:run.run_position(name,target,recipe['iq_levels_A'],previous_levels=saved['levels'])
                finally:self.can.client.end_power_session()
                self._complete(job,run)
                kt=fit_thrust(run.level_rows,min_points=len(recipe['iq_levels_A']),
                              min_span_a=cfg['kt_min_span_a'],min_r2=cfg['kt_min_r2'])
                checkpoint.complete_position(index,kt)
                job.result=checkpoint.partial_result()
                save_json(job.folder/'已完成位置.json',[p for p in checkpoint.data['positions'] if p['completed']])
        finally:
            checkpoint.data['state']='completed' if len(checkpoint.data['positions'])==len(checkpoint.plan) and all(p['completed'] for p in checkpoint.data['positions']) else 'interrupted'
            checkpoint.save()
            self.can.client.end_power_session()
            self.can.disable_dut()
        return thrust_result(checkpoint.data['positions'])


class SimMeasurements:
    simulated=True
    def __init__(self, config, delay=.001):
        self.config=config;self.delay=delay;self.position=0.
        self.simulated_flash = {}
        self.reset_force_zero()
        self.force_N=0.;self.iq_A=0.;self.phase_current_A=0.

    def reset_force_zero(self):
        self.force_zero_offset_N = 0.0
        self.force_zeroed_at = None

    @property
    def force_N(self):
        return self._force_raw_N-self.force_zero_offset_N

    @force_N.setter
    def force_N(self, value):
        self._force_raw_N = float(value)

    def force_zero_metadata(self):
        return dict(offset_N=self.force_zero_offset_N, zeroed_at=self.force_zeroed_at,
                    method='software; force_N = sensor_N - offset_N; simulated=True')

    def zero_force(self):
        if not math.isfinite(self._force_raw_N):
            raise ValueError('模拟力读数无效，未执行力置零')
        self.force_zero_offset_N = self._force_raw_N
        self.force_zeroed_at = time.time()
        return self.force_zero_metadata()

    def stop(self, job):
        pass

    def _wait(self, job):
        job.check()
        if self.delay: job.cancel.wait(self.delay)
        job.check()

    def measure(self, job):
        if job.task=='hall': return self._hall(job)
        if job.task=='force': return self._force(job)
        return self._thrust(job)

    def _hall(self, job):
        from prod_dynamic_capture import dynamic_targets, MODE
        from bench_hall_position import source_profile
        job.retryable = False
        r=job.recipe
        small_hall_firmware = bool(r['small_firmware'] or
                                   (r['profile'] == 'small' and r['motor_id'] == 2))
        p=source_profile(r['motor_id'],small_hall_firmware)
        simulated_params=getattr(self,'hall_parameters',{}).get((r['profile'],r['motor_id']))
        if simulated_params:
            from bench_hall_position import profile_with_params
            p=profile_with_params(p,simulated_params)
        points=[];samples=[];force_rows=[]
        cfg=dict(start_mm=0.,end_mm=r['end_mm'],cycles=1,combined_force_hall=True,
                 step_mm=.3,acquisition_mode=MODE,step_settle_s=0.,step_sample_s=0.,
                 speed_mm_s=float(r['settings'].get('dynamic_force_speed_mm_s',1.)))
        from prod_dynamic_route import KEY, start_endpoint, starting_position
        cfg[KEY] = start_endpoint(r['settings'])
        if uses_position_table(job):
            cfg.update(position_datum=getattr(self, 'position_generation', 0x4C550001), position_zero_rad=0.,
                       can_motor_id=r['motor_id'])
        targets=dynamic_targets(cfg)
        cfg['planned_points']=len(targets)
        from bench_stepper import Mechanics
        _,cfg['actual_speed_mm_s']=Mechanics(**self.config['bench']['mechanics']).speed(cfg['speed_mm_s'])
        cfg['nominal_trigger_period_s']=.3/cfg['actual_speed_mm_s']
        folder=job.folder/'原始数据'
        origin = list(getattr(self, 'origin_context', [0., 1]))
        metadata = dict(config=cfg, hall_position=dict(profile=asdict(p)), simulated=True,
                        simulated_hall_coordinate_version=2, resume_version=1, origin=origin,
                        bus=dict(force_zero=self.force_zero_metadata()))
        completed = 0
        segment = 0
        if job.resume:
            from prod_dynamic_resume import load_resume, prepare_files, resume_lead_in
            resume = load_resume(folder, config=cfg, profile=p, force_zero=self.force_zero_metadata(),
                                 simulated=True, origin=origin)
            prepare_files(resume)
            completed, segment = resume.completed, resume.segment
            points, samples, force_rows = resume.rows, resume.samples, resume.force_rows
            self.position = resume_lead_in(cfg, completed)
            for row in restore_preview(points, samples, asdict(p), force_rows,
                                       current_limit=float(r['settings']['passive_current_limit_counts'])):
                job.emit('point', dict(task=job.task, row=row))
        else:
            folder.mkdir()
            self.position = starting_position(cfg)
        metadata.update(capture_segment=segment, retained_points=completed)
        save_json(folder/'config.json', metadata)
        actual_pitch=p.pitch_mm*1.012
        # Simulate the independent continuous Hall/scale acquisition between force triggers.
        if 'position_datum' in cfg:
            dense = []
            legs = [('outbound', 0., r['end_mm']), ('return', r['end_mm'], 0.)]
            if cfg[KEY] == 'end': legs.reverse()
            for leg, start, end in legs:
                n = max(2, math.ceil(abs(end-start)/.025))
                for j in range(n+1):
                    x = start + (end-start)*j/n
                    angle = p.angle_sign*x*TWO_PI/actual_pitch
                    raw = p.angle_sign*(angle+.004*math.sin(2*angle))*p.pitch_mm/TWO_PI
                    phase = angle + .004*math.sin(2*angle)
                    dense.append(dict(direction=leg, raw_mm=raw, truth_mm=x, seq=len(dense)+1, t=len(dense)*.01,
                                      sin_raw=p.sin_offset+p.sin_amplitude*math.sin(phase),
                                      cos_raw=p.cos_offset+p.cos_amplitude*math.cos(phase)))
            csv_rows(folder/'position_lut_samples.csv', dense)
        capture_state='failed'
        try:
            for index,(cycle,direction,x) in enumerate(targets,1):
                if index <= completed:
                    continue
                self._wait(job);self.position=x
                # The decoder applies angle_sign to the physical Hall phase.
                # Generate that phase so decoded position and the scale share
                # the workpiece direction, keeping the simulated pitch error.
                phi=p.angle_sign*x*TWO_PI/actual_pitch
                phi+=.004*math.sin(2*phi)
                group=[]
                for k in range(1):
                    angle=phi
                    raw=p.angle_sign*angle*p.pitch_mm/TWO_PI
                    sample=dict(point_index=index,cycle=cycle,direction=direction,capture_segment=segment, sin_raw=p.sin_offset+p.sin_amplitude*math.sin(angle),
                                cos_raw=p.cos_offset+p.cos_amplitude*math.cos(angle),source_hall_angle_rad=math.atan2(math.sin(angle),math.cos(angle)),
                                source_hall_position_mm=raw,board_raw_position_mm=raw,comparison_magnetic_mm=x,magnetic_relative_mm=x,
                                iq_meas=0.,iq_ref=0.,ia_counts=0,ib_counts=0)
                    group.append(sample);samples.append(sample)
                point=dict(point_index=index,cycle=cycle,direction=direction,target_mm=x,magnetic_relative_mm=x,
                            acquisition_mode=MODE,step_mm=.3,capture_segment=segment,
                            plot_scale_sign=1,comparison_magnetic_mm=x,source_hall_position_mm=sum(v['source_hall_position_mm'] for v in group)/len(group),
                            hall_sin_raw_mean=sum(v['sin_raw'] for v in group)/len(group),
                            hall_cos_raw_mean=sum(v['cos_raw'] for v in group)/len(group),
                            hall_count=len(group))
                self.hall_adc_current=(point['hall_sin_raw_mean'],point['hall_cos_raw_mean'])
                points.append(point)
                force=simulated_passive_force(x, r['nominal_pitch_mm'], direction=='outbound')
                self.force_N=force;self.iq_A=0.
                force_row=dict(point_index=index,cycle=cycle,direction=direction,target_stroke_mm=x,position_mm=x,
                               force_N=self.force_N,force_unzeroed_N=force,force_zero_offset_N=self.force_zero_offset_N,
                               force_std_N='',force_samples=1,valid_pair=True,stationary=False,cruise=True,fresh_force=True,
                               acquisition_mode=MODE,step_mm=.3,force_seq=index,trigger_position_mm=x,capture_segment=segment)
                force_rows.append(force_row)
                job.status('模拟连续运动 · 磁栅触发即时测力',index,len(targets))
                job.emit('point',dict(task=job.task,row=preview_point(point,group,asdict(p),force_row,
                    current_limit=float(r['settings']['passive_current_limit_counts']))))
            capture_state='completed'
        finally:
            # Drop frames of the point that was being sampled when cancelled.
            accepted_indices={int(row['point_index']) for row in points}
            samples=[row for row in samples if int(row['point_index']) in accepted_indices]
            csv_rows(folder/'hall_step_points.csv',points);csv_rows(folder/'point_hall_samples.csv',samples)
            csv_rows(folder/'force_points.csv',force_rows)
            save_json(folder/'config.json',metadata)
            save_json(folder/'result.json',dict(state='stopped' if job.cancel.is_set() else capture_state,planned_points=len(targets),simulated=True))
        self.position=starting_position(cfg)
        return combined_result(folder,r['settings'],force_rows,len(targets)//2,float(r['settings']['hall_arrival_mm']),
                               fit_hall=getattr(job,'fit_hall',True))

    def _force(self, job):
        r=job.recipe
        length=abs(r['end_mm']);sign=1 if r['end_mm']>0 else -1
        count=math.ceil(length/.15);grid=[sign*min(i*.15,length) for i in range(count+1)]
        rows=[];folder=job.folder/'原始数据';folder.mkdir()
        try:
            for direction,positions in [('outbound',grid),('return',list(reversed(grid)))]:
                for x in positions:
                    self._wait(job);self.position=x
                    force=simulated_passive_force(x, r['nominal_pitch_mm'], direction=='outbound')
                    self.force_N=force
                    row=dict(point_index=len(rows)+1,cycle=1,direction=direction,target_stroke_mm=x,position_mm=x,
                             force_N=self.force_N,force_std_N=.005,valid_pair=True,stationary=True)
                    rows.append(row);job.emit('point',dict(task='force',row=row));job.status('模拟停稳测力',len(rows),2*len(grid))
        finally:
            csv_rows(folder/'force_points.csv',rows)
        result=force_result(rows,len(grid));write_csv(job.folder/'齿槽力_摩擦力.csv',result['pairs'],PAIR_FIELDS)
        return result

    def _thrust(self, job):
        r=job.recipe
        checkpoint=ThrustCheckpoint(job.folder,r,dict(simulated=True,origin=getattr(self,'origin_context',[0.,1])),job.resume)
        job.result=checkpoint.partial_result()
        try:
            for index,(name,target) in enumerate(checkpoint.plan):
                saved=checkpoint.position(index)
                if saved['completed']:continue
                self.position=target
                levels=list(saved['levels'])
                for current in r['iq_levels_A'][len(levels):]:
                    self._wait(job)
                    # A fresh zero-current baseline belongs to each simulated level.
                    baseline=.2 + .03*len(levels)
                    iq=current*.997
                    self.iq_A=iq;self.force_N=(7.5+index*.1)*iq+baseline
                    row=dict(iq_set_A=current,iq_A=iq,force_N=self.force_N,valid=True,note='模拟',position_mm=target,
                             baseline_method='per_current',baseline_force_N=baseline-self.force_zero_offset_N,
                             delta_force_N=self.force_N-(baseline-self.force_zero_offset_N),baseline_iq_A=0.,baseline_position_mm=target)
                    levels.append(row)
                    checkpoint.commit(index,levels,target,'模拟关闭已确认')
                    job.result=checkpoint.partial_result()
                    job.emit('point',dict(task='thrust',row=dict(row,position_name=name)))
                    job.status('模拟 '+name+' 测力',index*len(r['iq_levels_A'])+len(levels),len(checkpoint.plan)*len(r['iq_levels_A']))
                checkpoint.complete_position(index,fit_thrust(levels,min_points=len(levels)))
                save_json(job.folder/'已完成位置.json',[p for p in checkpoint.data['positions'] if p['completed']])
        finally:
            self.iq_A=0.
            checkpoint.data['state']='completed' if len(checkpoint.data['positions'])==len(checkpoint.plan) and all(p['completed'] for p in checkpoint.data['positions']) else 'interrupted'
            checkpoint.save()
        return thrust_result(checkpoint.data['positions'])


TWO_PI=2*math.pi
