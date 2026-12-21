"""Hardware-free sequencing and result gates for the production experiments.

The controller never moves a motor or sets an operator confirmation.  The UI
owns preflight checks, job creation and retry scheduling.  Associate the token
returned by ``begin_task`` with each worker and return it to ``finish`` so a
delayed completion cannot advance a newer attempt.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

from prod_fixed_angle import (FIGURE, KB_B_SWEEP_SCHEMA, KB_SWEEP_SCHEMA, TRIALS, SCHEMA as FIXED,
                              VECTOR_SCHEMAS, require_fixed_period_k)
from prod_analysis import VECTOR_THRUST_FORMULA_VERSION, vector_thrust_coefficient
from prod_recipes import TASKS


ORDER = tuple(TASKS)
AUTO_TASKS = ORDER
HALL_COEFFICIENTS = ('C0_MM', 'C1', 'A2_MM', 'B2_MM', 'A4_MM', 'B4_MM')


class SequenceController:
    """A small deterministic state machine, independent of Tk and devices."""

    def __init__(self, max_retries=3):
        if not isinstance(max_retries, int) or isinstance(max_retries, bool) or max_retries < 0:
            raise ValueError('续测次数必须是非负整数')
        self.max_retries = max_retries
        self.states = dict.fromkeys(ORDER, 'pending')
        self.retries = dict.fromkeys(AUTO_TASKS, 0)
        self.current = None
        self.single_task = None
        self.single_current_retest = False
        self.pending_single_check = None
        self.phase = 'idle'
        self.error = ''
        self._serial = 0
        self._attempt = None

    @property
    def active(self):
        return self.phase in ('waiting', 'running', 'retry', 'dialog', 'manual')

    def reset(self):
        """Forget the previous recipe's display state without reusing tokens.

        This controller owns no hardware. The caller must cancel outstanding
        work and invalidate its connection evidence before resetting the view.
        Keep the monotonic attempt serial so a late old completion cannot match
        the first worker started for the new recipe.
        """
        self.states = dict.fromkeys(ORDER, 'pending')
        self.retries = dict.fromkeys(AUTO_TASKS, 0)
        self.current = self.single_task = self._attempt = None
        self.single_current_retest = False
        self.pending_single_check = None
        self.phase, self.error = 'idle', ''
        return 'idle'

    def start(self):
        if self.active:
            raise RuntimeError('已有流程进行中，请先停止当前流程')
        self.single_task = None
        self.single_current_retest = False
        self.pending_single_check = None
        self.states = dict.fromkeys(ORDER, 'pending')
        self.states[ORDER[0]] = 'active'
        self.retries = dict.fromkeys(AUTO_TASKS, 0)
        self.current, self.error = ORDER[0], ''
        self.phase = 'waiting'
        self._attempt = None
        return 'start_next'

    def continue_at(self, task, completed=()):
        """Enter an unfinished node using results already validated by the UI.

        This only restores controller state. Firmware, physical checks and
        saved-data validation remain the caller's responsibility. A fresh
        continuation never authorizes an old worker's completion token.
        """
        if self.active:
            raise RuntimeError('已有流程进行中，请先停止当前流程')
        if task not in ORDER:
            raise ValueError('未知实验节点')
        try:
            done = set(completed)
        except TypeError as exc:
            raise ValueError('已完成实验节点列表无效') from exc
        if not done.issubset(ORDER):
            raise ValueError('已完成列表包含未知实验节点')
        if task in done:
            raise ValueError('当前实验已完成，不能作为未完成节点继续')
        if not set(ORDER[:ORDER.index(task)]).issubset(done):
            raise ValueError('前序实验尚未全部完成并通过结果检查')
        self.single_task = None
        self.single_current_retest = False
        self.pending_single_check = None
        self.states = {name: 'done' if name in done else 'pending' for name in ORDER}
        self.states[task] = 'active'
        self.retries = dict.fromkeys(AUTO_TASKS, 0)
        self.current, self.error, self._attempt = task, '', None
        self.phase = 'waiting'
        return 'start_next'

    def start_single(self, task, completed=(), *, current_only=False):
        """Run one node independently, retaining any other completed results.

        Firmware and physical checks remain the UI's responsibility. A pause
        or retry retains this single-node scope, even without any prior results.
        """
        if self.active:
            raise RuntimeError('已有流程进行中，请先停止当前流程')
        if task not in ORDER:
            raise ValueError('未知实验节点')
        try:
            done = set(completed)
        except TypeError as exc:
            raise ValueError('已完成实验节点列表无效') from exc
        if not done.issubset(ORDER):
            raise ValueError('已完成列表包含未知实验节点')
        self.states = {name: 'done' if name in done else 'pending' for name in ORDER}
        self.states[task] = 'active'
        self.retries = dict.fromkeys(AUTO_TASKS, 0)
        self.current, self.error, self._attempt = task, '', None
        self.phase = 'waiting'
        self.single_task = task
        self.single_current_retest = current_only
        self.pending_single_check = None
        return 'start_next'

    def cancel(self, reason='操作者停止流程'):
        self.phase, self.error = 'cancelled', str(reason)
        self._attempt = None
        return 'cancelled'

    def begin_task(self, task=None):
        task = self.current if task is None else task
        if self.pending_single_check or task != self.current or task not in AUTO_TASKS or self.phase not in ('waiting', 'retry'):
            raise RuntimeError('当前节点尚不能启动采集')
        self._serial += 1
        self._attempt = self._serial
        self.phase, self.error = 'running', ''
        return self._attempt

    def finish(self, task, state, error='', ready=True, token=None, retryable=True):
        if (task != self.current or self.phase != 'running'
                or (token is not None and token != self._attempt)):
            return 'ignore'
        if state not in ('completed', 'failed', 'stopped'):
            return 'ignore'
        self._attempt = None
        if state == 'completed':
            if not ready:
                self.phase = 'error'
                self.error = str(error) or '测量已结束，但所需拟合结果或结果图不完整'
                return 'error'
            if task == self.single_task and task in ('hall', 'phase_hall'):
                # Capture and verification belong to the same single experiment.
                self.pending_single_check = task
                self.phase, self.error = 'waiting', ''
                return 'verify_hall' if task == 'hall' else 'verify_comp'
            return self._advance_after(task)
        self.error = str(error) or ('测量已中断' if state == 'stopped' else '测量失败，未提供具体原因')
        if not retryable:
            self.phase = 'error'
            return 'error'
        if self.retries[task] < self.max_retries:
            self.retries[task] += 1
            self.phase = 'retry'
            return 'retry'
        self.phase = 'error'
        self.error = f'已自动从断点续测 {self.max_retries} 次，仍无法完成：{self.error}'
        return 'error'

    @property
    def single_hall_pending(self):
        return self.pending_single_check == 'hall'

    @property
    def single_phase_pending(self):
        return self.pending_single_check == 'phase_hall'

    @property
    def stage_task(self):
        if self.single_phase_pending:
            return 'phase_comp'
        return 'phase_hall' if self.single_hall_pending else self.current

    def finish_single_check(self, task):
        if (task not in ('hall', 'phase_hall') or self.current != task or self.single_task != task
                or self.pending_single_check != task or self.phase != 'waiting'):
            raise RuntimeError('当前没有等待完成的单项回读或复测')
        self.pending_single_check = None
        return self._advance_after(task)

    def finish_hall_check(self):
        return self.finish_single_check('hall')

    def retry_current(self, restart=False):
        """Accept explicit recovery after a pause or error; never start hardware."""
        if self.current not in ORDER or self.phase not in ('dialog', 'error', 'cancelled'):
            raise RuntimeError('当前没有等待处理的失败实验')
        if restart and self.current in self.retries:
            self.retries[self.current] = 0
        self.phase, self.error = 'waiting', ''
        self._attempt = None
        return 'start_next'

    def complete_manual(self):
        """Call only after the operator successfully saves/ends the manual round."""
        if self.current != 'elec_alignment' or self.phase != 'manual':
            return 'ignore'
        return self._advance_after('elec_alignment')

    def _advance_after(self, task):
        """Choose the next unfinished node without starting its hardware."""
        self.states[task] = 'done'
        self.error, self._attempt = '', None
        self.current = (None if self.single_task == task else
                        next((name for name in ORDER[ORDER.index(task)+1:]
                              if self.states[name] != 'done'), None))
        if self.current is None:
            self.phase = 'completed'
            return 'completed'
        self.states[self.current] = 'active'
        self.phase = 'waiting'
        return 'start_next'


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _series_ready(series, numeric_keys, *, both_directions=False):
    if not isinstance(series, dict):
        return False
    lengths = []
    for key in numeric_keys:
        values = series.get(key)
        if not isinstance(values, (list, tuple)) or not values or not all(_finite(v) for v in values):
            return False
        lengths.append(len(values))
    if len(set(lengths)) != 1:
        return False
    if both_directions:
        directions = series.get('direction', ())
        if (not isinstance(directions, (list, tuple)) or len(directions) != lengths[0]
                or not all(isinstance(value, str) for value in directions)
                or not {'outbound', 'return'}.issubset(directions)):
            return False
    return True


def _files_ready(folder, names):
    try:
        for name in names:
            file = folder / name
            if not file.is_file() or file.stat().st_size == 0:
                return False, '结果文件缺失或为空：' + name
    except OSError as exc:
        return False, '无法读取结果文件：' + str(exc)
    return True, ''


def result_ready(task, result, folder, *, use_recorded_thrust_window=False):
    """Check that every required fit and chart exists, ignoring fit quality.

    This gate applies to current production-format hall/thrust outputs.  A low
    R², a partial Hall fit or ``quality_valid=False`` does not prevent passing;
    absent/NaN coefficients, empty plot data, insufficient dynamic sampling
    coverage and failed exports do.
    """
    if task not in ('elec_alignment', 'hall', 'phase_hall', 'thrust_scan', 'thrust'):
        return False, '该实验没有自动拟合检查规则：' + str(task)
    if not isinstance(result, dict) or not result:
        return False, '尚未生成实验结果'
    if folder is None:
        return False, '尚未生成实验结果目录'
    try:
        folder = Path(folder)
    except (TypeError, ValueError):
        return False, '实验结果目录无效'
    if task == 'thrust_scan':
        if result.get('force_retest_angles'):
            return False, '原测角度仍缺往返测力数据'
        if (result.get('current_retest') or {}).get('pending'):
            return False, '仍有原测位置待补测电流'
        try:
            raw = json.loads((folder/'自动往返原始数据'/'result.json').read_text(encoding='utf-8-sig'))
        except (OSError, ValueError) as exc:
            return False, '无法核验本轮往返和关断记录：'+str(exc)
        if (not isinstance(raw, dict) or raw.get('state') != 'completed' or
                raw.get('complete_scans') != result.get('complete_scans') or
                raw.get('shutdown_confirmed') is not True or raw.get('stop_confirmed') is not True):
            return False, '原始记录未确认全部往返完成、励磁关闭和步进停稳'
        from prod_thrust_scan import EXPORTS, PEAK_WINDOWS_MM, SCHEMA
        from prod_vector_scan import THRUST_ANGLES
        peaks = result.get('angle_peaks') or []
        window = result.get('peak_window_mm')
        expected_angles = THRUST_ANGLES
        scan_config = result.get('scan_config')
        profile = scan_config.get('motor_profile') if isinstance(scan_config, dict) else None
        profile = profile or result.get('motor_profile')
        if profile is not None and not isinstance(profile, str):
            return False, '推力系数结果中的电机规格无效'
        expected_window = PEAK_WINDOWS_MM.get(profile)
        if window is None and expected_window and not use_recorded_thrust_window:
            return False, '该电机规格的取峰区间尚未应用，请恢复工件记录以重新计算'
        if window is not None:
            skipped = result.get('skipped_angles')
            valid_bounds = (isinstance(window, (list,tuple)) and len(window)==2 and all(_finite(v) for v in window)
                            and window[0] < window[1])
            matches = use_recorded_thrust_window or any(window == list(bounds) for motor, bounds in PEAK_WINDOWS_MM.items()
                                                        if profile is None or motor == profile)
            if (not valid_bounds or not matches or not isinstance(skipped, list)
                    or any(not isinstance(p, dict) or p.get('command_deg') not in THRUST_ANGLES
                           or not p.get('skip_reason') for p in skipped)):
                return False, '取峰区间与电机规格不符，或无峰角度的记录不完整'
            excluded = {p['command_deg'] for p in skipped}
            if len(excluded) != len(skipped):
                return False, '无峰角度有重复记录'
            expected_angles = [a for a in THRUST_ANGLES if a not in excluded]
        if (result.get('measurement_schema') != SCHEMA
                or result.get('measurement_complete') is not True or result.get('complete_scans') != list(range(1, 2 * len(THRUST_ANGLES) + 1))
                or not peaks or len(peaks) != len(expected_angles)):
            return False, result.get('error') or '给定角度的峰值或无峰记录尚未完成'
        for angle, peak in zip(expected_angles, peaks):
            if (not isinstance(peak, dict) or peak.get('command_deg') != angle or not all(_finite(peak.get(k))
                    for k in ('position_mm', 'forward_force_N', 'reverse_force_N', 'mean_force_N'))):
                return False, f'{angle}° 的峰值记录不完整'
            if window and not window[0] <= peak['position_mm'] <= window[1]:
                return False, f'{angle}° 的推力峰值超出规定的取峰区间'
            force = (peak['forward_force_N'] + peak['reverse_force_N'])/2
            if (result.get('all_measured_forces') and peak.get('kt_N_per_A') is None
                    and peak != result.get('selected_peak') and math.isclose(force, peak['mean_force_N'])):
                continue
            if not all(_finite(peak.get(k)) for k in ('forward_current_A','reverse_current_A','mean_current_A','kt_N_per_A')):
                return False, f'{angle}° 的峰值电流待补测'
            current = (peak['forward_current_A'] + peak['reverse_current_A'])/2
            if (current <= 0 or min(peak['forward_current_A'], peak['reverse_current_A']) < 0
                    or not math.isclose(force, peak['mean_force_N']) or not math.isclose(current, peak['mean_current_A'])
                    or not math.isclose(force/current, peak['kt_N_per_A'])):
                return False, f'{angle}° 的去回程力、电流与推力系数记录不一致'
        if result.get('selected_peak') != max(peaks, key=lambda p: p['mean_force_N']):
            return False, '最终取值与有效角度的平均力极大值不一致'
        return _files_ready(folder, [*EXPORTS, '自动往返原始数据/points.csv'])
    if task == 'phase_hall':
        if result.get('state') != 'completed':
            return False, '电流对霍尔影响尚未完成'
        try:
            from prod_position_protocol import extract_current_comp_groups
            extract_current_comp_groups(result)
        except Exception as exc:
            return False, '电流补偿参数尚未有效生成：' + str(exc)
        return _files_ready(folder, ['结果.json', 'points.csv', 'linear_fits.csv',
                                     'linear_fits.json', 'current_vs_hall_all.png'])
    if task == 'elec_alignment' and result.get('calibration_schema') == KB_B_SWEEP_SCHEMA:
        if (result.get('measurement_complete') is not True
                or not all(_finite(result.get(k)) for k in ('best_b_deg', 'best_k_board', 'best_b_board', 'best_net_force_N'))
                or not (result.get('scan') or [])):
            return False, result.get('error') or 'Kx+B 电角度 B 扫参尚未完成'
        try:
            require_fixed_period_k(result)
        except ValueError as exc:
            return False, str(exc)
        files = ['结果.json', 'B扫参汇总.csv', 'B扫参曲线.png']
        preflight = result.get('preflight_flash') or {}
        if preflight.get('alignment_range'):
            from prod_position_lut import alignment_stroke
            scan = result.get('scan_config') or {}
            try:
                stroke = alignment_stroke(result['recipe'], preflight)
            except (KeyError, TypeError, ValueError):
                return False, '局部板表的来源或有效行程无效'
            if [scan.get('start_mm'), scan.get('end_mm')] != stroke:
                return False, '电角度标定的实际扫描行程与局部板表不符'
        if (result.get('scan_config') or {}).get('b_reference') in ('candidate_deg', 'ruler_zero'):
            receipt = result.get('kb_flash_receipt') or {}
            if (not receipt.get('verified') or not receipt.get('from_flash')
                    or receipt.get('k_rad_per_mm') != result['best_k_board']
                    or receipt.get('b_rad') != result['best_b_board']):
                return False, '标定 K/B 尚未通过 Flash 组 9 回读校验'
            files.append('电角度KB写板回读.json')
        return _files_ready(folder, files)
    if task == 'elec_alignment' and result.get('calibration_schema') == KB_SWEEP_SCHEMA:
        from prod_kb_sweep import SWEEP_ANGLE_FIG, SWEEP_TRIALS_CSV
        fit = result.get('fit') or {}
        thrust_fit = result.get('thrust_fit') or {}
        positions = result.get('positions') or []
        if fit.get('valid') is not True or fit.get('method') != KB_SWEEP_SCHEMA or not fit.get('points_detail'):
            return False, fit.get('reason') or '扫参法电角度标定尚未生成有效 K/B'
        if not (_finite(fit.get('slope_zeroed_rad_per_mm')) and _finite(fit.get('intercept_at_zero_rad'))):
            return False, '扫参法缺少有效的弧度制 K/B 参数'
        if thrust_fit.get('valid') is not True or len(positions) != 8:
            return False, thrust_fit.get('reason') or '八位置闭环推力系数尚未全部生成'
        for idx, pos in enumerate(positions, 1):
            kt = (pos or {}).get('kt') or {}
            if not isinstance(pos, dict) or pos.get('completed') is not True or not all(
                    _finite(kt.get(k)) for k in ('kt_N_per_A', 'intercept_N', 'r2')):
                return False, f'位置 {idx} 推力系数尚未完成有效拟合'
        req_files = [
            '结果.json', 'fit.json', SWEEP_TRIALS_CSV, '电角度峰值.csv',
            '八位置推力系数.csv', '八位置电流档位.csv', '推力系数拟合.json',
            f'{SWEEP_ANGLE_FIG}.png', '电角度拟合残差.png', '位置推力系数.png', '扫描力曲线.png',
        ] + [f'位置{i}/曲线.png' for i in range(1, 9)]
        return _files_ready(folder, req_files)
    if task == 'elec_alignment':
        from prod_angle_resume import capture_dir
        from prod_vector_reprocess import MARKER
        try:
            raw_folder = capture_dir(folder)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            return False, '无法读取电角度续测记录：'+str(exc)
        if (folder/MARKER).exists():
            return False, '校正结果尚未完整保存，请恢复工件记录以重新生成'
        compensation = result.get('force_compensation')
        if compensation is not None and (not isinstance(compensation, dict) or compensation.get('state') != 'applied'):
            return False, (compensation.get('reason') if isinstance(compensation, dict) else '') or '尚未生成经 1 mm/s 基线校正的八点推力系数'
        fixed = result.get('calibration_schema') == FIXED
        if fixed:
            fit = result.get('fit') or {}
            if fit.get('valid') is not True or fit.get('method') != FIXED or not fit.get('points_detail'):
                return False, fit.get('reason') or '定点扫角未获得有效偏置'
            ready, reason = _files_ready(raw_folder, [TRIALS])
            if not ready:
                return False, reason
        if (result.get('calibration_schema') not in VECTOR_SCHEMAS
                or result.get('measurement_complete') is not True
                or result.get('complete_scans') != list(range(1, 17))
                or not ((result.get('fit') or {}).get('valid') or (result.get('fit') or {}).get('reason'))
                or not (result.get('thrust_fit') or {}).get('valid')):
            return False, result.get('error') or '电角度或推力系数尚未成功拟合'
        points = result.get('thrust_points') or []
        valid_angles = set(range(0, 360, 45))
        if (not 4 <= len(points) <= 8 or any(not isinstance(p, dict) or not all(
                _finite(p.get(k)) for k in ('position_mm', 'kt_N_per_A', 'command_deg', 'opposite_deg'))
                for p in points)
                or len({p['command_deg'] % 360 for p in points}) != len(points)
                or not {p['command_deg'] % 360 for p in points}.issubset(valid_angles)
                or any((p['opposite_deg'] - p['command_deg']) % 360 != 180 for p in points)):
            return False, '同位置峰谷推力结果不足（至少需要 4 个有效电角度位置）'
        version = result.get('thrust_formula_version', 1)
        if type(version) is not int or version not in (1, VECTOR_THRUST_FORMULA_VERSION):
            return False, '无法核验该版本的八位置推力系数公式'
        for point in points:
            force, opposite, current = (point.get(k) for k in ('peak_force_N', 'opposite_force_N', 'mean_current_A'))
            if (not all(_finite(v) for v in (force, opposite, current)) or current <= 0 or
                    not math.isclose(point['kt_N_per_A'], vector_thrust_coefficient(force, opposite, current, version), rel_tol=1e-8)):
                return False, '同位置峰谷、电流与推力系数记录不一致'
        try:
            raw = json.loads((raw_folder/'result.json').read_text(encoding='utf-8-sig'))
        except (OSError, ValueError) as exc:
            return False, '无法核验本轮往返和关断记录：'+str(exc)
        if (not isinstance(raw, dict) or raw.get('state') != 'completed' or
                raw.get('complete_scans') != result['complete_scans'] or
                raw.get('shutdown_confirmed') is not True or raw.get('stop_confirmed') is not True):
            return False, '原始记录未确认全部往返完成、励磁关闭和步进停稳'
        return _files_ready(folder, ['结果.json', 'fit.json', '八位置推力系数.csv', '八位置去回程峰谷.csv',
                                     '八位置推力系数拟合.csv', '电角度峰值.csv', '推力系数拟合.json',
                                     (FIGURE+'.png') if fixed else '电角度标定_磁栅.png', '位置推力系数.png', '扫描力曲线.png',
                                     raw_folder.resolve()/'points.csv'])
    files = ['结果.json', '测量曲线.png', '测量曲线.svg']
    if task == 'hall':
        from prod_workflow import spatial_hall_result
        try:
            result = spatial_hall_result(result, folder, only_if_coverage_stale=True)
        except (OSError, ValueError, TypeError, KeyError) as exc:
            return False, '历史采样记录无法核验：'+str(exc)
        if result.get('speed_sweep') or (folder/'三档往返.json').is_file():
            from prod_force_sweep import verify_exports
            try:
                verify_exports(folder, result)
            except (OSError, ValueError, TypeError, KeyError, IndexError) as exc:
                return False, '三档往返结果不完整：'+str(exc)
        if result.get('hall_fitted') is False:
            hall_err = result.get('hall_fit_error') or next((n for n in (result.get('notes') or ())
                             if isinstance(n, str) and n.startswith('霍尔位置标定失败')), '')
            return False, hall_err or '霍尔 0.1 mm 位置表生成失败，请检查工件零点与原始数据'
        if result.get('sampling_coverage', {}).get('sufficient') is False:
            return False, '连续采样数据不足，请降低速度后重新测量齿槽力/摩擦力与霍尔'
        coefficients = result.get('firmware_coefficients') or {}
        from prod_calibration import medium_hall_result
        medium = medium_hall_result(result)
        if medium and result.get('cos_error'):
            return False, '组 13 尚未制表。'+result['cos_error']
        if 'position_lut' in result:
            from prod_position_lut import valid_table
            if result.get('hall_fitted') is not True or not valid_table(result['position_lut']):
                return False, '霍尔 0.1 mm 位置表尚未完成'
        elif result.get('hall_fitted') is not True or not isinstance(coefficients, dict) or not all(
                _finite(coefficients.get(key)) for key in HALL_COEFFICIENTS):
            return False, '历史记录缺少有效的霍尔标定参数'
        if not _series_ready(result.get('series'), ('position_mm', 'raw_mm', 'corrected_mm'), both_directions=True):
            return False, '霍尔去程拟合或回程验证曲线数据不完整'
        if not _series_ready(result.get('hall_adc'), ('position_mm', 'sin_raw', 'cos_raw'), both_directions=True):
            return False, '两路霍尔原始 ADC 曲线数据不完整'
        force = result.get('force') or {}
        pairs = force.get('pairs', ()) if isinstance(force, dict) else ()
        if not isinstance(pairs, (list, tuple)) or not any(
                isinstance(pair, dict) and pair.get('status') == '已配对' and all(
                    _finite(pair.get(key)) for key in ('target_stroke_mm', 'forward_force_N', 'return_force_N',
                                                      'cogging_force_N', 'friction_force_N'))
                for pair in pairs):
            return False, '齿槽力或摩擦力尚未生成有效曲线数据'
        from prod_calibration import hall_table_filename
        if medium and result.get('position_cos_lut'):
            files += ['位置COS补偿表.json','位置COS补偿表.csv','位置COS补偿表.svg']
        files += [hall_table_filename(result), '位置误差.csv', '霍尔两路原始ADC.csv']
    else:
        positions = result.get('positions')
        if not isinstance(positions, (list, tuple)) or len(positions) != 8:
            return False, '八位置推力系数结果未全部生成'
        for index, position in enumerate(positions, 1):
            if not isinstance(position, dict) or position.get('completed') is not True:
                return False, f'位置 {index} 尚未完成测量'
            fit = position.get('kt') or {}
            if not isinstance(fit, dict) or not all(_finite(fit.get(key)) for key in ('kt_N_per_A', 'intercept_N', 'r2')):
                return False, f'位置 {index} 推力系数尚未成功拟合'
            levels = position.get('levels')
            if not isinstance(levels, (list, tuple)) or not levels:
                return False, f'位置 {index} 电流与力曲线数据缺失'
            files.append(f'位置{index}/曲线.png')
        files += ['八位置推力系数.csv', '八位置电流档位.csv']
    return _files_ready(folder, files)
