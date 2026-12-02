"""Hardware-free sequencing and result gates for the three production experiments.

The controller never moves a motor or sets an operator confirmation.  The UI
owns preflight checks, job creation and retry scheduling.  Associate the token
returned by ``begin_task`` with each worker and return it to ``finish`` so a
delayed completion cannot advance a newer attempt.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

from prod_analysis import VECTOR_THRUST_FORMULA_VERSION, vector_thrust_coefficient


ORDER = ('hall', 'elec_alignment', 'phase_hall')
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
        self.phase, self.error = 'idle', ''
        return 'idle'

    def start(self):
        if self.active:
            raise RuntimeError('已有流程进行中，请先停止当前流程')
        self.single_task = None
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
        self.states = {name: 'done' if name in done else 'pending' for name in ORDER}
        self.states[task] = 'active'
        self.retries = dict.fromkeys(AUTO_TASKS, 0)
        self.current, self.error, self._attempt = task, '', None
        self.phase = 'waiting'
        return 'start_next'

    def start_single(self, task, completed=()):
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
        return 'start_next'

    def cancel(self, reason='操作者停止流程'):
        self.phase, self.error = 'cancelled', str(reason)
        self._attempt = None
        return 'cancelled'

    def begin_task(self, task=None):
        task = self.current if task is None else task
        if task != self.current or task not in AUTO_TASKS or self.phase not in ('waiting', 'retry'):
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


def result_ready(task, result, folder):
    """Check that every required fit and chart exists, ignoring fit quality.

    This gate applies to current production-format hall/thrust outputs.  A low
    R², a partial Hall fit or ``quality_valid=False`` does not prevent passing;
    absent/NaN coefficients, empty plot data, insufficient dynamic sampling
    coverage and failed exports do.
    """
    if task not in ('elec_alignment', 'hall', 'thrust'):
        return False, '该实验没有自动拟合检查规则：' + str(task)
    if not isinstance(result, dict) or not result:
        return False, '尚未生成实验结果'
    if folder is None:
        return False, '尚未生成实验结果目录'
    try:
        folder = Path(folder)
    except (TypeError, ValueError):
        return False, '实验结果目录无效'
    if task == 'elec_alignment':
        from prod_vector_reprocess import MARKER
        if (folder/MARKER).exists():
            return False, '校正结果尚未完整保存，请恢复工件记录以重新生成'
        compensation = result.get('force_compensation')
        if compensation is not None and (not isinstance(compensation, dict) or compensation.get('state') != 'applied'):
            return False, (compensation.get('reason') if isinstance(compensation, dict) else '') or '尚未生成经 1 mm/s 基线校正的八点推力系数'
        if (result.get('calibration_schema') != 'force_peak_vector_v1'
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
            raw = json.loads((folder/'自动往返原始数据'/'result.json').read_text(encoding='utf-8-sig'))
        except (OSError, ValueError) as exc:
            return False, '无法核验本轮往返和关断记录：'+str(exc)
        if (not isinstance(raw, dict) or raw.get('state') != 'completed' or
                raw.get('complete_scans') != result['complete_scans'] or
                raw.get('shutdown_confirmed') is not True or raw.get('stop_confirmed') is not True):
            return False, '原始记录未确认全部往返完成、励磁关闭和步进停稳'
        return _files_ready(folder, ['结果.json', 'fit.json', '八位置推力系数.csv', '八位置去回程峰谷.csv',
                                     '八位置推力系数拟合.csv', '电角度峰值.csv', '推力系数拟合.json',
                                     '电角度标定_磁栅.png', '位置推力系数.png', '扫描力曲线.png',
                                     '自动往返原始数据/points.csv'])
    files = ['结果.json', '测量曲线.png', '测量曲线.svg']
    if task == 'hall':
        if result.get('speed_sweep') or (folder/'三档往返.json').is_file():
            from prod_force_sweep import verify_exports
            try:
                verify_exports(folder, result)
            except (OSError, ValueError, TypeError, KeyError, IndexError) as exc:
                return False, '三档往返结果不完整：'+str(exc)
        if result.get('hall_fitted') is False:
            detail = result.get('hall_fit_error') or next((note for note in result.get('notes', [])
                if isinstance(note, str) and note.startswith('霍尔位置标定失败')), '')
            if detail:
                return False, detail
        if result.get('sampling_coverage', {}).get('sufficient') is False:
            return False, '连续采样数据不足，请降低速度后重新测量齿槽力/摩擦力与霍尔'
        coefficients = result.get('firmware_coefficients') or {}
        if 'host_adc_path' in result:
            from prod_hall_adc_path import verified_result
            if (result.get('sampling_coverage', {}).get('sufficient') is not True
                    or result.get('hall_fitted') is not True or not verified_result(result)):
                return False, '上位机双通道位置表或独立回程验证不完整'
        elif 'position_lut' in result:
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
