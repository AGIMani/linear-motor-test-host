"""Fixed-angle thrust round trips. Align force, pair on shared support and select the force maximum."""
from collections import defaultdict
import csv
import math

from prod_vector_scan import THRUST_ANGLES
from prod_thrust_alignment import (PER_ANGLE_ALGORITHM, align_thrust_forces, alignment_caption,
                                   angle_alignment, has_applied_shift, shift_label)
from bench_current_retest import attempt, number, position_tolerance, resolve_currents
from bench_force_coverage import CoveredLeg, FORCE_PAIRING, force_coverage, pending_force_angles, spatial_gap


SCHEMA = 'roundtrip_peak_thrust_v1'
LARGE_PEAK_WINDOW_MM = (-14., -1.)
PEAK_WINDOWS_MM = {'large': LARGE_PEAK_WINDOW_MM, 'medium': (-12., -1.5), 'small': (-10., -2.)}
PAIR_FILE = '去回程力逐点均值.csv'
PEAK_FILE = '各角度峰值取值.csv'
FORCE_PLOT = '去回程平均力与取峰'
KT_PLOT = '各角度峰值与推力系数'
EXPORTS = ('结果.json', PAIR_FILE, PEAK_FILE, *(name+'.'+ext for name in (FORCE_PLOT, KT_PLOT)
                                              for ext in ('png', 'svg')))
PAIR_FIELDS = {
    'command_deg': '给定电角度°', 'position_mm': '相对位置mm',
    'forward_force_N': '去程实测力N', 'reverse_force_N': '回程实测力N', 'mean_force_N': '平均力N',
    'forward_current_A': '去程实测电流幅值A', 'reverse_current_A': '回程实测电流幅值A',
    'mean_current_A': '平均电流A', 'joined': '与前一点连续',
    'forward_force_attempt': '去程力轮次（0为初测）', 'reverse_force_attempt': '回程力轮次（0为初测）',
    'forward_force_position_mm': '去程力原磁栅位置mm', 'reverse_force_position_mm': '回程力原磁栅位置mm',
}
PEAK_FIELDS = {**PAIR_FIELDS, 'kt_N_per_A': '推力系数N每A', 'pair_count': '有效配对位置数'}


def _pair_angle(angle, legs, max_gap, shift_mm=0.):
    """Evaluate F_out(x−δ/2), F_back(x+δ/2), and both currents at unshifted x."""
    first, second = legs[angle, 'forward'], legs[angle, 'reverse']
    half = shift_mm/2
    # Keep exact knots at segment boundaries. Adding and subtracting half is not bit-exact.
    forward = {k+half: k for k in first.x}
    reverse = {k-half: k for k in second.x}
    pairs = []
    previous = None
    for x in sorted(forward.keys() | reverse.keys()):
        xf, xr = forward.get(x, x-half), reverse.get(x, x+half)
        a, b = first.at(xf), second.at(xr)
        if a is None or b is None:
            previous = None
            continue
        joined = bool(previous and x-previous[0] <= max_gap+1e-8 and
                      a[2] == previous[1] and b[2] == previous[2])
        # A force waveform delay is not evidence for shifting the PWM/ADC or ruler axis.
        current_a, current_b = (first.at(x), second.at(x)) if shift_mm else (a, b)
        ia = current_a[1] if current_a else None
        ib = current_b[1] if current_b else None
        pairs.append(dict(command_deg=angle, position_mm=x, forward_force_N=a[0], reverse_force_N=b[0],
                          forward_force_position_mm=xf, reverse_force_position_mm=xr,
                          mean_force_N=(a[0]+b[0])/2, forward_current_A=ia, reverse_current_A=ib,
                          mean_current_A=None if ia is None or ib is None else (ia+ib)/2, joined=joined,
                          forward_force_attempt=a[3], reverse_force_attempt=b[3]))
        previous = x, a[2], b[2]
    return pairs


def _window_peaks(pairs, window):
    """Yield tops of continuous rises followed by falls, including flat tops inside the window."""
    low, high = window
    rising = False
    top_start = 0
    for i in range(1, len(pairs)):
        before = pairs[i-1]['mean_force_N']
        after = pairs[i]['mean_force_N']
        if not pairs[i]['joined']:
            rising = False
        elif math.isclose(after, before, rel_tol=1e-12, abs_tol=1e-12):
            continue
        else:
            if rising and after < before:
                for p in pairs[top_start:i]:
                    if low <= p['position_mm'] <= high:
                        yield p
            rising = after > before
        top_start = i


def angle_decisions(result):
    return sorted([*result.get('angle_peaks', []), *result.get('skipped_angles', [])],
                  key=lambda row: row['command_deg'])


def analyze_thrust_scan(rows, config, completed):
    expected = [(angle, leg) for angle in THRUST_ANGLES for leg in ('forward', 'reverse')]
    if tuple(config['angles_deg']) != THRUST_ANGLES or sorted(completed) != list(range(1, len(expected)+1)):
        raise ValueError('推力系数采集缺少规定的四组完整往返')
    original, current_report = resolve_currents(rows, position_tolerance(config))
    readings = original + [r for r in rows if attempt(r)]
    for r in readings:
        if r.get('kind') != 'excited':
            continue
        scan = r['scan_id']
        if not 1 <= scan <= len(expected) or expected[scan-1] != (r.get('command_deg'), r.get('leg')):
            raise ValueError('推力扫描编号与给定角度、行程方向不一致')
    legs, intervals = force_coverage(readings, config, THRUST_ANGLES)
    max_gap = spatial_gap(config)
    profile = config.get('motor_profile')
    alignment = align_thrust_forces(legs, PEAK_WINDOWS_MM.get(profile))
    all_pairs = []
    for row in alignment['angles']:
        all_pairs.extend(_pair_angle(row['command_deg'], legs, max_gap, row['shift_mm']))
    result = summarize_thrust_pairs(all_pairs, profile)
    result['force_alignment'] = alignment
    if alignment['status'] == 'unreliable':
        result['quality_valid'] = False
    result['summary'] += ' ' + alignment_caption(alignment)
    result.update(measurement_schema=SCHEMA, scan_config=dict(config), complete_scans=sorted(completed), max_pair_gap_mm=max_gap,
                  all_measured_forces=True, force_sample_count=sum(number(r.get('force_N')) is not None for r in rows),
                  original_force_count=sum(number(r.get('force_N')) is not None for r in original),
                  current_retest=current_report, force_pairing=FORCE_PAIRING, force_intervals=intervals,
                  force_retest_angles=sorted(pending_force_angles(intervals)))
    if result['force_retest_angles']:
        angles = '、'.join(f'{a:g}°' for a in result['force_retest_angles'])
        result['summary'] += f' {angles} 仍有力或补点电流待补测，详见区间明细。'
    if current_report['pending']:
        result['quality_valid'] = False
        result['summary'] += f" 另有 {current_report['pending']} 个原测位置待补测电流。"
    return result, all_pairs


def summarize_thrust_pairs(all_pairs, profile):
    window = PEAK_WINDOWS_MM.get(profile)
    by_angle = defaultdict(list)
    for row in all_pairs:
        by_angle[row['command_deg']].append(row)
    peaks, skipped, preview, missing = [], [], [], []
    for angle in THRUST_ANGLES:
        pairs = by_angle[angle]
        if window:
            count = sum(window[0] <= p['position_mm'] <= window[1] for p in pairs)
            peak = max(_window_peaks(pairs, window), key=lambda p: p['mean_force_N'], default=None)
            if peak is None:
                reason = '区间内没有有效配对位置' if not count else '区间内未找到两侧有下降的局部峰值'
                skipped.append(dict(command_deg=angle, pair_count=count, skip_reason=reason))
        else:
            count = len(pairs)
            peak = max(pairs, key=lambda p: p['mean_force_N']) if count >= 2 else None
        if peak is None:
            missing.append(f'{angle}°')
        else:
            current = peak['mean_current_A']
            peaks.append(dict(peak, kt_N_per_A=peak['mean_force_N']/current if current and current > 0 else None,
                              pair_count=count))
        stride = max(1, math.ceil(len(pairs)/240))
        preview.extend(p for i, p in enumerate(pairs) if i % stride == 0 or p is peak or not p['joined']
                       or i == len(pairs)-1 or not pairs[i+1]['joined'])
    chosen = max(peaks, key=lambda p: p['mean_force_N'], default=None) if window or not missing else None
    reason = ''
    if chosen is None:
        reason = (f'在 {window[0]:g} 至 {window[1]:g} mm 内的四个角度均无可用峰值，无法计算推力系数。' if window else
                  '以下角度缺少有效的共同位置：'+'、'.join(missing))
    if chosen and chosen['kt_N_per_A'] is None:
        reason = f"{chosen['command_deg']:g}° 的平均力峰值为 {chosen['mean_force_N']:.6g} N，同点缺少可用于计算的实测电流。"
    summary = reason or (f"采用 {chosen['command_deg']:g}°、{chosen['position_mm']:.5g} mm 的平均力极大值 "
        f"{chosen['mean_force_N']:.6g} N，同点平均电流 {chosen['mean_current_A']:.6g} A，"
        f"推力系数 Kt = {chosen['kt_N_per_A']:.6g} N/A。")
    result = dict(measurement_complete=not reason, quality_valid=not reason, error=reason, summary=summary,
                  angle_peaks=peaks, selected_peak=chosen, force_preview=preview)
    if window:
        result.update(motor_profile=profile, peak_window_mm=list(window), skipped_angles=skipped)
        if chosen and skipped:
            result['summary'] += '区间内无峰的角度：' + '、'.join(missing) + '。'
    return result


def _write_table(path, fields, rows):
    with path.open('w', newline='', encoding='utf-8-sig') as stream:
        writer = csv.writer(stream)
        writer.writerow(fields.values())
        writer.writerows([row.get(key) for key in fields] for row in rows)


def read_pairs(folder):
    with (folder/PAIR_FILE).open(newline='', encoding='utf-8-sig') as stream:
        return [{key: r[label] == 'True' if key == 'joined' else number(r[label])
                 for key, label in PAIR_FIELDS.items() if label in r} for r in csv.DictReader(stream)]


def draw_angle_peak_panels(axes, angles, result, *, compact=False):
    """Plot the measured peak force and Kt against the recorded command angles."""
    peaks = {p['command_deg']: p for p in result.get('angle_peaks', ())}
    chosen = result.get('selected_peak')
    for ax, key, ylabel in zip(axes, ('mean_force_N', 'kt_N_per_A'), ('峰值平均力 / N', '推力系数 / (N/A)')):
        label = ylabel.split(' / ')[0]
        ax.set(xlabel='给定电角度 / °', ylabel=ylabel, xticks=angles)
        ax.grid(alpha=.2)
        if compact:
            ax.set_title(label)
        if peaks:
            ax.plot(angles, [peaks.get(a, {}).get(key) for a in angles], 'o-', label=label)
            if chosen and chosen.get(key) is not None:
                ax.scatter(chosen['command_deg'], chosen[key], c='#af2437', marker='D', zorder=4, label='最终取值点')
            if not compact:
                ax.legend()


def thrust_plots(folder, result, pairs, *, models_only=False, raw_folder=None, force_only=False):
    from matplotlib import rc_context
    from matplotlib.figure import Figure
    from prod_report_plot_data import figure_model
    angles = tuple((result.get('scan_config') or {}).get('angles_deg') or sorted({p['command_deg'] for p in pairs}) or THRUST_ANGLES)
    groups = defaultdict(list)
    for p in pairs:
        groups[p['command_deg']].append(p)
    alignment = result.get('force_alignment') or {}
    shifted = has_applied_shift(alignment)
    independent = alignment.get('algorithm') == PER_ANGLE_ALGORITHM
    native = defaultdict(list)
    repaired = {(p['command_deg'], p['leg']) for p in result.get('force_intervals', ()) if p['attempt'] is not None}
    repair_rows = defaultdict(list)
    from prod_vector_compensation import vector_point_sources
    raw = (raw_folder or folder)/'自动往返原始数据'
    sources = vector_point_sources(raw, result.get('scan_config') or {}) if (raw/'points.csv').is_file() else ()
    for source in sources:
        with source.open(encoding='utf-8-sig', newline='') as stream:
            for row in csv.DictReader(stream):
                x, force = number(row.get('position_mm')), number(row.get('force_N'))
                if row.get('kind') != 'excited':
                    continue
                key = float(row['command_deg']), row['leg']
                origin = row.get('capture_part') or source.parent.name
                if key in repaired:
                    repair_rows[key].append(dict(row, source_run=origin))
                points = native[key[0], key[1], attempt(row), origin]
                if x is None or force is None:
                    points.append((math.nan, math.nan))
                    continue
                if points and abs(x-points[-1][0]) > result.get('max_pair_gap_mm', math.inf)+1e-8:
                    points.append((math.nan, math.nan))
                points.append((x, force))
    peaks = {p['command_deg']: p for p in result.get('angle_peaks', [])}
    chosen = result.get('selected_peak')
    window = result.get('peak_window_mm')
    skipped = {row['command_deg'] for row in result.get('skipped_angles', [])}
    prefix = '【模拟数据】' if result.get('simulated') else ''
    models = {}
    def finish(fig, name):
        if models_only:
            models[name] = figure_model(fig)
        else:
            for ext in ('png', 'svg'):
                fig.savefig(folder/(name+'.'+ext), dpi=120)
        fig.clear()
    with rc_context({'font.sans-serif':['Microsoft YaHei', 'SimHei', 'DejaVu Sans'], 'axes.unicode_minus': False}):
        fig = Figure(figsize=(11, max(6, 2.4 * ((len(angles)+1)//2))), layout='constrained')
        caption = prefix+FORCE_PLOT+(f'（取峰区间 {window[0]:g} 至 {window[1]:g} mm）' if window else '')
        if independent:
            caption += ' · 各角度独立对齐（Δx 为相对位移）'
        elif shifted:
            caption += f" · 已对齐 Δx = {alignment['shift_mm']:+.4f} mm"
        elif alignment:
            caption += ' · 无需平移' if alignment['status'] == 'no_shift' else ' · 未平移，待复核'
        fig.suptitle(caption)
        fig.supxlabel('水平对齐后的分析位置 / mm' if shifted else '磁栅相对位置 / mm')
        for ax, angle in zip(fig.subplots(max(1,(len(angles)+1)//2), 2, sharex=True, squeeze=False).flat, angles):
            row = angle_alignment(alignment, angle)
            offsets = {leg: row[leg+'_shift_mm'] if row.get('status') == 'applied' else 0.
                       for leg in ('forward', 'reverse')}
            title = f'{angle}°'
            if independent and row:
                title += ' · '+shift_label(row)
            ax.set(title=title+(' · 无峰' if angle in skipped else ''), ylabel='力 / N')
            if window:
                ax.axvspan(*window, color='#c2decb', alpha=.24, zorder=0)
            ax.grid(alpha=.2)
            group = groups[angle]
            for leg, label, color in [('forward', '去程力', '#3075a4'), ('reverse', '回程力', '#b06d37')]:
                if (angle, leg) in repair_rows:
                    stroke = CoveredLeg(repair_rows[angle, leg], result['scan_config'], angle, leg)
                    xs, ys, previous = [], [], None
                    for x in stroke.x:
                        force, _, section, _ = stroke.at(x)
                        if previous is not None and section != previous:
                            xs.append(math.nan)
                            ys.append(math.nan)
                        xs.append(x+offsets[leg])
                        ys.append(force)
                        previous = section
                    ax.plot(xs, ys, color=color, lw=1, marker='.', markersize=1.6, label=label)
            for (command, leg, retry, origin), points in native.items():
                if command == angle:
                    xs, ys = zip(*points)
                    suffix = f' · 补测{retry}' if retry else ' · 初测' if (angle, leg) in repaired else ''
                    label = ('去程力' if leg == 'forward' else '回程力') + suffix
                    ax.plot([x+offsets[leg] for x in xs], ys, color='#3075a4' if leg == 'forward' else '#b06d37',
                            lw=1, marker='.', markersize=1.6, linestyle=':' if retry else '-', label=label)
            series = [('mean_force_N','去回程平均力','#14745b')]
            if not native:
                series[:0] = [('forward_force_N','去程力','#3075a4'), ('reverse_force_N','回程力','#b06d37')]
            for key, label, color in series:
                xs, ys = [], []
                for p in group:
                    if xs and not p['joined']:
                        xs.append(math.nan)
                        ys.append(math.nan)
                    xs.append(p['position_mm'])
                    ys.append(p[key])
                ax.plot(xs, ys, label=label, color=color, lw=1.25, marker='.', markersize=1.6)
            if angle in peaks:
                p = peaks[angle]
                label = '最终取值点' if p == chosen else '本角度极大值'
                ax.scatter(p['position_mm'], p['mean_force_N'], c='#af2437', marker='D', s=24, label=label, zorder=4)
            ax.legend(fontsize=7, ncol=2)
        finish(fig, FORCE_PLOT)
        if force_only:
            return models
        fig = Figure(figsize=(9, 6), layout='constrained')
        fig.suptitle(prefix+KT_PLOT)
        draw_angle_peak_panels(fig.subplots(2, 1, sharex=True), angles, result)
        finish(fig, KT_PLOT)
    return models


def save_peak_outputs(folder, result, pairs, raw_folder=None):
    if result.get('peak_window_mm'):
        rows = []
        for point in angle_decisions(result):
            decision = ('无峰：'+point['skip_reason'] if 'skip_reason' in point else
                        '最终力峰（待补测电流）' if point == result['selected_peak'] and point.get('kt_N_per_A') is None else
                        '最终采用' if point == result['selected_peak'] else '本角度峰值')
            rows.append(dict(point, decision=decision))
        fields = {**PEAK_FIELDS, 'pair_count': '区间内配对位置数', 'decision': '取值说明'}
        alignment = result.get('force_alignment') or {}
        if alignment.get('algorithm') == PER_ANGLE_ALGORITHM:
            fields.update(estimated_shift_mm='估计相对错位mm', shift_mm='实际相对位移mm',
                          forward_shift_mm='去程平移mm', reverse_shift_mm='回程平移mm',
                          alignment_state='对齐状态', alignment_reason='未平移原因')
            for point in rows:
                row = angle_alignment(alignment, point['command_deg'])
                point.update(estimated_shift_mm=row['estimated_shift_mm'], shift_mm=row['shift_mm'],
                             forward_shift_mm=row['forward_shift_mm'], reverse_shift_mm=row['reverse_shift_mm'],
                             alignment_state='已对齐' if row['status'] == 'applied' else shift_label(row),
                             alignment_reason=row['reason'])
        _write_table(folder/PEAK_FILE, fields, rows)
    else:
        _write_table(folder/PEAK_FILE, PEAK_FIELDS, result['angle_peaks'])
    thrust_plots(folder, result, pairs, raw_folder=raw_folder)


def save_thrust_analysis(folder, result, pairs, raw_folder=None):
    _write_table(folder/PAIR_FILE, PAIR_FIELDS, pairs)
    save_peak_outputs(folder, result, pairs, raw_folder)


def refresh_force_samples(folder, result, profile):
    """Regenerate derived files from the original sensor records; retain the previous publication."""
    from pathlib import Path
    from shutil import copy2
    from tempfile import TemporaryDirectory
    from prod_report import save_json
    from prod_vector_compensation import read_vector_capture

    if tuple((result.get('scan_config') or {}).get('angles_deg') or ()) != THRUST_ANGLES:
        return result
    if result.get('measurement_schema') != SCHEMA:
        return result
    if result.get('force_pairing') == FORCE_PAIRING:
        return refresh_peak_window(folder, result, profile)
    recorded_profile = (result.get('scan_config') or {}).get('motor_profile') or result.get('motor_profile')
    if recorded_profile and recorded_profile != profile:
        return result
    try:
        rows, config, complete = read_vector_capture(folder, thrust_scan=True, effective=False)
        if config.get('motor_profile') and config['motor_profile'] != profile:
            return result
        config = dict(config, motor_profile=profile)
        recalculated, pairs = analyze_thrust_scan(rows, config, complete)
    except (OSError, ValueError, TypeError, KeyError, csv.Error):
        return refresh_peak_window(folder, result, profile)
    updated = dict(result, **recalculated)
    with TemporaryDirectory(dir=folder) as temporary:
        stage = Path(temporary)
        save_thrust_analysis(stage, updated, pairs, raw_folder=folder)
        save_json(stage/'结果.json', updated)
        archive = folder/('历史仅初测配对结果' if result.get('all_measured_forces') else '历史筛选测力结果')
        if not archive.exists():
            originals = stage/archive.name
            originals.mkdir()
            for name in EXPORTS:
                if (folder/name).is_file():
                    copy2(folder/name, originals/name)
            try:
                originals.rename(archive)
            except FileExistsError:
                if not archive.is_dir():
                    raise
        for name in (*EXPORTS[1:], '结果.json'):
            (stage/name).replace(folder/name)
    return updated


def refresh_large_peak_window(folder, result):
    return refresh_peak_window(folder, result, 'large')


def refresh_peak_window(folder, result, profile):
    """Apply the current profile window to all saved pairs and keep the earlier peak publication."""
    from pathlib import Path
    from shutil import copy2
    from tempfile import TemporaryDirectory
    from prod_report import save_json
    from prod_sequence import result_ready

    if tuple((result.get('scan_config') or {}).get('angles_deg') or ()) != THRUST_ANGLES:
        return result
    previous = result.get('peak_window_mm')
    if (profile not in PEAK_WINDOWS_MM or result.get('measurement_schema') != SCHEMA
            or previous == list(PEAK_WINDOWS_MM[profile])):
        return result
    recorded_profile = (result.get('scan_config') or {}).get('motor_profile') or result.get('motor_profile')
    if recorded_profile and recorded_profile != profile:
        return result
    if not result_ready('thrust_scan', result, folder, use_recorded_thrust_window=True)[0]:
        return result
    try:
        pairs = read_pairs(folder)
        counts = defaultdict(int)
        last = {}
        for p in pairs:
            a, x = p['command_deg'], p['position_mm']
            currents = (p['forward_current_A'], p['reverse_current_A'])
            if (a not in THRUST_ANGLES or x <= last.get(a, -math.inf)
                    or not all(math.isfinite(p[k]) for k in ('position_mm','forward_force_N','reverse_force_N','mean_force_N'))
                    or not math.isclose(p['mean_force_N'], (p['forward_force_N']+p['reverse_force_N'])/2, abs_tol=1e-12)
                    or any(i is not None and i < 0 for i in currents)):
                return result
            if None in currents:
                if p['mean_current_A'] is not None or not result.get('all_measured_forces'):
                    return result
            elif ((not result.get('all_measured_forces') and min(currents) <= 0)
                  or not math.isclose(p['mean_current_A'], sum(currents)/2, abs_tol=1e-12)):
                return result
            last[a] = x
            if previous is None or previous[0] <= x <= previous[1]:
                counts[a] += 1
        if any(counts[p['command_deg']] != p['pair_count'] for p in angle_decisions(result)):
            return result
    except (OSError, ValueError, TypeError, KeyError, csv.Error):
        return result
    updated = dict(result, **summarize_thrust_pairs(pairs, profile))
    alignment = updated.get('force_alignment')
    if alignment:
        updated['summary'] += ' ' + alignment_caption(alignment)
        if alignment['status'] == 'unreliable':
            updated['quality_valid'] = False
    outputs = [name for name in EXPORTS if name not in (PAIR_FILE, '结果.json')]
    with TemporaryDirectory(dir=folder) as temporary:
        stage = Path(temporary)
        save_peak_outputs(stage, updated, pairs, raw_folder=folder if result.get('all_measured_forces') else None)
        save_json(stage/'结果.json', updated)
        archive = folder/('历史全行程取峰' if previous is None else
                          f'历史取峰区间_{previous[0]:g}至{previous[1]:g}mm')
        if not archive.exists():
            originals = stage/archive.name
            originals.mkdir()
            for name in [*outputs, '结果.json']:
                copy2(folder/name, originals/name)
            try:
                originals.rename(archive)
            except FileExistsError:
                if not archive.is_dir():
                    raise
        # Publishing the JSON last makes a partially interrupted upgrade retryable.
        for name in [*outputs, '结果.json']:
            (stage/name).replace(folder/name)
    return updated
