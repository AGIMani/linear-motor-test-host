"""电角度标定（Kx+B 往返扫参）与历史矢量扫描的实时曲线和结果视图。"""
import tkinter as tk
from tkinter import ttk

from prod_recipes import PROFILES, TASKS
from prod_chart import Chart
from prod_analysis import vector_thrust_formula_text
from prod_fixed_angle import KB_B_SWEEP_SCHEMA, KB_SWEEP_SCHEMA
from prod_report import vector_force_caption

COLORS = ('#1869aa', '#cd6927', '#16826f', '#9056a8', '#bf4662', '#648135', '#5870bb', '#8c674c')
ANGLE_COLUMNS = ('B (°)', '去程净推力 (N)', '回程净推力 (N)', '平均净推力 (N)',
                 '实测 Iq (A)', 'K (rad/mm)', 'B_board (rad)')


class VectorAngleChart(ttk.Frame):
    """Display the published D-axis figure or live/finished Kx+B sweep chart."""
    def __init__(self, parent, **chart_options):
        super().__init__(parent)
        self.legacy = Chart(self, **chart_options)
        self.legacy.pack(fill='both', expand=True)
        self.figure_canvas = None

    def _clear_figure(self):
        if self.figure_canvas is not None:
            self.figure_canvas.get_tk_widget().destroy()
            self.figure_canvas.figure.clear()
            self.figure_canvas = None

    def show_result(self, data, workpiece=None, timestamp=None):
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        from prod_vector_angle_plot import make_angle_figure
        figure = make_angle_figure(data, workpiece=workpiece, timestamp=timestamp,
                                   simulated=bool(data.get('simulated')))
        self._clear_figure()
        self.legacy.pack_forget()
        self.figure_canvas = FigureCanvasTkAgg(figure, master=self)
        widget = self.figure_canvas.get_tk_widget()
        widget.configure(width=700, height=460)
        widget.pack(fill='both', expand=True)
        self.figure_canvas.draw()

    def set_series(self, series, **options):
        self._clear_figure()
        self.legacy.pack(fill='both', expand=True)
        self.legacy.set_series(series, **options)

    def clear(self):
        self.set_series([])


def build_vector_page(app):
    page = app.pages['elec_alignment']
    status_row = ttk.Frame(page)
    status_row.pack(fill='x')
    status = tk.StringVar(value='尚未测试')
    result = tk.StringVar(value='尚未测试')
    ttk.Label(status_row, textvariable=status, wraplength=990).pack(side='left')
    progress = ttk.Progressbar(page, maximum=100)
    progress.pack(fill='x', pady=3)
    ttk.Label(page, textvariable=result, wraplength=990).pack(anchor='w')
    tabs = ttk.Notebook(page)
    tabs.pack(fill='both', expand=True)
    charts = []
    for name, xlabel, ylabel in [
        ('力—磁栅曲线', '工件相对位置 / mm', '净推力 / N'),
        ('净推力—B 角度', 'B / °', '平均净推力 / N'),
        ('拟合残差', '工件相对位置 / mm', '电角度残差 / °'),
        ('位置推力系数', 'B / °', '推力系数 / (N/A)'),
    ]:
        tab = ttk.Frame(tabs)
        tabs.add(tab, text=name)
        chart_type = VectorAngleChart if name == '净推力—B 角度' else Chart
        chart = chart_type(tab, xlabel=xlabel, ylabel=ylabel, height=300, legend_wrap=True)
        chart.pack(fill='both', expand=True)
        charts.append(chart)
    pair_page = ttk.Frame(tabs)
    formula = tk.StringVar()
    ttk.Label(pair_page, textvariable=formula).pack(anchor='w', pady=(2, 4))
    table = ttk.Treeview(pair_page, columns=ANGLE_COLUMNS, show='headings', height=8)
    table.pack(fill='both', expand=True)
    for col in ANGLE_COLUMNS:
        table.heading(col, text=col)
        table.column(col, width=105, minwidth=65, anchor='center')
    tabs.add(pair_page, text='B 扫参明细')
    app.views['elec_alignment'] = dict(
        confirm=tk.BooleanVar(), status=status,
        result=result, progress=progress,
        chart=charts[0], angle_chart=charts[1], residual_chart=charts[2], force_chart=charts[3],
        vector_table=table, vector_formula=formula, vector_tabs=tabs,
    )
    configure_angle_view(app.views['elec_alignment'])
    app.vector_last_draw = 0.


def configure_angle_view(view, mode='angle'):
    """Select the table headings and plots for the current kind of calibration."""
    if view.get('angle_view_mode') == mode:
        return
    headings = ANGLE_COLUMNS
    if mode == 'kb_sweep':
        headings = (*ANGLE_COLUMNS[:4], '推力系数 (N/A)', *ANGLE_COLUMNS[5:])
    elif mode == 'historical_kb':
        headings = ('最佳 B (°)', '断电力 (N)', '通电力 (N)', '净推力 (N)', '残差 (°)', 'K (rad/mm)', 'B (rad)')
    elif mode == 'historical_vectors':
        headings = ('指令角 (°)', '反相角 (°)', '位置 (mm)', '峰值力 (N)', '反相力 (N)', '电流 (A)', '推力系数 (N/A)')
    table = view['vector_table']
    for col, label in zip(ANGLE_COLUMNS, headings):
        table.heading(col, text=label)
    view['vector_tabs'].tab(view['force_chart'].master, state='hidden' if mode == 'angle' else 'normal')
    view['angle_view_mode'] = mode


def draw_force(chart, rows, *, title='采集中 · 原始测力', corrected=False, thrust_points=()):
    grouped = {}
    for row in rows:
        if row.get('kind') == 'baseline' or not row.get('valid_pair', True):
            continue
        x, y = row.get('position_mm'), row.get('net_force_N')
        if x is None or y is None:
            continue
        angle, leg = row['command_deg'], row['leg']
        grouped.setdefault((angle, leg), []).append((x, y))
    series = []
    for (angle, leg), points in grouped.items():
        stride = max(1, len(points) // 280)
        series.append(dict(name=f"{angle:g}°" + (' 去' if leg == 'forward' else ' 回'),
                           color=COLORS[round(angle / 45) % 8], points=points[::stride],
                           radius=0, dash=None if leg == 'forward' else (4, 2)))
    if thrust_points:
        for key, name, marker, color in (('peak_force_N', '取峰', 'o', '#aa2534'),
                                         ('opposite_force_N', '同位置反相取值', 's', '#176241')):
            series.append(dict(name=name, marker=marker, color=color, style='scatter', radius=4,
                               points=[(p['position_mm'], p[key]) for p in thrust_points]))
    chart.set_series(series, xlabel='工件相对位置 / mm', ylabel='校正后力 / N' if corrected else '力 / N', title=title)


def draw_vector_result(app, data):
    if data.get('calibration_schema') == KB_B_SWEEP_SCHEMA:
        draw_kb_sweep_result(app, data)
        return
    view = app.views['elec_alignment']
    fit = data.get('fit') or {}
    comp = data.get('force_compensation') or {}
    caption = vector_force_caption(data)
    pending = comp.get('state') == 'pending'
    applied = comp.get('state') == 'applied'
    kb_legacy = data.get('calibration_schema') == KB_SWEEP_SCHEMA
    configure_angle_view(view, 'historical_kb' if kb_legacy else 'historical_vectors')
    points = [] if pending else (data.get('thrust_points') or [])
    details = fit.get('points_detail') or fit.get('diagnostic_points') or []
    workpiece = timestamp = None
    session = getattr(app, 'session', None)
    if not data.get('angle_plot_context'):
        saved = (getattr(app, 'saved_result_views', {}) or {}).get('elec_alignment') or {}
        if saved.get('result') is data:
            workpiece = saved.get('recipe')
            timestamp = (saved.get('record') or {}).get('finished')
        elif session:
            record = session.data['measurements'].get('elec_alignment') or {}
            if record.get('result') is data:
                workpiece = session.recipe_for('elec_alignment')
                timestamp = record.get('finished')
    view['angle_chart'].show_result(data, workpiece=workpiece, timestamp=timestamp)
    residual = [(p['position_mm'], p['residual_deg']) for p in details if 'position_mm' in p and 'residual_deg' in p]
    residual_series = []
    if residual:
        xs = [x for x, _ in residual]
        residual_series = [
            dict(name='零残差', points=[(min(xs), 0), (max(xs), 0)], color='#87939c', dash=(4, 2), radius=0),
            dict(name='标定残差' if fit.get('valid') else '诊断残差（标定需复核）',
                 points=residual, color='#1768aa', style='scatter')]
    view['residual_chart'].set_series(residual_series, xlabel='工件相对位置 / mm', ylabel='电角度残差 / °',
        title=caption, empty_text=fit.get('reason') or '尚无电角度拟合残差')
    curve = [] if pending else ((data.get('thrust_fit') or {}).get('curve') or [])
    unavailable = comp.get('reason') or '等待同一工件的 1 mm/s 齿槽力与摩擦力基线'
    view['force_chart'].set_series([
        dict(name='拟合曲线', points=[(p['position_mm'], p['kt_N_per_A']) for p in curve], color='#168079'),
        dict(name='实测八点', points=[(p['position_mm'], p['kt_N_per_A']) for p in points], color='#b95425', style='scatter')],
        title=caption, empty_text=unavailable if pending else '尚无八位置推力系数')
    view['vector_formula'].set(
        caption if kb_legacy else (unavailable if pending else
            caption + '。' + vector_thrust_formula_text(data.get('thrust_formula_version', 1)))
    )
    table = view['vector_table']
    table.delete(*table.get_children())
    if kb_legacy:
        for p in details:
            table.insert('', 'end', values=[
                f"{p.get('optimal_b_deg', 0):.2f}",
                f"{p.get('force_off_N', 0):+.3f}",
                f"{p.get('force_on_N', 0):+.3f}",
                f"{p.get('net_force_N', 0):+.3f}",
                f"{p.get('residual_deg', 0):+.2f}",
                f"{fit.get('slope_zeroed_rad_per_mm', 0):.6f}",
                f"{fit.get('intercept_at_zero_rad', 0):+.6f}",
            ])
    else:
        for p in points:
            table.insert('', 'end', values=[f"{p.get(k, 0):.5g}" for k in (
                'command_deg', 'opposite_deg', 'position_mm',
                'peak_force_N', 'opposite_force_N', 'mean_current_A', 'kt_N_per_A',
            )])
    draw_force(view['chart'], data.get('force_preview') or [], title=caption, corrected=applied, thrust_points=points)


def _draw_kb_force(view, b_deg, curves):
    baseline = b_deg is None
    name = '0 A 基线' if baseline else f'B={b_deg:g}°'
    quantity = '实测力' if baseline else '净推力'
    series = []
    for leg, label, color in (('forward', '去程', '#2768a6'), ('reverse', '回程', '#ba5835')):
        pts = curves.get(leg) or []
        if pts:
            stride = max(1, (len(pts) + 299) // 300)
            # Preserve the newest sample, including the first single point of a stroke.
            sampled = list(pts[:-1:stride]) + [pts[-1]]
            series.append(dict(name=f'{name} {label}', color=color, points=sampled,
                               radius=2 if len(sampled) == 1 else 0, preserve_order=True))
    view['chart'].set_series(series, xlabel='工件相对位置 (mm)', ylabel=f'{quantity} (N)',
                             title=f'{name} 去回程{quantity}', empty_text='等候当前行程的有效测点')


def accept_kb_curve(view, event):
    """Handle a real leg cursor or a simulated batch; paint once per Tk event loop."""
    if view.get('angle_view_mode') != 'kb_sweep':
        configure_angle_view(view)
    leg, angle = event['leg'], event['b_deg']
    state = view.get('kb_preview')
    if state is None or (event.get('start') and leg == 'forward') or state['b_deg'] != angle:
        state = view['kb_preview'] = dict(b_deg=angle, curves={'forward': [], 'reverse': []},
                                          leg=leg, reader=None, dirty=True)
    elif event.get('start') and state['reader'] is not None:
        state['curves'][state['leg']].extend(state['reader'].read())
        state['dirty'] = True
    state.update(leg=leg, reader=event.get('reader'))
    if event.get('points'):
        state['curves'][leg].extend(event['points'])
        state['dirty'] = True


def paint_kb_curve(view):
    state = view.get('kb_preview')
    if state is None:
        return
    reader = state['reader']
    points = reader.read() if reader is not None else []
    if points:
        state['curves'][state['leg']].extend(points)
    if state['dirty'] or points:
        _draw_kb_force(view, state['b_deg'], state['curves'])
        state['dirty'] = False


def draw_kb_sweep_live(app, row):
    view = app.views['elec_alignment']
    scan = sorted(row.get('scan') or [], key=lambda r: r['b_deg'])
    has_kt = any(r.get('kt_N_per_A') is not None for r in scan)
    configure_angle_view(view, 'kb_sweep' if has_kt else 'angle')
    if not scan:
        return
    xs_f = [(r['b_deg'], r['forward_mean_N']) for r in scan]
    xs_r = [(r['b_deg'], r['reverse_mean_N']) for r in scan]
    xs_m = [(r['b_deg'], r['net_force_N']) for r in scan]
    view['angle_chart'].set_series([
        dict(name='去程平均净推力', color='#2768a6', points=xs_f, dash=(4, 2)),
        dict(name='回程平均净推力', color='#16826f', points=xs_r, dash=(4, 2)),
        dict(name='去回程平均净推力', color='#ba5835', points=xs_m),
    ], xlabel='B (°)', ylabel='中间 80% 平均净推力 (N)',
        title=f"{row.get('stage', 'B 扫参')} · {row.get('index', len(scan))}/{row.get('total', len(scan))}")
    view.pop('kb_preview', None)
    curves = row.get('curves') or {}
    if curves:
        _draw_kb_force(view, row['latest']['b_deg'], curves)
    if has_kt:
        _show_b_coefficients(view, scan)
    _show_b_rows(view, scan, has_kt=has_kt)
    total = row.get('total') or len(scan)
    view['progress']['value'] = 100.0 * row.get('index', len(scan)) / max(1, total)


def draw_kb_sweep_result(app, data):
    view = app.views['elec_alignment']
    scan = data.get('scan') or []
    has_kt = any(r.get('kt_N_per_A') is not None for r in scan)
    configure_angle_view(view, 'kb_sweep' if has_kt else 'angle')
    best_b = data.get('best_b_deg')
    xs_f = [(r['b_deg'], r['forward_mean_N']) for r in scan]
    xs_r = [(r['b_deg'], r['reverse_mean_N']) for r in scan]
    xs_m = [(r['b_deg'], r['net_force_N']) for r in scan]
    series_b = [
        dict(name='去程平均净推力', color='#2768a6', points=xs_f, dash=(4, 2)),
        dict(name='回程平均净推力', color='#16826f', points=xs_r, dash=(4, 2)),
        dict(name='去回程平均净推力', color='#ba5835', points=xs_m),
    ]
    if best_b is not None and data.get('best_net_force_N') is not None:
        series_b.append(dict(name=f'最佳 B = {best_b:g}°', color='#aa2534', style='scatter',
                             radius=5, points=[(best_b, data['best_net_force_N'])]))
    view['angle_chart'].set_series(series_b, xlabel='B (°)', ylabel='中间 80% 平均净推力 (N)',
                                   title=f"Kx+B 扫参结果 · 最佳 B = {best_b:g}° ({data.get('best_net_force_N', 0):+.3f} N)")
    best_curves = data.get('best_curves') or {}
    c_series = []
    for leg, label, color in (('forward', f'最佳 B={best_b:g}° 去程', '#2768a6'),
                              ('reverse', f'最佳 B={best_b:g}° 回程', '#ba5835')):
        pts = best_curves.get(leg) or []
        if pts:
            c_series.append(dict(name=label, color=color, points=pts, radius=0))
    view['chart'].set_series(c_series, xlabel='工件相对位置 (mm)', ylabel='净推力 (N)',
                             title=f'最佳 B = {best_b:g}° 去回程净推力—磁栅曲线')
    if has_kt:
        _show_b_coefficients(view, scan)
    lut_rows = data.get('elec_lut_rows') or []
    if lut_rows:
        r_raw = [(r['board_pos_mm'], r['residual_raw_deg']) for r in lut_rows]
        r_sm = [(r['board_pos_mm'], r['residual_deg']) for r in lut_rows]
        view['residual_chart'].set_series([
            dict(name='原始残差 θ_opt − (Kx+B)', color='#7d8a96', dash=(4, 2), points=r_raw, radius=0),
            dict(name=f"查表平滑残差 (RMS={data.get('residual_rms_deg', 0):.2f}°, Max={data.get('residual_max_deg', 0):.2f}°)",
                 color='#ba5835', points=r_sm, radius=0),
        ], xlabel='板端补偿位置 x (mm)', ylabel='电角度残差 (°)',
            title=f"电角度非线性残差 Δθ(x) · 拟合周期 {data.get('fitted_period_mm', 0):.3f} mm")
    else:
        view['residual_chart'].set_series([], title='纯 Kx+B 扫参无电角度残差表',
                                          empty_text='本轮未使用电角度残差表')
    lut_obj = data.get('elec_angle_lut') or {}
    lut_txt = (f" · 电角度查表 {len(lut_obj.get('delta_01mrad', []))} 点 "
               f"(RMS={data.get('residual_rms_deg', 0):.2f}°, Max={data.get('residual_max_deg', 0):.2f}°)") if lut_obj else ''
    view['vector_formula'].set(
        f"正向峰 B={data.get('positive_peak_b_deg', 0):g}° ({data.get('positive_peak_force_N', 0):+.3f} N) · "
        f"负向峰 B={data.get('negative_peak_b_deg', 0):g}° ({data.get('negative_peak_force_N', 0):+.3f} N) · "
        f"位置表节点数 {data.get('position_lut_count', 0)}{lut_txt}"
    )
    _show_b_rows(view, scan, has_kt=has_kt)


def _show_b_coefficients(view, scan):
    points = [(r['b_deg'], r['kt_N_per_A']) for r in scan if r.get('kt_N_per_A') is not None]
    view['force_chart'].set_series([dict(name='推力系数 Kt', color='#168079', points=points)],
                                   xlabel='B (°)', ylabel='推力系数 (N/A)', title='各 B 角度等效推力系数')


def _show_b_rows(view, scan, has_kt=False):
    table = view['vector_table']
    table.delete(*table.get_children())
    for r in scan:
        reading = r.get('kt_N_per_A' if has_kt else 'iq_A')
        table.insert('', 'end', values=[
            f"{r['b_deg']:g}", f"{r['forward_mean_N']:+.3f}", f"{r['reverse_mean_N']:+.3f}",
            f"{r['net_force_N']:+.3f}", f"{reading:.3f}" if reading is not None else '—',
            f"{r['k_board_rad_per_mm']:.6f}", f"{r['b_board_rad']:+.6f}",
        ])


def build_thrust_scan_page(app):
    task = 'thrust_scan'
    page = app.pages[task]
    app._label(page, TASKS[task], style='Title.TLabel')
    recipe = tk.StringVar()
    ttk.Label(page, textvariable=recipe).pack(anchor='w', pady=(0, 5))
    status_row = ttk.Frame(page)
    status_row.pack(fill='x')
    status = tk.StringVar(value='尚未测试')
    result = tk.StringVar(value='尚未测试')
    ttk.Label(status_row, textvariable=status, wraplength=990).pack(side='left')
    progress = ttk.Progressbar(page, maximum=100)
    progress.pack(fill='x', pady=3)
    ttk.Label(page, textvariable=result, wraplength=990).pack(anchor='w')
    tabs = ttk.Notebook(page)
    tabs.pack(fill='both', expand=True)
    charts = []
    for name, ylabel in (('往返力曲线', '力 / N'), ('各角度推力系数', '推力系数 / (N/A)')):
        tab = ttk.Frame(tabs)
        tabs.add(tab, text=name)
        chart = Chart(tab, xlabel='工件相对位置 / mm', ylabel=ylabel, height=300, legend_wrap=True)
        chart.pack(fill='both', expand=True)
        charts.append(chart)
    view = dict(recipe=recipe, confirm=tk.BooleanVar(), status=status, result=result,
                progress=progress, chart=charts[0], vector_tabs=tabs)
    app.views[task] = view
    app.vector_last_draw = 0.
    columns = ('角度 °', '峰位置 mm', '去程力 N', '回程力 N', '平均力 N', '平均电流 A', 'Kt N/A', '相对位移 mm', '取值')
    pair_page = ttk.Frame(tabs)
    from prod_thrust_scan import PEAK_WINDOWS_MM
    ranges = '，'.join(f"{PROFILES[key]['label']} {lo:g} 至 {hi:g} mm" for key,(lo,hi) in PEAK_WINDOWS_MM.items())
    ttk.Label(pair_page, wraplength=940, justify='left',
              text=f'新测量按各角度的相对错位 Δx 独立对齐，去程力平移 +Δx/2，回程力平移 −Δx/2。Kt = 平均力峰值 / 同点平均电流，电流仍按磁栅位置取值。取峰区间为{ranges}。无峰角度保留曲线并标注“无峰”。').pack(anchor='w', pady=4)
    table = ttk.Treeview(pair_page, columns=columns, show='headings', height=8)
    table.pack(fill='both', expand=True)
    for col in columns:
        table.heading(col, text=col)
        table.column(col, width=90, minwidth=55, anchor='center')
    tabs.add(pair_page, text='峰值取值明细')
    view.update(force_chart=charts[1], peak_table=table)


def draw_thrust_scan_result(app, result):
    from prod_thrust_scan import angle_decisions
    from prod_thrust_alignment import angle_alignment, has_applied_shift
    alignment = result.get('force_alignment') or {}
    view = app.views['thrust_scan']
    peaks = result.get('angle_peaks') or []
    selected = result.get('selected_peak')
    table = view['peak_table']
    table.delete(*table.get_children())
    for p in angle_decisions(result):
        fields = ('command_deg', 'position_mm', 'forward_force_N', 'reverse_force_N',
                  'mean_force_N', 'mean_current_A', 'kt_N_per_A')
        status = ('无峰' if 'skip_reason' in p else '待补测电流' if p.get('kt_N_per_A') is None else
                  '采用' if p == selected else '')
        row = angle_alignment(alignment, p['command_deg'])
        shift = (f"{row['shift_mm']:+.4f}" if row.get('status') == 'applied' else
                 '待复核' if row.get('status') == 'unreliable' else '0' if row else '—')
        table.insert('', 'end', values=[*(f'{p[k]:.6g}' if p.get(k) is not None else '—' for k in fields),
                                        shift, status])
    by_angle = {}
    for p in result.get('force_preview') or []:
        if 'mean_force_N' in p:
            segments = by_angle.setdefault(p['command_deg'], [])
            if not segments or not p.get('joined', True):
                segments.append([])
            segments[-1].append((p['position_mm'], p['mean_force_N']))
    view['chart'].set_series([dict(name=f'{angle}° 平均力' if n == 0 else '', points=points, color=COLORS[i % len(COLORS)])
                              for i, (angle, segments) in enumerate(by_angle.items()) for n, points in enumerate(segments)],
                             xlabel=('水平对齐后的分析位置 / mm' if has_applied_shift(alignment)
                                     else '工件相对位置 / mm'), ylabel='去回程平均力 / N', title='往返平均力')
    view['force_chart'].set_series([dict(name='各角度峰值点 Kt', points=[(p['command_deg'], p['kt_N_per_A']) for p in peaks if p.get('kt_N_per_A') is not None])],
                                   xlabel='给定电角度 / °', ylabel='推力系数 / (N/A)')


def draw_thrust_scan_live(chart, rows):
    grouped = {}
    for row in rows:
        if row.get('kind') == 'baseline':
            continue
        x, y = row.get('position_mm'), row.get('net_force_N')
        if x is None or y is None:
            continue
        angle, leg = row['command_deg'], row['leg']
        grouped.setdefault((angle, leg, int(row.get('current_attempt') or 0)), []).append((x, y))
    series = []
    colors = {angle: COLORS[i % len(COLORS)] for i, angle in enumerate(sorted({k[0] for k in grouped}))}
    for (angle, leg, retry), points in grouped.items():
        suffix = f' · 补测{retry}' if retry else ''
        series.append(dict(name=f"{angle:g}°"+(' 去' if leg == 'forward' else ' 回')+suffix,
                           color=colors[angle], points=points,
                           radius=0, dash=None if leg == 'forward' else (4, 2)))
    chart.set_series(series, xlabel='工件相对位置 / mm', ylabel='实测力 / N', title='采集中 · 原始测力')
