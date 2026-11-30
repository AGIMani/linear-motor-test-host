"""八矢量往返扫描的实时曲线和同位置峰谷配对结果。"""
import tkinter as tk
from tkinter import ttk

from prod_chart import Chart
from prod_analysis import vector_thrust_formula_text
from prod_report import vector_force_caption

COLORS = ('#1869aa', '#cd6927', '#16826f', '#9056a8', '#bf4662', '#648135', '#5870bb', '#8c674c')


class VectorAngleChart(ttk.Frame):
    """Display the published D-axis figure or an archived adsorption measurement."""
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
    app._label(page, '电角度标定、推力系数', style='Title.TLabel')
    recipe = tk.StringVar()
    ttk.Label(page, textvariable=recipe).pack(anchor='w', pady=(0, 5))
    status_row = ttk.Frame(page)
    status_row.pack(fill='x')
    timer = tk.StringVar(value=app._stopwatch_text(0))
    ttk.Label(status_row, textvariable=timer).pack(side='right')
    status = tk.StringVar(value='尚未测试')
    result = tk.StringVar(value='尚未测试')
    ttk.Label(status_row, textvariable=status, wraplength=990).pack(side='left')
    progress = ttk.Progressbar(page, maximum=100)
    progress.pack(fill='x', pady=3)
    ttk.Label(page, textvariable=result, wraplength=990).pack(anchor='w')
    tabs = ttk.Notebook(page)
    tabs.pack(fill='both', expand=True)
    charts = []
    for name, ylabel in [('力—磁栅曲线', '力 / N'), ('电角度—磁栅', '电角度 / °'),
                          ('拟合残差', '电角度残差 / °'), ('位置推力系数', '推力系数 / (N/A)')]:
        tab = ttk.Frame(tabs)
        tabs.add(tab, text=name)
        chart_type = VectorAngleChart if name == '电角度—磁栅' else Chart
        chart = chart_type(tab, xlabel='工件相对位置 / mm', ylabel=ylabel, height=300, legend_wrap=True)
        chart.pack(fill='both', expand=True)
        charts.append(chart)
    columns = ('角度 °', '反向角 °', '位置 mm', '峰力 N', '同位置反向力 N', '平均电流 A', '推力系数 N/A')
    pair_page = ttk.Frame(tabs)
    formula = tk.StringVar()
    ttk.Label(pair_page, textvariable=formula).pack(anchor='w', pady=(2, 4))
    table = ttk.Treeview(pair_page, columns=columns, show='headings', height=8)
    table.pack(fill='both', expand=True)
    for col in columns:
        table.heading(col, text=col)
        table.column(col, width=90, minwidth=55, anchor='center')
    tabs.add(pair_page, text='八位置配对数据')
    app.views['elec_alignment'] = dict(recipe=recipe, confirm=tk.BooleanVar(), status=status,
        result=result, timer=timer, progress=progress, chart=charts[0], angle_chart=charts[1], residual_chart=charts[2],
        force_chart=charts[3], vector_table=table, vector_formula=formula, vector_tabs=tabs)
    app.vector_last_draw = 0.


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
        stride = max(1, len(points)//280)
        series.append(dict(name=f"{angle:g}°"+(' 去' if leg == 'forward' else ' 回'),
                           color=COLORS[round(angle/45) % 8], points=points[::stride],
                           radius=0, dash=None if leg == 'forward' else (4, 2)))
    if thrust_points:
        for key, name, marker, color in (('peak_force_N','取峰','o','#aa2534'),
                ('opposite_force_N','同位置反相取值','s','#176241')):
            series.append(dict(name=name, marker=marker, color=color, style='scatter', radius=4,
                               points=[(p['position_mm'], p[key]) for p in thrust_points]))
    chart.set_series(series, xlabel='工件相对位置 / mm', ylabel='校正后力 / N' if corrected else '力 / N', title=title)


def draw_vector_result(app, data):
    view = app.views['elec_alignment']
    fit = data.get('fit') or {}
    comp = data.get('force_compensation') or {}
    caption = vector_force_caption(data)
    pending = comp.get('state') == 'pending'
    applied = comp.get('state') == 'applied'
    points = [] if pending else (data.get('thrust_points') or [])
    details = fit.get('points_detail') or fit.get('diagnostic_points') or []
    # Older vector files predate the embedded workpiece identity.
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
    residual = [(p['position_mm'], p['residual_deg']) for p in details]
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
    view['vector_formula'].set(unavailable if pending else
        caption+'。'+vector_thrust_formula_text(data.get('thrust_formula_version', 1)))
    table = view['vector_table']
    table.delete(*table.get_children())
    for p in points:
        table.insert('', 'end', values=[f'{p[k]:.5g}' for k in ('command_deg', 'opposite_deg', 'position_mm',
            'peak_force_N', 'opposite_force_N', 'mean_current_A', 'kt_N_per_A')])
    draw_force(view['chart'], data.get('force_preview') or [], title=caption, corrected=applied, thrust_points=points)
