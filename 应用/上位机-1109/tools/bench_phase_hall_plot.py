"""Current/Hall plots: measured current on X, unmodified raw Hall means on Y."""
from html import escape
from pathlib import Path
import statistics as st


def groups(rows):
    for phase in ("A", "B"):
        for leg, dash in (("increase", False), ("decrease", True)):
            selected = sorted((r for r in rows if r["phase"] == phase and r["leg"] == leg), key=lambda r: r["measured_A"])
            if selected:
                yield phase, leg, dash, selected


def _position_items(rows):
    grouped = {}
    for row in rows:
        index = int(row.get("position_index", 1))
        grouped.setdefault(index, []).append(row)
    return sorted(grouped.items(), key=lambda item: (
        float(item[1][0].get("target_position_mm", item[0])), item[0]))


def _zero_reference(rows, key):
    """Return the Hall value used as the zero-current reference for a curve."""
    if not rows:
        return 0.0
    zero = [r for r in rows if abs(float(r.get("measured_A", 0.0))) <= .05]
    if not zero:
        nearest = min(abs(float(r.get("measured_A", 0.0))) for r in rows)
        zero = [r for r in rows if abs(abs(float(r.get("measured_A", 0.0))) - nearest) < 1e-9]
    return st.fmean(float(r[key]) for r in zero)


def _coupling_panels():
    return (
        ("A", "hall_sin", "A相 → Hall Sin（主耦合）"),
        ("B", "hall_cos", "B相 → Hall Cos（主耦合）"),
        ("A", "hall_cos", "A相 → Hall Cos（交叉项）"),
        ("B", "hall_sin", "B相 → Hall Sin（交叉项）"),
    )


def _panel_rows(rows, position_index, phase, key, leg):
    selected = [r for r in rows if int(r.get("position_index", 1)) == position_index
                and r.get("phase") == phase and r.get("leg") == leg]
    selected.sort(key=lambda r: float(r.get("measured_A", 0.0)))
    if not selected:
        return []
    all_phase = [r for r in rows if int(r.get("position_index", 1)) == position_index
                 and r.get("phase") == phase]
    baseline = _zero_reference(all_phase, key)
    return [(float(r["measured_A"]), float(r[key]) - baseline) for r in selected]


def _export_all_positions(folder, rows, *, data_only=False):
    """Export the four-panel principal/cross coupling result across positions."""
    items = _position_items(rows)
    if not items:
        return
    try:
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        import matplotlib
    except ImportError:
        return
    colors = {}
    palette = ("#482878", "#3E4989", "#31688E", "#26828E", "#1F9E89",
               "#6DCD59", "#B4DE2C", "#FDE725", "#D95F02", "#7570B3")
    for index, (position_index, selected) in enumerate(items):
        position = selected[0].get("target_position_mm", position_index)
        colors[position_index] = palette[index % len(palette)]
    currents = [float(r["measured_A"]) for r in rows]
    xlo, xhi = (min(currents), max(currents)) if currents else (-3., 3.)
    xpad = max(.1, (xhi - xlo) * .08)
    xlo, xhi = xlo - xpad, xhi + xpad
    if xhi <= xlo:
        xlo, xhi = xlo - 1., xhi + 1.
    with matplotlib.rc_context({"font.family": ["Microsoft YaHei", "SimHei", "DejaVu Sans"],
                                "axes.unicode_minus": False}):
        fig = Figure(figsize=(12, 8), layout="constrained")
        FigureCanvasAgg(fig)
        axs = fig.subplots(2, 2).ravel()
        for ax, (phase, key, title) in zip(axs, _coupling_panels()):
            for position_index, selected in items:
                position = float(selected[0].get("target_position_mm", position_index))
                label = f"{position:g} mm"
                for leg, style in (("increase", "-"), ("decrease", "--")):
                    points = _panel_rows(rows, position_index, phase, key, leg)
                    if not points:
                        continue
                    line, = ax.plot([x for x, _ in points], [y for _, y in points],
                            color=colors[position_index], linestyle=style, marker="o",
                            markersize=3, linewidth=1.2,
                            label=label if leg == "increase" else None)
                    line.set_gid(f"zoom:{label} {'正扫' if leg == 'increase' else '反扫'}")
            ax.set_title(title, fontsize=11)
            ax.set_xlabel("实测相电流 / A")
            ax.set_ylabel("相对零电流霍尔磁场变化 / count")
            ax.set_xlim(xlo, xhi)
            ax.axhline(0, color="#888", linewidth=.8)
            ax.axvline(0, color="#888", linewidth=.8)
            ax.grid(alpha=.25)
            ax.legend(fontsize=8, ncol=2, loc="best", title="位置")
        fig.suptitle(f"{len(items)}个位置的电流—霍尔响应：实线正扫，虚线反扫",
                     fontsize=14)
        if data_only:
            from prod_report_plot_data import figure_model
            return figure_model(fig)
        fig.savefig(Path(folder) / "current_vs_hall_all.png", dpi=180)
        fig.savefig(Path(folder) / "current_vs_hall_all.svg")

def _export_single(folder, rows, *, data_only=False):
    if not rows:
        return
    folder = Path(folder)
    # SVG is dependency-free, so a capture always yields a portable plot.
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="500" viewBox="0 0 1200 500">',
           '<rect width="1200" height="500" fill="white"/>',
           '<g font-family="Microsoft YaHei, sans-serif" font-size="16">',
           '<text x="600" y="28" text-anchor="middle">单相实测电流与两路霍尔原始值（固定位置测试）</text>']
    colors = {"A": "#C0392B", "B": "#225785"}
    from bench_phase_hall_fit import linear_fit
    currents = [float(r["measured_A"]) for r in rows]
    xlo, xhi = (min(currents), max(currents)) if currents else (-3., 3.)
    xpad = max(.1, (xhi - xlo) * .08)
    xlo, xhi = xlo - xpad, xhi + xpad
    if xhi <= xlo:
        xlo, xhi = xlo - 1., xhi + 1.
    for j, key in enumerate(("hall_sin", "hall_cos")):
        x0, y0, w, h = 75+j*600, 75, 480, 335
        values = [r[key] for r in rows]
        lo, hi = min(values), max(values)
        pad = max(2., (hi-lo)*.08)
        lo, hi = lo-pad, hi+pad
        svg += [f'<text x="{x0+w/2}" y="58" text-anchor="middle">霍尔 {"Sin" if j==0 else "Cos"} / ADC</text>',
                f'<rect x="{x0}" y="{y0}" width="{w}" height="{h}" fill="none" stroke="#555"/>']
        for i in range(5):
            x = x0+w*i/4
            y = y0+h*i/4
            svg += [f'<path d="M{x},{y0}V{y0+h} M{x0},{y}H{x0+w}" stroke="#ddd" fill="none"/>',
                    f'<text x="{x}" y="435" text-anchor="middle">{xlo+(xhi-xlo)*i/4:.2f}</text>',
                    f'<text x="{x0-8}" y="{y+5}" text-anchor="end">{hi-(hi-lo)*i/4:.1f}</text>']
        for phase, leg, dash, selected in groups(rows):
            points = " ".join(f"{x0+(r['measured_A']-xlo)/(xhi-xlo)*w:.2f},{y0+(hi-r[key])/(hi-lo)*h:.2f}" for r in selected)
            svg.append(f'<polyline points="{points}" fill="none" stroke="{colors[phase]}" stroke-width="2"'+(' stroke-dasharray="6,4"' if dash else '')+'/>' )
        svg.append(f'<text x="{x0+w/2}" y="465" text-anchor="middle">实测相电流 (A)；红=A相，蓝=B相；虚线=反扫</text>')
    svg += ['</g></svg>']
    if not data_only:
        (folder/"current_vs_hall.svg").write_text("\n".join(svg), encoding="utf8")
    try:
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        import matplotlib
    except ImportError:
        return  # SVG remains available without optional matplotlib.
    from bench_phase_hall_fit import linear_fit
    with matplotlib.rc_context({"font.family": ["Microsoft YaHei", "SimHei", "DejaVu Sans"], "axes.unicode_minus": False}):
        fig = Figure(figsize=(12, 5.5), layout="constrained")
        FigureCanvasAgg(fig)
        axs = fig.subplots(1, 2)
        for ax, key, title in zip(axs, ("hall_sin", "hall_cos"), ("霍尔 Sin", "霍尔 Cos")):
            for phase, leg, dash, selected in groups(rows):
                ax.errorbar([r["measured_A"] for r in selected], [r[key] for r in selected],
                            yerr=[r[key+"_std"] for r in selected], color=colors[phase],
                            ls="--" if dash else "-", marker="o", ms=3, lw=1.4,
                            label=f"{phase}相 {'反扫' if dash else '正扫'}")
                fit = linear_fit(selected, key)
                if fit["valid"]:
                    xs = [min(r["measured_A"] for r in selected), max(r["measured_A"] for r in selected)]
                    ax.plot(xs, [fit["intercept_counts"]+fit["k_counts_per_A"]*x for x in xs],
                            color=colors[phase], ls=":", lw=1.,
                            label=f"{phase} {'反扫' if dash else '正扫'} k={fit['k_counts_per_A']:.3f} counts/A")
            ax.set(title=title, xlabel="实测相电流 (A)", ylabel="原始霍尔 ADC", xlim=(xlo, xhi))
            ax.axvline(0, color="#888", lw=.8)
            ax.grid(alpha=.25)
            ax.legend()
        position = rows[0].get("target_position_mm")
        where = f"位置 {position:g} mm" if position is not None else "定子固定测试"
        fig.suptitle(where+"：单相电流对原始霍尔的影响\n点为均值，误差棒为标准差，点线为线性拟合", fontsize=14)
        if data_only:
            from prod_report_plot_data import figure_model
            return figure_model(fig)
        fig.savefig(folder/"current_vs_hall.png", dpi=180)


def export_plots(folder, rows):
    if not rows:
        return
    folder = Path(folder)
    _export_all_positions(folder, rows)
    by_position = {}
    for row in rows:
        by_position.setdefault(row.get("position_index", 1), []).append(row)
    if len(by_position) == 1:
        _export_single(folder, rows)
    else:
        for index, selected in by_position.items():
            target = folder/f"position_{int(index):03d}"
            target.mkdir(exist_ok=True)
            _export_single(target, selected)


def draw_canvas(canvas, rows):
    """Draw the same four principal/cross coupling panels in the live Tk view."""
    canvas.delete("all")
    width = max(canvas.winfo_width(), 620)
    height = max(canvas.winfo_height(), 420)
    colors = {"A": "#C0392B", "B": "#225785"}
    currents = [float(r["measured_A"]) for r in rows]
    xlo, xhi = (min(currents), max(currents)) if currents else (-3., 3.)
    xpad = max(.1, (xhi - xlo) * .08)
    xlo, xhi = xlo - xpad, xhi + xpad
    if xhi <= xlo:
        xlo, xhi = xlo - 1., xhi + 1.
    panels = _coupling_panels()
    from bench_phase_hall_fit import linear_fit
    for panel_index, (phase, key, title) in enumerate(panels):
        col, row_index = panel_index % 2, panel_index // 2
        left = 45 + col * width / 2
        top = 38 + row_index * height / 2
        w = width / 2 - 75
        h = height / 2 - 82
        selected_all = [r for r in rows if r.get("phase") == phase]
        baseline = _zero_reference(selected_all, key)
        values = [float(r[key]) - baseline for r in selected_all] or [-1., 1.]
        low, high = min(values), max(values)
        pad = max(2., (high - low) * .12)
        low, high = low - pad, high + pad
        canvas.create_text(left + w / 2, top - 16, text=title, fill="#16496a")
        canvas.create_rectangle(left, top, left + w, top + h, outline="#888")
        for k in range(5):
            x = left + w * k / 4
            y = top + h * k / 4
            canvas.create_line(x, top, x, top + h, fill="#ddd")
            canvas.create_line(left, y, left + w, y, fill="#ddd")
            canvas.create_text(x, top + h + 13, text=f"{xlo + (xhi - xlo) * k / 4:.1f}")
        for leg, dash in (("increase", ()), ("decrease", (5, 3))):
            selected = [r for r in selected_all if r.get("leg") == leg]
            selected.sort(key=lambda r: float(r["measured_A"]))
            points = []
            for r in selected:
                x = left + (float(r["measured_A"]) - xlo) / (xhi - xlo) * w
                y = top + (high - (float(r[key]) - baseline)) / (high - low) * h
                points.extend((x, y))
            if len(points) >= 4:
                canvas.create_line(*points, fill=colors[phase], width=2, dash=dash)
            fit = linear_fit(selected, key) if selected else {"valid": False}
            if fit.get("valid"):
                fx0 = min(float(r["measured_A"]) for r in selected)
                fx1 = max(float(r["measured_A"]) for r in selected)
                fy0 = float(fit["intercept_counts"]) + float(fit["k_counts_per_A"]) * fx0 - baseline
                fy1 = float(fit["intercept_counts"]) + float(fit["k_counts_per_A"]) * fx1 - baseline
                fit_points = (
                    left + (fx0 - xlo) / (xhi - xlo) * w,
                    top + (high - fy0) / (high - low) * h,
                    left + (fx1 - xlo) / (xhi - xlo) * w,
                    top + (high - fy1) / (high - low) * h)
                canvas.create_line(*fit_points, fill=colors[phase], width=1,
                                   dash=(2, 2))
        canvas.create_text(left + w / 2, top + h + 31,
                           text="实测电流 / A；实线正扫，虚线反扫")

