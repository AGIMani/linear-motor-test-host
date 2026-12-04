"""轻量 Tk 画布图表：折线 / 散点，不依赖 matplotlib。

只做本程序需要的几件事：网格、坐标轴、零线、图例、空状态。
颜色与字体由调用方传入，保持与界面一致。
"""
from __future__ import annotations

import math
import tkinter as tk
from tkinter import font as tkfont

TEXT = "#1f2d3d"
MUTED = "#6b7a8c"
GRID = "#e8eef4"
AXIS = "#c3ced9"
FONT = "Microsoft YaHei UI"


def _nice_step(span: float) -> float:
    if not math.isfinite(span) or span <= 0:
        return 1.0
    raw = span / 4.0
    power = 10 ** math.floor(math.log10(raw))
    for factor in (1, 2, 2.5, 5, 10):
        if raw <= factor * power:
            return factor * power
    return 10 * power


def _fmt(value: float, step: float = 1.0) -> str:
    """按刻度间隔决定小数位，避免同一根轴出现 0.00 与 1.0 混排。"""
    if step >= 1:
        decimals = 0
    elif step >= 0.1:
        decimals = 1
    elif step >= 0.01:
        decimals = 2
    else:
        decimals = 3
    return f"{value:.{decimals}f}"


class Chart(tk.Canvas):
    def __init__(self, master, *, title: str = "", xlabel: str = "", ylabel: str = "",
                 height: int = 220, background: str = "#ffffff", empty_text: str = "尚无数据",
                 zero_color: str = AXIS, include_zero: bool = False, legend_wrap: bool = False):
        super().__init__(master, height=height, background=background,
                         highlightthickness=0, bd=0)
        self.chart_title = title
        self.xlabel = xlabel
        self.ylabel = ylabel
        self.empty_text = empty_text
        self.zero_color, self.include_zero, self.legend_wrap = zero_color, include_zero, legend_wrap
        self.legend_font = tkfont.Font(self, font=(FONT, 10)) if legend_wrap else None
        self._legend_layout = []
        self.series: list[dict] = []
        self.bind("<Configure>", lambda _event: self.redraw())

    # ------------------------------------------------------------------ 数据
    def set_series(self, series: list[dict], *, xlabel: str | None = None,
                   ylabel: str | None = None, title: str | None = None,
                   empty_text: str | None = None) -> None:
        self.series = [dict(item, points=list(item.get("points", []))) for item in series]
        if xlabel is not None:
            self.xlabel = xlabel
        if ylabel is not None:
            self.ylabel = ylabel
        if title is not None:
            self.chart_title = title
        if empty_text is not None:
            self.empty_text = empty_text
        self.redraw()

    def clear(self) -> None:
        self.series = []
        self.redraw()

    # ------------------------------------------------------------------ 绘制
    def redraw(self) -> None:
        self.delete("all")
        width, height = self.winfo_width(), self.winfo_height()
        if width < 120 or height < 90:
            return
        left, right, top, bottom = 84, 18, 38, 46
        if self.legend_wrap:
            cursor, row = left, 0
            self._legend_layout = []
            for item in self.series:
                if not item.get('name'):
                    continue
                needed = self.legend_font.measure(item['name'])+42
                if cursor > left and cursor+needed > width-right:
                    row += 1; cursor = left
                self._legend_layout.append((cursor, 44+row*22, item))
                cursor += needed
            top = 62+row*22
            if height < top+bottom+100:
                self.configure(height=top+bottom+140)
                return
        x0, x1 = left, width - right
        y0, y1 = top, height - bottom

        points = [
            (x, y)
            for item in self.series
            for x, y in item["points"]
            if x is not None and y is not None and math.isfinite(x) and math.isfinite(y)
        ]
        if not points:
            self._draw_frame(x0, y0, x1, y1)
            self.create_text((x0 + x1) / 2, (y0 + y1) / 2, text=self.empty_text,
                             fill=MUTED, font=(FONT, 12))
            self._draw_titles(x0, x1, y0, y1, width, height)
            return

        xs = [p[0] for p in points]
        ys = [p[1] for p in points]
        if self.include_zero:
            ys.append(0.)
        xmin, xmax = min(xs), max(xs)
        ymin, ymax = min(ys), max(ys)
        if xmax - xmin < 1e-9:
            xmin, xmax = xmin - 1, xmax + 1
        if ymax - ymin < 1e-9:
            padding = abs(ymax) * 0.1 + 1
            ymin, ymax = ymin - padding, ymax + padding

        step_y = _nice_step(ymax - ymin)
        y_lo = math.floor(ymin / step_y) * step_y
        y_hi = math.ceil(ymax / step_y) * step_y
        if y_hi - y_lo < 1e-9:
            y_hi = y_lo + step_y

        step_x = _nice_step(xmax - xmin)
        x_lo = math.floor(xmin / step_x) * step_x
        x_hi = math.ceil(xmax / step_x) * step_x
        if x_hi - x_lo < 1e-9:
            x_hi = x_lo + step_x

        def sx(value: float) -> float:
            return x0 + (value - x_lo) / (x_hi - x_lo) * (x1 - x0)

        def sy(value: float) -> float:
            return y1 - (value - y_lo) / (y_hi - y_lo) * (y1 - y0)

        # 网格与刻度
        value = y_lo
        while value <= y_hi + 1e-9:
            y = sy(value)
            self.create_line(x0, y, x1, y, fill=GRID)
            self.create_text(x0 - 8, y, text=_fmt(value, step_y), anchor="e",
                             fill=MUTED, font=(FONT, 11))
            value += step_y
        value = x_lo
        while value <= x_hi + 1e-9:
            x = sx(value)
            self.create_line(x, y0, x, y1, fill=GRID)
            self.create_text(x, y1 + 10, text=_fmt(value, step_x), anchor="n",
                             fill=MUTED, font=(FONT, 11))
            value += step_x

        # 零线
        if not self.include_zero and y_lo < 0 < y_hi:
            y = sy(0)
            self.create_line(x0, y, x1, y, fill=AXIS, dash=(3, 3))

        # 曲线：先画折线，再画散点，避免拟合线盖住实测点
        ordered_series = sorted(self.series, key=lambda s: 0 if s.get("style", "line") == "line" else 1)
        for item in ordered_series:
            points_list = item["points"]
            if not points_list:
                continue
            colour = item.get("color", "#1878b9")
            style = item.get("style", "line")
            preserve_order = bool(item.get("preserve_order", False))
            segments = []
            current_seg = []
            for x, y in points_list:
                if x is None or y is None or not (math.isfinite(x) and math.isfinite(y)):
                    if current_seg:
                        segments.append(current_seg)
                        current_seg = []
                else:
                    current_seg.append((x, y))
            if current_seg:
                segments.append(current_seg)
            if style == "line":
                for seg in segments:
                    ordered = seg if preserve_order else sorted(seg)
                    if len(ordered) > 1:
                        coords = []
                        for x, y in ordered:
                            coords.extend((sx(x), sy(y)))
                        self.create_line(*coords, fill=colour, width=item.get("width", 2),
                                         smooth=False, dash=item.get("dash"))
            radius = item.get("radius", 3)
            for seg in segments:
                for x, y in seg:
                    cx, cy = sx(x), sy(y)
                    if radius <= 0:continue
                    marker = item.get('marker', 'o')
                    if marker == 'x':
                        self.create_line(cx-radius, cy-radius, cx+radius, cy+radius, fill=colour, width=2)
                        self.create_line(cx-radius, cy+radius, cx+radius, cy-radius, fill=colour, width=2)
                    else:
                        draw = self.create_rectangle if marker == 's' else self.create_oval
                        draw(cx-radius, cy-radius, cx+radius, cy+radius,
                             fill='' if item.get('hollow') else colour,
                             outline=colour if item.get('hollow') else '#ffffff', width=1)

        self._draw_frame(x0, y0, x1, y1)
        if self.include_zero and y_lo <= 0 <= y_hi:
            self.create_line(x0, sy(0), x1, sy(0), fill=self.zero_color, width=2, tags='zero_baseline')
            near_top = sy(0)-y0 < 22
            self.create_text(x1-4, sy(0)+(4 if near_top else -4), text='0 N',
                             anchor='ne' if near_top else 'se', fill=self.zero_color,
                             font=(FONT, 10), tags='zero_baseline_label')
        self._draw_titles(x0, x1, y0, y1, width, height)

    def _draw_frame(self, x0, y0, x1, y1) -> None:
        self.create_rectangle(x0, y0, x1, y1, outline=AXIS)

    def _draw_titles(self, x0, x1, y0, y1, width, height) -> None:
        if self.chart_title:
            self.create_text(x0, 20 if self.legend_wrap else y0 - 18, text=self.chart_title, anchor="w",
                             fill=TEXT, font=(FONT, 12, "bold"))
        if self.legend_wrap:
            for x, y, item in self._legend_layout:
                self.create_line(x, y, x+18, y, fill=item.get('color', '#1878b9'),
                                 dash=item.get('dash'), width=2)
                self.create_text(x+23, y, text=item['name'], anchor='w', fill=MUTED,
                                 font=self.legend_font, tags='wrapped_legend')
        # 图例靠右；按可用宽度显示。
        cursor = x1
        for item in (() if self.legend_wrap else reversed(self.series)):
            name = item.get("name", "")
            if not name:
                continue
            text_width = 16 + len(name) * 15
            if cursor - text_width < x0 + 40:
                break
            cursor -= text_width
            self.create_line(cursor, y0 - 18, cursor + 16, y0 - 18,
                             fill=item.get("color", "#1878b9"), width=3)
            self.create_text(cursor + 20, y0 - 18, text=name, anchor="w",
                             fill=MUTED, font=(FONT, 11))
            cursor -= 8
        if self.xlabel:
            self.create_text((x0 + x1) / 2, height - 16, text=self.xlabel,
                             fill=MUTED, font=(FONT, 11))
        if self.ylabel:
            self.create_text(18, (y0 + y1) / 2, text=self.ylabel, angle=90,
                             fill=MUTED, font=(FONT, 11))
