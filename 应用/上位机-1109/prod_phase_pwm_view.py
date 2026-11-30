"""Live, per-phase current vs. confirmed bridge PWM, using the report's fit."""
import tkinter as tk
from tkinter import ttk

from prod_chart import Chart, FONT, MUTED
from prod_phase_pwm_report import analyze_pwm_current, current_equation, pwm_level_means


class PhasePwmCurrentView(ttk.Frame):
    def __init__(self, parent):
        super().__init__(parent)
        self.charts = {}
        self.captions = {}
        header = ttk.Frame(self)
        header.grid(row=0, column=0, columnspan=2, sticky='ew', pady=(2, 4))
        ttk.Label(header, text='A/B 相电流随 PWM 变化 · 实时拟合',
                  font=(FONT, 12, 'bold')).pack(side='left')
        ttk.Label(header, text='点：实测　蓝实线：各档均值　橙虚线：线性拟合',
                  style='Sub.TLabel').pack(side='left', padx=(12, 0))
        for col, phase in enumerate(('A', 'B')):
            self.columnconfigure(col, weight=1, uniform='phase')
            chart = Chart(self, title=f'{phase} 相', xlabel='PWM 回读差值 ΔCCR（计数）',
                          ylabel='实测相电流 / A', height=226, empty_text='等待有效 PWM 回读与电流测点')
            chart.configure(width=1)
            chart.grid(row=1, column=col, sticky='nsew')
            self.charts[phase] = chart
            caption = tk.StringVar(self)
            self.captions[phase] = caption
            tk.Label(self, textvariable=caption, bg='white', fg=MUTED, font=(FONT, 10),
                     height=2, anchor='n').grid(row=2, column=col, sticky='ew')
        self.set_rows(())

    def set_rows(self, rows):
        points, fits = analyze_pwm_current(rows)
        for phase, samples in points.items():
            fit = fits[phase]
            series = []
            caption = ''
            if samples:
                means = pwm_level_means(samples)
                series = [dict(style='scatter', points=samples, color='#347b9b', radius=2.5),
                          dict(style='line', points=means, color='#0b6684', radius=0)]
                slope, intercept = fit['slope_A_per_CCR'], fit['intercept_A']
                counts = f"{fit['points']} 个有效测点 · {fit['pwm_levels']} 档 PWM"
                if slope is None:
                    caption = counts + ' · 等待第二个不同档位'
                else:
                    ends = (means[0][0], means[-1][0])
                    series.append(dict(style='line', points=[(x, slope*x+intercept) for x in ends],
                                       color='#b34b27', dash=(6, 4), radius=0))
                    r2 = '—' if fit['r_squared'] is None else f"{fit['r_squared']:.4f}"
                    caption = f"I = {current_equation(fit)}\nR² = {r2}　·　{counts}"
            self.captions[phase].set(caption)
            self.charts[phase].set_series(series)
