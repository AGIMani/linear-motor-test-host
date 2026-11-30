"""Stationary Hall/scale comparison on Tk Canvas, SVG and optional PNG."""
from html import escape
import math
import tkinter as tk

COLORS = {"outbound": "#1976c5", "return": "#e67c20"}


def comparison_position(row):
    return row["comparison_hall_position_mm"] if "comparison_hall_position_mm" in row else row["source_hall_position_mm"]


def comparison_label(rows):
    return "板端最终反馈位置" if rows and rows[0].get("comparison_position_source") == "reported" else "原始ADC重算位置"


def plot_geometry(rows, width=1000, height=760):
    groups = {}
    for row in rows:
        x, y = row["comparison_magnetic_mm"], comparison_position(row)
        if not math.isfinite(x) or not math.isfinite(y):
            continue
        groups.setdefault((row["cycle"], row["direction"]), []).append((x, y))
    values = [p for points in groups.values() for p in points]
    xs = [x for x, _ in values]+[0.]
    xmin, xmax = min(xs), max(xs)
    if xmax-xmin < 1e-6:
        xmin, xmax = -.15, .15
    reverse = abs(xmin) > abs(xmax)
    margin = (xmax-xmin)*.02
    xstart, xend = (xmax+margin, xmin-margin) if reverse else (xmin-margin, xmax+margin)
    ys = [y for _, y in values]+[xmin, xmax]
    ymin, ymax = min(ys), max(ys)
    pad = max((ymax-ymin)*.05, .03)
    ymin, ymax = ymin-pad, ymax+pad
    errors = [y-x for x, y in values]+[0.]
    emin, emax = min(errors), max(errors)
    pad = max((emax-emin)*.12, .01)
    emin, emax = emin-pad, emax+pad
    left, right = 86, max(220, width-24)
    top, bottom = 74, max(140, height*.49)
    etop, ebottom = height*.64, max(height*.64+65, height-62)
    tx = lambda x: left+(x-xstart)/(xend-xstart)*(right-left)
    ty = lambda y: bottom-(y-ymin)/(ymax-ymin)*(bottom-top)
    te = lambda y: ebottom-(y-emin)/(emax-emin)*(ebottom-etop)
    curves = [(COLORS[key[1]], [(tx(x),ty(y)) for x,y in pts], [(tx(x),te(y-x)) for x,y in pts])
              for key, pts in groups.items()]
    return dict(left=left,right=right,top=top,bottom=bottom,etop=etop,ebottom=ebottom,
                xstart=xstart,xend=xend,ymin=ymin,ymax=ymax,emin=emin,emax=emax,
                curves=curves,ideal=(tx(xmin),ty(xmin),tx(xmax),ty(xmax)),zero=(left,te(0),right,te(0)))


def svg_step_chart(rows, width=1000, height=760, title=None):
    g=plot_geometry(rows,width,height)
    parts=[f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
           '<rect width="100%" height="100%" fill="white"/>',
           '<g font-family="Microsoft YaHei, sans-serif" font-size="14" fill="#344454">']
    def text(x,y,value,anchor="middle"):
        parts.append(f'<text x="{x:.2f}" y="{y:.2f}" text-anchor="{anchor}">{escape(str(value))}</text>')
    def line(coords,color="#dce3eb",dash=False):
        x1,y1,x2,y2=coords
        parts.append(f'<line x1="{x1:.2f}" y1="{y1:.2f}" x2="{x2:.2f}" y2="{y2:.2f}" stroke="{color}"'+(' stroke-dasharray="6 4"' if dash else '')+'/>')
    text(width/2,24,title or "0.15 mm 定步：磁栅真值与"+comparison_label(rows))
    text(g["left"],50,comparison_label(rows)+" mm","start")
    text(g["left"],g["etop"]-19,"误差：霍尔位置 − 磁栅真值 mm","start")
    for i in range(6):
        u=i/5
        px=g["left"]+u*(g["right"]-g["left"])
        xv=g["xstart"]+u*(g["xend"]-g["xstart"])
        for top,bottom,lo,hi in ((g["top"],g["bottom"],g["ymin"],g["ymax"]),
                                  (g["etop"],g["ebottom"],g["emin"],g["emax"])):
            py=bottom-u*(bottom-top)
            line((px,top,px,bottom));line((g["left"],py,g["right"],py))
            text(px,bottom+22,f"{xv:.4g}")
            text(g["left"]-8,py+5,f"{lo+u*(hi-lo):.4g}","end")
    line(g["ideal"],"#333333",True);line(g["zero"],"#333333",True)
    for color,positions,errors in g["curves"]:
        for pts in (positions,errors):
            coordinates=" ".join(f"{x:.2f},{y:.2f}" for x,y in pts)
            parts.append(f'<polyline points="{coordinates}" stroke="{color}" stroke-width="1.7" fill="none"/>')
            for x,y in pts:
                parts.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="2.4" fill="{color}"/>')
    for x,label,color in ((width-300,"去程",COLORS["outbound"]),(width-205,"回程",COLORS["return"]),(width-105,"理想 y=x","#333333")):
        line((x-28,48,x-7,48),color,color=="#333333");text(x,53,label,"start")
    text(width/2,height-15,"磁栅实测相对位置 mm（绘图方向按本次设置；不重新拟合零点或比例）")
    if not rows:
        text(width/2,height*.25,"等待有效停稳测点；已保存的原始数据不受影响")
    parts.append('</g></svg>')
    return "\n".join(parts)


def export_step_plots(folder, rows, title=None):
    svg=folder/"hall_step_comparison.svg"
    svg.write_text(svg_step_chart(rows,title=title),encoding="utf-8")
    files=[svg.name]
    try:
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        from matplotlib.font_manager import FontProperties
    except ImportError:
        return files,"未安装 Matplotlib，已生成 SVG 图，可用浏览器打开"
    font=FontProperties(family=["Microsoft YaHei","SimHei","DejaVu Sans"],size=10)
    fig=Figure(figsize=(10,8),layout="constrained");FigureCanvasAgg(fig)
    axes=fig.subplots(2,1)
    groups={}
    for r in rows:
        groups.setdefault((r["cycle"],r["direction"]),[]).append(r)
    seen=set()
    for (_,direction),points in groups.items():
        x=[p["comparison_magnetic_mm"] for p in points];y=[comparison_position(p) for p in points]
        label=("去程" if direction=="outbound" else "回程") if direction not in seen else "_nolegend_"
        seen.add(direction)
        axes[0].plot(x,y,".-",color=COLORS[direction],label=label,linewidth=1,markersize=4)
        axes[1].plot(x,[b-a for a,b in zip(x,y)],".-",color=COLORS[direction],label=label,linewidth=1,markersize=4)
    xvalues=[r["comparison_magnetic_mm"] for r in rows]+[0.]
    lo,hi=min(xvalues),max(xvalues)
    if hi-lo<1e-9:lo,hi=-.15,.15
    axes[0].plot([lo,hi],[lo,hi],"k--",label="理想 y=x",linewidth=1)
    axes[1].axhline(0,color="black",linestyle="--",linewidth=1)
    for ax in axes:
        if abs(lo)>abs(hi):ax.invert_xaxis()
        ax.set_xlabel("磁栅实测相对位置 (mm)",fontproperties=font)
        ax.grid(True,alpha=.25)
        ax.legend(prop=font)
    axes[0].set_ylabel(comparison_label(rows)+" (mm)",fontproperties=font)
    axes[1].set_ylabel("霍尔位置 − 磁栅真值 (mm)",fontproperties=font)
    fig.suptitle(title or "0.15 mm 定步霍尔位置对比（停稳逐点）",fontproperties=font)
    png=folder/"hall_step_comparison.png";fig.savefig(png,dpi=180)
    files.append(png.name)
    return files,""


class HallStepPlot(tk.Canvas):
    def __init__(self,parent):
        super().__init__(parent,background="white",highlightthickness=0)
        self.rows=[]
        self.bind("<Configure>",lambda _:self.redraw())

    def set_rows(self,rows):
        self.rows=list(rows);self.redraw()

    def redraw(self):
        self.delete("all")
        w,h=self.winfo_width(),self.winfo_height()
        if w<250 or h<250:return
        g=plot_geometry(self.rows,w,h)
        self.create_text(w/2,19,text="0.15 mm 定步：磁栅与"+comparison_label(self.rows),fill="#16496a")
        self.create_text(g["left"],48,text="霍尔位置 mm",anchor="w")
        self.create_text(g["left"],g["etop"]-17,text="误差 mm（霍尔 − 磁栅）",anchor="w")
        for i in range(6):
            u=i/5;x=g["left"]+u*(g["right"]-g["left"])
            for top,bottom,lo,hi in ((g["top"],g["bottom"],g["ymin"],g["ymax"]),(g["etop"],g["ebottom"],g["emin"],g["emax"])):
                y=bottom-u*(bottom-top)
                self.create_line(x,top,x,bottom,fill="#e3e8ed")
                self.create_line(g["left"],y,g["right"],y,fill="#e3e8ed")
                self.create_text(x,bottom+16,text=f"{g['xstart']+u*(g['xend']-g['xstart']):.4g}")
                self.create_text(g["left"]-8,y,text=f"{lo+u*(hi-lo):.4g}",anchor="e")
        self.create_line(*g["ideal"],fill="#333333",dash=(6,4))
        self.create_line(*g["zero"],fill="#333333",dash=(6,4))
        for color,positions,errors in g["curves"]:
            for points in (positions,errors):
                if len(points)>1:self.create_line(*(v for p in points for v in p),fill=color,width=1.5)
                for x,y in points:self.create_oval(x-2,y-2,x+2,y+2,fill=color,outline=color)
        self.create_text(w/2,h-16,text="磁栅实测相对位置 mm；虚线 y=x；蓝去程 / 橙回程")
        if not self.rows:self.create_text(w/2,h*.3,text="等待停稳测点",fill="#777777")
