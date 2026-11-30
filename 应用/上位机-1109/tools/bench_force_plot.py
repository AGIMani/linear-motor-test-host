"""Lightweight force/stroke chart shared by the Tk view and SVG export."""
from html import escape
import math
import tkinter as tk

COLORS = {"outbound":"#1976c5", "return":"#e67c20"}


def curves(rows, include_nonuniform=False):
    groups, current, key = [], [], None
    for row in rows:
        wanted = (row.get("valid_pair") and row.get("direction") in COLORS
                  and (include_nonuniform or row.get("cruise") or row.get("stationary")))
        candidate = (row.get("cycle"), row.get("direction")) if wanted else None
        if candidate != key or not wanted:
            if current:groups.append((key[1], current))
            current=[]; key=candidate
        if wanted:
            x,y=float(row["stroke_mm"]),float(row["force_N"])
            if math.isfinite(x) and math.isfinite(y):current.append((x,y))
    if current:groups.append((key[1], current))
    return groups


def geometry(rows, width, height, include_nonuniform=False, stroke_length=None):
    groups=curves(rows,include_nonuniform)
    values=[p for _,group in groups for p in group]
    invalid=[r for r in rows if r.get("phase")=="invalid" and not r.get("valid_pair")
             and r.get("direction") in COLORS and math.isfinite(float(r["target_stroke_mm"]))]
    xmax=stroke_length if stroke_length is not None and stroke_length>0 else max(
        [x for x,_ in values]+[float(r["target_stroke_mm"]) for r in invalid],default=1)
    xmax=max(xmax,1e-9)
    ymin=min((y for _,y in values),default=-1); ymax=max((y for _,y in values),default=1)
    pad=max((ymax-ymin)*.1, abs(ymax)*.02, .01)
    ymin-=pad;ymax+=pad
    left,top,right,bottom=72,58,max(100,width-22),max(110,height-(116 if invalid else 68))
    xy=lambda x,y:(left+x/xmax*(right-left),bottom-(y-ymin)/(ymax-ymin)*(bottom-top))
    lines=[]
    for direction,group in groups:
        # Bound the number of screen/export vertices, preserving endpoints.
        stride=max(1,math.ceil(len(group)/3000))
        selected=group[::stride]
        if selected[-1]!=group[-1]:selected.append(group[-1])
        lines.append((COLORS[direction],[xy(x,y) for x,y in selected]))
    crosses=[(COLORS[r["direction"]], xy(float(r["target_stroke_mm"]),ymin)[0],
              bottom+(42 if r["direction"]=="outbound" else 60),
              f"第{r.get('point_index','?')}点 / 往返{r.get('cycle','?')}：{r.get('error_reason','无效点')}") for r in invalid]
    return dict(left=left,top=top,right=right,bottom=bottom,xmax=xmax,ymin=ymin,ymax=ymax,lines=lines,crosses=crosses)


def svg_chart(rows, include_nonuniform=False, stroke_length=None, stationary=False):
    stationary = stationary or any(r.get("stationary") for r in rows)
    w,h=1000,650;g=geometry(rows,w,h,include_nonuniform,stroke_length)
    parts=[f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
           '<rect width="100%" height="100%" fill="white"/>',
           '<g font-family="Microsoft YaHei, sans-serif" font-size="15" fill="#344454">']
    def text(x,y,value,anchor="middle"):
        parts.append(f'<text x="{x:.2f}" y="{y:.2f}" text-anchor="{anchor}">{escape(str(value))}</text>')
    text(w/2,25,"断电往返受力—行程图"+("（静止逐点）" if stationary else "（全程）" if include_nonuniform else "（匀速段）"))
    for i in range(6):
        x=g["left"]+(g["right"]-g["left"])*i/5
        y=g["bottom"]-(g["bottom"]-g["top"])*i/5
        parts.append(f'<path d="M{x:.2f},{g["top"]} V{g["bottom"]} M{g["left"]},{y:.2f} H{g["right"]}" stroke="#e3e8ed" fill="none"/>')
        text(x,g["bottom"]+23,f'{g["xmax"]*i/5:.4g}')
        text(g["left"]-9,y+5,f'{g["ymin"]+(g["ymax"]-g["ymin"])*i/5:.4g}',"end")
    parts.append(f'<path d="M{g["left"]},{g["top"]} V{g["bottom"]} H{g["right"]}" stroke="#536676" fill="none"/>')
    for color,points in g["lines"]:
        if len(points)==1:
            x,y=points[0];parts.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="2" fill="{color}"/>')
        else:
            coords=" ".join(f"{x:.2f},{y:.2f}" for x,y in points)
            parts.append(f'<polyline points="{coords}" stroke="{color}" stroke-width="1.8" fill="none"/>')
            if stationary:
                for x,y in points:
                    parts.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="2.5" fill="{color}"/>')
    for color,x,y,reason in g["crosses"]:
        parts.append(f'<path d="M{x-4:.2f},{y-4:.2f} l8,8 m-8,0 l8,-8" stroke="{color}" stroke-width="2"><title>{escape(reason)}</title></path>')
    if g["crosses"]:
        text(g["left"]-8,g["bottom"]+47,"去 ×","end")
        text(g["left"]-8,g["bottom"]+65,"回 ×","end")
        text(w/2,g["bottom"]+87,"× 无效测点：按计划位置标记，不代表力值；原因见 CSV / 悬停标记")
    text(w/2,h-12,"磁栅实测行程 mm（去程起点 = 0，回程沿同一坐标返回）")
    text(g["left"],45,"有符号力 N","start")
    for x,label,color in ((w-210,"去程",COLORS["outbound"]),(w-95,"回程",COLORS["return"])):
        parts.append(f'<path d="M{x-35},43 H{x-8}" stroke="{color}" stroke-width="3"/>');text(x,48,label,"start")
    if not g["lines"]:text(w/2,h/2,"暂无有效数据；原始记录仍保留")
    parts.append('</g></svg>')
    return "\n".join(parts)


class ForcePlot(tk.Canvas):
    def __init__(self,parent,stationary=False):
        super().__init__(parent,background="white",highlightthickness=0)
        self.rows=[];self.include_nonuniform=False;self.stroke_length=None
        self.stationary=stationary
        self.bind("<Configure>",lambda _:self.redraw())

    def set_rows(self,rows,include_nonuniform=False,stroke_length=None):
        self.rows=rows;self.include_nonuniform=include_nonuniform
        if stroke_length is not None:self.stroke_length=stroke_length
        self.redraw()

    def redraw(self):
        self.delete("all")
        w,h=self.winfo_width(),self.winfo_height()
        if w<150 or h<150:return
        g=geometry(self.rows,w,h,self.include_nonuniform,self.stroke_length)
        stationary=self.stationary or any(r.get("stationary") for r in self.rows)
        self.create_text(w/2,18,text="断电往返受力—行程图"+("（静止逐点）" if stationary else "（全程）" if self.include_nonuniform else "（匀速段）"),fill="#16496a")
        for i in range(6):
            x=g["left"]+(g["right"]-g["left"])*i/5
            y=g["bottom"]-(g["bottom"]-g["top"])*i/5
            self.create_line(x,g["top"],x,g["bottom"],fill="#e3e8ed")
            self.create_line(g["left"],y,g["right"],y,fill="#e3e8ed")
            self.create_text(x,g["bottom"]+18,text=f'{g["xmax"]*i/5:.4g}')
            self.create_text(g["left"]-9,y,text=f'{g["ymin"]+(g["ymax"]-g["ymin"])*i/5:.4g}',anchor="e")
        self.create_line(g["left"],g["top"],g["left"],g["bottom"],g["right"],g["bottom"],fill="#536676")
        for color,points in g["lines"]:
            if len(points)>1:self.create_line(*(v for p in points for v in p),fill=color,width=2)
            else:
                x,y=points[0];self.create_oval(x-2,y-2,x+2,y+2,fill=color,outline=color)
            if stationary and len(points)>1:
                for x,y in points:self.create_oval(x-2,y-2,x+2,y+2,fill=color,outline=color)
        for color,x,y,reason in g["crosses"]:
            for coords in ((x-4,y-4,x+4,y+4),(x-4,y+4,x+4,y-4)):
                self.create_line(*coords,fill=color,width=2,tags="invalid_point")
        if g["crosses"]:
            self.create_text(g["left"]-8,g["bottom"]+42,text="去 ×",anchor="e")
            self.create_text(g["left"]-8,g["bottom"]+60,text="回 ×",anchor="e")
            self.create_text(w/2,g["bottom"]+82,text="× 无效点（计划位置，非力值；原因见数据表）",fill="#9a3030")
        self.create_text(w/2,h-18,text="磁栅实测行程 mm（去程起点 = 0）")
        self.create_text(g["left"],43,text="有符号力 N",anchor="w")
        for x,label,color in ((w-160,"去程",COLORS["outbound"]),(w-70,"回程",COLORS["return"])):
            self.create_line(x-28,43,x-7,43,fill=color,width=3)
            self.create_text(x,43,text=label,anchor="w")
        if not g["lines"]:self.create_text(w/2,h/2,text="等待有效静止测力点" if stationary else "暂无有效匀速数据 / 可切换查看全程",fill="#777")
