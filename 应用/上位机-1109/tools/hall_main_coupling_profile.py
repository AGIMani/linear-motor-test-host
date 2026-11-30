"""Reproducible nine-point main-coupling profiles from the current seven-position run."""
import csv
import hashlib
from pathlib import Path
import statistics as st

ROOT = Path(__file__).resolve().parents[1]
CAPTURE = ROOT/'tools/captures/电流对霍尔影响/大电机1/不同位置/1/电流影响霍尔/phase_hall_20261027_153453_098410'
SELECTED_CCR = (-2781, -1855, -927, -463, 0, 463, 927, 1855, 2781)
PHASE_CHANNEL = {'A':'hall_sin', 'B':'hall_cos'}

def read_csv(name):
    with (CAPTURE/name).open(encoding='utf-8-sig',newline='') as f:
        rows=list(csv.DictReader(f))
    for row in rows:
        for key,value in list(row.items()):
            try: row[key]=float(value) if value else None
            except (ValueError,TypeError): pass
    return rows

def profiles(rows=None, excluded_position=None):
    rows=read_csv('points.csv') if rows is None else rows
    indices=sorted({int(r['position_index']) for r in rows if int(r['position_index'])!=excluded_position})
    result={}
    for phase,channel in PHASE_CHANNEL.items():
        groups={i:[r for r in rows if r['position_index']==i and r['phase']==phase and r['leg']=='increase'] for i in indices}
        zeros={i:next(r[channel] for r in g if r['target_ccr']==0) for i,g in groups.items()}
        knots=[]
        for target in SELECTED_CCR:
            selected=[next(r for r in groups[i] if r['target_ccr']==target) for i in indices]
            knots.append([st.fmean(r['measured_A'] for r in selected) if target else 0.,
                          st.fmean(r[channel]-zeros[i] for i,r in zip(indices,selected)) if target else 0.])
        assert len(knots)==9 and all(a[0]<b[0] for a,b in zip(knots,knots[1:]))
        result[phase]=knots
    return result

def delta(current,knots):
    import math
    if not math.isfinite(current): return 0.
    segment=0
    while segment<len(knots)-2 and current>knots[segment+1][0]:segment+=1
    x0,y0=knots[segment];x1,y1=knots[segment+1]
    return y0+(current-x0)/(x1-x0)*(y1-y0)

def header_text(table):
    text='''#ifndef APP_HALL_CURRENT_COMP_L_H
#define APP_HALL_CURRENT_COMP_L_H
/* LARGE motor 1 only: 2026-10-27, seven-position held-mover run, node 3.
 * Bench A=DRV2 -> Sin; bench B=DRV1 -> Cos. No cross-channel terms.
 * Source: tools/captures/电流对霍尔影响/大电机1/不同位置/1/电流影响霍尔/
 * phase_hall_20261027_153453_098410/points.csv.
 * Only increase rows train the profiles. For each position subtract that
 * phase's increase zero-current Hall value, then equally average seven
 * measured-current/delta pairs. Zero knot is exactly (0,0).
 * Selected CCR differences: -2781,-1855,-927,-463,0,463,927,1855,2781.
 * Inner segments interpolate; outer segments extend, never clamp.
 * Selected only for MOTOR_SIZE_L by app_hall_current_comp.h.
 */
'''
    for phase,name in [('A','Sin'),('B','Cos')]:
        knots=table[phase]
        xs=', '.join(f'{p[0]:.10f}f' for p in knots)
        ys=', '.join(f'{p[1]:.10f}f' for p in knots)
        text+=f'''
/* Bench {phase}, signed measured current in A, raw Hall delta in counts. */
static inline float APP_HallCurrentComp_L_{name}Delta(float currentA)
{{
    static const float x[9] = {{ {xs} }};
    static const float y[9] = {{ {ys} }};
    return APP_HallCurrentComp_Interpolate(currentA, x, y);
}}
'''
    return text+'\n#endif /* APP_HALL_CURRENT_COMP_L_H */\n'

if __name__=='__main__':
    import json
    target=ROOT/'User/App/Inc/app_hall_current_comp_l.h'
    table=profiles()
    target.write_text(header_text(table),encoding='utf8')
    print(json.dumps(table,ensure_ascii=False,indent=2))
