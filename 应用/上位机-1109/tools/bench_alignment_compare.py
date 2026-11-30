"""Fixed-PWM three-level acquisition metadata and measured-current comparisons."""
import csv
import json
import math
from pathlib import Path
import statistics as st

TARGET_CURRENTS = (.45, .8, 1.2)
DEFAULT_LEVEL_PWMS = (1000, 1800, 2700)  # Editable starting estimates, never guaranteed amperes.


def validate_levels(config, max_diff):
    levels = config.get("current_levels")
    single=config.get("single_current_target_A")
    if levels is None and single is None:
        return
    if single is not None and (levels is not None or single not in TARGET_CURRENTS):
        raise ValueError("单档目标须为0.45、0.8或1.2 A，且不能同时选择三档")
    if levels is not None:
        _validate_three_levels(levels,max_diff)
    target=TARGET_CURRENTS[-1] if levels is not None else single
    if target>=config["current_limit_A"]:
        raise ValueError("实测电流停止上限必须高于所选目标档")
    tolerance=config.setdefault("current_band_tolerance_A",.1)
    interval=config.setdefault("level_cooldown_s",2.)
    if not math.isfinite(tolerance) or not .01<=tolerance<=.3:
        raise ValueError("目标电流容差须为0.01..0.3 A")
    if not math.isfinite(interval) or not .1<=interval<=30:
        raise ValueError("档间关断等待须为0.1..30 s")


def _validate_three_levels(levels,max_diff):
    if len(levels)!=3 or tuple(level.get("target_A") for level in levels)!=TARGET_CURRENTS:
        raise ValueError("三档目标必须依次为0.45、0.8、1.2 A")
    pwms = [level.get("pwm") for level in levels]
    if any(not isinstance(pwm,int) or not 1<=pwm<=max_diff for pwm in pwms):
        raise ValueError(f"三档CCR差值须为1..{max_diff}整数")
    if not pwms[0]<pwms[1]<pwms[2]:
        raise ValueError("三档CCR差值须逐档增加")


def comparison_summary(rows):
    """Never pool distinct parameters or replace measured amperes by nominal targets."""
    tagged=[r for r in rows if r.get("current_target_A") is not None and r.get("valid")]
    if not tagged:
        return dict(available=False, reason="尚无三档实测数据", rows=[], complete=False)
    latest=tagged[-1]
    group=latest["comparison_group"]
    selected=[r for r in tagged if r["comparison_group"]==group]
    groups={}
    for row in selected:
        key=(float(row["current_target_A"]),int(row["pwm"]),row["direction"])
        groups.setdefault(key,[]).append(row)
    summary=[]
    for (target,pwm,direction),part in sorted(groups.items(),key=lambda item:(item[0][0],item[0][1],("alpha+","beta+","alpha-","beta-").index(item[0][2]))):
        phase=[float(r["hall_current_comp_rad"]) for r in part]
        center=math.atan2(st.fmean(math.sin(v) for v in phase),st.fmean(math.cos(v) for v in phase))
        deviation=[math.atan2(math.sin(v-center),math.cos(v-center)) for v in phase]
        measured=[float(r["active_current_A"]) for r in part]
        summary.append(dict(target_A=target,pwm=pwm,direction=direction,count=len(part),
                            measured_mean_A=st.fmean(measured),measured_min_A=min(measured),measured_max_A=max(measured),
                            current_error_A=st.fmean(measured)-target,
                            within_target_count=sum(bool(r["within_current_band"]) for r in part),
                            all_within_target=all(bool(r["within_current_band"]) for r in part),
                            mean_hall_rad=center,mean_hall_deg=math.degrees(center),
                            repeatability_std_deg=math.degrees(st.pstdev(deviation)) if len(part)>1 else None,
                            repeatability_p2p_deg=math.degrees(max(deviation)-min(deviation)) if len(part)>1 else None,
                            delta_from_lowest_deg=None,
                            source_folders=sorted({r["capture_folder"] for r in part})))
    for row in summary:
        baseline=[r for r in summary if r["target_A"]==TARGET_CURRENTS[0] and r["direction"]==row["direction"]]
        # No ambiguous comparison if the operator tried more than one low-level PWM.
        if len(baseline)==1:
            d=row["mean_hall_rad"]-baseline[0]["mean_hall_rad"]
            row["delta_from_lowest_deg"]=math.degrees(math.atan2(math.sin(d),math.cos(d)))
    directions={"alpha+","beta+","alpha-","beta-"}
    coverage=all({r["direction"] for r in summary if r["target_A"]==target}==directions for target in TARGET_CURRENTS)
    return dict(available=True,comparison_group=group,node=latest["node"],motor_size=latest["motor_size"],
                rows=summary,complete=coverage and all(r["count"]>=2 and r["all_within_target"] for r in summary),
                four_direction_coverage=coverage,
                matched_points=sum(bool(r["within_current_band"]) for r in selected),total_points=len(selected),
                control="Fixed PWM per level; current is measured/classified, never servoed to nominal target",
                meaning="Window stability and target-current match do not prove physical d-axis alignment")


def export_comparison(folder,rows):
    folder=Path(folder)
    result=comparison_summary(rows)
    (folder/"current_comparison.json").write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False),encoding="utf8")
    if result["rows"]:
        with (folder/"current_comparison.csv").open("w",newline="",encoding="utf-8-sig") as f:
            writer=csv.DictWriter(f,fieldnames=list(result["rows"][0]));writer.writeheader();writer.writerows(result["rows"])
    return result
