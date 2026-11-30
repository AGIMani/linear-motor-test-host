"""Per-position OLS of raw Hall counts versus measured phase current."""
import csv
import json
import math
from pathlib import Path
import statistics as st


def linear_fit(rows, channel):
    """Equal weight per stopped current level; never force the intercept to zero."""
    result = dict(valid=False, reason="", points=len(rows), k_counts_per_A=None,
                  intercept_counts=None, r_squared=None, rmse_counts=None,
                  max_abs_residual_counts=None, k_standard_error=None,
                  current_min_A=None, current_max_A=None)
    if len(rows) < 3 or len({round(r.get("target_A", r.get("target_ccr")), 8) for r in rows}) < 3:
        result["reason"] = "至少需要3个不同扫描档位"
        return result
    xs, ys = [r["measured_A"] for r in rows], [r[channel] for r in rows]
    if not all(math.isfinite(v) for v in xs+ys):
        result["reason"] = "电流或霍尔数据含非有限值"
        return result
    result.update(current_min_A=min(xs), current_max_A=max(xs))
    mx, my = st.fmean(xs), st.fmean(ys)
    sxx = sum((x-mx)**2 for x in xs)
    if max(xs)-min(xs) < .01 or sxx < 1e-12:
        result["reason"] = "实测电流跨度不足0.01 A，无法可靠拟合"
        return result
    k = sum((x-mx)*(y-my) for x,y in zip(xs,ys))/sxx
    b = my-k*mx
    residuals = [y-(k*x+b) for x,y in zip(xs,ys)]
    sse, syy = sum(v*v for v in residuals), sum((y-my)**2 for y in ys)
    result.update(valid=True, k_counts_per_A=k, intercept_counts=b,
                  r_squared=1-sse/syy if syy > 1e-12 else None,
                  rmse_counts=math.sqrt(sse/len(xs)),
                  max_abs_residual_counts=max(abs(v) for v in residuals),
                  k_standard_error=math.sqrt(sse/(len(xs)-2)/sxx))
    return result


def fit_rows(rows):
    groups = {}
    for row in rows:
        if row["leg"] in ("increase", "decrease"):
            groups.setdefault((row.get("position_index", 1), row["phase"]), []).append(row)
    results = []
    for (index, phase), points in sorted(groups.items()):
        for leg in ("combined", "increase", "decrease"):
            selected = [r for r in points if leg == "combined" or r["leg"] == leg]
            if not selected:
                continue
            positions = [r["position_mm"] for r in selected if r.get("position_mm") is not None]
            for channel in ("hall_sin", "hall_cos"):
                results.append(dict(position_index=index,
                    target_position_mm=selected[0].get("target_position_mm"),
                    position_mm=st.fmean(positions) if positions else None,
                    phase=phase, leg=leg, channel=channel, **linear_fit(selected, channel)))
    return results


def export_fits(folder, rows):
    folder = Path(folder)
    fits = fit_rows(rows)
    document = dict(model="Hall_raw_counts = intercept_counts + k_counts_per_A * measured_current_A",
                    weighting="equal weight per stationary current point; increase/decrease fitted separately and combined; baseline/final_zero excluded",
                    scope="per position, per excited phase, per raw Hall channel; not a pooled fit across positions",
                    fits=fits)
    (folder/"linear_fits.json").write_text(json.dumps(document, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf8")
    with (folder/"linear_fits.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        if fits:
            writer = csv.DictWriter(stream, fieldnames=list(fits[0]))
            writer.writeheader()
            writer.writerows(fits)
    return fits
