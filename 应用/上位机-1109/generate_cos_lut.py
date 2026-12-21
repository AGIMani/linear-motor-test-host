#!/usr/bin/env python3
"""从霍尔原始 ADC 数据生成 31 点位置 COS 补偿表（CAN 0x20E 组 13）。

输入 CSV 需包含方向、工件位置、COS 原始 counts 三列，默认列名为
`方向`、`工件位置mm`、`Cos原始counts`。脚本按方向分别插值到
14.0～17.0 mm（位置 −14.0～−17.0 mm）的 0.1 mm 网格，再取平均。
"""
from __future__ import annotations

import argparse
import bisect
import csv
import html
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Iterable, Sequence

DEFAULT_START_MM = 14.0
DEFAULT_STEP_MM = 0.1
DEFAULT_POINTS = 31
DEFAULT_DIRECTION_COLUMN = "方向"
DEFAULT_POSITION_COLUMN = "工件位置mm"
DEFAULT_COS_COLUMN = "Cos原始counts"
DEFAULT_CSV_NAME = "霍尔两路原始ADC.csv"
DEFAULT_OUTPUT_JSON = "位置COS补偿表.json"
DEFAULT_OUTPUT_CSV = "位置COS补偿表.csv"
DEFAULT_OUTPUT_SVG = "位置COS补偿表.svg"


def find_input_csv(path: Path) -> Path:
    """接受 CSV 文件或电机数据目录，返回霍尔原始 ADC CSV 路径。"""
    if path.is_file():
        return path
    if not path.is_dir():
        raise FileNotFoundError(f"输入路径不存在: {path}")
    candidates = (
        path / "位置补偿表数据" / DEFAULT_CSV_NAME,
        path / DEFAULT_CSV_NAME,
    )
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    matches = list(path.rglob(DEFAULT_CSV_NAME))
    if len(matches) == 1:
        return matches[0]
    if not matches:
        raise FileNotFoundError(
            f"在 {path} 下未找到 {DEFAULT_CSV_NAME}，请用 --input 指定 CSV"
        )
    raise ValueError(f"在 {path} 下找到多个 {DEFAULT_CSV_NAME}，请用 --input 指定")


def infer_motor_serial(csv_path: Path) -> str:
    parent = csv_path.parent
    if parent.name == "位置补偿表数据":
        return parent.parent.name
    return parent.name


def default_output_dir(input_path: Path, csv_path: Path) -> Path:
    if input_path.is_dir():
        candidate = input_path / "位置补偿表数据"
        return candidate if candidate.is_dir() else input_path
    return csv_path.parent


def _merge_duplicate_positions(points: Iterable[tuple[float, float]]) -> list[tuple[float, float]]:
    merged: dict[float, list[float]] = {}
    for position, cos_counts in points:
        merged.setdefault(position, []).append(cos_counts)
    return sorted((position, sum(values) / len(values)) for position, values in merged.items())


def load_hall_csv(
    csv_path: Path,
    direction_column: str = DEFAULT_DIRECTION_COLUMN,
    position_column: str = DEFAULT_POSITION_COLUMN,
    cos_column: str = DEFAULT_COS_COLUMN,
) -> dict[str, list[tuple[float, float]]]:
    """读取 CSV，返回 {方向: [(位置mm, COS counts), ...]}，每个方向按位置排序。"""
    groups: dict[str, list[tuple[float, float]]] = {}
    with csv_path.open(encoding="utf-8-sig", newline="") as fp:
        reader = csv.DictReader(fp)
        fields = set(reader.fieldnames or ())
        missing = {direction_column, position_column, cos_column} - fields
        if missing:
            raise ValueError(f"CSV 缺少列: {', '.join(sorted(missing))}")
        for line_no, row in enumerate(reader, 2):
            direction = (row.get(direction_column) or "").strip() or "default"
            try:
                position = float(row[position_column])
                cos_counts = float(row[cos_column])
            except (TypeError, ValueError) as exc:
                raise ValueError(f"第 {line_no} 行位置或 COS 不是有效数值") from exc
            if not math.isfinite(position) or not math.isfinite(cos_counts):
                raise ValueError(f"第 {line_no} 行包含 NaN 或无穷大")
            groups.setdefault(direction, []).append((position, cos_counts))
    groups = {
        direction: _merge_duplicate_positions(points)
        for direction, points in groups.items()
        if len(points) >= 2
    }
    if not groups:
        raise ValueError("没有可用的方向数据（每个方向至少需要 2 个点）")
    return groups


def interp_extrap(points: Sequence[tuple[float, float]], x: float) -> float:
    """分段线性插值；超出范围时用最近两点线性外推。"""
    xs = [point[0] for point in points]
    ys = [point[1] for point in points]
    if len(xs) < 2:
        raise ValueError("插值至少需要 2 个点")
    if x <= xs[0]:
        x0, x1, y0, y1 = xs[0], xs[1], ys[0], ys[1]
    elif x >= xs[-1]:
        x0, x1, y0, y1 = xs[-2], xs[-1], ys[-2], ys[-1]
    else:
        index = bisect.bisect_left(xs, x)
        x0, x1, y0, y1 = xs[index - 1], xs[index], ys[index - 1], ys[index]
    if x1 == x0:
        return y0
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0)


def build_cos_lut(
    groups: dict[str, list[tuple[float, float]]],
    start_mm: float = DEFAULT_START_MM,
    step_mm: float = DEFAULT_STEP_MM,
    points: int = DEFAULT_POINTS,
    *,
    allow_nonmonotonic: bool = False,
) -> tuple[list[float], list[str]]:
    """返回 (31 点平均 COS 表, 警告列表)。位置轴为 start_mm 到 start_mm+(points-1)*step_mm。"""
    if points < 2:
        raise ValueError("points 必须至少为 2")
    if step_mm <= 0.0 or not math.isfinite(step_mm) or not math.isfinite(start_mm):
        raise ValueError("start_mm/step_mm 必须是有限数且 step_mm > 0")
    targets = [start_mm + index * step_mm for index in range(points)]
    warnings: list[str] = []
    outside = {name: 0 for name in groups}
    ranges = {name: (points[0][0], points[-1][0]) for name, points in groups.items()}
    values: list[float] = []
    for travel in targets:
        position = -travel
        samples = []
        for name, group in groups.items():
            low, high = ranges[name]
            if position < low or position > high:
                outside[name] += 1
            samples.append(interp_extrap(group, position))
        values.append(round(sum(samples) / len(samples), 2))

    for name, count in outside.items():
        if count:
            low, high = ranges[name]
            warnings.append(
                f"{name}: {count} 个目标点超出数据范围 [{low:.3f}, {high:.3f}] mm，已线性外推"
            )
    if any(value == 0.0 for value in values):
        warnings.append("表中存在 0，固件会视为整表不启用")
    for index, value in enumerate(values):
        if not math.isfinite(value) or not 0.0 <= value <= 4095.0:
            raise ValueError(f"第 {index} 点 {value} 超出 0～4095")
    if not allow_nonmonotonic:
        for index in range(1, len(values)):
            if values[index] <= values[index - 1]:
                raise ValueError(
                    f"第 {index - 1}、{index} 点非严格递增（{values[index - 1]}, {values[index]}）；"
                    "可加 --allow-nonmonotonic 跳过检查"
                )
    if (start_mm, step_mm, points) != (DEFAULT_START_MM, DEFAULT_STEP_MM, DEFAULT_POINTS):
        warnings.append(
            f"当前表参数 {start_mm}/{step_mm}/{points} 与固件固定值 "
            f"{DEFAULT_START_MM}/{DEFAULT_STEP_MM}/{DEFAULT_POINTS} 不一致"
        )
    return values, warnings


def _svg_polyline(points: Sequence[tuple[float, float]], px, py) -> str:
    return " ".join(f"{px(travel):.2f},{py(value):.2f}" for travel, value in points)


def write_svg(
    path: Path,
    values: Sequence[float],
    groups: dict[str, list[tuple[float, float]]],
    start_mm: float,
    step_mm: float,
    title: str,
) -> None:
    targets = [start_mm + index * step_mm for index in range(len(values))]
    series = []
    for name, points in groups.items():
        series.append((name, [interp_extrap(points, -travel) for travel in targets]))
    series.append(("平均（表值）", list(values)))
    y_values = [value for _, values_ in series for value in values_]
    y_min, y_max = min(y_values), max(y_values)
    y_pad = max(10.0, (y_max - y_min) * 0.08)
    y_lo, y_hi = y_min - y_pad, y_max + y_pad
    width, height = 960, 520
    left, right, top, bottom = 80, 930, 40, 450
    span = max(1e-9, (len(values) - 1) * step_mm)

    def px(travel: float) -> float:
        return left + (travel - start_mm) / span * (right - left)

    def py(value: float) -> float:
        return bottom - (value - y_lo) / (y_hi - y_lo) * (bottom - top)

    colors = ("#1f77b4", "#d62728", "#9467bd", "#ff7f0e", "#17becf")
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
        f'viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
        f'<rect x="{left}" y="{top}" width="{right - left}" height="{bottom - top}" '
        'fill="none" stroke="#888"/>',
    ]
    tick_count = min(4, len(values) - 1)
    for tick in range(tick_count + 1):
        travel = start_mm + tick * span / tick_count
        x = px(travel)
        parts.append(f'<line x1="{x:.2f}" y1="{top}" x2="{x:.2f}" y2="{bottom}" stroke="#e5e5e5"/>')
        parts.append(
            f'<text x="{x:.2f}" y="{bottom + 20}" text-anchor="middle" font-size="13" '
            f'fill="#444">{travel:.1f} mm</text>'
        )
    for tick in range(5):
        value = y_lo + (y_hi - y_lo) * tick / 4
        y = py(value)
        parts.append(f'<line x1="{left}" y1="{y:.2f}" x2="{right}" y2="{y:.2f}" stroke="#e5e5e5"/>')
        parts.append(
            f'<text x="{left - 8}" y="{y + 4:.2f}" text-anchor="end" font-size="13" '
            f'fill="#444">{value:.0f}</text>'
        )
    legend_x = right - 260
    for index, (name, values_) in enumerate(series):
        color = "#2ca02c" if name.startswith("平均") else colors[index % len(colors)]
        width_attr = 2.4 if name.startswith("平均") else 1.5
        dash = "" if name.startswith("平均") else ' stroke-dasharray="5 4"'
        points = list(zip(targets, values_))
        parts.append(
            f'<polyline points="{_svg_polyline(points, px, py)}" fill="none" '
            f'stroke="{color}" stroke-width="{width_attr}"{dash}/>'
        )
        parts.append(
            f'<text x="{legend_x}" y="{top + 20 + index * 20}" font-size="13" '
            f'fill="{color}">{html.escape(name)}</text>'
        )
    parts.append(
        f'<text x="{(left + right) / 2:.2f}" y="22" text-anchor="middle" font-size="16" '
        f'fill="#222">{html.escape(title)}</text>'
    )
    parts.append(
        f'<text x="{(left + right) / 2:.2f}" y="{height - 12}" text-anchor="middle" '
        'font-size="13" fill="#444">行程 mm（对应位置为负值）</text>'
    )
    parts.append(
        f'<text x="18" y="{(top + bottom) / 2:.2f}" text-anchor="middle" font-size="13" '
        f'fill="#444" transform="rotate(-90 18 {(top + bottom) / 2:.2f})">COS ADC counts</text>'
    )
    parts.append("</svg>")
    path.write_text("\n".join(parts) + "\n", encoding="utf-8")


def write_outputs(
    output_dir: Path,
    values: Sequence[float],
    groups: dict[str, list[tuple[float, float]]],
    *,
    start_mm: float,
    step_mm: float,
    motor_serial: str,
    motor_id: int | None,
    motor_size: str | None,
    source: str,
    warnings: Sequence[str],
    write_preview: bool = True,
) -> tuple[Path, Path, Path | None]:
    output_dir.mkdir(parents=True, exist_ok=True)
    json_path = output_dir / DEFAULT_OUTPUT_JSON
    csv_path = output_dir / DEFAULT_OUTPUT_CSV
    svg_path = output_dir / DEFAULT_OUTPUT_SVG if write_preview else None
    targets = [start_mm + index * step_mm for index in range(len(values))]
    document = {
        "kind": "position_cos_lut",
        "format": 1,
        "motor_serial": motor_serial,
        "motor_id": motor_id,
        "motor_size": motor_size,
        "start_mm": start_mm,
        "step_mm": step_mm,
        "point_count": len(values),
        "source": source,
        "method": "各方向分别线性插值到目标位置后取平均；超出数据范围时用最近两点线性外推",
        "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "warnings": list(warnings),
        "values": list(values),
    }
    with json_path.open("w", encoding="utf-8") as fp:
        json.dump(document, fp, ensure_ascii=False, indent=2)
        fp.write("\n")

    with csv_path.open("w", encoding="utf-8-sig", newline="") as fp:
        writer = csv.writer(fp)
        writer.writerow(
            ["序号", "位置mm", "行程mm"]
            + [f"{name}_COS_counts" for name in groups]
            + ["平均COS_counts"]
        )
        for index, (travel, value) in enumerate(zip(targets, values)):
            writer.writerow(
                [index, f"{-travel:.1f}", f"{travel:.1f}"]
                + [f"{interp_extrap(group, -travel):.2f}" for group in groups.values()]
                + [f"{value:.2f}"]
            )

    if svg_path is not None:
        write_svg(
            svg_path,
            values,
            groups,
            start_mm,
            step_mm,
            f"{motor_serial} 位置 COS 补偿表（{start_mm:g}～{start_mm + (len(values) - 1) * step_mm:g} mm）",
        )
    return json_path, csv_path, svg_path


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="从霍尔原始 ADC 数据生成 31 点位置 COS 补偿表（0x20E 组 13）。"
    )
    parser.add_argument("--input", required=True, type=Path,
                        help="电机数据目录或霍尔原始 ADC CSV 路径")
    parser.add_argument("--output-dir", type=Path, default=None,
                        help="输出目录；默认写到 CSV 所在目录")
    parser.add_argument("--motor-serial", default=None,
                        help="电机编号；默认从数据目录名推断")
    parser.add_argument("--motor-id", type=int, default=None, help="CAN 节点 ID")
    parser.add_argument("--motor-size", default=None, help="电机尺寸说明，如 中电机")
    parser.add_argument("--start-mm", type=float, default=DEFAULT_START_MM)
    parser.add_argument("--step-mm", type=float, default=DEFAULT_STEP_MM)
    parser.add_argument("--points", type=int, default=DEFAULT_POINTS)
    parser.add_argument("--direction-column", default=DEFAULT_DIRECTION_COLUMN)
    parser.add_argument("--position-column", default=DEFAULT_POSITION_COLUMN)
    parser.add_argument("--cos-column", default=DEFAULT_COS_COLUMN)
    parser.add_argument("--no-svg", action="store_true", help="不生成 SVG 预览")
    parser.add_argument("--allow-nonmonotonic", action="store_true",
                        help="允许表值非严格递增（固件查表可能异常）")
    args = parser.parse_args(argv)
    try:
        input_path = args.input
        csv_path = find_input_csv(input_path)
        groups = load_hall_csv(
            csv_path,
            args.direction_column,
            args.position_column,
            args.cos_column,
        )
        values, warnings = build_cos_lut(
            groups,
            args.start_mm,
            args.step_mm,
            args.points,
            allow_nonmonotonic=args.allow_nonmonotonic,
        )
        output_dir = args.output_dir or default_output_dir(input_path, csv_path)
        serial = args.motor_serial or infer_motor_serial(csv_path)
        json_path, out_csv_path, svg_path = write_outputs(
            output_dir,
            values,
            groups,
            start_mm=args.start_mm,
            step_mm=args.step_mm,
            motor_serial=serial,
            motor_id=args.motor_id,
            motor_size=args.motor_size,
            source=csv_path.name,
            warnings=warnings,
            write_preview=not args.no_svg,
        )
    except Exception as exc:
        print(f"错误: {exc}", file=sys.stderr)
        return 1
    print(f"输入: {csv_path}")
    print(f"方向: {', '.join(f'{name}({len(points)}点)' for name, points in groups.items())}")
    print(f"输出: {json_path}")
    print(f"      {out_csv_path}")
    if svg_path is not None:
        print(f"      {svg_path}")
    for warning in warnings:
        print(f"警告: {warning}")
    print("表值:")
    print(json.dumps(values, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
