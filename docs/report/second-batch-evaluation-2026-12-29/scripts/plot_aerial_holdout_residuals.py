#!/usr/bin/env python3
"""Generate the hold-out checkpoint vertical-residual map from archived JSON."""

import json
from pathlib import Path
from xml.etree import ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / "evidence" / "aerial-pilot"
OUT = ROOT / "figures" / "aerial-holdout-residuals.svg"
WIDTH, HEIGHT = 960, 650
LEFT, TOP, PLOT_W, PLOT_H = 120, 72, 480, 480
RANGE_M = 130.0
LIMIT_Z = 1.0


def element(parent, tag, **attrs):
    return ET.SubElement(parent, tag, {key.replace("_", "-"): str(value) for key, value in attrs.items()})


def color(value):
    fraction = max(-1.0, min(1.0, value / LIMIT_Z))
    if fraction < 0:
        amount = int(round(255 * (1 + fraction)))
        return f"#{amount:02x}{amount:02x}ff"
    amount = int(round(255 * (1 - fraction)))
    return f"#ff{amount:02x}{amount:02x}"


def main():
    evaluation = json.loads((EVIDENCE / "checkpoint-evaluation.json").read_text())
    coordinate_rows = (EVIDENCE / "input" / "gcp" / "GCP_MN95.txt").read_text().splitlines()
    coordinates = {}
    for row in coordinate_rows:
        point_id, east, north, _height = row.split()
        coordinates[int(point_id)] = (float(east), float(north))

    ids = evaluation["holdout_cp_ids"]
    errors = evaluation["holdout_errors"]
    east_center = sum(coordinates[point_id][0] for point_id in ids) / len(ids)
    north_center = sum(coordinates[point_id][1] for point_id in ids) / len(ids)
    points = []
    for point_id in ids:
        east, north = coordinates[point_id]
        dz = errors[str(point_id)]["xyz_error_m"][2]
        x = LEFT + (east - east_center + RANGE_M) / (2 * RANGE_M) * PLOT_W
        y = TOP + (RANGE_M - (north - north_center)) / (2 * RANGE_M) * PLOT_H
        points.append((point_id, x, y, dz))

    svg = ET.Element(
        "svg",
        {
            "xmlns": "http://www.w3.org/2000/svg",
            "width": str(WIDTH),
            "height": str(HEIGHT),
            "viewBox": f"0 0 {WIDTH} {HEIGHT}",
            "role": "img",
            "aria-labelledby": "title desc",
        },
    )
    element(svg, "title", id="title").text = "航拍 pilot 独立检查点高程残差"
    element(svg, "desc", id="desc").text = (
        "22 个 hold-out 检查点的平面位置与高程残差。颜色表示有符号高程误差，"
        "蓝色为负、红色为正。"
    )
    element(svg, "rect", x=0, y=0, width=WIDTH, height=HEIGHT, fill="#ffffff")
    element(svg, "text", x=LEFT, y=36, font_family="sans-serif", font_size=22, font_weight="bold").text = (
        "独立检查点高程残差（Sim(3) 仅由 8 个 GCP 拟合）"
    )

    for offset in (-100, -50, 0, 50, 100):
        x = LEFT + (offset + RANGE_M) / (2 * RANGE_M) * PLOT_W
        y = TOP + (RANGE_M - offset) / (2 * RANGE_M) * PLOT_H
        element(svg, "line", x1=x, y1=TOP, x2=x, y2=TOP + PLOT_H, stroke="#d8dee8", stroke_width=1)
        element(svg, "line", x1=LEFT, y1=y, x2=LEFT + PLOT_W, y2=y, stroke="#d8dee8", stroke_width=1)
        element(svg, "text", x=x, y=TOP + PLOT_H + 24, text_anchor="middle", font_family="sans-serif", font_size=13).text = str(offset)
        element(svg, "text", x=LEFT - 12, y=y + 5, text_anchor="end", font_family="sans-serif", font_size=13).text = str(offset)
    element(svg, "rect", x=LEFT, y=TOP, width=PLOT_W, height=PLOT_H, fill="none", stroke="#667085")
    element(svg, "text", x=LEFT + PLOT_W / 2, y=TOP + PLOT_H + 54, text_anchor="middle", font_family="sans-serif", font_size=15).text = (
        "相对 hold-out 均值的 East (m)"
    )
    element(svg, "text", x=26, y=TOP + PLOT_H / 2, text_anchor="middle", transform=f"rotate(-90 26 {TOP + PLOT_H / 2})", font_family="sans-serif", font_size=15).text = (
        "相对 hold-out 均值的 North (m)"
    )

    for point_id, x, y, dz in points:
        element(svg, "circle", cx=x, cy=y, r=8, fill=color(dz), stroke="#243247", stroke_width=1.5)
        element(svg, "text", x=x + 10, y=y - 8, font_family="sans-serif", font_size=12, fill="#263238").text = str(point_id)

    gradient = element(svg, "linearGradient", id="z-gradient", x1="0%", y1="100%", x2="0%", y2="0%")
    for offset, stop_color in (("0%", "#0000ff"), ("50%", "#ffffff"), ("100%", "#ff0000")):
        element(gradient, "stop", offset=offset, stop_color=stop_color)
    element(svg, "rect", x=700, y=TOP, width=24, height=PLOT_H, fill="url(#z-gradient)", stroke="#667085")
    for dz in (-1.0, -0.5, 0.0, 0.5, 1.0):
        y = TOP + (LIMIT_Z - dz) / (2 * LIMIT_Z) * PLOT_H
        element(svg, "line", x1=724, y1=y, x2=731, y2=y, stroke="#344054")
        element(svg, "text", x=738, y=y + 5, font_family="sans-serif", font_size=13).text = f"{dz:+.1f}"
    element(svg, "text", x=712, y=TOP + PLOT_H + 28, text_anchor="middle", font_family="sans-serif", font_size=14).text = (
        "dZ (m)"
    )
    element(svg, "text", x=700, y=TOP + PLOT_H + 62, font_family="sans-serif", font_size=13).text = "蓝：负值"
    element(svg, "text", x=700, y=TOP + PLOT_H + 82, font_family="sans-serif", font_size=13).text = "红：正值"
    element(svg, "text", x=LEFT, y=HEIGHT - 18, font_family="sans-serif", font_size=12, fill="#475467").text = (
        "事后检查点诊断；未用于 SfM、对齐或参数调优。"
    )

    OUT.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(svg).write(OUT, encoding="utf-8", xml_declaration=True)
    print(OUT)


if __name__ == "__main__":
    main()
