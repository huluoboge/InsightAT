#!/usr/bin/env python3
import json
from experiments import F, SOURCES, load

S = load(F / "summary.json")
C = load(F / "comparisons.json")
NAMES = {"main": "origin/main", "before": "修复前", "fixed": "修复后"}


def n(x, digits=3):
    if x is None:
        return "—"
    if isinstance(x, float):
        return f"{x:.{digits}f}"
    return str(x)


def status(x):
    return {
        "accepted": "接受", "rolled_back": "回滚", "rejected": "拒绝",
        "off": "关闭", "disabled": "关闭", "not_run": "未运行",
        "skipped": "跳过", "recorded": "记录", "partial": "部分接受",
        "partially_accepted": "部分接受",
    }.get(x, x or "—")


def main():
    lines = [
        "| 数据集 | 配置 | 版本 | 退出码 | 注册影像 | 三维点 | 观测 | 位置 RMSE (mm) | 旋转中位数 (°) | 重投影中位数 (px) | 高精度优化 | 耗时 (s) | 峰值内存 (MiB) |",
        "|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|",
    ]
    for ds in SOURCES:
        runs = S.get(ds, {}).get("runs", {})
        variants = []
        for key in runs:
            v = key.split("--")[1]
            if v not in variants:
                variants.append(v)
        for variant in variants:
            for version in ["main", "before", "fixed"]:
                r = runs.get(f"{version}--{variant}")
                if r is None:
                    continue
                a = r.get("accuracy") or {}
                s = r.get("structure") or {}
                post = r.get("postprocessing") or {}
                ref = (post.get("high_precision_refinement") or post.get("refinement") or {})
                reg = f"{r['registered']}/{r['input_images']}" if "registered" in r else "—"
                lines.append(
                    f"| {ds} | `{variant}` | {NAMES[version]} | {r['exit_code']} | {reg} | "
                    f"{n(s.get('points'))} | {n(s.get('observations'))} | "
                    f"{n((a.get('position_mm') or {}).get('rmse'))} | "
                    f"{n((a.get('rotation_deg') or {}).get('median'))} | "
                    f"{n((s.get('reprojection_px') or {}).get('median'))} | "
                    f"{status(ref.get('status'))} | {n(r.get('wall_s'), 1)} | "
                    f"{n(r.get('peak_rss_mib'), 1)} |"
                )
    (F / "tables.md").write_text("\n".join(lines) + "\n")

    lines = [
        "| 数据集 | 配置 | 对比 | 匹配 | 几何 | 轨迹 | 注册影像相同 | 相机中心最大差 | 旋转矩阵最大差 | 内参最大差 | COLMAP 三点文件相同 |",
        "|---|---|---|---|---|---|---|---:|---:|---:|---|",
    ]

    def eq(x):
        if not x:
            return "—"
        if x["equal"]:
            return f"相同 ({x['first_files']})"
        return f"不同 ({x['different_files']}/{max(x['first_files'], x['second_files'])})"

    def sci(x):
        return "—" if x is None else f"{x:.3g}"

    for key, c in C.items():
        ds, variant, pair = key.split("/")
        p = c.get("poses") or {}
        cam = c.get("cameras") or {}
        col = c.get("colmap_identical")
        lines.append(
            f"| {ds} | `{variant}` | {NAMES[pair.split('->')[0]]} → 修复后 | "
            f"{eq(c.get('match'))} | {eq(c.get('geo'))} | {eq(c.get('tracks'))} | "
            f"{('是' if p['same_registered_images'] else '否') if p else '—'} | "
            f"{sci(p.get('max_center_difference'))} | {sci(p.get('max_rotation_difference'))} | "
            f"{sci(cam.get('max_parameter_difference'))} | "
            f"{('是' if col.get('points3D.bin') else '否') if col else '—'} |"
        )
    (F / "comparison-table.md").write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
