#!/usr/bin/env python3
"""Write the review-fix report from archived experiment results."""
import json
import shutil

import tables
from experiments import F, R, SOURCES, load

D = R / "docs/report/calibrated-sfm-review-fixes"
S = load(F / "summary.json")
NAMES = dict(tables.NAMES, **{"fixed-optional": "修复后，可选去畸变"})


def table(header, rows):
    out = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    out += ["| " + " | ".join(str(x) for x in row) + " |" for row in rows]
    return "\n".join(out)


def f(x, digits=3):
    if x is None:
        return "—"
    if isinstance(x, float):
        if abs(x) >= 100000:
            return f"{x:.3g}"
        return f"{x:.{digits}f}"
    return str(x)


def runs():
    for ds in SOURCES:
        for name, r in S[ds]["runs"].items():
            v, variant = name.split("--")
            yield ds, v, variant, r


def main():
    tables.main()
    parts = []
    add = parts.append
    add("""# 已知内参重建流程评审修复与实验

日期：2026-12-28。本地分支：`cursor/calibrated-sfm-integration-b235`。状态：修复完成，等待独立复审。

## 1. 评审结论

独立评审检查了 `a9a856f6807f5ff06e8d7c723320772b421e428e`，建议修复 20 项阻塞问题 B1–B20 后再合并到 `main`。主要问题包括：Brown 反投影丢弃有效观测；默认针孔流程偏离 `origin/main`；PnP 误差和畸变参数转换错误；CUDA 光束法平差未完整保持固定内参；续跑、导出、检索匹配和 GUI 相机设置存在错误。完整评审保存在 [评审原文](review.md)。

本次对照 `origin/main`（`5b8c9ddf05491afb9a3918cd1cc933550708dbdb`）和受审提交核实了这 20 项问题，全部完成修复并添加回归测试。评审中的 N1–N33 为非阻塞建议，本次未单独修改。此前的[统一流程报告](../calibrated-sfm-pipeline/calibrated-sfm-pipeline.md)以 `0c2835b` 为对照，该提交已经包含相对 `origin/main` 的部分行为变化，因此本次直接与 `origin/main` 比较。
""")
    fixes = (F / "fixes.md").read_text()
    fixes = fixes.replace(
        "Brown 反投影在固定点迭代未收敛时检查最终残差，仍不满足要求则使用阻尼牛顿法；必要时从原始坐标重新求解。",
        "Brown 反投影检查固定点迭代的最终残差，未达到要求时使用阻尼牛顿法。")
    add(fixes.strip())

    add("""## 3. 实验设置

使用与此前报告相同的五组数据：ETH3D office（26 张无畸变针孔影像）、EuRoC V1_01（40 张带畸变针孔影像）、TUM-VI room1（40 张鱼眼影像）、TUM-VI room1 110°（同一组影像，扩大最大入射角），以及由 TUM-VI 生成的 40 张针孔与鱼眼混合影像。

每组数据只使用一份此前保存的特征。实验将 `isat_extract` 替换为复制特征的脚本，并核对影像顺序；每次运行结束后，用 SHA-256 核对工作目录中的特征。其余阶段从匹配开始完整执行。共运行 46 次：`origin/main` 2 次、修复前 20 次、修复后 24 次，全部 46 次的特征校验值一致。39 次成功，7 次因 ETH3D 默认流程找不到初始像对而失败。

除 `default-unseeded` 外，随机种子为 1。`origin/main` 不支持 `--random-seed`，因此与它比较的三个版本都不传该参数。所有运行使用穷举匹配和 4 个线程，在 Intel Core i9-10900X 和 NVIDIA GeForce RTX 3090 上执行。每个配置运行一次。耗时不包含实际特征提取。本次未采样显存。

| 配置 | 含义 |
|---|---|
| `default-unseeded` | 默认针孔流程，不指定随机种子 |
| `default` | 默认针孔流程，随机种子 1 |
| `default-record` | 默认流程，仅记录低置信度影像 |
| `default-reregister` | 默认流程，仅重新注册 |
| `default-refine` | 默认流程，仅高精度优化 |
| `default-on` | 默认流程，开启两项后处理 |
| `calibrated` | 提供相机文件，默认开启两项后处理 |
| `calibrated-off` | 提供相机文件，关闭后处理 |
| `calibrated-cpu` | 已知内参，CPU 几何验证 |
| `calibrated-legacy-cuda` | 已知内参，原有 CUDA 几何验证 |
| `legacy-fisheye` | 使用旧式鱼眼相机输入 |

参考位姿仅用于事后评估。位置误差在相似变换对齐后计算，旋转误差使用单独的全局旋转对齐。
""")
    add("## 4. 完整重建结果\n\n" + (F / "tables.md").read_text())
    add("""表中失败运行的后处理状态是失败时保存的记录；这些运行未进入后处理。

### 4.1 与 origin/main 的默认针孔对比

ETH3D 和 EuRoC 上，修复后与 `origin/main` 的匹配、几何验证和初始轨迹的二进制数据均相同。ETH3D 两者都在尝试 33 个影像对后报告找不到初始像对。EuRoC 两者都注册 40 张影像，得到 5299 个三维点和 18328 个观测；相机中心最大绝对差为 $4.76\\times10^{-10}$，旋转矩阵最大绝对差为 $8.44\\times10^{-12}$，内参最大绝对差为 $5.77\\times10^{-10}$，三维点坐标最大绝对差为 $2.38\\times10^{-7}$。COLMAP 文件因这些浮点差异而不是逐字节相同。

ETH3D 的失败是恢复 `origin/main` 视图图规则后的结果。`origin/main` 要求基础矩阵和本质矩阵有效、两视重建成功且稳定，并满足视差条件。修复前的分支放宽了这些条件，接受了影像对 (1, 7)，最终注册全部 26 张影像。该影像对在三个版本保存的视图图中都标记为两视重建失败且不稳定。修复后的 ETH3D 默认流程因此无法运行后处理；提供相机文件的四个 ETH3D 配置均成功注册 26 张影像。

EuRoC 默认流程修复后耗时 31.2 秒，`origin/main` 为 31.1 秒，修复前为 15.4 秒。恢复原有默认行为后，该数据上的运行时间也恢复到 `origin/main` 的水平。

### 4.2 版本间逐项对比

""" + (F / "comparison-table.md").read_text() + """
中间阶段比较二进制数据块，不比较 JSON 元数据。相机中心差直接比较未对齐的重建坐标，单位为单目重建的任意尺度；选择不同初始像对时，该差值也会反映坐标系差异。

混合相机修复前后选择了不同的初始策略。修复前的初始像对评估把鱼眼和混合相机的三维点记为 0；修复后读取到实际点数，混合相机的三次运行都从 `balanced` 改为 `wide_baseline`。
""")

    post = []
    for ds, v, variant, r in runs():
        c = r.get("checkpoint_comparison")
        if not c:
            continue
        p = r.get("postprocessing") or {}
        ref = p.get("refinement") or {}
        reg = p.get("reregistration") or {}
        reasons = "；".join(x["reason"] for x in r.get("refinement_rounds") or [] if x.get("reason"))
        post.append([
            ds, f"`{variant}`", NAMES[v],
            f(c["before"]["position_mm"]["rmse"]), f(c["after"]["position_mm"]["rmse"]),
            f(c["before"]["position_mm"]["median"]), f(c["after"]["position_mm"]["median"]),
            f"{tables.status(reg.get('status'))}（{reg.get('flagged', 0)}/{reg.get('reregistered', 0)}）",
            f"{tables.status(ref.get('status'))}（{ref.get('accepted_rounds', 0)}/{ref.get('attempted_rounds', 0)}）",
            reasons or "—",
        ])
    add("### 4.3 后处理\n\n" + table(
        ["数据集", "配置", "版本", "处理前 RMSE (mm)", "处理后 RMSE (mm)",
         "处理前中位数 (mm)", "处理后中位数 (mm)", "重新注册（标记/重注册）",
         "高精度优化（接受/尝试）", "回滚原因"], post))
    add("""EuRoC 修复前的两次后处理都因观测损失超过 30% 而回滚，原因是 Brown 反投影错误地丢弃了有效观测。修复后，默认策略和已知内参策略的 EuRoC 后处理都接受了全部三轮，30% 的损失限制保持不变。已知内参运行的三维点由修复前的 5458 个增加到 6035 个，观测由 18364 个增加到 20989 个，重投影误差中位数由 0.505 像素降至 0.418 像素；位置均方根误差由 33.662 mm 变为 34.689 mm。

TUM-VI 110° 的 CUDA 运行仍因留出观测误差增大而回滚。TUM-VI 默认视场和 110° CPU 运行仍只接受第一轮。混合相机的三次修复后运行仍注册 31 张影像，其中鱼眼 19/20 张、针孔 12/20 张。混合相机默认 CUDA 运行的位置均方根误差由 4.574 mm 变为 4.812 mm。""")

    valid = []
    for ds, v, variant, r in runs():
        if r["exit_code"]:
            continue
        s = r["structure"]
        fixed = r.get("fixed_intrinsics_unchanged")
        valid.append([
            ds, f"`{variant}`", NAMES[v],
            "—" if fixed is None else ("是" if fixed else "否"),
            s.get("inconsistent_direction"), s.get("nonfinite_reprojections"),
            s.get("fisheye_observations_over_90deg"),
            f(s.get("max_fisheye_incidence_deg"), 2),
            f(r.get("postprocessing_seconds")),
        ])
    add("### 4.4 内参与观测检查\n\n" + table(
        ["数据集", "配置", "版本", "固定内参不变", "方向不一致观测", "非有限重投影",
         "超过 90° 的鱼眼观测", "最大鱼眼入射角 (°)", "后处理耗时 (s)"], valid))

    seeds = load(F / "seed-evaluation.json")
    seed_rows = []
    for ds in SOURCES:
        for variant in ["default-unseeded", "legacy-fisheye", "calibrated"]:
            for v in ["main", "before", "fixed"]:
                data = seeds.get(f"{ds}/{v}--{variant}")
                if not data:
                    continue
                for rep in data["reports"]:
                    if rep["file"].endswith("/report.json"):
                        d = rep["data"]
                        vals = []
                        for x in sorted(d["results"], key=lambda x: x["strategy"]["id"]):
                            c = data["candidates"].get("strategy_" + x["strategy"]["id"], {})
                            vals.append(
                                f"{x['metrics'].get('triangulated_points', '—')} / "
                                f"{c.get('colmap_points', '—')}")
                        seed_rows.append([ds, f"`{variant}`", NAMES[v], d["best_strategy"], *vals])
    add("""### 4.5 初始像对评估

下表每个候选单元格为“评估报告的三维点数 / COLMAP 实际三维点数”。其余配置的完整记录见 `data/seed-evaluation.json.gz`。

""" + table(["数据集", "配置", "版本", "选中策略", "balanced", "wide_baseline",
             "support_first", "conservative"], seed_rows))

    g = load(F / "standalone-geometry.json")
    detail = load(F / "export-detail.json")
    geo = []
    for name, case in g.items():
        for v, r in case["versions"].items():
            c = r["counts"]
            t = r.get("track_counts") or {}
            comp = case["comparisons"].get(f"main->{v}")
            if v == "main":
                same = "—"
            elif comp:
                same = "相同" if comp["geometry"]["equal"] else f"{comp['geometry']['different_files']} 个文件不同"
            else:
                same = "—"
            tracks = "—"
            if comp and "track_blobs_equal" in comp:
                tracks = "相同" if all(comp["track_blobs_equal"].values()) else "不同"
            geo.append([
                name, NAMES[v], c["files"], c["fundamental_inliers"], c["essential_inliers"],
                c["stable_two_view"], c["calibrated_fundamental"],
                t.get("tracks", "—"), t.get("observations", "—"),
                ", ".join(f(x) for x in r.get("focal_px", [])), same, tracks,
            ])
    add("""## 5. 独立阶段实验

### 5.1 几何验证、建轨和焦距估计

各版本使用 `origin/main` 完整运行产生的同一组特征和匹配。`pinhole` 将畸变设为零，`distorted` 使用 EuRoC 的实际畸变。`fixed-optional` 额外传入 `--undistorted-fundamental`。所有独立几何验证、建轨和焦距估计均成功退出。

""" + table(["实验", "版本", "几何文件", "基础矩阵内点", "本质矩阵内点", "稳定两视重建",
             "去畸变基础矩阵", "轨迹", "观测", "估计焦距 (px)", "几何与 main 比较",
             "轨迹与 main 比较"], geo))
    add("""三组 CPU 实验和 ETH3D GPU 实验中，修复后与 `origin/main` 的几何数据、轨迹数据和估计焦距完全相同。这些实验的视图图只增加了 `F_calibrated`、`F_radial` 和 `geometry_type` 三个元数据字段，原有字段的值相同。

EuRoC 的两组 GPU 实验中，修复后与 `origin/main` 各有 7 个几何文件不同。`origin/main` 自身在无畸变和带畸变输入下的 GPU 结果也略有差异（基础矩阵内点分别为 24331 和 24326），说明该 GPU 路径存在运行间波动；这两组实验没有进一步重复运行。完整流程中，EuRoC 默认运行与 `origin/main` 的几何数据相同。

EuRoC 带畸变 CPU 实验中，修复前估计的焦距为 706.949 像素。修复后启用可选的去畸变基础矩阵，估计焦距为 562.791 像素，与 `origin/main` 相同。
""")

    exports = load(F / "standalone-export.json")
    er = []
    for ds, versions in exports.items():
        for v, r in versions.items():
            s = r.get("stored_error_px") or {}
            d = detail["exports"][ds].get(v, {})
            diff = d.get("max_difference_front_points_px")
            er.append([
                ds, NAMES[v], r["exit_code"], r.get("points") if r.get("points") is not None else "—",
                f(s.get("mean")), f(s.get("median")), f(s.get("p95")), f(s.get("max")),
                "—" if diff is None else f"{diff:.3g}",
            ])
    add("""### 5.2 二进制去畸变导出

各版本导出同一份此前保存的重建结果。TUM-VI 使用可选的 `--full-frame-pinhole`。

""" + table(["数据集", "版本", "退出码", "三维点", "保存误差均值 (px)", "中位数 (px)",
             "P95 (px)", "最大值 (px)", "与导出数据重算的最大差 (px)"], er))
    add("""重算时使用导出的针孔相机和观测，只统计位于相机前方的点。EuRoC 保存误差的均值由 31.688 像素恢复为 0.934 像素，与 `origin/main` 相同。TUM-VI 的中位数由 104.738 像素降至 1.512 像素。`origin/main` 不支持该鱼眼导出选项。

TUM-VI 全幅导出仍包含大量位于输出影像之外的观测（12936 个观测中有 4886 个），部分点非常接近相机平面，因此仍有极大的误差。这类点的误差对导出数据的舍入也很敏感。默认鱼眼导出使用影像切分；全幅鱼眼导出的限制见评审中的 N30。
""")

    retrieval = load(F / "standalone-retrieval.json")
    rr = []
    for ds, versions in retrieval.items():
        for v, r in versions.items():
            lines = (F / "standalone" / f"retrieval-{ds}" / v / "retrieval.log").read_text(
                errors="replace").splitlines()
            backend, event = "—", {}
            for line in lines:
                if "backend]:" in line:
                    backend = line.split("backend]:", 1)[1].strip()
                if line.startswith("ISAT_EVENT "):
                    e = json.loads(line[len("ISAT_EVENT "):])
                    if e.get("type") == "geo.complete":
                        event = e["data"]
            backend = event.get("backend", backend)
            rr.append([
                ds, NAMES[v], r["exit_code"], backend, r.get("verified_pairs"),
                r.get("final_pairs"), event.get("pairs_E", event.get("pairs_with_E", "—")),
                event.get("pairs_F", event.get("pairs_with_F", "—")),
            ])
    add("""### 5.3 检索匹配

使用 `--match-impl cascade -k 0` 运行检索匹配工具。

""" + table(["数据集", "版本", "退出码", "几何后端", "验证影像对", "最终影像对",
             "有本质矩阵的影像对", "有基础矩阵的影像对"], rr))
    add("""修复后，鱼眼项目改用支持鱼眼模型的 PoseLib 几何验证，混合相机项目改用支持相机模型的 GPU 几何验证。ETH3D 针孔项目继续使用 CUDA 几何验证。修复前后保存的影像对数量相同，区别在于验证时使用的相机模型。

### 5.4 光束法平差中的无效观测

旧式鱼眼输入的 TUM-VI 运行中，修复前的标准错误日志记录了 28 次无效解，并累计删除 119 个无效观测。修复后同样记录了 28 次无效解，每次都移除无效观测后重试，最终删除 116 个无效观测。该运行的三维点由 2367 个增加到 2371 个。其他完整运行未记录这类无效解。
""")

    add("""## 6. 构建、测试与 GUI 验证

```bash
cmake --build build -j12
ctest --test-dir build --output-on-failure -j4 --timeout 180
npm --prefix sfm-gui run check
npm --prefix sfm-viewer run check
```

完整构建成功，40 项 CTest 全部通过，GUI 和查看器的脚本检查通过。之后仅调整了两处代码的换行，重新构建成功后运行了修复后的实验。当前构建未包含可选的 `third_party/cuda-ba`，因此 CUDA 光束法平差只通过因子图单元测试、流水线写回测试和单独编译 `cuda_ba_backend.cpp`、`bundle_adjustment_analytic.cpp` 验证，没有实际运行该 CUDA 后端。

在最终构建上，通过 Chrome DevTools 操作 Electron GUI：创建项目并添加三张 ETH3D 影像，分别保存手动 Brown 相机和手动鱼眼相机（焦距 1234 像素，`k1=-0.12`，`k2=0.03`），再切换到自动估计。两种情况下，项目都恢复为 EXIF 估计的无畸变 Brown 相机，焦距为 1555.257 像素；导出的任务相机也一致。重新打开项目后，界面仍显示自动模式。

![手动鱼眼相机](figures/fisheye-manual.png)

![切换到自动估计](figures/fisheye-auto.png)

## 7. 遗留限制

- 恢复 `origin/main` 的默认视图图规则后，ETH3D office 在默认策略下无法初始化。该数据可使用已知内参策略完成重建。
- 混合相机仍有 9 张影像未注册，TUM-VI 的部分高精度优化仍因留出误差增大而回滚。
- 可选的全幅鱼眼导出仍会保留输出影像之外的观测。
- 评审中的非阻塞建议 N1–N33 保留，供后续处理。

## 8. 数据与复现

| 文件 | 内容 |
|---|---|
| [review.md](review.md) | 修复前的完整独立评审 |
| [data/summary.csv](data/summary.csv)、[data/summary.json.gz](data/summary.json.gz) | 46 次完整运行的汇总、逐影像误差和后处理记录 |
| [data/comparisons.json.gz](data/comparisons.json.gz) | 版本间中间数据和最终重建对比 |
| [data/seed-evaluation.json.gz](data/seed-evaluation.json.gz) | 初始像对评估的全部候选 |
| [data/standalone-geometry.json.gz](data/standalone-geometry.json.gz) | 独立几何验证、建轨和焦距估计 |
| [data/standalone-export.json.gz](data/standalone-export.json.gz)、[data/export-detail.json.gz](data/export-detail.json.gz) | 去畸变导出误差及视图图字段对比 |
| [data/standalone-retrieval.json.gz](data/standalone-retrieval.json.gz) | 检索匹配命令和结果 |
| [data/diagnostics.json.gz](data/diagnostics.json.gz) | ETH3D 初始化诊断和光束法平差日志统计 |
| [data/features.json](data/features.json) | 共用特征的来源和 SHA-256 |
| [data/environment.json](data/environment.json) | 版本、机器环境、程序和源代码校验值 |
| [data/results.tar.gz](data/results.tar.gz) | 数据集记录、运行命令、位姿、COLMAP 结果、后处理报告、日志和 GUI 记录 |
| [scripts/](scripts/) | 运行、评估、归档和 GUI 验证脚本 |

完整输出位于 `/home/recon/Git/04jones/insightat-branches/feature-fisheye/review-fixes-20261228/`。归档不包含原始影像和特征文件。`diagnostics.json.gz` 中 `diagnostic-before-on-main` 保存的是一次因输出目录缺失而写入失败的诊断运行，不用于判断重建结果。

复现时，将脚本放到上述实验目录，并准备三个版本的构建目录以及此前实验目录 `pipeline-strategy-20261227/`。依次运行：

```bash
python3 experiments.py main
python3 experiments.py before
python3 experiments.py fixed
python3 compare.py
python3 standalone.py
python3 diagnostics.py
python3 export_detail.py
python3 tables.py
```

`experiments.py` 会跳过已有 `run.json` 的运行。GUI 验证脚本 `gui-test.js` 需要放在实验目录的 `cli-gui/` 下，并在该目录准备 Electron 和 `electron-wrapper.js`。

[开发日记](../../journal/2026-12-28-calibrated-sfm-review-fixes.md) · [设计文档](../../design/pipeline-strategies.md) · [返回文档索引](../../README.md)
""")
    (D / "README.md").write_text("\n\n".join(p.strip() for p in parts) + "\n")
    (D / "figures").mkdir(exist_ok=True)
    shutil.copy2(F / "gui/final-opencv_fisheye-manual.png", D / "figures/fisheye-manual.png")
    shutil.copy2(F / "gui/final-opencv_fisheye-auto.png", D / "figures/fisheye-auto.png")


if __name__ == "__main__":
    main()
