# InsightAT 技术现状

**InsightAT：Simple Automated SfM**

[简体中文](TECHNICAL_STATUS.md) | [English](TECHNICAL_STATUS_EN.md)

| 项目 | 内容 |
|------|------|
| 软件名称 | InsightAT |
| 版本 | `0.3.3`（仓库根 `VERSION`） |
| 文档日期 | 2026-12-24 |
| 许可 | MIT License，Copyright (c) 2026 Yang Hu |
| 引用 | DOI [10.5281/zenodo.20042104](https://doi.org/10.5281/zenodo.20042104) |

本文只做现状看板：当前能做什么、默认怎么跑、基准数字和明确边界。设计和实现细节见 [`design/`](design/README.md)，成体系叙述见 [`report/report.md`](report/report.md)。

## 当前能力

- CLI-first 单机稀疏重建：`isat_sfm -i <images> -w <work>`
- 任务快照输入：`create-at-task` → `extract -t` → `isat_sfm --existing-task`
- Electron GUI 与 COLMAP 稀疏查看器
- CUDA 路径：PopSift / 级联哈希 / 几何验证；global BA 优先 `cuda-ba`，失败回退 Ceres
- Linux 集成 AppImage；Windows 集成 zip（GUI + Viewer + CLI）

## 默认流水线

```text
create → extract → match → tracks → seed_eval → incremental_sfm
```

`undistort` 为可选阶段。成果目录是 `<work>/incremental_sfm/`。

![流水线](assets/pipeline/isat_sfm_pipeline.svg)

## 关键默认值

| 项 | 默认 |
|----|------|
| 后端 | 有 CUDA 时 `extract/match/geo = cuda`，匹配实现 `cascade-gpu` |
| BA | CUDA 可用时优先 `cuda-ba`，否则 Ceres |
| `--image-max-dim` | `isat_sfm` 传入 3200 |
| `--auto-exhaustive-max-images` | 60 |
| `--focal-from-geo` | `auto` |
| `--geo-min-inliers` / `--geo-thresh-f` | 10 / 16 px |

完整阶段与 CLI 清单见 [`design/pipeline.md`](design/pipeline.md)。

## 基准

ETH3D 训练子集 13 场景、GTX 1060 6GB 上的历史对照：

| 系统 | 端到端总耗时 |
|------|-------------:|
| COLMAP | 1264.7 s |
| InsightAT v0.1 | 761.3 s |
| InsightAT v0.2 | 523.1 s |

这些数字与硬件和计时口径相关，只作量级参考。0.3.0 的 CUDA-BA 进展见 [`CHANGELOG.md`](../CHANGELOG.md)。绘图与脚本见 [`benchmarks/README.md`](../benchmarks/README.md) 和 [`assets/benchmarks/`](assets/benchmarks/)。

## 明确未实现

- 分块、Sim3 合并、位姿图、跨机调度
- 父任务位姿播种
- CRS / GNSS / IMU / GCP 进入默认求解
- 全 CUDA 增量 SfM

详见 [`design/roadmap.md`](design/roadmap.md)。

## 文档去向

| 内容 | 位置 |
|------|------|
| 项目主页 | [`index.html`](index.html) |
| 现行设计 | [`design/`](design/README.md) |
| 技术报告 | [`report/report.md`](report/report.md) |
| 开发日记 | [`journal/`](journal/README.md) |
