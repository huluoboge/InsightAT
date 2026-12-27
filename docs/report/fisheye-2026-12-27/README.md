# 2026-12-27 鱼眼重建技术报告

本目录汇总 2026-12-27（UTC+8）InsightAT 鱼眼直接匹配重建的实验和第一手资料，包括从前一天开始、当天完成的预建轨迹与按需三角化对比。已有报告保留原位置和原内容，本索引按实验顺序连接这些报告、开发日记和原始数据。

## 汇总文档

| 文档 | 内容 |
|---|---|
| [实验设置、版本与结论](overview.md) | 数据与采样、实验环境、代码版本、主要结果、失败实验和被否定的假设、最终决策 |
| [精度评估口径与动捕一致性](evaluation.md) | 相机位姿误差、重投影误差、动捕一致观测的定义，以及两视图点对比例的影响 |
| [全部运行记录](runs.md) | 135 条运行记录的完整命令、代码版本、精度、耗时、内存和退出状态 |
| [原始数据](data/README.md) | 原始命令、配置、位姿、日志、评估结果、诊断补丁、逐影像误差和复现方法 |
| [可视化](visualizations.md) | 当天全部实验的图片 |

## 按实验顺序排列的完整报告

| 顺序 | 完整报告 | 开发日记 | 原始数据 |
|---|---|---|---|
| 1 | [鱼眼预建轨迹与按需三角化对比](dual-track-modes.md) | [双轨迹模式](../../journal/2026-12-27-fisheye-dual-track-modes.md) | [压缩包](data/dual-track-out-20261226.tar.xz) |
| 2 | [room2 预建轨迹重建：大误差、观测删除与 BA 采样](../fisheye-room2/room2-prebuilt-error-analysis.md) | [sub BA 采样对照](../../journal/2026-12-27-room2-sub-ba-ablation.md) | [压缩包](data/room2-prebuilt-diag-20261227.tar.xz) |
| 3 | [room2 预建轨迹重建：大误差原因对照实验](../fisheye-room2/room2-error-cause-experiments.md) | [大误差原因实验](../../journal/2026-12-27-room2-error-cause-experiments.md) | [压缩包](data/room2-error-cause-20261227.tar.xz) |
| 4 | [第 5 张注册影像的全局 BA 重放与单因素对照](../fisheye-room2/room2-error-cause-experiments.md#11-第-5-张注册影像的全局-ba-重放与单因素对照) | [全局 BA 重放](../../journal/2026-12-27-room2-global-ba-replay.md) | [压缩包](data/room2-ba-replay-20261227.tar.xz) |
| 5 | [鱼眼重建中各类较差位姿与低置信度影像判断条件](../fisheye-room2/fisheye-low-confidence-criteria.md) | [低置信度判断条件](../../journal/2026-12-27-fisheye-low-confidence-criteria.md) | [压缩包](data/fisheye-confidence-20261227.tar.xz) |
| 6 | [鱼眼最终重新注册与高精度优化实验](../fisheye-room2/fisheye-final-refinement-experiments.md)，[汇总 JSON](../fisheye-room2/fisheye-final-refinement-experiments.json) | [最终优化实现](../../journal/2026-12-27-fisheye-final-refinement.md) | [压缩包](data/fisheye-final-refinement-20261227.tar.xz) |
| 7 | [TUM-VI room4 和 room6 鱼眼重新注册与高精度优化测试](../fisheye-room4-room6/fisheye-room4-room6-experiments.md)，[汇总 JSON](../fisheye-room4-room6/fisheye-room4-room6-experiments.json) | [room4 和 room6 测试](../../journal/2026-12-27-fisheye-room4-room6-tests.md) | [压缩包](data/fisheye-generalization-20261227.tar.xz) |

构建和测试日志、实现计划见 [补充记录](data/supplemental.tar.xz)；room1、room2 的动捕和标定见 [参考数据](data/reference.tar.xz)。

## 前一天的背景报告

- [TUM-VI room2 精度分析与改进方案](../fisheye-room2/room2-accuracy-analysis.md)（2026-12-26）
- [room2 初始轨迹合并问题与 COLMAP 增量重建对比](../fisheye-room2/room2-track-analysis.md)（2026-12-26）
- [前一天分析报告使用的脚本](data/previous-day.tar.xz)
- [room1 直接匹配基线](../../journal/2026-12-26-room1-direct-match-baseline.md)、[room2 直接匹配复测](../../journal/2026-12-26-room2-direct-match-retest.md)

## 设计文档

- [鱼眼轨迹模式](../../design/fisheye-track-modes.md)
- [鱼眼最终重新注册与高精度优化](../../design/fisheye-final-refinement.md)
- [鱼眼完整支持计划](../../design/fisheye.md)

[技术报告索引](../README.md) · [文档索引](../../README.md) · [开发日记索引](../../journal/README.md)
