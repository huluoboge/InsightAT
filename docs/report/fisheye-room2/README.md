# room2 鱼眼重建分析报告

> 2026-12-27 归档：[2026-12-27 鱼眼重建技术报告](../fisheye-2026-12-27/README.md) · [精度评估口径与动捕一致性](../fisheye-2026-12-27/evaluation.md)。

这里保存 TUM-VI room2 鱼眼直接匹配重建的完整分析报告、实验数据和结论。报告按日期排列。前两份基于 2026-12-26 的历史重建，随后三份主要基于 `8c6f77c` 的预建轨迹重建，最后一份记录在这些重建结果上进行的最终重新注册与高精度优化。

| 日期 | 完整报告 | 内容 | 相关开发日记 |
|---|---|---|---|
| 2026-12-26 | [TUM-VI room2 精度分析与改进方案](room2-accuracy-analysis.md) | 历史重建的精度分析与离线重新定位 | [room2 直接匹配复测](../../journal/2026-12-26-room2-direct-match-retest.md)、[最终 BA 重投影误差更正](../../journal/2026-12-26-final-ba-rmse-correction.md) |
| 2026-12-26 | [room2 初始轨迹合并问题与 COLMAP 增量重建对比](room2-track-analysis.md) | 初始轨迹合并、逻辑拆分与轨迹补全分析 | [鱼眼预建轨迹与按需三角化对比](../../journal/2026-12-27-fisheye-dual-track-modes.md) |
| 2026-12-27 | [room2 预建轨迹重建：大误差、观测删除与 BA 采样](room2-prebuilt-error-analysis.md) | 预建轨迹重建的大误差、观测删除与 sub BA 采样 | [sub BA 采样对照实验](../../journal/2026-12-27-room2-sub-ba-ablation.md) |
| 2026-12-27 | [room2 预建轨迹重建：大误差原因对照实验](room2-error-cause-experiments.md) | 大误差原因、几何验证阈值、重新注册与全局 BA 重放 | [大误差原因实验](../../journal/2026-12-27-room2-error-cause-experiments.md)、[全局 BA 重放实验](../../journal/2026-12-27-room2-global-ba-replay.md) |
| 2026-12-27 | [鱼眼重建中各类较差位姿与低置信度影像判断条件](fisheye-low-confidence-criteria.md) | 旋转、平移、局部尺度压缩和右侧区域误差；适用于未来多相机 rig 的判断条件及离线比较 | [低置信度影像判断条件离线分析](../../journal/2026-12-27-fisheye-low-confidence-criteria.md) |
| 2026-12-27 | [鱼眼最终重新注册与高精度优化实验](fisheye-final-refinement-experiments.md) | room1 和 room2 的重新注册、轨迹重建、高精度优化、消融实验、耗时和精度 | [最终重新注册与高精度优化实现](../../journal/2026-12-27-fisheye-final-refinement.md) |

其他序列的验证见 [TUM-VI room4 和 room6 鱼眼重新注册与高精度优化测试](../fisheye-room4-room6/fisheye-room4-room6-experiments.md)。

当前对大误差原因的结论见 [大误差原因对照实验](room2-error-cause-experiments.md#11-第-5-张注册影像的全局-ba-重放与单因素对照)。早期注册影像集中在相近位置，视差很小，全局 BA 和后续注册使这些相机逐渐重合。
