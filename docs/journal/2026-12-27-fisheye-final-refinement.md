# 鱼眼最终重新注册与高精度优化实现

> 2026-12-27 归档：[2026-12-27 鱼眼重建技术报告](../report/fisheye-2026-12-27/README.md) · [fisheye-final-refinement-20261227.tar.xz](../report/fisheye-2026-12-27/data/fisheye-final-refinement-20261227.tar.xz) · [精度评估口径与动捕一致性](../report/fisheye-2026-12-27/evaluation.md)。

日期：2026-12-27。

用户认可了最终重新注册和高精度优化的总体计划。本次先写详细实现计划，再在 `cursor/fisheye-final-refinement-ef3f` 分支实现。该分支从 `cursor/dual-track-modes-ef3f` 创建。

增量阶段继续使用直接匹配选图和预建轨迹。新增阶段默认关闭，在最终 BA 和清理后执行。低置信度影像按当前位姿与重新求解 PnP 的一致性标记，观测数量变化作为辅助条件；相机中心重合只记录统计。高精度阶段汇总初始并查集轨迹、最终逻辑轨迹和已删除观测，重建轨迹并逐步收紧阈值。

首轮实验发现，鱼眼边界附近的观测会让新增阶段的全局 BA 停止更新。修正时只扩展新增阶段 BA 内部的投影范围，输出仍保留用户内参。修正后重新运行了完整 room1 和 room2 的对照实验。

| 数据 | 原增量耗时 | 原位置中位数 / RMSE | 新增阶段耗时 | 优化后位置中位数 / RMSE |
|---|---:|---:|---:|---:|
| room1 | 1109.34 s | 4.24 / 5.41 mm | 293.88 s | 3.96 / 4.85 mm |
| room2 | 964.67 s | 9.71 / 15.91 mm | 418.77 s | 3.67 / 4.52 mm |

新增实验使用 6 个 BA 线程。32 项 CTest 全部通过。完整数据、消融实验和限制见 [鱼眼最终重新注册与高精度优化实验](../report/fisheye-room2/fisheye-final-refinement-experiments.md)，使用方法见 [设计文档](../design/fisheye-final-refinement.md)。
