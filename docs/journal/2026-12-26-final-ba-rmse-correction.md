# 2026-12-26 最终 BA 重投影误差更正

## 更正

之前记录的 room1 和 room2 直接匹配“最终 BA 像素 RMSE”，取的是 `sfm.log` 中最后一条 `raw pixel RMSE`。这些数值来自固定相机位姿、只优化未进入 BA 的三维点的步骤。实际同时优化相机位姿和三维点的最终全局 BA，其结果记录在 `Final BA RMSE`。

| 序列 | 最终全局 BA（优化相机位姿） | 固定位姿优化（之前记录的数值） |
|---|---:|---:|
| room1 | 0.807869 px | 0.407495 px |
| room2 | 1.27865 px | 0.47827 px |

## 日志依据

- room1：`/home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/sfm.log`。`Running final global BA...` 之后，`run_global_ba` 优化 2821 张影像，`run_global_ba: RMSE=0.807869 px`，随后 `Final BA RMSE=0.807869 px`。`retri_skipped_tracks_fixed_pose` 和 `Post-final fixed-pose BA (skipped tracks)` 均为 0.407495 px。
- room2：`/home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/sfm.log`。最终全局 BA 优化 2882 张影像，`run_global_ba: RMSE=1.27865 px`，随后 `Final BA RMSE=1.27865 px`。固定位姿优化为 0.47827 px。

## 涉及的记录

- [room1 直接匹配 baseline](2026-12-26-room1-direct-match-baseline.md)：其中“最终 BA 用 `sfm.log` 最后一条 `raw pixel RMSE=0.407495 px`，不用更早报告里的 0.808 px”的决定有误。更早报告中的 0.808 px 才是最终全局 BA 的结果。
- [room1 直接匹配策略评估](2026-12-26-room1-direct-match-eval.md)：直接匹配的最终全局 BA 为 0.807869 px。表中其他对照方案的数值也取自各自日志的最后一条记录，本次未逐一重新核对，不能直接与 0.807869 px 比较。
- [room2 直接匹配复测](2026-12-26-room2-direct-match-retest.md)：room2 和 room1 的最终全局 BA 分别为 1.27865 px 和 0.807869 px。

原日记保留历史内容，以本篇更正为准。后续对比统一使用 `Final BA RMSE`，固定位姿优化的结果单独列出。
