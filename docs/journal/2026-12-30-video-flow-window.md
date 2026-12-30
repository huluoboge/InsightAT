# 光流相对位姿与滑窗局部 BA 实验

2026-12-30，基于 `origin/feature/video` `c14d473`。工作树 `/home/jones/Git/01jones/insight-at/feat-video-flow-window`，分支 `feature/video-flow-window`。没有改全局 SfM，也没有重跑关键帧建图。真值只用于评分。

## 接入边界

现有 `scripts/video_flow.py` 用金字塔 LK 跟踪点，只拟合旋转并计算去旋转残差，用于选关键帧。光流不建轨，也不输出 6DoF 位姿。关键帧进入原生 SfM；非关键帧由 `scripts/video_poses.py` 对固定地图做 PnP。

本次实验把同一套 LK 轨迹接到局部相对位姿：相邻帧用本质矩阵恢复旋转和平移方向，步长用常速度假设，不读取真值。滑窗取连续 12 帧、步长 3，调用已有 `isat_video_ba`。这条前端停在局部轨迹，不替换选帧、SIFT 建图或全局 BA。

## 复现

缓存只读：

```bash
python3 benchmarks/video/flow_window.py \
  --frames /home/jones/.codex/worktrees/1454/InsightAT/build/video-data/rgbd_dataset_freiburg1_room/rgb \
  --scene /home/jones/.codex/worktrees/1454/InsightAT/build/video-data/rgbd_dataset_freiburg1_room \
  --camera /home/jones/.codex/worktrees/1454/InsightAT/build/video-data/fr1.json \
  --cache /home/jones/.codex/worktrees/1454/InsightAT/build/video-data/room-flow \
  --binary /home/jones/.codex/worktrees/1454/InsightAT/build/isat_video_ba \
  --output /tmp/insightat-flow-window-cv \
  --window 12 --stride 3
```

选帧复跑 8.16 s，193 个关键帧，与 `room-flow/video/selection.json` 一致。评分见同一次 `/tmp/insightat-flow-window-cv/report.json`。局部误差是每 30 帧独立 Sim(3) 后的位置 RMSE 中位数。漂移是每 90 帧只对齐前 30 帧、再量后 60 帧。

## 实测

|臂|耗时 s|已解|局部 30 帧中位 RMSE|90 帧漂移中位|全程 Sim(3) RMSE|1 s RPE|
|---|---:|---:|---:|---:|---:|---:|
|光流只选帧，缓存 `room-flow` 后端|选帧 8.16；缓存全程 74.10|1281/1362|8.67 mm|98.39 mm|632.20 mm|289.34 mm / 6.46°|
|光流相对位姿|11.11|1362/1362|22.43 mm|183.53 mm|428.82 mm|180.85 mm / 5.43°|
|再加 12 帧滑窗 BA|176.05|1362/1362|32.98 mm|302.79 mm|977.40 mm|485.03 mm / 6.31°|

对照：缓存子图 `p0-room` 全程 RMSE 123.29 mm，局部 30 帧中位 7.36 mm。它不是本次新跑的后端。

中位数深度传尺度会在 fr1_room 上塌缩；局部地图 PnP 也会在尺度收缩后跟丢。这两次试跑没有作为上表数字。常速度步长让相对位姿跑完全程，但每步长度被固定为 1，轨迹尺度不均匀。当前滑窗 BA 没有改善局部误差。
