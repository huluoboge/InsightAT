# 2026-12-24 鱼眼三角化、PnP 与外点剔除的超半球深度

## 目标

完成 T05：`θ > 90°` 时，三角化、初始对、PnP 和外点剔除不再把全体 `z > 0` 当作唯一深度检查，改为沿观测射线的正深度检查。残差仍在原图像素域。

## 当时的问题

投影内核已经允许超半球，但 CPU 三角化仍要求各视 `Xc(2) > 0`，并且鱼眼观测先转成虚拟针孔射线。`θ >= 90°` 时虚拟针孔失败，即使投影成功也会被丢掉。初始对、深度外点剔除和 resection 后的重投影修剪也按 `z > 0` 删点。GPU PnP 和 GPU BA 外点过滤仍是针孔/`z` 规则。

## 决定

1. 鱼眼“点在相机前方”定义为：三维点相对相机中心的方向与该观测反投影射线一致，且沿该射线深度为正。`z` 可以为负。
2. 鱼眼三角化和初始对改用 bearing 交会；Brown 继续 DLT 和 `z > 0`。全景继续用原来的球面规则。
3. 鱼眼 PnP 继续走原图像素 PoseLib。即使后端被设成 GPU，鱼眼也不会进入针孔 GPU PnP。
4. 含鱼眼或全景的场景，BA 外点深度过滤走 CPU，避免 GPU 的 `z` 检查误杀超半球点。
5. 不改默认几何分流和 Brown 两视图。

## 验证

- `cmake --build build --target test_incremental_triangulation_fisheye test_resection_fisheye test_incremental_triangulation -j$(nproc)` 成功。
- `FisheyeIncrementalTriangulationTests`、`FisheyeResectionTests`、`IncrementalTriangulationTests` 通过，3/3。
- 完整 `ctest --test-dir build --output-on-failure`：25 通过，0 失败。
- 超半球鱼眼点可以三角化，且不会仅因 `z < 0` 被深度剔除；射线后方点和 Brown 的 `z <= 0` 仍被拒绝。
- 超半球鱼眼 PnP 在 GPU 后端标志打开时仍走 CPU PoseLib，位姿可恢复。

## 留下的限制

- 默认 CUDA geo 与鱼眼 two-view / tracks 仍留给 T09/T10。
- GPU 针孔 PnP 和 CUDA 鱼眼 BA 仍不在本轮。
- Brown+鱼眼混合默认支持仍留给 T11。
