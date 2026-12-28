# 2026-12-24 鱼眼 BA 可观测性释放与快照回放

## 目标

完成 T04：在现有 10 参数 Ceres BA 上，按可观测性释放鱼眼参数，并让快照能回放鱼眼模型、`k4` 和有效域。

## 当时的问题

Ceres 已经能按模型投影，用户初值也能在 BA 内冻结，但释放仍只看已注册图像数。BA 投影和回滚没有把 `theta_max` 传进去，超半球有效域会退回前半球。快照虽然写出 10 列，描述符仍把模型写成 Brown，也没有每相机 `theta_max`；旧 9 列 Brown 快照读不回来。Python 回放脚本仍按 9 参数 Brown 投影。

## 决定

1. 图像数只提供候选阶段。`cx, cy, σ, k3, k4` 还要信息矩阵和留出误差支持；`k3`/`k4` 另外要求边缘覆盖。
2. 用户初值继续两种用法：禁止细化或 `--fix-intrinsics` 时全程固定；允许细化时从用户初值出发，残差仍在原图像素上。
3. BA 代价函数、回滚检查和结果写回都保留 `theta_max`。
4. 快照写 10 列、`k4` 掩码位、每相机 `camera_model` 和 `theta_max`。旧 9 列 Brown 快照补 `k4=0` 后仍可读。
5. CUDA BA 仍只服务 Brown。鱼眼、全景和混合继续走 Ceres。不改默认几何、两视图或三角化。

## 验证

- `cmake --build build --target test_ba_analytic test_ba_snapshot test_intrinsics_schedule -j$(nproc)` 成功。
- `ba_analytic_contracts`、`ba_snapshot_round_trip`、`IntrinsicsScheduleTests`、`cuda_ba_backend*` 通过。
- `python3 scripts/isat_ba_snapshot.py` 能读取 Brown、鱼眼和旧 9 列 Brown 快照；鱼眼参考解按鱼眼投影重算。

## 留下的限制

- 默认可增量重建仍未切到鱼眼模型几何。
- CUDA BA 仍不支持鱼眼。
- 三角化 / PnP 的超半球深度仍留给 T05。
- cascade 均值描述子仍可能读到未过滤的旧特征；不是本任务范围。
