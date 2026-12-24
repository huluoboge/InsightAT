# T04 BA 可观测性、回滚与快照契约

状态：已完成。

对应架构：[fisheye.md](../fisheye.md) 决策 2、决策 5.2。

## 目标

在现有 10 参数 Ceres BA 上补齐：用户初值可固定或细化、可观测性释放、域失效回滚，以及能保存模型 / `k4` / 有效域的快照。不新开求解器，不做自标定。

## 前置

建议在 T02 之后做，这样快照里的有效域与内核一致。可与 T05 并行。

## 不做

- 不实现 CUDA 鱼眼 BA
- 不把 BA 残差改成 bearing 角误差
- 不改 Brown CUDA BA 优先策略
- 不新开一套鱼眼求解器
- 不在缺用户初值时让 BA 自己估计一套鱼眼相机
- 不实现自标定

## 复现缺口

- Ceres 已按模型投影，鱼眼固定 `p1/p2`，Brown 固定 `k4`
- [`incremental_sfm_pipeline.h`](../../../src/algorithm/modules/sfm/incremental_sfm_pipeline.h) 的 `IntrinsicsSchedule::fix_mask_for` 只按已注册图像数分阶段，并把 `k4` 延后到最后一档
- `ba_snapshot.cpp` 已写出 10 列，末项为 `k4`，掩码 `kFixIntrAll = (1<<10)-1`
- [`docs/design/ba-snapshot.md`](../ba-snapshot.md) 仍写 9 参数 Brown，`fixed_mask` 仍按 `0x1FF`
- [`scripts/isat_ba_snapshot.py`](../../../scripts/isat_ba_snapshot.py) 仍用 `FIX_ALL = (1 << 9) - 1`
- 快照描述符还没有相机模型和 `θ_max`

## 要改的文件

- `src/algorithm/modules/sfm/bundle_adjustment_analytic.cpp` / `.h`
- `src/algorithm/modules/sfm/incremental_sfm_pipeline.cpp` / `.h`
- `src/algorithm/modules/sfm/ba_snapshot.cpp` / `.h`
- `src/algorithm/modules/sfm/bundle_adjustment_analytic_test.cpp`
- `src/algorithm/modules/sfm/ba_snapshot_test.cpp`
- `src/algorithm/modules/sfm/intrinsics_schedule_test.cpp`
- `docs/design/ba-snapshot.md`
- `scripts/isat_ba_snapshot.py`

## 步骤

1. 保持参数块 `[fx, σ, cx, cy, k1, k2, k3, p1, p2, k4]` 和原图像素残差。
2. 在现有分阶段释放上增加可观测性门：图像数只提供候选时机；`cx, cy, σ, k3, k4` 还要信息矩阵和留出误差支持才真正放开。
3. 每次接受步检查有效域；失败回滚并报告越域观测。T02 之后，有效域使用同一 `θ_max`。
4. 用户初值的两种用法都要成立：
   - `source==kUser && !allow_refinement`，或 `--fix-intrinsics`：全程固定。
   - `allow_refinement=true`：从用户初值出发细化，仍走原图像素残差和分阶段释放。
   现有 BA 已有冻结分支，补鱼眼固定与细化两条回归。
5. 快照继续写 10 列和 `k4` 掩码位，并增加每相机 `camera_model` 与 `theta_max`。旧 9 列 Brown 快照仍应能读。
6. 更新 `ba-snapshot.md` 与 `scripts/isat_ba_snapshot.py`，避免把鱼眼问题回放成 Brown。
7. CUDA BA 仍只服务 Brown-only。鱼眼/全景/混合继续走 Ceres。

## 测试

```bash
cmake --build build --target test_ba_analytic test_ba_snapshot test_intrinsics_schedule -j$(nproc)
ctest --test-dir build -R 'ba_analytic_contracts|ba_snapshot_round_trip|IntrinsicsScheduleTests|cuda_ba_backend' --output-on-failure
python3 scripts/isat_ba_snapshot.py <problem.isat_ba>
```

至少覆盖：

- 鱼眼像素残差 / Jacobian
- 用户初值冻结
- 用户允许时从初值细化
- 无效域回滚
- 快照往返保留 `k4`、模型和 `θ_max`
- 旧 9 列 Brown 快照仍可读
- Brown BA 与 CUDA BA 回归

## 验收

- 鱼眼/全景/混合继续走 Ceres；Brown-only 仍优先 CUDA
- 快照不再丢失鱼眼模型
- 像素残差定义不变
- 快照文档与实现的列数一致

## 完成后回写

- `docs/design/ba-snapshot.md`
- `docs/design/sfm.md`
- `docs/design/fisheye.md` 第 12 节
- `docs/design/fisheye-tasks/README.md` 中 T04 状态
