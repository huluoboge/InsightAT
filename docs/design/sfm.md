# 增量 SfM

算法入口是 `run_incremental_sfm_pipeline`。它读取轨迹与视图图，选择初始像对，然后循环注册新相机、三角化、调度 BA 并剔除不可靠观测。

![增量 SfM 内部流程](../assets/pipeline/isat_sfm_process.svg)

## 坐标系、单位与相机模型

重建在局部坐标系中进行。初始像对锚定这个坐标系：锚点图像作为世界原点，尺度任意，不绑定 CRS 或 GNSS。内部角度一律用弧度。

求解器里的图像和轨迹只用下标。`poses.json` 用 `image_index` 指代图像，并用 `image_to_camera_index` 给出相机下标。位姿写出为旋转矩阵 `R`（3×3，行主序）和相机中心 `C`。

BA 优化的参数块是：

- 位姿 `[qx, qy, qz, qw, Cx, Cy, Cz]`
- 内参 `[fx, sigma, cx, cy, k1, k2, k3, p1, p2]`，其中 `fy = sigma · fx`

观测模型是针孔投影加 Brown–Conrady 畸变。切向畸变使用 Bentley / ContextCapture 约定。COLMAP 导出时交换切向系数顺序；`k3 ≠ 0` 时使用 `FULL_OPENCV`。

`CoordinateSystem` 可以保存 local / ENU / EPSG / WKT 元数据，`rotation_convention` 也可以记下 OPK 或 yaw-pitch-roll。这些字段不参与默认求解，也不驱动当前导出。`isat_project set-cs --type local|enu|epsg|wkt` 只改项目文件。

## TrackStore

`src/algorithm/modules/sfm/track_store.h` 使用 SoA 布局：

- 轨迹坐标、状态和观测分开放在连续数组里。
- 删除只改标志位，不搬移数组。
- `image_index → 观测下标` 的反向索引，使按图像剔除观测是局部操作。
- 因重投影误差删除的观测可带 `kRestorable`；焦距明显变化后可以重新评估。几何原因删除的观测不会自动恢复。

## 初始化

`run_initial_pair_loop` 按得分枚举初始对。当前门限包括足够的轨迹支持、E-RANSAC 内点、前向运动比例、最小夹角和 BA RMSE。第一个初始对图像作为世界原点，后续 global BA 固定它。

种子评估阶段会先比较多种初始对策略，再把胜出参数交给增量重建。

## 主循环

每次迭代注册一张新图，直到没有合格候选：

1. 按可见性覆盖率和 3D-2D 数量选择候选。
2. 对少量候选做 resection dry-run，提交最优者。
3. 三角化新轨迹。
4. 按已注册图像数调度 local / global BA。
5. 用稳健核和 MAD 剔除 BA 外点。
6. 按节奏重三角化。
7. global BA 后，若焦距变化明显，恢复可恢复观测。

内参按每个相机自身的已注册图像数逐步解锁：先固定全部内参，再放开焦距和低阶畸变，最后放开其余参数。`--fix-intrinsics` 可全程固定。

## BA

观测模型使用针孔投影加 Brown–Conrady 畸变。`fy = sigma · fx`。观测权重按特征尺度映射到像素域标准差，稳健核默认 Huber。

求解路径：

- CUDA 可用时，global BA 优先走 `cuda-ba`（FP32 + CUDA Graph）。
- `cuda-ba` 失败或不可用时回退 Ceres。
- Ceres 稀疏后端优先级是 `CUDA_SPARSE → SUITE_SPARSE → EIGEN_SPARSE`，再回退迭代 Schur。
- 小问题可用 dense Schur；相机数阈值默认 30。

BA 问题可以导出为 [BA 快照](ba-snapshot.md)，供回放和对照。

## 输出

成功重建后写出位姿、Bundler 模型和 COLMAP `sparse/0`。`poses.json` 的格式标识是 `isat_incremental_sfm_pose_bundle_v2`。`--output-interval-sfm` 或调试间隔可以把中间迭代写入 `sfm_interval/`。轨迹文件的 schema 与标志位见 [data.md](data.md)。
