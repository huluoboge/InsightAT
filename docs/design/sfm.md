# 增量 SfM

算法入口是 `run_incremental_sfm_pipeline`。它读取轨迹与视图图，选择初始像对，然后循环注册新相机、三角化、调度 BA 并剔除不可靠观测。

![增量 SfM 内部流程](../assets/pipeline/isat_sfm_process.svg)

## 坐标系、单位与相机模型

重建在局部坐标系中进行。初始像对锚定这个坐标系：锚点图像作为世界原点，尺度任意，不绑定 CRS 或 GNSS。内部角度一律用弧度。

求解器里的图像和轨迹只用下标。`poses.json` 用 `image_index` 指代图像，并用 `image_to_camera_index` 给出相机下标。位姿写出为旋转矩阵 `R`（3×3，行主序）和相机中心 `C`。

BA 优化的参数块是：

- 位姿 `[qx, qy, qz, qw, Cx, Cy, Cz]`
- 内参 `[fx, sigma, cx, cy, k1, k2, k3, p1, p2, k4]`，其中 `fy = sigma · fx`

Ceres 内参块是 10 参数，末项为 OpenCV fisheye 的 `k4`。Brown 路径固定 `k4`。鱼眼路径固定 `p1/p2`。残差仍在原图像素上。这不改变默认 Brown 观测模型。全鱼眼默认接入见 [fisheye.md](fisheye.md)。

观测模型是针孔投影加 Brown–Conrady 畸变。切向畸变使用 Bentley / ContextCapture 约定。COLMAP 导出时交换切向系数顺序；`k3 ≠ 0` 时使用 `FULL_OPENCV`。

默认增量 SfM 对 Brown-only 项目仍按上述 Brown 模型叙述。全鱼眼且带用户初值的项目走同一套增量循环，但投影、深度和 BA 按鱼眼模型计算。Brown+鱼眼混合项目按边分流：Brown/Brown 仍用 F/H 与 Brown 投影，涉及鱼眼的边使用各相机自己的模型和原图像素残差。完整鱼眼支持的计划见 [fisheye.md](fisheye.md)。

`CoordinateSystem` 可以保存 local / ENU / EPSG / WKT 元数据，`rotation_convention` 也可以记下 OPK 或 yaw-pitch-roll。这些字段不参与默认求解，也不驱动当前导出。`isat_project set-cs --type local|enu|epsg|wkt` 只改项目文件。

## TrackStore

`src/algorithm/modules/sfm/track_store.h` 使用 SoA 布局：

- 轨迹坐标、状态和观测分开放在连续数组里。
- 删除只改标志位，不搬移数组。
- `image_index → 观测下标` 的反向索引，使按图像剔除观测是局部操作。
- 因重投影误差删除的观测可带 `kRestorable`；焦距明显变化后可以重新评估。几何原因删除的观测不会自动恢复。

鱼眼项目支持预建轨迹（`prebuilt`，默认）和按需三角化（`incremental`），见 [fisheye-track-modes.md](fisheye-track-modes.md)。

## 初始化

`run_initial_pair_loop` 按得分枚举初始对。当前门限包括足够的轨迹支持、E-RANSAC 内点、前向运动比例、最小夹角和 BA RMSE。第一个初始对图像作为世界原点，后续 global BA 固定它。

种子评估阶段会先比较多种初始对策略，再把胜出参数交给增量重建。小场景会把评估做到全部影像，并记录剩余可扩展影像数，避免只凭短窗口点数选中无法继续生长的局部团。

## 主循环

每次迭代注册一张新图，直到没有合格候选：

1. 按已验证直接匹配选择下一张图。候选特征必须连到当前已注册、且已挂上三维点的观测。默认针孔预建轨迹和鱼眼路径都走这套选图；默认针孔仍用原来的 F tracks 和初始对搜索。
2. 对少量候选做 resection dry-run。试验 PnP 用直接匹配收集到的 3D-2D，提交后再把内点接到对应三维 track。连续失败后，默认针孔会再做一次放宽门槛的重排。
3. 三角化新轨迹。
4. 按已注册图像数调度 local / global BA。
5. 用稳健核和 MAD 剔除 BA 外点。
6. 按节奏重三角化。
7. global BA 后，若焦距变化明显，恢复可恢复观测。

内参按每个相机自身的已注册图像数给出候选阶段：先固定全部内参，再放开焦距和低阶畸变。`cx, cy, σ, k3, k4` 还要信息矩阵和留出误差支持才真正放开；`k3`/`k4` 另外要求边缘覆盖。用户或导入标定在未允许细化，或指定 `--fix-intrinsics` 时全程固定；允许细化时从这些初值出发优化。`--from-k` 写入的 `imported` 与 `user` 使用同一条冻结规则。

## BA

观测模型使用针孔投影加 Brown–Conrady 畸变。`fy = sigma · fx`。观测权重按特征尺度映射到像素域标准差，稳健核默认 Huber。

求解路径：

- CUDA 可用时，Brown-only 的 global BA 优先走 `cuda-ba`（FP32 + CUDA Graph）。
- 鱼眼或全景相机、或 `cuda-ba` 失败/不可用时回退 Ceres。
- Ceres 稀疏后端优先级是 `CUDA_SPARSE → SUITE_SPARSE → EIGEN_SPARSE`，再回退迭代 Schur。
- 小问题可用 dense Schur；相机数阈值默认 30。

BA 问题可以导出为 [BA 快照](ba-snapshot.md)，供回放和对照。

## 输出

全鱼眼预建轨迹项目可在最终 BA 和清理之后、写出最终结果之前，启用可选的最终重新注册和高精度优化，见 [鱼眼最终重新注册与高精度优化](fisheye-final-refinement.md)。

成功重建后写出位姿、Bundler 模型和 COLMAP `sparse/0`。`poses.json` 的格式标识是 `isat_incremental_sfm_pose_bundle_v2`。`--output-interval-sfm` 或调试间隔可以把中间迭代写入 `sfm_interval/`。轨迹文件的 schema 与标志位见 [data.md](data.md)。

默认 COLMAP 文本和二进制都按相机模型写出：Brown 为 `OPENCV` / `FULL_OPENCV` 并交换切向系数，鱼眼为 `OPENCV_FISHEYE` 与 `fx fy cx cy k1 k2 k3 k4`，全景为 `EQUIRECTANGULAR`。任一相机是鱼眼或全景时，Bundler 跳过导出并打明确日志，不再把鱼眼写成 Brown。

## 多模型现状与缺口

下列内容描述当前代码，不是 [fisheye.md](fisheye.md) 里的目标架构。

已经具备：

- 算法层 `brown`、`opencv_fisheye`、`equirectangular`
- 原生 `isat_sfm --video` 接受一台 2:1 等距柱状相机，保持默认球面路径、时序配对和 `--refine off`。静图全景继续用 `--camera-model equirectangular`
- OpenCV fisheye 投影、反投影、Jacobian 和单调性检查。缺省 `θ_max` 仍是前半球；把 `Intrinsics::theta_max` 设到可逆上限后，入射角可以超过 90°
- Ceres BA 按模型切换投影，鱼眼固定 `p1/p2`，失败时回滚；有效域使用相机自己的 `θ_max`
- 用户鱼眼初值可固定，也可在允许时细化
- BA 快照写 10 列内参、每相机模型和 `θ_max`；旧 9 列 Brown 快照仍可读
- 鱼眼 / 全景的 CPU PoseLib PnP 与模型感知三角化。鱼眼三角化、初始对前向检查和外点剔除按观测射线深度判断，允许 `z < 0`；Brown 仍用 `z > 0`
- CUDA BA 遇到鱼眼或全景时回退 Ceres
- `isat_sfm --camera-model opencv_fisheye` 可用用户初值创建项目。缺 `fx, fy, cx, cy, k1..k4` 直接失败；create 成功后 `images_all.json` 写出 `camera_model` 与 `k4`
- 默认 `isat_sfm` 对全鱼眼且带用户初值的项目走 CPU 模型几何、跳过 `focal_from_geo`，增量 SfM 使用这些初值，不再 bootstrap。全鱼眼缺初值、全景+中心相机混用会失败
- Brown+鱼眼混合默认按边分流。Brown/Brown 保持 F/H；鱼眼端缺用户初值时，混合边不进入正式几何
- 鱼眼 BA 走 Ceres。未允许细化时固定用户/`imported` 初值；`--allow-refinement` 时从初值出发优化
- 默认 `isat_incremental_sfm` 的 COLMAP 文本和二进制都写出真实鱼眼/全景模型；含鱼眼或全景时跳过 Bundler
- 鱼眼 `--undistort` 默认导出重叠 `PINHOLE` 切片；原生稀疏模型仍保留 `OPENCV_FISHEYE`。Brown 继续走整图去畸变

尚未成为默认能力：

- 自标定后移，缺初值不会自动估计。T13 已验收用户初值鱼眼，T08 仍未执行
- CUDA 鱼眼 geo / CUDA 鱼眼 BA 不在本轮

Brown-only 项目继续走本节前面的默认路径。
