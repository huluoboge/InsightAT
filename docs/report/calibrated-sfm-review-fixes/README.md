# 已知内参重建流程评审修复与实验

日期：2026-12-28。本地分支：`cursor/calibrated-sfm-integration-b235`。状态：[独立复审](rereview.md)确认 `d8f07f2` 已解决 B1–B20，未发现修复引入新的阻塞问题，可以进入合并评审。

## 1. 评审结论

独立评审检查了 `a9a856f6807f5ff06e8d7c723320772b421e428e`，建议修复 20 项阻塞问题 B1–B20 后再合并到 `main`。主要问题包括：Brown 反投影丢弃有效观测；默认针孔流程偏离 `origin/main`；PnP 误差和畸变参数转换错误；CUDA 光束法平差未完整保持固定内参；续跑、导出、检索匹配和 GUI 相机设置存在错误。完整评审保存在 [评审原文](review.md)。

本次对照 `origin/main`（`5b8c9ddf05491afb9a3918cd1cc933550708dbdb`）和受审提交核实了这 20 项问题，全部完成修复并添加回归测试。评审中的 N1–N33 为非阻塞建议，本次未单独修改。此前的[统一流程报告](../calibrated-sfm-pipeline/calibrated-sfm-pipeline.md)以 `0c2835b` 为对照，该提交已经包含相对 `origin/main` 的部分行为变化，因此本次直接与 `origin/main` 比较。

## 2. 逐项修复记录

对照 `origin/main` 和 `a9a856f` 的代码、回归测试及实验，确认了评审列出的 20 项阻塞问题。B3 通过代码检查、因子图单元测试和单独编译 CUDA 后端代码验证；当前构建未启用可选的 CUDA 光束法平差。

| 编号 | 修复内容 | 回归测试 |
|---|---|---|
| B1 | Brown 反投影检查固定点迭代的最终残差，未达到要求时使用阻尼牛顿法。已知内参针孔几何验证统一使用该反投影函数。保留后处理丢失 30% 观测时回滚的限制。 | `CameraProjection.EurocBrownDistortionRoundTrip` |
| B2 | 默认焦距先验恢复为像素单位 $\sqrt{w}(f_x-f_{x0})$，旧快照也使用这一定义。相对先验仅在程序内部显式选择时启用，快照记录其模式和版本；CUDA 使用等价的权重换算。 | `BAResectionRegression.B2DefaultFocalPriorUsesPixelsAndRelativePriorIsExplicit` |
| B3 | CUDA 因子图按与 Ceres 相同的规则固定用户提供或导入的相机。CUDA 返回结果和流水线写回时保留原相机的标定来源、优化许可及视场信息，并拒绝覆盖固定相机。 | `BAResectionRegression.B3FactorGraphFixesCalibrationsAndPreservesCameraMetadata`、`B3PipelineWritebackPreservesFixedCalibration` |
| B4 | 默认 Brown 影像对建轨时，存在基础矩阵内点掩码就使用该掩码，缺少时才使用本质矩阵掩码。鱼眼、混合相机和显式已知内参策略继续使用本质矩阵。 | `CalibratedFisheyeGeometry.DefaultBrownTracksPreferFundamentalMask`、`test_b4_track_mask_priority` |
| B5 | 默认针孔视图图恢复按基础矩阵评分，并恢复基础矩阵有效、非退化、两视重建成功、稳定和视差条件。鱼眼、全景和已知内参项目启用本质矩阵规则。 | `ViewGraphGeometry.DefaultBrownRequiresStableTwoViewAndParallax` 及该测试组中更新的用例 |
| B6 | 默认 Brown 相机恢复先去畸变、再进行针孔 PnP 的路径；初始相对位姿也恢复原有针孔计算。鱼眼、全景、混合相机和已知内参策略使用按相机模型求解的路径。 | `PoseLibBackend.B6DefaultBrownResectionUndistortsBeforePinholeSolve` |
| B7 | 按相机模型求解的 PnP 将平方误差之和除以点数。细化过程中无法投影的点受到惩罚；最终剔除无法投影的内点，剩余内点不足时拒绝该位姿。 | `PoseLibBackend.B7CameraAwareRmseMatchesPinholeDefinition` |
| B8 | 各处转换为 PoseLib 相机时使用共用函数。Brown 相机的 `k3` 非零时使用 `FULL_OPENCV`，保留全部径向畸变，并保持正确的切向畸变顺序。 | `PoseLibBackend.B8PoseLibConversionPreservesBrownK3AndTangentialDistortion` |
| B9 | 由输入目录创建的任务在输入影像变化后，要求从 `create` 重新运行。只完成 `create` 的任务同样检查，错误在应用旧项目相机之前返回。 | `test_changed_input_images_require_create` |
| B10 | 保存实际相机参数、影像到相机映射以及内参优化设置的指纹。已有任务的相机发生变化时，要求从受影响阶段重新运行；GUI 继续运行前先检查配置。 | `test_existing_task_camera_changes_invalidate_pipeline`、`test_gui_continue_restarts_after_camera_change` |
| B11 | 可选的去畸变基础矩阵路径另外保存像素坐标中的 `F_pixel_matrix`。焦距估计读取该矩阵；旧文件只有归一化矩阵时跳过该影像对。单独文件和打包文件均已处理。 | `test_b11_b18_distorted_brown_geometry_and_focal` |
| B12 | 二进制去畸变导出使用导出后的针孔相机计算重投影误差。全景相机继续使用球面投影。 | `test_b12_binary_undistorted_reprojection_error` |
| B13 | 重跑上游阶段时，将已有下游阶段持久标记为过期。结果清单、查询命令和 GUI 反映该状态，并阻止跳过过期阶段继续运行。修改后处理设置时要求重新执行相应阶段，或使旧重建过期。 | `test_rerunning_upstream_stage_marks_downstream_stale`、`test_failed_rerun_keeps_stages_stale`、`test_postprocessing_change_requires_reconstruction_or_refinement` |
| B14 | 新提供的相机文件决定内参模式，省略 `intrinsics_mode` 时固定内参。只有同一次运行中同级或更高优先级的显式设置可以覆盖它。原始相机文件、覆盖设置和最终相机分别保存。 | `test_new_camera_document_replaces_saved_intrinsics_override` |
| B15 | 新增 `isat_camera_estimator --reset-cameras`。GUI 切换到自动估计时调用该选项，清除手动相机的模型和畸变；估计失败时不写入项目。事件按实际写入情况报告 `written_to_project`。 | `test_reset_replaces_manual_cameras`、`test_failed_reset_keeps_project`、`test_default_estimator_preserves_fixed_user_camera`、`test_gui_switch_to_automatic_estimation` |
| B16 | 鱼眼、混合相机和已知内参项目的初始像对评估优先读取 COLMAP 三维点数，缺少时读取 Bundler。默认针孔项目保留 Bundler 优先顺序。 | `test_fisheye_and_mixed_count_colmap_points`、`test_calibrated_pinhole_and_fallbacks` |
| B17 | 默认针孔光束法平差恢复 `origin/main` 的验收方式。按相机模型优化时，移除无法投影的观测后重试；只有在最终保留状态中仍无法投影的观测才会被删除。 | `BAResectionRegression.B17DefaultAcceptanceAndCameraAwareRetry`、`B17PipelineRetryRemovesOnlyUnprojectableObservations` |
| B18 | 默认带畸变 Brown 相机恢复原有几何验证和 GPU 本质矩阵估计。`isat_geo --undistorted-fundamental` 可显式启用去畸变后的基础矩阵估计，失败时回退到像素坐标中的基础矩阵。 | `test_b11_b18_distorted_brown_geometry_and_focal`、`test_b18_optional_undistorted_geometry_falls_back` |
| B19 | 默认针孔相机恢复归一化坐标中的 Sampson 距离筛选，两视重建恢复由基础矩阵推导本质矩阵。 | `test_b19_default_essential_mask_and_two_view` |
| B20 | 检索匹配与最终几何验证使用相同的相机模型路由。默认鱼眼和全景项目使用支持相机模型的 `isat_geo`；混合 Brown 与鱼眼项目在可用时使用其 GPU 后端。 | `test_b20_retrieval_routes_camera_models` |

测试文件：

- `src/algorithm/modules/camera/camera_utils_test.cpp`
- `src/algorithm/modules/sfm/ba_resection_regression_test.cpp`
- `src/algorithm/modules/sfm/calibrated_fisheye_geometry_test.cpp`
- `src/algorithm/modules/sfm/view_graph_loader_test.cpp`
- `src/cli/test_geometry_compatibility.py`
- `src/cli/test_pipeline_strategy.py`
- `src/cli/test_camera_reset_seed_eval.py`

续跑和阶段过期检查适用于保存了 `pipeline_config.json` 的任务，即使用新策略、相机文件、后处理选项或已有保存配置的任务。未使用这些选项的原有默认流程保持原有行为。

## 3. 实验设置

使用与此前报告相同的五组数据：ETH3D office（26 张无畸变针孔影像）、EuRoC V1_01（40 张带畸变针孔影像）、TUM-VI room1（40 张鱼眼影像）、TUM-VI room1 110°（同一组影像，扩大最大入射角），以及由 TUM-VI 生成的 40 张针孔与鱼眼混合影像。

每组数据只使用一份此前保存的特征。实验将 `isat_extract` 替换为复制特征的脚本，并核对影像顺序；每次运行结束后，用 SHA-256 核对工作目录中的特征。其余阶段从匹配开始完整执行。共运行 46 次：`origin/main` 2 次、修复前 20 次、修复后 24 次，全部 46 次的特征校验值一致。39 次成功，7 次因 ETH3D 默认流程找不到初始像对而失败。

除 `default-unseeded` 外，随机种子为 1。`origin/main` 不支持 `--random-seed`，因此与它比较的三个版本都不传该参数。所有运行使用穷举匹配和 4 个线程，在 Intel Core i9-10900X 和 NVIDIA GeForce RTX 3090 上执行。每个配置运行一次。耗时不包含实际特征提取。本次未采样显存。

| 配置 | 含义 |
|---|---|
| `default-unseeded` | 默认针孔流程，不指定随机种子 |
| `default` | 默认针孔流程，随机种子 1 |
| `default-record` | 默认流程，仅记录低置信度影像 |
| `default-reregister` | 默认流程，仅重新注册 |
| `default-refine` | 默认流程，仅高精度优化 |
| `default-on` | 默认流程，开启两项后处理 |
| `calibrated` | 提供相机文件，默认开启两项后处理 |
| `calibrated-off` | 提供相机文件，关闭后处理 |
| `calibrated-cpu` | 已知内参，CPU 几何验证 |
| `calibrated-legacy-cuda` | 已知内参，原有 CUDA 几何验证 |
| `legacy-fisheye` | 使用旧式鱼眼相机输入 |

参考位姿仅用于事后评估。位置误差在相似变换对齐后计算，旋转误差使用单独的全局旋转对齐。

## 4. 完整重建结果

| 数据集 | 配置 | 版本 | 退出码 | 注册影像 | 三维点 | 观测 | 位置 RMSE (mm) | 旋转中位数 (°) | 重投影中位数 (px) | 高精度优化 | 耗时 (s) | 峰值内存 (MiB) |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|
| eth3d-office | `default-refine` | 修复后 | 1 | — | — | — | — | — | — | 关闭 | 5.5 | 418.3 |
| eth3d-office | `calibrated-cpu` | 修复前 | 0 | 26/26 | 3596 | 9577 | 6.438 | 0.063 | 0.380 | 接受 | 12.8 | 427.0 |
| eth3d-office | `calibrated-cpu` | 修复后 | 0 | 26/26 | 3596 | 9577 | 6.438 | 0.063 | 0.380 | 接受 | 12.8 | 427.3 |
| eth3d-office | `default` | 修复前 | 0 | 26/26 | 2967 | 7964 | 23.817 | 0.146 | 0.679 | 关闭 | 22.2 | 423.9 |
| eth3d-office | `default` | 修复后 | 1 | — | — | — | — | — | — | 关闭 | 5.3 | 417.0 |
| eth3d-office | `calibrated-off` | 修复前 | 0 | 26/26 | 3088 | 8042 | 5.948 | 0.066 | 0.530 | 关闭 | 10.9 | 422.9 |
| eth3d-office | `calibrated-off` | 修复后 | 0 | 26/26 | 3088 | 8042 | 5.948 | 0.066 | 0.529 | 关闭 | 11.0 | 424.0 |
| eth3d-office | `default-reregister` | 修复后 | 1 | — | — | — | — | — | — | 关闭 | 5.0 | 419.1 |
| eth3d-office | `default-record` | 修复后 | 1 | — | — | — | — | — | — | 关闭 | 5.2 | 418.8 |
| eth3d-office | `calibrated` | 修复前 | 0 | 26/26 | 3561 | 9483 | 6.505 | 0.070 | 0.382 | 接受 | 12.5 | 426.5 |
| eth3d-office | `calibrated` | 修复后 | 0 | 26/26 | 3561 | 9483 | 6.505 | 0.070 | 0.382 | 接受 | 11.4 | 426.5 |
| eth3d-office | `default-on` | 修复前 | 0 | 26/26 | 3439 | 9244 | 10.288 | 0.123 | 0.430 | 接受 | 21.4 | 427.1 |
| eth3d-office | `default-on` | 修复后 | 1 | — | — | — | — | — | — | 关闭 | 5.3 | 418.9 |
| eth3d-office | `default-unseeded` | origin/main | 1 | — | — | — | — | — | — | — | 5.0 | 416.2 |
| eth3d-office | `default-unseeded` | 修复前 | 0 | 26/26 | 2967 | 7964 | 23.817 | 0.146 | 0.679 | 关闭 | 22.6 | 423.4 |
| eth3d-office | `default-unseeded` | 修复后 | 1 | — | — | — | — | — | — | 关闭 | 5.3 | 416.6 |
| eth3d-office | `calibrated-legacy-cuda` | 修复后 | 0 | 26/26 | 3456 | 9200 | 5.715 | 0.059 | 0.380 | 接受 | 11.9 | 426.4 |
| euroc-v1-01 | `default` | 修复前 | 0 | 40/40 | 5311 | 18353 | 30.662 | 1.709 | 0.593 | 关闭 | 14.9 | 434.7 |
| euroc-v1-01 | `default` | 修复后 | 0 | 40/40 | 5299 | 18328 | 30.924 | 1.696 | 0.639 | 关闭 | 31.3 | 433.0 |
| euroc-v1-01 | `calibrated-off` | 修复前 | 0 | 40/40 | 5458 | 18364 | 33.662 | 1.382 | 0.505 | 关闭 | 7.9 | 431.9 |
| euroc-v1-01 | `calibrated-off` | 修复后 | 0 | 40/40 | 5486 | 18515 | 33.760 | 1.381 | 0.509 | 关闭 | 8.1 | 431.8 |
| euroc-v1-01 | `calibrated` | 修复前 | 0 | 40/40 | 5458 | 18364 | 33.662 | 1.382 | 0.505 | 回滚 | 8.3 | 432.7 |
| euroc-v1-01 | `calibrated` | 修复后 | 0 | 40/40 | 6035 | 20989 | 34.689 | 1.369 | 0.418 | 接受 | 8.6 | 436.8 |
| euroc-v1-01 | `default-on` | 修复前 | 0 | 40/40 | 5311 | 18353 | 30.662 | 1.709 | 0.593 | 回滚 | 15.3 | 436.3 |
| euroc-v1-01 | `default-on` | 修复后 | 0 | 40/40 | 5926 | 20939 | 30.396 | 1.684 | 0.461 | 接受 | 32.3 | 432.8 |
| euroc-v1-01 | `default-unseeded` | origin/main | 0 | 40/40 | 5299 | 18328 | 30.924 | 1.696 | 0.639 | — | 31.1 | 429.9 |
| euroc-v1-01 | `default-unseeded` | 修复前 | 0 | 40/40 | 5311 | 18353 | 30.662 | 1.709 | 0.593 | 关闭 | 15.4 | 432.9 |
| euroc-v1-01 | `default-unseeded` | 修复后 | 0 | 40/40 | 5299 | 18328 | 30.924 | 1.696 | 0.639 | 关闭 | 31.2 | 431.3 |
| tumvi-room1 | `legacy-fisheye` | 修复前 | 0 | 40/40 | 2367 | 11389 | 8.866 | 0.310 | 0.448 | 关闭 | 16.9 | 427.3 |
| tumvi-room1 | `legacy-fisheye` | 修复后 | 0 | 40/40 | 2371 | 11458 | 8.972 | 0.309 | 0.449 | 关闭 | 17.7 | 427.7 |
| tumvi-room1 | `calibrated-off` | 修复前 | 0 | 40/40 | 2326 | 10958 | 9.838 | 0.276 | 0.366 | 关闭 | 8.4 | 427.0 |
| tumvi-room1 | `calibrated-off` | 修复后 | 0 | 40/40 | 2326 | 10958 | 9.838 | 0.276 | 0.366 | 关闭 | 8.6 | 427.9 |
| tumvi-room1 | `calibrated` | 修复前 | 0 | 40/40 | 2709 | 12936 | 9.413 | 0.285 | 0.417 | 部分接受 | 8.8 | 431.3 |
| tumvi-room1 | `calibrated` | 修复后 | 0 | 40/40 | 2709 | 12936 | 9.413 | 0.285 | 0.417 | 部分接受 | 9.0 | 430.9 |
| tumvi-room1-wide | `calibrated-cpu` | 修复前 | 0 | 40/40 | 2755 | 13151 | 5.273 | 0.217 | 0.400 | 部分接受 | 9.4 | 431.6 |
| tumvi-room1-wide | `calibrated-cpu` | 修复后 | 0 | 40/40 | 2755 | 13151 | 5.273 | 0.217 | 0.400 | 部分接受 | 9.9 | 430.5 |
| tumvi-room1-wide | `calibrated-off` | 修复前 | 0 | 40/40 | 2347 | 11123 | 4.861 | 0.215 | 0.357 | 关闭 | 8.0 | 427.0 |
| tumvi-room1-wide | `calibrated-off` | 修复后 | 0 | 40/40 | 2347 | 11114 | 5.243 | 0.222 | 0.355 | 关闭 | 8.0 | 427.8 |
| tumvi-room1-wide | `calibrated` | 修复前 | 0 | 40/40 | 2347 | 11123 | 4.861 | 0.215 | 0.357 | 回滚 | 8.2 | 431.1 |
| tumvi-room1-wide | `calibrated` | 修复后 | 0 | 40/40 | 2347 | 11114 | 5.243 | 0.222 | 0.355 | 回滚 | 8.5 | 430.6 |
| tumvi-mixed | `calibrated-cpu` | 修复前 | 0 | 31/40 | 2457 | 11155 | 5.077 | 0.210 | 0.346 | 接受 | 10.4 | 430.4 |
| tumvi-mixed | `calibrated-cpu` | 修复后 | 0 | 31/40 | 2486 | 11203 | 4.955 | 0.216 | 0.340 | 接受 | 10.7 | 429.1 |
| tumvi-mixed | `calibrated-off` | 修复前 | 0 | 31/40 | 2211 | 9856 | 6.314 | 0.196 | 0.355 | 关闭 | 7.7 | 425.9 |
| tumvi-mixed | `calibrated-off` | 修复后 | 0 | 31/40 | 2176 | 9710 | 5.299 | 0.208 | 0.353 | 关闭 | 8.9 | 426.7 |
| tumvi-mixed | `calibrated` | 修复前 | 0 | 31/40 | 2454 | 11142 | 4.574 | 0.218 | 0.346 | 接受 | 8.3 | 429.7 |
| tumvi-mixed | `calibrated` | 修复后 | 0 | 31/40 | 2470 | 11167 | 4.812 | 0.208 | 0.342 | 接受 | 9.3 | 429.6 |

表中失败运行的后处理状态是失败时保存的记录；这些运行未进入后处理。

### 4.1 与 origin/main 的默认针孔对比

ETH3D 和 EuRoC 上，修复后与 `origin/main` 的匹配、几何验证和初始轨迹的二进制数据均相同。ETH3D 两者都在尝试 33 个影像对后报告找不到初始像对。EuRoC 两者都注册 40 张影像，得到 5299 个三维点和 18328 个观测；相机中心最大绝对差为 $4.76\times10^{-10}$，旋转矩阵最大绝对差为 $8.44\times10^{-12}$，内参最大绝对差为 $5.77\times10^{-10}$，三维点坐标最大绝对差为 $2.38\times10^{-7}$。COLMAP 文件因这些浮点差异而不是逐字节相同。

ETH3D 的失败是恢复 `origin/main` 视图图规则后的结果。`origin/main` 要求基础矩阵和本质矩阵有效、两视重建成功且稳定，并满足视差条件。修复前的分支放宽了这些条件，接受了影像对 (1, 7)，最终注册全部 26 张影像。该影像对在三个版本保存的视图图中都标记为两视重建失败且不稳定。修复后的 ETH3D 默认流程因此无法运行后处理；提供相机文件的四个 ETH3D 配置均成功注册 26 张影像。

EuRoC 默认流程修复后耗时 31.2 秒，`origin/main` 为 31.1 秒，修复前为 15.4 秒。恢复原有默认行为后，该数据上的运行时间也恢复到 `origin/main` 的水平。

### 4.2 版本间逐项对比

| 数据集 | 配置 | 对比 | 匹配 | 几何 | 轨迹 | 注册影像相同 | 相机中心最大差 | 旋转矩阵最大差 | 内参最大差 | COLMAP 三点文件相同 |
|---|---|---|---|---|---|---|---:|---:|---:|---|
| eth3d-office | `calibrated` | 修复前 → 修复后 | 相同 (273) | 相同 (1) | 相同 (1) | 是 | 2.31e-08 | 2.51e-11 | 0 | 否 |
| eth3d-office | `calibrated-cpu` | 修复前 → 修复后 | 相同 (273) | 相同 (1) | 相同 (1) | 是 | 5.31e-05 | 1.82e-11 | 0 | 否 |
| eth3d-office | `calibrated-off` | 修复前 → 修复后 | 相同 (273) | 相同 (1) | 相同 (1) | 是 | 2.31e-08 | 2.16e-10 | 0 | 否 |
| eth3d-office | `default` | 修复前 → 修复后 | 相同 (273) | 相同 (1) | 不同 (1/1) | — | — | — | — | — |
| eth3d-office | `default-on` | 修复前 → 修复后 | 相同 (273) | 相同 (1) | 不同 (1/1) | — | — | — | — | — |
| eth3d-office | `default-unseeded` | 修复前 → 修复后 | 相同 (273) | 相同 (1) | 不同 (1/1) | — | — | — | — | — |
| eth3d-office | `default-unseeded` | origin/main → 修复后 | 相同 (273) | 相同 (1) | 相同 (1) | — | — | — | — | — |
| euroc-v1-01 | `calibrated` | 修复前 → 修复后 | 相同 (445) | 相同 (1) | 相同 (1) | 是 | 0.00551 | 0.00607 | 0 | 否 |
| euroc-v1-01 | `calibrated-off` | 修复前 → 修复后 | 相同 (445) | 相同 (1) | 相同 (1) | 是 | 0.00112 | 0.00107 | 0 | 否 |
| euroc-v1-01 | `default` | 修复前 → 修复后 | 相同 (445) | 相同 (1) | 不同 (1/1) | 是 | 0.134 | 0.0605 | 0.282 | 否 |
| euroc-v1-01 | `default-on` | 修复前 → 修复后 | 相同 (445) | 相同 (1) | 不同 (1/1) | 是 | 0.134 | 0.0603 | 0.484 | 否 |
| euroc-v1-01 | `default-unseeded` | 修复前 → 修复后 | 相同 (445) | 相同 (1) | 不同 (1/1) | 是 | 0.134 | 0.0605 | 0.282 | 否 |
| euroc-v1-01 | `default-unseeded` | origin/main → 修复后 | 相同 (445) | 相同 (1) | 相同 (1) | 是 | 4.76e-10 | 8.44e-12 | 5.77e-10 | 否 |
| tumvi-room1 | `calibrated` | 修复前 → 修复后 | 相同 (543) | 相同 (1) | 相同 (1) | 是 | 7.49e-16 | 1.96e-16 | 0 | 否 |
| tumvi-room1 | `calibrated-off` | 修复前 → 修复后 | 相同 (543) | 相同 (1) | 相同 (1) | 是 | 3.7e-16 | 5e-16 | 0 | 否 |
| tumvi-room1 | `legacy-fisheye` | 修复前 → 修复后 | 相同 (543) | 相同 (1) | 相同 (1) | 是 | 0.00624 | 0.00122 | 0 | 否 |
| tumvi-room1-wide | `calibrated` | 修复前 → 修复后 | 相同 (545) | 相同 (1) | 相同 (1) | 是 | 0.0022 | 0.00251 | 0 | 否 |
| tumvi-room1-wide | `calibrated-cpu` | 修复前 → 修复后 | 相同 (545) | 相同 (1) | 相同 (1) | 是 | 5.88e-15 | 8.88e-16 | 0 | 否 |
| tumvi-room1-wide | `calibrated-off` | 修复前 → 修复后 | 相同 (545) | 相同 (1) | 相同 (1) | 是 | 0.0022 | 0.00251 | 0 | 否 |
| tumvi-mixed | `calibrated` | 修复前 → 修复后 | 相同 (454) | 相同 (1) | 相同 (1) | 是 | 0.797 | 0.438 | 0 | 否 |
| tumvi-mixed | `calibrated-cpu` | 修复前 → 修复后 | 相同 (454) | 不同 (1/1) | 相同 (1) | 是 | 0.799 | 0.44 | 0 | 否 |
| tumvi-mixed | `calibrated-off` | 修复前 → 修复后 | 相同 (454) | 相同 (1) | 相同 (1) | 是 | 0.794 | 0.438 | 0 | 否 |

中间阶段比较二进制数据块，不比较 JSON 元数据。相机中心差直接比较未对齐的重建坐标，单位为单目重建的任意尺度；选择不同初始像对时，该差值也会反映坐标系差异。

混合相机修复前后选择了不同的初始策略。修复前的初始像对评估把鱼眼和混合相机的三维点记为 0；修复后读取到实际点数，混合相机的三次运行都从 `balanced` 改为 `wide_baseline`。

### 4.3 后处理

| 数据集 | 配置 | 版本 | 处理前 RMSE (mm) | 处理后 RMSE (mm) | 处理前中位数 (mm) | 处理后中位数 (mm) | 重新注册（标记/重注册） | 高精度优化（接受/尝试） | 回滚原因 |
|---|---|---|---|---|---|---|---|---|---|
| eth3d-office | `calibrated-cpu` | 修复前 | 5.986 | 6.438 | 3.866 | 2.621 | 接受（0/0） | 接受（3/3） | — |
| eth3d-office | `calibrated-cpu` | 修复后 | 5.986 | 6.438 | 3.866 | 2.621 | 接受（0/0） | 接受（3/3） | — |
| eth3d-office | `calibrated` | 修复前 | 5.948 | 6.505 | 4.107 | 3.083 | 接受（0/0） | 接受（3/3） | — |
| eth3d-office | `default-on` | 修复前 | 23.817 | 10.288 | 12.519 | 7.451 | 接受（0/0） | 接受（3/3） | — |
| eth3d-office | `calibrated` | 修复后 | 5.948 | 6.505 | 4.107 | 3.083 | 接受（0/0） | 接受（3/3） | — |
| eth3d-office | `calibrated-legacy-cuda` | 修复后 | 7.604 | 5.715 | 4.821 | 2.726 | 接受（0/0） | 接受（3/3） | — |
| euroc-v1-01 | `calibrated` | 修复前 | 33.662 | 33.662 | 25.449 | 25.449 | 接受（0/0） | 回滚（0/1） | more than 30% of observations lost |
| euroc-v1-01 | `default-on` | 修复前 | 30.662 | 30.662 | 24.775 | 24.775 | 接受（0/0） | 回滚（0/1） | more than 30% of observations lost |
| euroc-v1-01 | `calibrated` | 修复后 | 33.760 | 34.689 | 25.988 | 26.457 | 接受（0/0） | 接受（3/3） | — |
| euroc-v1-01 | `default-on` | 修复后 | 30.924 | 30.396 | 27.015 | 26.488 | 接受（1/1） | 接受（3/3） | — |
| tumvi-room1 | `calibrated` | 修复前 | 9.838 | 9.413 | 5.808 | 5.676 | 接受（1/1） | 部分接受（1/2） | held-out reprojection error increased |
| tumvi-room1 | `calibrated` | 修复后 | 9.838 | 9.413 | 5.808 | 5.676 | 接受（1/1） | 部分接受（1/2） | held-out reprojection error increased |
| tumvi-room1-wide | `calibrated-cpu` | 修复前 | 5.688 | 5.273 | 3.918 | 3.935 | 接受（1/1） | 部分接受（1/2） | held-out reprojection error increased |
| tumvi-room1-wide | `calibrated-cpu` | 修复后 | 5.688 | 5.273 | 3.918 | 3.935 | 接受（1/1） | 部分接受（1/2） | held-out reprojection error increased |
| tumvi-room1-wide | `calibrated` | 修复前 | 4.861 | 4.861 | 3.702 | 3.702 | 接受（0/0） | 回滚（0/1） | held-out reprojection error increased |
| tumvi-room1-wide | `calibrated` | 修复后 | 5.243 | 5.243 | 4.022 | 4.022 | 接受（0/0） | 回滚（0/1） | held-out reprojection error increased |
| tumvi-mixed | `calibrated-cpu` | 修复前 | 7.200 | 5.077 | 4.123 | 4.184 | 接受（0/0） | 接受（3/3） | — |
| tumvi-mixed | `calibrated-cpu` | 修复后 | 5.621 | 4.955 | 3.625 | 4.132 | 接受（0/0） | 接受（3/3） | — |
| tumvi-mixed | `calibrated` | 修复前 | 6.314 | 4.574 | 4.141 | 3.535 | 接受（0/0） | 接受（3/3） | — |
| tumvi-mixed | `calibrated` | 修复后 | 5.299 | 4.812 | 3.422 | 3.994 | 接受（0/0） | 接受（3/3） | — |

EuRoC 修复前的两次后处理都因观测损失超过 30% 而回滚，原因是 Brown 反投影错误地丢弃了有效观测。修复后，默认策略和已知内参策略的 EuRoC 后处理都接受了全部三轮，30% 的损失限制保持不变。已知内参运行的三维点由修复前的 5458 个增加到 6035 个，观测由 18364 个增加到 20989 个，重投影误差中位数由 0.505 像素降至 0.418 像素；位置均方根误差由 33.662 mm 变为 34.689 mm。

TUM-VI 110° 的 CUDA 运行仍因留出观测误差增大而回滚。TUM-VI 默认视场和 110° CPU 运行仍只接受第一轮。混合相机的三次修复后运行仍注册 31 张影像，其中鱼眼 19/20 张、针孔 12/20 张。混合相机默认 CUDA 运行的位置均方根误差由 4.574 mm 变为 4.812 mm。

### 4.4 内参与观测检查

| 数据集 | 配置 | 版本 | 固定内参不变 | 方向不一致观测 | 非有限重投影 | 超过 90° 的鱼眼观测 | 最大鱼眼入射角 (°) | 后处理耗时 (s) |
|---|---|---|---|---|---|---|---|---|
| eth3d-office | `calibrated-cpu` | 修复前 | 是 | 0 | 0 | 0 | — | 0.292 |
| eth3d-office | `calibrated-off` | 修复前 | 是 | 0 | 0 | 0 | — | — |
| eth3d-office | `calibrated-off` | 修复后 | 是 | 0 | 0 | 0 | — | — |
| eth3d-office | `calibrated-cpu` | 修复后 | 是 | 0 | 0 | 0 | — | 0.301 |
| eth3d-office | `default` | 修复前 | — | 0 | 0 | 0 | — | — |
| eth3d-office | `calibrated` | 修复前 | 是 | 0 | 0 | 0 | — | 0.276 |
| eth3d-office | `default-on` | 修复前 | — | 0 | 0 | 0 | — | 0.505 |
| eth3d-office | `calibrated` | 修复后 | 是 | 0 | 0 | 0 | — | 0.287 |
| eth3d-office | `default-unseeded` | 修复前 | — | 0 | 0 | 0 | — | — |
| eth3d-office | `calibrated-legacy-cuda` | 修复后 | 是 | 0 | 0 | 0 | — | 0.364 |
| euroc-v1-01 | `default` | 修复后 | — | 0 | 0 | 0 | — | — |
| euroc-v1-01 | `calibrated-off` | 修复前 | 是 | 0 | 0 | 0 | — | — |
| euroc-v1-01 | `calibrated-off` | 修复后 | 是 | 0 | 0 | 0 | — | — |
| euroc-v1-01 | `default` | 修复前 | — | 0 | 0 | 0 | — | — |
| euroc-v1-01 | `calibrated` | 修复前 | 是 | 0 | 0 | 0 | — | 0.288 |
| euroc-v1-01 | `default-on` | 修复前 | — | 0 | 0 | 0 | — | 0.198 |
| euroc-v1-01 | `calibrated` | 修复后 | 是 | 0 | 0 | 0 | — | 0.537 |
| euroc-v1-01 | `default-unseeded` | 修复后 | — | 0 | 0 | 0 | — | — |
| euroc-v1-01 | `default-unseeded` | 修复前 | — | 0 | 0 | 0 | — | — |
| euroc-v1-01 | `default-on` | 修复后 | — | 0 | 0 | 0 | — | 0.740 |
| euroc-v1-01 | `default-unseeded` | origin/main | — | 0 | 0 | 0 | — | — |
| tumvi-room1 | `legacy-fisheye` | 修复后 | — | 0 | 0 | 0 | 89.93 | — |
| tumvi-room1 | `calibrated-off` | 修复前 | 是 | 0 | 0 | 0 | 90.00 | — |
| tumvi-room1 | `calibrated-off` | 修复后 | 是 | 0 | 0 | 0 | 90.00 | — |
| tumvi-room1 | `calibrated` | 修复前 | 是 | 0 | 0 | 0 | 90.00 | 0.261 |
| tumvi-room1 | `calibrated` | 修复后 | 是 | 0 | 0 | 0 | 90.00 | 0.270 |
| tumvi-room1 | `legacy-fisheye` | 修复前 | — | 0 | 0 | 0 | 89.93 | — |
| tumvi-room1-wide | `calibrated-cpu` | 修复前 | 是 | 0 | 0 | 153 | 102.02 | 0.285 |
| tumvi-room1-wide | `calibrated-off` | 修复前 | 是 | 0 | 0 | 114 | 102.02 | — |
| tumvi-room1-wide | `calibrated-off` | 修复后 | 是 | 0 | 0 | 114 | 102.02 | — |
| tumvi-room1-wide | `calibrated-cpu` | 修复后 | 是 | 0 | 0 | 153 | 102.02 | 0.270 |
| tumvi-room1-wide | `calibrated` | 修复前 | 是 | 0 | 0 | 114 | 102.02 | 0.226 |
| tumvi-room1-wide | `calibrated` | 修复后 | 是 | 0 | 0 | 114 | 102.02 | 0.214 |
| tumvi-mixed | `calibrated-cpu` | 修复前 | 是 | 0 | 0 | 64 | 101.16 | 0.627 |
| tumvi-mixed | `calibrated-off` | 修复前 | 是 | 0 | 0 | 50 | 100.45 | — |
| tumvi-mixed | `calibrated-off` | 修复后 | 是 | 0 | 0 | 62 | 101.16 | — |
| tumvi-mixed | `calibrated-cpu` | 修复后 | 是 | 0 | 0 | 68 | 101.16 | 0.446 |
| tumvi-mixed | `calibrated` | 修复前 | 是 | 0 | 0 | 67 | 101.16 | 0.598 |
| tumvi-mixed | `calibrated` | 修复后 | 是 | 0 | 0 | 70 | 101.16 | 0.406 |

### 4.5 初始像对评估

下表每个候选单元格为“评估报告的三维点数 / COLMAP 实际三维点数”。其余配置的完整记录见 `data/seed-evaluation.json.gz`。

| 数据集 | 配置 | 版本 | 选中策略 | balanced | wide_baseline | support_first | conservative |
|---|---|---|---|---|---|---|---|
| eth3d-office | `default-unseeded` | origin/main | balanced | 0 / — | 0 / — | 0 / — | 0 / — |
| eth3d-office | `default-unseeded` | 修复前 | balanced | 722 / 722 | 722 / 722 | 722 / 722 | 722 / 722 |
| eth3d-office | `default-unseeded` | 修复后 | balanced | 0 / — | 0 / — | 0 / — | 0 / — |
| eth3d-office | `calibrated` | 修复前 | balanced | 841 / 841 | 841 / 841 | 718 / 718 | 841 / 841 |
| eth3d-office | `calibrated` | 修复后 | balanced | 841 / 841 | 841 / 841 | 718 / 718 | 841 / 841 |
| euroc-v1-01 | `default-unseeded` | origin/main | balanced | 311 / 311 | 311 / 311 | 311 / 311 | 311 / 311 |
| euroc-v1-01 | `default-unseeded` | 修复前 | balanced | 310 / 310 | 310 / 310 | 310 / 310 | 310 / 310 |
| euroc-v1-01 | `default-unseeded` | 修复后 | balanced | 311 / 311 | 311 / 311 | 311 / 311 | 311 / 311 |
| euroc-v1-01 | `calibrated` | 修复前 | support_first | 640 / 640 | 778 / 778 | 867 / 867 | 867 / 867 |
| euroc-v1-01 | `calibrated` | 修复后 | support_first | 640 / 640 | 778 / 778 | 867 / 867 | 867 / 867 |
| tumvi-room1 | `legacy-fisheye` | 修复前 | balanced | 0 / 433 | 0 / 426 | 0 / 433 | 0 / 433 |
| tumvi-room1 | `legacy-fisheye` | 修复后 | balanced | 433 / 433 | 426 / 426 | 433 / 433 | 433 / 433 |
| tumvi-room1 | `calibrated` | 修复前 | balanced | 0 / 465 | 0 / 463 | 0 / 465 | 0 / 465 |
| tumvi-room1 | `calibrated` | 修复后 | balanced | 465 / 465 | 463 / 463 | 465 / 465 | 465 / 465 |
| tumvi-room1-wide | `calibrated` | 修复前 | balanced | 0 / 482 | 0 / 473 | 0 / 482 | 0 / 482 |
| tumvi-room1-wide | `calibrated` | 修复后 | balanced | 482 / 482 | 473 / 473 | 482 / 482 | 482 / 482 |
| tumvi-mixed | `calibrated` | 修复前 | balanced | 0 / 475 | 0 / 486 | 0 / 475 | 0 / 475 |
| tumvi-mixed | `calibrated` | 修复后 | wide_baseline | 475 / 475 | 486 / 486 | 475 / 475 | 475 / 475 |

## 5. 独立阶段实验

### 5.1 几何验证、建轨和焦距估计

各版本使用 `origin/main` 完整运行产生的同一组特征和匹配。`pinhole` 将畸变设为零，`distorted` 使用 EuRoC 的实际畸变。`fixed-optional` 额外传入 `--undistorted-fundamental`。所有独立几何验证、建轨和焦距估计均成功退出。

| 实验 | 版本 | 几何文件 | 基础矩阵内点 | 本质矩阵内点 | 稳定两视重建 | 去畸变基础矩阵 | 轨迹 | 观测 | 估计焦距 (px) | 几何与 main 比较 | 轨迹与 main 比较 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| eth3d-office-pinhole-cpu | origin/main | 108 | 8347 | 8275 | 46 | 0 | 3491 | 9422 | 875.095 | — | — |
| eth3d-office-pinhole-cpu | 修复前 | 108 | 8347 | 8275 | 47 | 0 | 3396 | 9214 | 875.095 | 47 个文件不同 | 不同 |
| eth3d-office-pinhole-cpu | 修复后 | 108 | 8347 | 8275 | 46 | 0 | 3491 | 9422 | 875.095 | 相同 | 相同 |
| eth3d-office-pinhole-gpu | origin/main | 79 | 5587 | 3347 | 24 | 0 | 2782 | 7301 | 823.954 | — | — |
| eth3d-office-pinhole-gpu | 修复前 | 79 | 5587 | 3347 | 21 | 0 | 1977 | 4965 | 823.954 | 26 个文件不同 | 不同 |
| eth3d-office-pinhole-gpu | 修复后 | 79 | 5587 | 3347 | 24 | 0 | 2782 | 7301 | 823.954 | 相同 | 相同 |
| euroc-v1-01-pinhole-cpu | origin/main | 369 | 29691 | 27219 | 109 | 0 | 5723 | 20531 | 562.791 | — | — |
| euroc-v1-01-pinhole-cpu | 修复前 | 369 | 29691 | 27219 | 90 | 0 | 5458 | 19380 | 562.791 | 118 个文件不同 | 不同 |
| euroc-v1-01-pinhole-cpu | 修复后 | 369 | 29691 | 27219 | 109 | 0 | 5723 | 20531 | 562.791 | 相同 | 相同 |
| euroc-v1-01-pinhole-gpu | origin/main | 340 | 24331 | 17693 | 89 | 0 | 5117 | 18259 | 596.237 | — | — |
| euroc-v1-01-pinhole-gpu | 修复前 | 340 | 24318 | 17707 | 97 | 0 | 4617 | 15606 | 591.169 | 131 个文件不同 | 不同 |
| euroc-v1-01-pinhole-gpu | 修复后 | 340 | 24309 | 17701 | 89 | 0 | 5109 | 18241 | 594.110 | 7 个文件不同 | 不同 |
| euroc-v1-01-distorted-cpu | origin/main | 369 | 29691 | 27219 | 109 | 0 | 5723 | 20531 | 562.791 | — | — |
| euroc-v1-01-distorted-cpu | 修复前 | 371 | 31304 | 13452 | 68 | 371 | 4033 | 13388 | 706.948 | 372 个文件不同 | 不同 |
| euroc-v1-01-distorted-cpu | 修复后 | 369 | 29691 | 27219 | 109 | 0 | 5723 | 20531 | 562.791 | 相同 | 相同 |
| euroc-v1-01-distorted-cpu | 修复后，可选去畸变 | 372 | 31323 | 31053 | 126 | 372 | 5836 | 21049 | 562.791 | — | — |
| euroc-v1-01-distorted-gpu | origin/main | 340 | 24326 | 17693 | 89 | 0 | 5115 | 18253 | 588.426 | — | — |
| euroc-v1-01-distorted-gpu | 修复前 | 371 | 31304 | 13452 | 68 | 371 | 4033 | 13388 | 706.948 | 371 个文件不同 | 不同 |
| euroc-v1-01-distorted-gpu | 修复后 | 340 | 24304 | 17695 | 89 | 0 | 5109 | 18244 | 593.109 | 7 个文件不同 | 不同 |

三组 CPU 实验和 ETH3D GPU 实验中，修复后与 `origin/main` 的几何数据、轨迹数据和估计焦距完全相同。这些实验的视图图只增加了 `F_calibrated`、`F_radial` 和 `geometry_type` 三个元数据字段，原有字段的值相同。

EuRoC 的两组 GPU 实验中，修复后与 `origin/main` 各有 7 个几何文件不同。`origin/main` 自身在无畸变和带畸变输入下的 GPU 结果也略有差异（基础矩阵内点分别为 24331 和 24326），说明该 GPU 路径存在运行间波动；这两组实验没有进一步重复运行。完整流程中，EuRoC 默认运行与 `origin/main` 的几何数据相同。

EuRoC 带畸变 CPU 实验中，修复前估计的焦距为 706.949 像素。修复后启用可选的去畸变基础矩阵，估计焦距为 562.791 像素，与 `origin/main` 相同。

### 5.2 二进制去畸变导出

各版本导出同一份此前保存的重建结果。TUM-VI 使用可选的 `--full-frame-pinhole`。

| 数据集 | 版本 | 退出码 | 三维点 | 保存误差均值 (px) | 中位数 (px) | P95 (px) | 最大值 (px) | 与导出数据重算的最大差 (px) |
|---|---|---|---|---|---|---|---|---|
| eth3d-office | origin/main | 0 | 3561 | 0.607 | 0.379 | 1.998 | 3.888 | 3.09e-05 |
| eth3d-office | 修复前 | 0 | 3561 | 0.607 | 0.379 | 1.998 | 3.888 | 3.09e-05 |
| eth3d-office | 修复后 | 0 | 3561 | 0.607 | 0.379 | 1.998 | 3.888 | 3.09e-05 |
| euroc-v1-01 | origin/main | 0 | 5456 | 0.934 | 0.701 | 2.485 | 6.260 | 9.02e-05 |
| euroc-v1-01 | 修复前 | 0 | 5456 | 31.688 | 25.799 | 79.979 | 161.048 | 158 |
| euroc-v1-01 | 修复后 | 0 | 5456 | 0.934 | 0.701 | 2.485 | 6.260 | 9.02e-05 |
| tumvi-room1 | origin/main | 1 | — | — | — | — | — | — |
| tumvi-room1 | 修复前 | 0 | 2709 | 1087.968 | 104.738 | 1020.425 | 2.06e+06 | 3.95e+08 |
| tumvi-room1 | 修复后 | 0 | 2709 | 1.33e+05 | 1.512 | 25.415 | 3.58e+08 | 3.7e+07 |

重算时使用导出的针孔相机和观测，只统计位于相机前方的点。EuRoC 保存误差的均值由 31.688 像素恢复为 0.934 像素，与 `origin/main` 相同。TUM-VI 的中位数由 104.738 像素降至 1.512 像素。`origin/main` 不支持该鱼眼导出选项。

TUM-VI 全幅导出仍包含大量位于输出影像之外的观测（12936 个观测中有 4886 个），部分点非常接近相机平面，因此仍有极大的误差。这类点的误差对导出数据的舍入也很敏感。默认鱼眼导出使用影像切分；全幅鱼眼导出的限制见评审中的 N30。

### 5.3 检索匹配

使用 `--match-impl cascade -k 0` 运行检索匹配工具。

| 数据集 | 版本 | 退出码 | 几何后端 | 验证影像对 | 最终影像对 | 有本质矩阵的影像对 | 有基础矩阵的影像对 |
|---|---|---|---|---|---|---|---|
| eth3d-office | 修复前 | 0 | cuda | 292 | 292 | 284 | 292 |
| eth3d-office | 修复后 | 0 | cuda | 292 | 292 | 284 | 292 |
| tumvi-room1 | 修复前 | 0 | cuda | 549 | 549 | 549 | 549 |
| tumvi-room1 | 修复后 | 0 | poselib | 549 | 549 | 549 | 0 |
| tumvi-mixed | 修复前 | 0 | cuda | 453 | 453 | 453 | 453 |
| tumvi-mixed | 修复后 | 0 | gpu | 453 | 453 | 453 | 77 |

修复后，鱼眼项目改用支持鱼眼模型的 PoseLib 几何验证，混合相机项目改用支持相机模型的 GPU 几何验证。ETH3D 针孔项目继续使用 CUDA 几何验证。修复前后保存的影像对数量相同，区别在于验证时使用的相机模型。

### 5.4 光束法平差中的无效观测

旧式鱼眼输入的 TUM-VI 运行中，修复前的标准错误日志记录了 28 次无效解，并累计删除 119 个无效观测。修复后同样记录了 28 次无效解，每次都移除无效观测后重试，最终删除 116 个无效观测。该运行的三维点由 2367 个增加到 2371 个。其他完整运行未记录这类无效解。

## 6. 构建、测试与 GUI 验证

```bash
cmake --build build -j12
ctest --test-dir build --output-on-failure -j4 --timeout 180
npm --prefix sfm-gui run check
npm --prefix sfm-viewer run check
```

完整构建成功，40 项 CTest 全部通过，GUI 和查看器的脚本检查通过。之后仅调整了两处代码的换行，重新构建成功后运行了修复后的实验。当前构建未包含可选的 `third_party/cuda-ba`，因此 CUDA 光束法平差只通过因子图单元测试、流水线写回测试和单独编译 `cuda_ba_backend.cpp`、`bundle_adjustment_analytic.cpp` 验证，没有实际运行该 CUDA 后端。

在最终构建上，通过 Chrome DevTools 操作 Electron GUI：创建项目并添加三张 ETH3D 影像，分别保存手动 Brown 相机和手动鱼眼相机（焦距 1234 像素，`k1=-0.12`，`k2=0.03`），再切换到自动估计。两种情况下，项目都恢复为 EXIF 估计的无畸变 Brown 相机，焦距为 1555.257 像素；导出的任务相机也一致。重新打开项目后，界面仍显示自动模式。

![手动鱼眼相机](figures/fisheye-manual.png)

![切换到自动估计](figures/fisheye-auto.png)

## 7. 遗留限制

- 恢复 `origin/main` 的默认视图图规则后，ETH3D office 在默认策略下无法初始化。该数据可使用已知内参策略完成重建。
- 混合相机仍有 9 张影像未注册，TUM-VI 的部分高精度优化仍因留出误差增大而回滚。
- 可选的全幅鱼眼导出仍会保留输出影像之外的观测。
- 评审中的非阻塞建议 N1–N33 保留，供后续处理。

## 8. 数据与复现

| 文件 | 内容 |
|---|---|
| [review.md](review.md) | 修复前的完整独立评审 |
| [rereview.md](rereview.md) | 修复后的完整独立复审及非阻塞遗留问题 |
| [data/summary.csv](data/summary.csv)、[data/summary.json.gz](data/summary.json.gz) | 46 次完整运行的汇总、逐影像误差和后处理记录 |
| [data/comparisons.json.gz](data/comparisons.json.gz) | 版本间中间数据和最终重建对比 |
| [data/seed-evaluation.json.gz](data/seed-evaluation.json.gz) | 初始像对评估的全部候选 |
| [data/standalone-geometry.json.gz](data/standalone-geometry.json.gz) | 独立几何验证、建轨和焦距估计 |
| [data/standalone-export.json.gz](data/standalone-export.json.gz)、[data/export-detail.json.gz](data/export-detail.json.gz) | 去畸变导出误差及视图图字段对比 |
| [data/standalone-retrieval.json.gz](data/standalone-retrieval.json.gz) | 检索匹配命令和结果 |
| [data/diagnostics.json.gz](data/diagnostics.json.gz) | ETH3D 初始化诊断和光束法平差日志统计 |
| [data/features.json](data/features.json) | 共用特征的来源和 SHA-256 |
| [data/environment.json](data/environment.json) | 版本、机器环境、程序和源代码校验值 |
| [data/results.tar.gz](data/results.tar.gz) | 数据集记录、运行命令、位姿、COLMAP 结果、后处理报告、日志和 GUI 记录 |
| [scripts/](scripts/) | 运行、评估、归档和 GUI 验证脚本 |

完整输出位于 `/home/recon/Git/04jones/insightat-branches/feature-fisheye/review-fixes-20261228/`。归档不包含原始影像和特征文件。`diagnostics.json.gz` 中 `diagnostic-before-on-main` 保存的是一次因输出目录缺失而写入失败的诊断运行，不用于判断重建结果。

复现时，将脚本放到上述实验目录，并准备三个版本的构建目录以及此前实验目录 `pipeline-strategy-20261227/`。依次运行：

```bash
python3 experiments.py main
python3 experiments.py before
python3 experiments.py fixed
python3 compare.py
python3 standalone.py
python3 diagnostics.py
python3 export_detail.py
python3 tables.py
```

`experiments.py` 会跳过已有 `run.json` 的运行。GUI 验证脚本 `gui-test.js` 需要放在实验目录的 `cli-gui/` 下，并在该目录准备 Electron 和 `electron-wrapper.js`。

[开发日记](../../journal/2026-12-28-calibrated-sfm-review-fixes.md) · [设计文档](../../design/pipeline-strategies.md) · [返回文档索引](../../README.md)
