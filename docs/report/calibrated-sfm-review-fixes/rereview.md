本文保存对 `d8f07f2` 的独立复审全文。修复记录和实验见 [修复报告](README.md)。

# InsightAT 已知内参重建分支复审

## 结论

**B1–B20 均已解决。本次未发现修复引入新的阻塞问题，可以进入合并评审。** 默认针孔流程已恢复 `origin/main` 的焦距先验、建轨、视图图、PnP、几何验证和光束法平差验收方式。发现的几项遗留问题只影响旧工作目录升级或续跑状态提示，列为非阻塞建议。

- 复审范围：`cursor/calibrated-sfm-integration-b235`，`a9a856f6807f5ff06e8d7c723320772b421e428e..d8f07f212d7a3df3358d9e521b5a7448202c109d`。
- 对比基准：`origin/main`，`5b8c9ddf05491afb9a3918cd1cc933550708dbdb`。
- 原评审：[calibrated-sfm-review.md](review.md)，本次保留原文件。
- 实现方记录：`docs/report/calibrated-sfm-review-fixes/README.md`。
- 工作目录：`/home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT-calibrated-sfm-integration`。下文代码行号对应 `d8f07f2`。
- 本次为只读复审，运行输出写入临时目录；仓库未修改，也未推送。

## 逐项复审

| 编号 | 原问题 | 结论 | 复审依据 |
|---|---|---|---|
| B1 | Brown 反投影丢弃大量有效观测 | 已解决 | `src/algorithm/modules/camera/camera_utils.cpp:562-589` 检查固定点迭代的最终残差，仍不满足时使用阻尼牛顿法。已知内参针孔几何验证也使用该函数。实现方实验中，EuRoC 已知内参和默认策略的高精度优化均接受了全部三轮，30% 观测损失限制仍保留。 |
| B2 | 默认焦距先验被削弱 | 已解决 | `src/algorithm/modules/sfm/bundle_adjustment_analytic.cpp:743-770` 默认恢复为 `sqrt(w) · (fx − fx₀)`。旧快照缺少模式字段时也使用像素单位；相对先验需要显式启用，快照记录模式和版本，CUDA 按等价权重换算。 |
| B3 | CUDA 光束法平差可能改变固定内参并丢失标定信息 | 已解决（代码检查） | `src/algorithm/modules/sfm/ba_snapshot.cpp:1318-1326` 和 `src/algorithm/modules/sfm/cuda_ba_backend.cpp:77-89` 对用户提供或导入的相机应用固定规则。`ba_snapshot.cpp:1552-1605` 从原相机复制结果并保留标定来源、优化许可和视场信息；`incremental_sfm_pipeline.cpp:3672-3684` 写回时保留固定相机。当前构建未包含可选的 CUDA 光束法平差。 |
| B4 | 默认针孔建轨优先使用本质矩阵 | 已解决 | `src/algorithm/modules/sfm/calibrated_fisheye_geometry.cpp:251-275` 对默认 Brown 影像对优先使用 F，缺少 F 时使用 E。`src/cli/isat_tracks.cpp:870-946` 仍让鱼眼、混合相机和显式已知内参策略使用 E。 |
| B5 | 默认视图图评分和筛选变化 | 已解决 | `src/algorithm/modules/sfm/view_graph.cpp:23-235` 默认按 F 评分，恢复 F 有效、非退化、两视重建成功、稳定及视差至少 2° 的条件。鱼眼、全景、混合相机和已知内参项目继续使用 E 规则。 |
| B6 | 默认 PoseLib PnP 更换求解路径 | 已解决 | `src/algorithm/modules/sfm/resection.cpp:1083-1123` 默认 Brown 相机先去畸变，再进行针孔 PnP。`src/algorithm/modules/sfm/incremental_sfm_pipeline.cpp:2222-2239` 将默认初始相对位姿恢复为针孔计算。鱼眼、全景、混合相机和已知内参策略使用按相机模型求解的路径。 |
| B7 | 按相机模型求解的 PnP 误差偏小 | 已解决 | `src/algorithm/modules/sfm/resection.cpp:344-458` 按点数计算均方根误差。细化时无法投影的点会产生较大的惩罚；最终剔除这些点，剩余内点不足时拒绝位姿。球面 PnP 和 PoseLib PnP 都调用了该处理。 |
| B8 | PoseLib 转换丢失 Brown k3 | 已解决 | 原先遗漏 k3 的位置统一调用 `src/algorithm/modules/sfm/poselib_camera.h:11-32`。k3 非零时使用 `FULL_OPENCV`，参数为 `{fx, fy, cx, cy, k1, k2, p2, p1, k3, 0, 0, 0}`，保持了内部 p1、p2 与 OpenCV 之间的交换关系。 |
| B9 | 输入影像变化后继续使用旧影像 | 已解决 | `src/cli/isat_sfm.cpp:2106-2125` 在应用旧项目相机之前检查输入变化，包括只完成 `create` 的任务。实际数据测试中，增加影像后运行 `extract` 或 `--rebuild --steps extract` 均被拒绝；重新运行 `create` 后项目包含新增影像。 |
| B10 | 已有任务的相机变化未使先前阶段失效 | 已解决 | `src/cli/pipeline_strategy.cpp:1007-1043` 保存实际相机参数、影像到相机的映射和内参优化设置的指纹。模拟子进程的测试中，修改已有任务的 `fx` 后运行 `incremental_sfm` 被拒绝，从 `extract` 重新运行成功。GUI 在删除旧结果前先用 `--dry-run` 检查，并从兼容的阶段重新运行。 |
| B11 | 焦距估计误用归一化基础矩阵 | 已解决 | `src/cli/isat_geo.cpp:2214-2226` 为可选的去畸变路径另外保存像素坐标中的 `F_pixel_matrix`。`src/cli/isat_focal_from_geo.cpp:314-420` 对单独文件和打包文件读取该矩阵，旧文件只有归一化矩阵时跳过。本次复跑中，启用该选项后估计焦距为 562.791 像素，与 `origin/main` 相同。 |
| B12 | 二进制去畸变导出的重投影误差错误 | 已解决 | `src/cli/isat_undistort.cpp:639-660` 使用导出后的针孔相机计算误差，全景相机继续使用球面投影。本次重新导出 EuRoC，保存的平均误差为 0.93377 像素，根据导出数据重算为 0.93377 像素；修复前为 31.69 像素。 |
| B13 | 重跑上游阶段后旧重建仍显示已完成 | 已解决 | `src/cli/isat_sfm.cpp:201-307` 将当前阶段和已有下游阶段持久标记为过期，成功完成后清除当前阶段。结果清单、`isat inspect-work`、`isat inspect-result` 和 GUI 都会读取该状态。实际数据和模拟测试中，重跑 `extract` 后结果为 `partial`，跳过过期阶段被拒绝，失败的阶段保持过期。后处理设置变化也会使旧结果失效或要求重新执行相应阶段。 |
| B14 | 保存的允许优化设置覆盖新相机文件 | 已解决 | `src/cli/isat_sfm.cpp:2047-2059` 让新提供的相机文件决定内参模式，只有同一次运行中同级或更高优先级的设置可以覆盖它。原始相机文件与应用覆盖后的相机分别保存。实际测试中，先前使用 `--allow-refinement` 后提供省略 `intrinsics_mode` 的新相机文件，相机变为固定；不提供新文件而续跑时保留原有覆盖设置。 |
| B15 | GUI 无法从手动相机切换到自动估计 | 已解决（代码和测试） | `sfm-gui/src/pipeline.js:1525-1532` 切换到自动估计时传入 `--reset-cameras`。`src/cli/isat_camera_estimator.cpp:460-518` 清除旧相机模型和畸变，按实际写入情况报告 `written_to_project`；估计失败时不保存项目。相关回归测试通过，本次未重新操作 GUI。 |
| B16 | 鱼眼和混合相机的初始像对评估未统计三维点 | 已解决 | `src/cli/isat_seed_eval.cpp:290-305`、`379-394` 对鱼眼、混合相机和已知内参项目优先读取 COLMAP，缺少时读取 Bundler。默认针孔项目仍优先读取 Bundler。实现方保存的结果中，鱼眼和混合相机的评估点数与 COLMAP 实际点数一致。 |
| B17 | 单个无效观测使整次光束法平差失败 | 已解决 | `src/algorithm/modules/sfm/bundle_adjustment_analytic.cpp:1434-1482` 默认针孔恢复 `origin/main` 的验收和误差计算。`1660-1722` 对按相机模型的优化移除无法投影的观测，最多重试三次。`src/algorithm/modules/sfm/incremental_sfm_pipeline.cpp:5720-5757` 只删除在最终保留状态中仍无法投影的观测。 |
| B18 | 默认带畸变 Brown 相机改变几何验证 | 已解决 | `src/cli/isat_geo.cpp:1567-1578`、`2200-2235` 默认恢复像素坐标中的基础矩阵估计和 GPU 本质矩阵估计。去畸变后的基础矩阵改为通过 `--undistorted-fundamental` 启用，失败时回退到像素坐标中的基础矩阵。 |
| B19 | 默认本质矩阵筛选和两视重建变化 | 已解决 | `src/cli/isat_geo.cpp:520-555` 默认恢复归一化坐标中的 Sampson 距离筛选；`2347-2390` 默认由 F 推导 E 进行两视重建。鱼眼、混合相机和显式标定路径继续使用按相机模型计算的 E。 |
| B20 | 检索匹配对鱼眼和全景使用旧版 CUDA 验证 | 已解决 | `src/cli/isat_retrieval_match.cpp:390-480` 将鱼眼和全景检索匹配转到支持相机模型的 `isat_geo`；混合 Brown 与鱼眼项目在可用时使用其 GPU 后端。默认针孔项目继续使用 `isat_geo_cuda`。 |

续跑和阶段过期检查适用于保存了 `pipeline_config.json` 的任务。未使用新选项的原有默认流程保持原有续跑行为。

## 默认流程与 origin/main 的对比

本次使用 EuRoC V1_01 的同一组特征和匹配，独立运行 `origin/main` 与修复后的 `isat_geo`、`isat_tracks` 和 `isat_focal_from_geo`。

| 实验 | 结果 |
|---|---|
| 带畸变 Brown，CPU | 两者均为 369 个几何文件、5723 条轨迹，估计焦距均为 562.791 像素。几何二进制数据和轨迹二进制数据完全相同。 |
| 带畸变 Brown，GPU，两个版本各运行两次 | 跨版本有 3–7 个几何文件不同；`origin/main` 自身两次运行有 3 个不同，修复版本自身两次运行有 5 个不同。 |
| 无畸变针孔，GPU，两个版本各运行两次 | 跨版本有 2–5 个几何文件不同；`origin/main` 自身两次运行有 6 个不同，修复版本自身两次运行有 5 个不同。 |

GPU 差异在同一版本重复运行时也会出现，大小与跨版本差异相当，因此这些差异符合 GPU 运行间波动。

另外核对了实现方保存的完整默认运行数据。ETH3D 和 EuRoC 上，修复后与 `origin/main` 的匹配、几何验证和初始轨迹二进制数据相同。EuRoC 两者都注册 40 张影像，位姿数据最大绝对差为 `4.76e-10`，内参最大绝对差为 `5.77e-10`。ETH3D 两者都找不到初始像对：修复前的分支放宽了视图图条件，接受了一个两视重建失败且不稳定的影像对，因此能够完成重建。恢复原有规则后，该数据需要使用已知内参策略完成重建。

本次修复对 GUI 的修改只涉及 `sfm-gui/src/pipeline.js` 中的续跑状态、继续运行前的检查和切换到自动相机估计。GUI 继续运行前的额外检查仅用于保存了 `pipeline_config.json` 的任务。

已知内参策略仍使用分层轨迹和直接匹配，鱼眼及混合相机继续使用本质矩阵。核对了实现方保存的 14 次修复后已知内参运行，所有相机的焦距、主点和畸变参数均与输入一致，切向畸变的转换方向正确。

## 非阻塞的遗留问题

1. **升级前保存的工作目录缺少相机指纹。** `a9a856f` 保存的配置没有 `project_cameras_sha256`。模拟测试中，删除该指纹并修改已有任务的相机后，首次续跑仍然成功，并把修改后的相机记录为新指纹。建议升级后重建已有的未完成任务，或在读取旧配置时要求重新运行。
2. **恢复重建后可能残留可选阶段的过期提示。** 重跑 `extract` 后，再运行 `match,tracks,incremental_sfm`，重建结果为 `completed`，但 `seed_eval` 仍列为过期，结果中保留警告。`seed_eval` 只在同一次运行中使用，不影响新重建。若未重新导出，`undistort` 也会保留过期提示。
3. **修改相机后使用 `--rebuild` 只运行下游阶段，会先删除上游数据。** 实际数据测试中，修改相机并运行 `--rebuild --steps incremental_sfm`，流程删除了特征、匹配和轨迹，随后因缺少轨迹而失败。该行为在修复前已存在，且不会生成错误的完成结果；可以在删除前检查所选阶段是否完整。

原评审中的 N1–N33 本次未单独修复。混合相机仍只注册 31/40 张影像。可选的全幅鱼眼导出仍会写出无法投影的观测：本次对 TUM-VI 110° 使用 `--full-frame-pinhole`，11123 个观测中有 114 个坐标无效，部分三维点误差为 NaN，对应原评审 N30。鱼眼默认导出使用单独的影像切分工具。

## 验证范围

- 本次运行 `ctest --test-dir build --output-on-failure`，40 项测试全部通过。
- 独立运行了上述 CPU/GPU 几何对比、EuRoC 和 TUM-VI 二进制导出，以及续跑、输入变化和相机配置测试。部分续跑测试使用仓库中的模拟子进程。
- 完整重建结果来自实现方保存的实验数据，本次重新比较了其中的中间数据和相机参数，没有重新执行全部完整重建。
- 可选的 CUDA 光束法平差未实际运行；本次未重新操作 Electron GUI。
