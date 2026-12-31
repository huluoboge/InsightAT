# 开发日记

这里保存写代码过程中的严谨记录：当时要解决什么、做了哪些决定、如何验证、留下哪些限制。

规则：

1. 一篇日记对应一次明确的工作，文件名用 `YYYY-MM-DD-topic.md`。
2. 日记写完后作为历史记录保留。
3. 后来实现变了，去改 [`docs/design/`](../design/README.md)，并新开一篇日记说明变更。
4. 面向用户的版本变化写在根目录 [`CHANGELOG.md`](../../CHANGELOG.md)。
5. 2026-09-28 及以前的开发记录和设计稿保存在本目录。这些记录可能与当前代码不一致。

鱼眼实验的完整分析报告和结论同时记录到仓库 `docs/`。已补录的完整报告见 [room2 鱼眼重建分析报告](../report/fisheye-room2/README.md)。 2026-12-27 的全部鱼眼实验和原始数据见 [2026-12-27 鱼眼重建技术报告](../report/fisheye-2026-12-27/README.md)。

## 近期记录

| 日期 | 日记 |
|------|------|
| 2027-01-01 | [视觉惯性泛化验证、尺度退化与 BA 内时差](2027-01-01-imu-generalization.md) |
| 2027-01-01 | [视觉惯性紧耦合、偏置与时间差，TUM-VI 和 EuRoC 全长评测](2027-01-01-imu-tight.md) |
| 2026-12-31 | [视频与 Rig 的 IMU 融合、TUM-VI 精度与计时](2026-12-31-imu.md) |
| 2026-12-31 | [Rig 长序列漂移与弱重叠轨迹对齐](2026-12-31-rig-long.md) |
| 2026-12-31 | [Rig P4 缺图与双参考轨迹验证](2026-12-31-rig-p4-accuracy.md) |
| 2026-12-31 | [Rig P4 多设备与无序照片混合验证](2026-12-31-rig-p4.md) |
| 2026-12-31 | [Rig P1 双目求解与全序列评测](2026-12-31-rig-p1.md) |
| 2026-12-31 | [全景静图公开实验记录](2026-12-31-panorama-public-experiments.md) |
| 2026-12-31 | [SfM 版本评测文档归档](2026-12-31-sfm-evaluation-docs.md)：总表、逐批注册/耗时数字和后续追加口径 |
| 2026-12-30 | [Rig P0 项目导入与性能验证](2026-12-30-rig-p0.md) |
| 2026-12-30 | [鱼眼读出时间估计与补偿](2026-12-30-video-fisheye-readout.md) |
| 2026-12-30 | [视频逐行曝光补偿](2026-12-30-video-readout.md) |
| 2026-12-31 | [Rig 双槽位尺度恢复](2026-12-31-rig-alignment.md) |
| 2026-12-30 | [视频精度实验交接](2026-12-30-video-accuracy-handoff.md) |
| 2026-12-30 | [统一地图补配复测与精度试验](2026-12-30-video-accuracy.md) |
| 2026-12-31 | [Rig 曝光偏移与读出时间](2026-12-31-rig-timing.md) |
| 2026-12-30 | [统一观测与全局 BA](2026-12-30-video-global.md) |
| 2026-12-30 | [视频质量诊断与错误闭环回退](2026-12-30-video-quality.md) |
| 2026-12-30 | [重叠子图、断点与全局轨迹](2026-12-30-video-submaps.md) |
| 2026-12-30 | [视频流扩展验证](2026-12-30-video-validation.md) |
| 2026-12-30 | [真实视频流选帧、建图和逐帧定位](2026-12-30-video-flow.md) |
| 2026-12-29 | [已标定视频输入和时序配对实验](2026-12-29-video-sequence.md) |
| 2026-11-30 | [cuda-ba 3000+ 场景运行监控](2026-11-30-cuda-ba-3000plus-monitor.md) |
| 2026-12-22 | [构建入口与发布路径收敛](2026-12-22-build-entrypoints.md) |
| 2026-12-22 | [文档分层与现行设计重建](2026-12-22-docs-architecture.md) |
| 2026-12-23 | [从归档整理历史开发日志](2026-12-23-journal-from-archive.md) |
| 2026-12-23 | [剩余设计稿分类整理](2026-12-23-design-classification.md) |
| 2026-12-23 | [归档剩余材料整理](2026-12-23-archive-guides.md) |
| 2026-12-23 | [删除剩余归档材料](2026-12-23-archive-removed.md) |
| 2026-12-24 | [鱼眼完整支持的架构裁定](2026-12-24-fisheye-architecture-plan.md) |
| 2026-12-24 | [鱼眼计划拆成可执行任务](2026-12-24-fisheye-task-plans.md) |
| 2026-12-24 | [鱼眼本轮改为只接受用户初值](2026-12-24-fisheye-user-intrinsics-first.md) |
| 2026-12-24 | [鱼眼投影内核扩到可逆 θ_max](2026-12-24-fisheye-t02-projection-domain.md) |
| 2026-12-24 | [鱼眼 create 强制用户初值](2026-12-24-fisheye-t01-cli-contract.md) |
| 2026-12-24 | [鱼眼成像圆外特征屏蔽](2026-12-24-fisheye-t03-image-circle-mask.md) |
| 2026-12-24 | [鱼眼原生 COLMAP 与 Bundler 导出](2026-12-24-fisheye-t06-native-export.md) |
| 2026-12-24 | [鱼眼项目 JSON、轨迹 IDC 与 Viewer 往返](2026-12-24-fisheye-t07-data-roundtrip.md) |
| 2026-12-24 | [鱼眼 BA 可观测性释放与快照回放](2026-12-24-fisheye-t04-ba-observability-snapshot.md) |
| 2026-12-24 | [鱼眼三角化、PnP 与外点剔除的超半球深度](2026-12-24-fisheye-t05-triangulation-pnp-depth.md) |
| 2026-12-24 | [用户初值上的鱼眼几何、two-view 与 tracks](2026-12-24-fisheye-t09-calibrated-geometry.md) |
| 2026-12-24 | [默认流水线重接全鱼眼项目](2026-12-24-fisheye-t10-default-pipeline.md) |
| 2026-12-24 | [Brown 与鱼眼混合项目按边分流](2026-12-24-fisheye-t11-mixed-brown-fisheye.md) |
| 2026-12-24 | [超广角与鱼眼的切针孔下游出口](2026-12-24-fisheye-t12-pinhole-tiles.md) |
| 2026-12-24 | [用户初值鱼眼本轮验收](2026-12-24-fisheye-t13-acceptance.md) |
| 2026-12-25 | [鱼眼 Track 关联交接说明](2026-12-25-fisheye-track-association-handover.md) |
| 2026-12-25 | [Agent 原生适配交接](2026-12-25-agent-native-handoff.md) |
| 2026-12-26 | [room1 直接匹配 baseline](2026-12-26-room1-direct-match-baseline.md) |
| 2026-12-26 | [room1 直接匹配策略评估](2026-12-26-room1-direct-match-eval.md) |
| 2026-12-26 | [room2 直接匹配复测](2026-12-26-room2-direct-match-retest.md) |
| 2026-12-26 | [最终 BA 重投影误差更正](2026-12-26-final-ba-rmse-correction.md) |
| 2026-12-27 | [鱼眼预建轨迹与按需三角化对比](2026-12-27-fisheye-dual-track-modes.md) |
| 2026-12-27 | [room2 预建轨迹 BA 采样对照实验](2026-12-27-room2-sub-ba-ablation.md) |
| 2026-12-27 | [room2 大误差原因、几何验证阈值与重新注册实验](2026-12-27-room2-error-cause-experiments.md) |
| 2026-12-27 | [room2 第 5 张注册影像的全局 BA 重放与单因素对照](2026-12-27-room2-global-ba-replay.md) |
| 2026-12-27 | [鱼眼低置信度影像判断条件离线分析](2026-12-27-fisheye-low-confidence-criteria.md) |
| 2026-12-27 | [鱼眼最终重新注册与高精度优化实现](2026-12-27-fisheye-final-refinement.md) |
| 2026-12-27 | [TUM-VI room4 和 room6 鱼眼对比测试](2026-12-27-fisheye-room4-room6-tests.md) |
| 2026-12-27 | [归档鱼眼实验第一手资料](2026-12-27-fisheye-technical-report-archive.md) |
| 2026-12-27 | [针孔相机使用鱼眼重建策略的耗时和精度对比](2026-12-27-pinhole-refinement-evaluation.md) |
| 2026-12-27 | [已知内参针孔相机的标定几何验证](2026-12-27-pinhole-calibrated-geometry.md) |
| 2026-12-27 | [CUDA 基于三维视线的本质矩阵估计](2026-12-27-cuda-bearing-ransac.md) |
| 2026-12-27 | [统一已知内参重建流程](2026-12-27-calibrated-sfm-pipeline.md) |
| 2026-12-28 | [已知内参重建流程评审修复](2026-12-28-calibrated-sfm-review-fixes.md) |
| 2026-12-28 | [已知内参重建流程独立复审](2026-12-28-calibrated-sfm-rereview.md) |
| 2026-12-28 | [混合针孔与鱼眼相机重建质量分析](2026-12-28-mixed-camera-quality.md)：全部 43 次运行的精度、耗时和内存基准 |
| 2026-12-30 | [公开数据集精度文献记录](2026-12-30-dataset-accuracy-literature.md) |
| 2026-12-29 | [ETH3D office 默认针孔注册修复](2026-12-29-eth3d-office-registration.md)：WAI office 从 7/26 到 26/26 的耗时和点数对照 |
| 2026-12-29 | [针孔针对性评测阶段 0/1A 与定向诊断](2026-12-29-pinhole-targeted-evaluation.md)：WAI/ETH3D 主证据、MH_05 压力案例、MH_01 内存证据及航拍数据缺口 |
| 2026-12-29 | [ETH3D 第二批场景当前 SHA 回归与证据归档](2026-12-29-eth3d-second-batch.md)：delivery_area、terrains 的目标提交回归和原始证据归档 |
| 2026-12-29 | [第二批 ETH3D 与航拍 SfM 评测归档](2026-12-29-second-batch-evaluation.md)：当前 SHA 的 ETH3D 回归、HEIG-VD 32 图自标定 pilot、Sim(3) 评估修正与剩余覆盖缺口 |
| 2026-12-29 | [第三批双机 SfM 评测与诊断](2026-12-29-third-batch-evaluation.md)：ETH3D 13 场景、HEIG-VD 航拍高程、DTU 内参对照、Stereo vault 失败分析及一手证据归档 |

## 历史记录


### 2026-02

| 日期 | 日记 | 原路径 |
|------|------|------|
| 2026-02-08 | [相机模型设计文档（Camera Model Design）](2026-02-08-camera-model-design.md) | `docs/archive/2026-09-28/dev-notes/CAMERA_MODEL_DESIGN.md` |
| 2026-02-08 | [CameraRig 多相机配置设计](2026-02-08-camera-rig-design.md) | `docs/archive/2026-09-28/dev-notes/CAMERA_RIG_DESIGN.md` |
| 2026-02-08 | [InsightAT 现有代码分析](2026-02-08-code-analysis-rotation.md) | `docs/archive/2026-09-28/dev-notes/CODE_ANALYSIS_ROTATION.md` |
| 2026-02-08 | [GCP 集中化存储设计](2026-02-08-gcp-centralized-design.md) | `docs/archive/2026-09-28/dev-notes/GCP_CENTRALIZED_DESIGN.md` |
| 2026-02-08 | [GCP Measurement Multi-Image Observation Redesign](2026-02-08-gcp-measurement-redesign.md) | `docs/archive/2026-09-28/dev-notes/GCP_MEASUREMENT_REDESIGN.md` |
| 2026-02-08 | [Phase 2 - 完整架构设计：坐标系 & 测量数据管理](2026-02-08-implementation-phase2-architecture-design.md) | `docs/archive/2026-09-28/dev-notes/IMPLEMENTATION_PHASE2_ARCHITECTURE_DESIGN.md` |
| 2026-02-08 | [Phase 2 - P0 实现总结](2026-02-08-implementation-phase2-p0-summary.md) | `docs/archive/2026-09-28/dev-notes/IMPLEMENTATION_PHASE2_P0_SUMMARY.md` |
| 2026-02-08 | [Phase 2 - P1 设计文档：DBPose 增强与坐标系标准化](2026-02-08-implementation-phase2-p1-design.md) | `docs/archive/2026-09-28/dev-notes/IMPLEMENTATION_PHASE2_P1_DESIGN.md` |
| 2026-02-08 | [Phase 2 - P1 实现进度：DBPose 增强与坐标系标准化](2026-02-08-implementation-phase2-p1-progress.md) | `docs/archive/2026-09-28/dev-notes/IMPLEMENTATION_PHASE2_P1_PROGRESS.md` |
| 2026-02-08 | [旋转表示法标准化项目 - 完成阶段1](2026-02-08-rotation-project-summary.md) | `docs/archive/2026-09-28/dev-notes/ROTATION_PROJECT_SUMMARY.md` |
| 2026-02-09 | [坐标系配置实现完整重构 - 已完成](2026-02-09-coordinate-system-refactor-completed.md) | `docs/archive/2026-09-28/dev-notes/COORDINATE_SYSTEM_REFACTOR_COMPLETED.md` |
| 2026-02-09 | [ProjectInfoDialog UI 重新设计 - 完成报告](2026-02-09-projectinfodialog-ui-redesign.md) | `docs/archive/2026-09-28/dev-notes/PROJECTINFODIALOG_UI_REDESIGN.md` |
| 2026-02-11 | [SiftGPU EGL 无头渲染改造计划](2026-02-11-egl-migration-plan.md) | `docs/archive/2026-09-28/dev-notes/third_party/siftgpu/EGL_MIGRATION_PLAN.md` |
| 2026-02-11 | [SiftGPU EGL 改造完成总结](2026-02-11-egl-migration-summary.md) | `docs/archive/2026-09-28/dev-notes/third_party/siftgpu/EGL_MIGRATION_SUMMARY.md` |
| 2026-02-13 | [Image Retrieval System Design (isat_retrieve)](2026-02-13-isat-retrieve-design.md) | `docs/archive/2026-09-28/dev-notes/tools/isat_retrieve_DESIGN.md` |
| 2026-02-13 | [isat_retrieve Test Results](2026-02-13-isat-retrieve-test-results.md) | `docs/archive/2026-09-28/dev-notes/tools/isat_retrieve_TEST_RESULTS.md` |
| 2026-02-13 | [尺度加权VLAD实现总结](2026-02-13-scale-weighted-vlad-implementation.md) | `docs/archive/2026-09-28/dev-notes/retrieval/scale_weighted_vlad_implementation.md` |
| 2026-02-13 | [VLAD视觉检索系统设计文档](2026-02-13-vlad-design.md) | `docs/archive/2026-09-28/dev-notes/retrieval/vlad_design.md` |

### 2026-03

| 日期 | 日记 | 原路径 |
|------|------|------|
| 2026-03-01 | [ATTask 与 ImageGroup 集成设计](2026-03-01-attask-imagegroup-integration.md) | `docs/archive/2026-09-28/dev-notes/ATTASK_IMAGEGROUP_INTEGRATION.md` |
| 2026-03-01 | [ATTask 与 ImageGroup 集成总结报告](2026-03-01-attask-integration-summary.md) | `docs/archive/2026-09-28/dev-notes/ATTASK_INTEGRATION_SUMMARY.md` |
| 2026-03-01 | [Camera Intrinsics Automatic Estimation Logic](2026-03-01-camera-intrinsics-estimation-logic.md) | `docs/archive/2026-09-28/dev-notes/CAMERA_INTRINSICS_ESTIMATION_LOGIC.md` |
| 2026-03-01 | [开发笔记 Changelog（截至 v0.2.0）](2026-03-01-changelog.md) | `docs/archive/2026-09-28/dev-notes/CHANGELOG.md` |
| 2026-03-01 | [坐标系数据库加载修复总结](2026-03-01-coordinate-database-fix.md) | `docs/archive/2026-09-28/dev-notes/COORDINATE_DATABASE_FIX.md` |
| 2026-03-01 | [坐标系配置对话框 - 实现总结](2026-03-01-coordinate-system-config-implementation.md) | `docs/archive/2026-09-28/dev-notes/COORDINATE_SYSTEM_CONFIG_IMPLEMENTATION.md` |
| 2026-03-01 | [坐标系数据库加载修复 - 完整说明](2026-03-01-database-fix-detailed.md) | `docs/archive/2026-09-28/dev-notes/DATABASE_FIX_DETAILED.md` |
| 2026-03-01 | [坐标系数据库加载修复 - 最终确认报告](2026-03-01-database-fix-final-report.md) | `docs/archive/2026-09-28/dev-notes/DATABASE_FIX_FINAL_REPORT.md` |
| 2026-03-01 | [图像ID设计更新说明](2026-03-01-image-id-design.md) | `docs/archive/2026-09-28/dev-notes/image_id_design.md` |
| 2026-03-01 | [ImageGroup 相机分组架构设计](2026-03-01-imagegroup-design.md) | `docs/archive/2026-09-28/dev-notes/IMAGEGROUP_DESIGN.md` |
| 2026-03-01 | [ImageGroup 实现总结报告](2026-03-01-imagegroup-implementation.md) | `docs/archive/2026-09-28/dev-notes/IMAGEGROUP_IMPLEMENTATION.md` |
| 2026-03-01 | [ImageGroup 设计实现总结](2026-03-01-imagegroup-summary.md) | `docs/archive/2026-09-28/dev-notes/IMAGEGROUP_SUMMARY.md` |
| 2026-03-01 | [UI 层函数/方法统一为 snake_case 命名计划](2026-03-01-plan-ui-snake-case-naming.md) | `docs/archive/2026-09-28/dev-notes/plan-ui-snake-case-naming.md` |
| 2026-03-01 | [Project 结构体设计文档](2026-03-01-project-structure-design.md) | `docs/archive/2026-09-28/dev-notes/PROJECT_STRUCTURE_DESIGN.md` |
| 2026-03-01 | [ProjectInfoDialog UI 重新设计 - 完整总结](2026-03-01-projectinfodialog-ui-redesign-summary.md) | `docs/archive/2026-09-28/dev-notes/PROJECTINFODIALOG_UI_REDESIGN_SUMMARY.md` |
| 2026-03-01 | [SuperPoint Integration Plan for InsightAT](2026-03-01-superpoint-integration-plan.md) | `docs/archive/2026-09-28/dev-notes/third_party/superpoint/SUPERPOINT_INTEGRATION_PLAN.md` |
| 2026-03-01 | [SuperPoint Integration - Progress Report](2026-03-01-superpoint-progress-report.md) | `docs/archive/2026-09-28/dev-notes/third_party/superpoint/PROGRESS_REPORT.md` |
| 2026-03-01 | [InsightAT UI Framework - 项目进度总结](2026-03-01-ui-progress.md) | `docs/archive/2026-09-28/dev-notes/UI_PROGRESS.md` |
| 2026-03-01 | [InsightAT DBoW3 Vocabulary Tree Integration - Complete](2026-03-01-vocab-tree-complete.md) | `docs/archive/2026-09-28/dev-notes/VOCAB_TREE_COMPLETE.md` |
| 2026-03-01 | [DBoW3 Vocabulary Tree Integration - Implementation Summary](2026-03-01-vocab-tree-implementation.md) | `docs/archive/2026-09-28/dev-notes/tools/VOCAB_TREE_IMPLEMENTATION.md` |
| 2026-03-01 | [InsightAT 项目工作流实现 - 完成报告](2026-03-01-workflow-implementation-report.md) | `docs/archive/2026-09-28/dev-notes/WORKFLOW_IMPLEMENTATION_REPORT.md` |
| 2026-03-03 | [TODO：编码规范、Ceres 依赖与畸变](2026-03-03-todo.md) | `docs/archive/2026-09-28/dev-notes/2026-03-03.md` |
| 2026-03-04 | [TODO：继续整理与算法问题](2026-03-04-todo.md) | `docs/archive/2026-09-28/dev-notes/2026-03-04.md` |
| 2026-03-06 | [TODO：当日开发事项](2026-03-06-todo.md) | `docs/archive/2026-09-28/dev-notes/2026-03-06.md` |
| 2026-03-07 | [TODO：CLI 适配 Agent](2026-03-07-cli-agent-todo.md) | `docs/archive/2026-09-28/dev-notes/todo-list.md` |
| 2026-03-07 | [Index-only SfM 导出与工具链重构计划](2026-03-07-index-only-sfm-plan.md) | `docs/archive/2026-09-28/dev-notes/2026-03-07-index-only-sfm-plan.md` |
| 2026-03-09 | [2026-03-09 增量 SfM 重构实施计划](2026-03-09-incremental-sfm-refactor-plan.md) | `docs/archive/2026-09-28/dev-notes/2026-03-09-incremental-sfm-refactor-plan.md` |
| 2026-03-15 | [增量重建优化记录](2026-03-15-notes.md) | `docs/archive/2026-09-28/dev-notes/2026-03-15.md` |
| 2026-03-24 | [射线与三维重建](2026-03-24-ray-reconstruction.md) | `docs/archive/2026-09-28/experiment/ChatGPT-射线与三维重建.md` |

### 2026-04

| 日期 | 日记 | 原路径 |
|------|------|------|
| 2026-04-13 | [InsightAT v0.1.0 发布计划](2026-04-13-release-plan-v0-1.md) | `docs/archive/2026-09-28/dev-notes/RELEASE_PLAN_v0.1.md` |
| 2026-04-16 | [2度点（2-View Track）在Global BA中的差异化策略](2026-04-16-two-view-track-ba.md) | `docs/archive/2026-09-28/dev-notes/2026-04-16.md` |
| 2026-04-18 | [测试实验 TODO](2026-04-18-experiment-todo.md) | `docs/archive/2026-09-28/dev-notes/2026-04-18.md` |
| 2026-04-25 | [Why InsightAT](2026-04-25-why-insight-at.md) | `docs/archive/2026-09-28/develop/design/00_why_Insight_AT.md` |
| 2026-04-25 | [并行混合 SfM 设计摘要](2026-04-25-parallel-hybrid-sfm.md) | `docs/archive/2026-09-28/archive/design/01_algorithm_sfm_philosophy.md` |
| 2026-04-25 | [编码规范旧稿](2026-04-25-coding-style.md) | `docs/archive/2026-09-28/develop/design/02-coding_style.md` |
| 2026-04-25 | [源码树布局旧稿](2026-04-25-directory-organization.md) | `docs/archive/2026-09-28/develop/design/03_directory_organization.md` |
| 2026-04-25 | [函数式 AT 工具包旧稿](2026-04-25-functional-at-toolkit.md) | `docs/archive/2026-09-28/develop/design/04_functional_at_toolkit.md` |
| 2026-04-25 | [CLI I/O 约定旧稿](2026-04-25-cli-io-conventions.md) | `docs/archive/2026-09-28/develop/design/05_cli_io_conventions.md` |
| 2026-04-25 | [Qt UI 框架旧稿](2026-04-25-qt-ui-framework.md) | `docs/archive/2026-09-28/archive/design/06_ui_framework.md` |
| 2026-04-25 | [序列化旧稿](2026-04-25-serialization.md) | `docs/archive/2026-09-28/develop/design/07_serialization.md` |
| 2026-04-25 | [坐标系与旋转约定旧稿](2026-04-25-coordinate-and-rotation.md) | `docs/archive/2026-09-28/archive/design/08_coordinate_and_rotation.md` |
| 2026-04-25 | [数据模型旧稿](2026-04-25-data-model.md) | `docs/archive/2026-09-28/develop/design/09_data_model.md` |
| 2026-04-25 | [产品总览旧稿](2026-04-25-product-overview.md) | `docs/archive/2026-09-28/archive/design/10_introduction.md` |
| 2026-04-25 | [系统架构旧稿](2026-04-25-architecture-overview.md) | `docs/archive/2026-09-28/develop/design/11_architecture_overview.md` |
| 2026-04-25 | [实现细节与开发规范旧稿](2026-04-25-implementation-details.md) | `docs/archive/2026-09-28/develop/design/12_implementation_details.md` |
| 2026-04-25 | [旧设计文档索引](2026-04-25-design-index.md) | `docs/archive/2026-09-28/develop/design/index.md` |
| 2026-04-26 | [Release 0.1.0](2026-04-26-release-0-1-0.md) | `docs/archive/2026-09-28/develop/release/0.1.0.md` |

### 2026-05

| 日期 | 日记 | 原路径 |
|------|------|------|
| 2026-05-05 | [2026-05-05 开发总结（SfM效率、12.8链路、可复用分析）](2026-05-05-sfm-performance-summary.md) | `docs/archive/2026-09-28/dev-notes/2026-05-05.md` |
| 2026-05-06 | [InsightAT v0.2.0 发布说明](2026-05-06-release-v0-2-0.md) | `docs/archive/2026-09-28/dev-notes/release-v0.2.0.md` |
| 2026-05-08 | [InsightAT v0.2.1 Pre-release Notes](2026-05-08-release-v0-2-1.md) | `docs/archive/2026-09-28/dev-notes/release-v0.2.1.md` |
| 2026-05-09 | [2026-05-09 TrackStore GPU 持久化架构设计](2026-05-09-gpu-track-store-design.md) | `docs/archive/2026-09-28/dev-notes/2026-05-09-gpu-track-store-design.md` |
| 2026-05-09 | [2026-05-09 增量 SfM 全面 CUDA 化架构设计](2026-05-09-incremental-sfm-cuda-architecture.md) | `docs/archive/2026-09-28/dev-notes/2026-05-09-incremental-sfm-cuda-architecture.md` |
| 2026-05-09 | [2026-05-09 增量 SfM 性能优化总计划](2026-05-09-incremental-sfm-perf-plan.md) | `docs/archive/2026-09-28/dev-notes/2026-05-09-incremental-sfm-perf-plan.md` |
| 2026-05-10 | [2026-05-10 GPU 批量 Resection 设计记录](2026-05-10-gpu-batch-resection-design.md) | `docs/archive/2026-09-28/dev-notes/2026-05-10-gpu-batch-resection-design.md` |
| 2026-05-15 | [异步SfM优化设计](2026-05-15-async-sfm.md) | `docs/archive/2026-09-28/dev-notes/2026-05-15.md` |
| 2026-05-16 | [IDC 格式规格旧稿](2026-05-16-idc-format-spec.md) | `docs/archive/2026-09-28/develop/design/13_idc_format_spec.md` |
| 2026-05-17 | [2026-05-17 多策略 Seed 评估 CLI 设计草案](2026-05-17-seed-eval-cli-design.md) | `docs/archive/2026-09-28/dev-notes/2026-05-17-seed-eval-cli-design.md` |
| 2026-05-19 | [InsightAT v0.2.4 Release Notes](2026-05-19-release-v0-2-4.md) | `docs/archive/2026-09-28/develop/release/v0.2.4.md` |

### 2026-09

| 日期 | 日记 | 原路径 |
|------|------|------|
| 2026-09-27 | [设计：SfM 日志落盘、Tail 与 ISAT_EVENT 进度](2026-09-27-sfm-log-progress-design.md) | `docs/archive/2026-09-28/dev-notes/2026-09-27-sfm-log-progress-design.md` |
| 2026-09-27 | [需求：isat_sfm 工作目录结构整理（方案 B）](2026-09-27-sfm-workdir-layout-req.md) | `docs/archive/2026-09-28/dev-notes/2026-09-27-sfm-workdir-layout-req.md` |
| 2026-09-28 | [路线图快照：当时尚未实现的能力](2026-09-28-roadmap-snapshot.md) | `docs/archive/2026-09-28/develop/design/14_roadmap.md` |
