# InsightAT 技术报告

| 报告 | 内容 |
|---|---|
| [视觉惯性跨场景验证](../journal/2027-01-01-imu-generalization.md) | 单目与同步双目七条序列，含失败、消融和[逐项指标](imu-generalization/) |
| [视觉惯性紧耦合与 room1 误差分析](../journal/2027-01-01-imu-tight.md) | 三条全长序列的单目与双目、时差与偏置，[逐项指标](imu-tight/) |
| [视频与 Rig 的 IMU 融合](../journal/2026-12-31-imu.md) | TUM-VI 全序列和视频端到端对照，[原始统计](imu/) |
| [全景静图公开实验](panorama-public-experiments/README.md) | TartanAir 与 Bath 上的默认 SIFT、方案 B、EDM、SCCM、SIFT+LightGlue 和 PanoVGGT。回退现在不能用 |
| [SfM 版本评测总表与当前报告](sfm-evaluation/README.md) | 按算法提交追加的逐场景评测总表，以及 `eeec17b930fcf77c8f612eb298bd76bba2030621` 的结果和精度参照说明 |
| [2026-12-31 当前版本评测报告](sfm-evaluation/2026-12-31-results.md) | ETH3D 官方 DSLR 与激光扫描、DTU、7-Scenes 已完成结果、参照边界及未覆盖项 |
| [鱼眼逐行曝光补偿](video-fisheye-readout/README.md) | TUM-VI 两窗验证和正反向读出注入 |
| [视频逐行曝光补偿](video-readout/README.md) | 三条 TUM fr1 序列的全帧精度与读出时间假设 |
| [视频统一 SfM](video-global/README.md) | 同名观测、全局 BA 与 fr1_room 两种初值验证。暂停后的保留结果和复现见[精度实验交接](../journal/2026-12-30-video-accuracy-handoff.md) |
| [视频几何质量与故障验证](video-quality/README.md) | 错误闭环回退、独立分量与相对误差 |
| [视频 Sim(3) 子图合并](video-submaps/README.md) | fr1_room 和 corridor1 的连续重建、失败诊断与真值范围 |
| [视频流扩展验证](video-validation/README.md) | fr1_desk、fr1_room、room4、corridor1 和尺度异常处理 |
| [离线视频流重建实测](video-flow/README.md) | TUM fr1_xyz 和 TUM-VI room1、room2 光流选帧、逐帧定位与误差 |
| [已标定视频帧序列](video-sequence/README.md) | 时序配对、重访轨迹与 18 次针孔和鱼眼合成验证 |
| [InsightAT 技术报告（中文）](report.md) | InsightAT 系统总体设计与算法 |
| [InsightAT technical report (English)](report-en.md) | 系统总体技术报告英文版 |
| [2026-12-27 鱼眼重建技术报告](fisheye-2026-12-27/README.md) | 当天全部鱼眼实验、评估口径、原始数据、运行命令和可视化 |
| [room2 鱼眼重建分析报告](fisheye-room2/README.md) | room2 精度分析、大误差原因、低置信度判断条件，以及 room1、room2 最终优化实验 |
| [room4 和 room6 鱼眼重建测试报告](fisheye-room4-room6/README.md) | 在另外两段 TUM-VI 序列上验证最终重新注册与高精度优化 |
| [针孔相机使用鱼眼重建策略的评测](pinhole-refinement/README.md) | 针孔相机使用鱼眼重建策略的耗时和精度对比 |
| [已知内参针孔相机的标定几何验证](pinhole-calibrated-geometry/README.md) | 已知内参和畸变时，针孔相机去畸变并估计本质矩阵 |
| [CUDA 基于三维视线的本质矩阵估计](cuda-bearing-ransac/README.md) | 针孔和鱼眼相机共用的 CUDA 三维视线本质矩阵估计及对比实验 |
| [统一已知内参重建流程](calibrated-sfm-pipeline/README.md) | 默认针孔、已知内参针孔、鱼眼和混合相机的统一流程及后处理实验 |
| [已知内参重建流程评审修复](calibrated-sfm-review-fixes/README.md) | 独立评审结论、20 项阻塞问题的修复、与 origin/main 的对比、复用特征的实验及[独立复审](calibrated-sfm-review-fixes/rereview.md) |
| [混合针孔与鱼眼相机重建质量分析](mixed-camera-quality/README.md) | 相同特征下的纯鱼眼、纯针孔和混合相机对照实验，以及未注册影像的原因分析；[全部实验设置与数据](mixed-camera-quality/experiment-data.md) |
| [公开数据集精度文献](dataset-accuracy-literature.md) | TUM RGB-D、TUM-VI、EuRoC、ETH3D 上已发表方法的精度数字、出处和口径，供和本仓库结果对照 |
| [ETH3D office 默认针孔注册修复](eth3d-office-registration/README.md) | WAI office 7/26 的原因、5090 对照，以及修复后默认参数注册 26/26 |
| [第三批双机 SfM 评测](third-batch-evaluation-2026-12-29/README.md) | 13 个 ETH3D 场景矩阵、HEIG-VD 航拍与 DTU 内参对照、Stereo vault 初始化诊断和两机一手证据 |
| [针孔针对性评测阶段 0/1A 与定向诊断](pinhole-targeted-evaluation-2026-12-29/README.md) | WAI/ETH3D 主评测、TUM/EuRoC 序列结果、MH_05 压力案例、MH_01 内存证据及航拍数据缺口 |
| [ETH3D 第二批场景当前 SHA 回归](eth3d-second-batch-2026-12-29/README.md) | `feature/pinhole` 当前 SHA 上的 delivery_area、terrains 回归，完整一手运行证据、评估口径及失败记录 |
| [第二批多视图 SfM 整体评测报告](second-batch-evaluation-2026-12-29/README.md) | ETH3D 两场景目标 SHA 回归与 HEIG-VD 32 图航拍 pilot；含自标定/独立 CP 口径、逐点误差、内参、资源和评估修正记录 |
| [视频支持讨论结论与调研](video-support-research/README.md) | 2026-12-29 视频支持讨论结论，以及[架构调研](video-support-research/architecture.md)和[前端调研](video-support-research/frontend.md) |

[返回文档索引](../README.md)。
