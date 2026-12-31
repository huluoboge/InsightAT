# InsightAT 文档

现行文档按职责分开维护。查现状先看设计，看体系先看报告，看过程先看日记。

| 内容 | 位置 |
|------|------|
| 视觉惯性跨场景验证 | [计划](todo/imu-generalization.md) · [自适应观测、比力增益与 BA 时差](journal/2027-01-01-imu-generalization.md) |
| 视觉惯性紧耦合 BA | [设计](design/imu.md) · [计划](todo/imu-tight.md) · [全长评测与 room1 分析](journal/2027-01-01-imu-tight.md) |
| 视频与 Rig 的 IMU 融合 | [设计](design/imu.md) · [计划](todo/imu.md) · [TUM-VI 全序列与视频验证](journal/2026-12-31-imu.md) |
| Rig 长序列与弱重叠 | [双目漂移和独立槽位对齐](journal/2026-12-31-rig-long.md) |
| Rig 精度与鲁棒性 | [P4 缺图与双参考轨迹验证](journal/2026-12-31-rig-p4-accuracy.md) |
| Rig 多设备与无序照片 | [P4 混合场景验证](journal/2026-12-31-rig-p4.md) |
| Rig 同步双目 | [使用说明](design/rig.md) · [P1 验证](journal/2026-12-31-rig-p1.md) |
| Rig 多相机重建计划 | [标定、清单、短基线与评测](todo/2026-12-30-rig.md) |
| 全景静图公开实验 | [注册与姿态](report/panorama-public-experiments/README.md) · [记录](journal/2026-12-31-panorama-public-experiments.md) |
| 鱼眼逐行曝光补偿 | [读出时间与零对照](report/video-fisheye-readout/README.md) · [复现](journal/2026-12-30-video-fisheye-readout.md) |
| Rig 项目导入 | [标定与清单](design/rig.md) · [P0 回归与性能](journal/2026-12-30-rig-p0.md) |
| Rig 时序估计 | [固定地图注入与零对照](journal/2026-12-31-rig-timing.md) |
| 视频逐行曝光补偿 | [TUM fr1 精度验证](report/video-readout/README.md) · [复现](journal/2026-12-30-video-readout.md) |
| Rig 分段与尺度 | [双槽位轨迹对齐与退化检查](journal/2026-12-31-rig-alignment.md) |
| 视频统一 SfM | [两种初值实测](report/video-global/README.md) · [复现](journal/2026-12-30-video-global.md) · [同机复测](journal/2026-12-30-video-accuracy.md) · [精度实验交接](journal/2026-12-30-video-accuracy-handoff.md) |
| 视频质量检查 | [故障验证](report/video-quality/README.md) · [复现](journal/2026-12-30-video-quality.md) |
| 重叠子图合并 | [全局轨迹分析](report/video-submaps/README.md) · [复现](journal/2026-12-30-video-submaps.md) |
| 视频流扩展验证 | [长走廊和尺度异常](report/video-validation/README.md) · [复现](journal/2026-12-30-video-validation.md) |
| 离线视频流重建 | [视频入口](design/video.md) · [TUM 与 TUM-VI 实测](report/video-flow/README.md) · [复现](journal/2026-12-30-video-flow.md) |
| 视频帧序列 | [接口](design/agent.md#已标定视频帧序列) · [针孔与鱼眼验证](report/video-sequence/README.md) · [实验日志](journal/2026-12-29-video-sequence.md) |
| 项目主页 | [`index.html`](index.html) |
| Viewer Help (English) | [`help/viewer.html`](help/viewer.html) |
| Viewer 用户说明（中文） | [`help/viewer.zh.html`](help/viewer.zh.html) |
| 现行设计（随实现维护） | [`design/`](design/README.md) |
| 鱼眼完整支持计划 | [`design/fisheye.md`](design/fisheye.md) |
| 鱼眼可执行任务 | [`design/fisheye-tasks/`](design/fisheye-tasks/README.md) |
| 发布流程 | [`design/release.md`](design/release.md) |
| 技术报告索引 | [`report/`](report/README.md) |
| SfM 版本评测总表 | [`report/sfm-evaluation/versions.md`](report/sfm-evaluation/versions.md) |
| 2026-12-31 SfM 评测报告 | [`report/sfm-evaluation/2026-12-31-results.md`](report/sfm-evaluation/2026-12-31-results.md)；[主题索引](report/sfm-evaluation/README.md) |
| 2026-12-27 鱼眼重建技术报告 | [`report/fisheye-2026-12-27/`](report/fisheye-2026-12-27/README.md) |
| 技术报告（中文） | [`report/report.md`](report/report.md) |
| room2 鱼眼重建分析报告 | [`report/fisheye-room2/`](report/fisheye-room2/README.md) |
| 鱼眼低置信度影像判断条件 | [`report/fisheye-room2/fisheye-low-confidence-criteria.md`](report/fisheye-room2/fisheye-low-confidence-criteria.md) |
| 鱼眼最终重新注册与高精度优化设计 | [`design/fisheye-final-refinement.md`](design/fisheye-final-refinement.md) |
| 鱼眼最终重新注册与高精度优化实验 | [`report/fisheye-room2/fisheye-final-refinement-experiments.md`](report/fisheye-room2/fisheye-final-refinement-experiments.md) |
| room4 和 room6 鱼眼重新注册与高精度优化测试 | [`report/fisheye-room4-room6/`](report/fisheye-room4-room6/README.md) |
| 针孔相机使用鱼眼重建策略的评测 | [`report/pinhole-refinement/`](report/pinhole-refinement/README.md) |
| 已知内参针孔相机的标定几何验证 | [`report/pinhole-calibrated-geometry/`](report/pinhole-calibrated-geometry/README.md) |
| CUDA 基于三维视线的本质矩阵估计 | [`report/cuda-bearing-ransac/`](report/cuda-bearing-ransac/README.md) |
| 统一已知内参重建流程 | [`report/calibrated-sfm-pipeline/`](report/calibrated-sfm-pipeline/README.md) |
| 已知内参重建流程评审修复 | [`report/calibrated-sfm-review-fixes/`](report/calibrated-sfm-review-fixes/README.md) |
| 已知内参重建流程独立复审 | [`report/calibrated-sfm-review-fixes/rereview.md`](report/calibrated-sfm-review-fixes/rereview.md) |
| 混合针孔与鱼眼相机重建质量分析 | [`report/mixed-camera-quality/`](report/mixed-camera-quality/README.md)；[全部实验数据](report/mixed-camera-quality/experiment-data.md) |
| 公开数据集精度文献 | [`report/dataset-accuracy-literature.md`](report/dataset-accuracy-literature.md) |
| ETH3D office 默认针孔注册修复 | [`report/eth3d-office-registration/`](report/eth3d-office-registration/README.md) |
| ETH3D 第二批场景当前 SHA 回归 | [`report/eth3d-second-batch-2026-12-29/`](report/eth3d-second-batch-2026-12-29/README.md) |
| 第二批多视图 SfM 整体评测报告 | [`report/second-batch-evaluation-2026-12-29/`](report/second-batch-evaluation-2026-12-29/README.md) |
| 第三批双机 SfM 评测报告 | [`report/third-batch-evaluation-2026-12-29/`](report/third-batch-evaluation-2026-12-29/README.md) |
| SfM 版本评测文档归档日记 | [`journal/2026-12-31-sfm-evaluation-docs.md`](journal/2026-12-31-sfm-evaluation-docs.md) |
| ETH3D 第二批场景评测日记 | [`journal/2026-12-29-eth3d-second-batch.md`](journal/2026-12-29-eth3d-second-batch.md) |
| 第二批整体评测日记 | [`journal/2026-12-29-second-batch-evaluation.md`](journal/2026-12-29-second-batch-evaluation.md) |
| 第三批双机评测日记 | [`journal/2026-12-29-third-batch-evaluation.md`](journal/2026-12-29-third-batch-evaluation.md) |
| 重建策略与已知内参输入 | [`design/pipeline-strategies.md`](design/pipeline-strategies.md) |
| SfM 版本评测追加规则 | [`todo/2026-12-31-sfm-evaluation-records.md`](todo/2026-12-31-sfm-evaluation-records.md) |
| Technical report (English) | [`report/report-en.md`](report/report-en.md) |
| 现状看板（中文） | [`TECHNICAL_STATUS.md`](TECHNICAL_STATUS.md) |
| Technical status (English) | [`TECHNICAL_STATUS_EN.md`](TECHNICAL_STATUS_EN.md) |
| Agent 原生接口 | [`design/agent.md`](design/agent.md) |
| Agent 原生适配交接 | [`journal/2026-12-25-agent-native-handoff.md`](journal/2026-12-25-agent-native-handoff.md) |
| 开发日记 | [`journal/`](journal/README.md) |
| TODO：想法和确定的做法 | [`todo/`](todo/README.md) |
| 视频支持分阶段实施计划 | [`todo/2026-12-29-video-support.md`](todo/2026-12-29-video-support.md) |
| 视频支持讨论结论与调研 | [`report/video-support-research/`](report/video-support-research/README.md) |
| 文档图片 | [`assets/`](assets/) |

2026-09-28 及以前的开发记录和设计稿见 [`journal/`](journal/README.md)。
