# cuda-ba 3000+ 场景运行监控报告

## 结论

本次 `cuda-ba` 流程正常完成。日志记录 `pipeline.end`，全部 6 个主阶段结束，状态文件将 `features`、`matching`、`sfm` 均标记为 `done`。3,930/3,930 张图像完成注册，输出 3,930 张去畸变图像；没有发现 CUDA 执行错误、OOM 或主阶段失败。

BA 日志多次明确记录 `cuda-ba FP32 + CUDA Graph`，最终 BA RMSE 为 0.724971 px，成本由 3,460,970 降至 3,351,810（该次全局 BA）。本次日志中没有看到 Ceres 回退事件。`run_global_ba` 计时行仍带有 `ceres=...ms` 字样，但同一调用附近有明确的 cuda-ba 后端记录，因此不能单凭该字段判断使用了 Ceres。

## 运行概况

- 场景目录：`/home/jones/Data/01-benchmark/03-insightat/scenes/3000+/cuda-ba`
- Run ID：`20261130_011548`
- 开始：2026-11-30 01:15:48 +08:00
- 结束：2026-11-30 02:30:58 +08:00
- 总耗时：4,510.53 秒（75 分 10.5 秒）
- 输入图像：3,930 张；注册成功：3,930 张
- SfM：4,142,054 个三维点（最终清理后）；主 tracks 构建统计为 4,488,191 条 tracks、41,677,134 条观测
- 最终 BA：RMSE 0.724971 px；后续固定相机位姿 BA 的 RMSE 为 0.830337 px

## 阶段耗时

| 阶段 | 耗时 |
|---|---:|
| 特征提取（匹配特征） | 263.18 秒（4 分 23 秒） |
| 特征提取（检索特征） | 261.49 秒（4 分 21 秒） |
| 检索匹配 | 197.91 秒（3 分 18 秒） |
| 主特征匹配 | 483.14 秒（8 分 03 秒） |
| 几何验证 | 73.81 秒（1 分 14 秒） |
| Tracks 构建 | 270.26 秒（4 分 30 秒） |
| Seed 评估 | 77.16 秒（1 分 17 秒） |
| Incremental SfM（含多轮 BA） | 2,631.76 秒（43 分 52 秒） |
| Undistort | 251.73 秒（4 分 12 秒） |

最耗时的是增量 SfM，约占总运行时间的 58.3%。这次没有同场景、同硬件的 Ceres 基线，因此本报告只记录实测耗时，不推算相对 Ceres 的加速倍数。

## 内存与显存

监控每 15 秒采样一次全局系统和 GPU 指标。系统为 30 GiB RAM、7.5 GiB swap，GPU 为 NVIDIA GeForce RTX 5090 D v2，显存总量 24,455 MiB。

| 指标 | 观测值 |
|---|---:|
| 系统可用内存 | 最低 8.1 GiB；采样均值约 20.1 GiB；结束时约 26 GiB |
| Swap 可用量 | 最低约 2.5 GiB（约 5.0 GiB 已用）；结束时约 5.9 GiB 可用 |
| GPU 全局显存占用 | 峰值 6,257 MiB（约 6.1 GiB / 23.9 GiB）；采样均值约 1,079 MiB |
| GPU 利用率 | 采样均值约 24.7%，峰值采样 100% |
| Incremental SfM 进程显存 | 15 秒采样期间 502–2,004 MiB；离散采样，非硬件瞬时峰值保证 |

显著的内存压力发生在主匹配阶段：可用内存最低约 8.1 GiB，swap 使用量一度增加到约 5 GiB。阶段结束后内存可用量回升，未发生 OOM。Incremental SfM/全局 BA 阶段可用内存多数在 18–24 GiB；末尾全局 BA 的 GPU 利用率采样达到 100%，系统 RAM 仍有约 22–23 GiB 可用。结束后 swap 仍有约 1.6 GiB 被占用，Linux 不一定会立即将已经换出的页面读回。

进程级显存的独立采样覆盖了 Incremental SfM；主匹配阶段另有一次离散 `nvidia-smi` 快照，CUDA cascade matcher 占用约 3.8 GiB。GPU 全局显存曲线则覆盖整个运行过程。

## 匹配与 BA 结果

- 检索匹配阶段处理 7,720,485 个 exhaustive pairs，输出 635,951 个候选匹配对；几何验证得到 635,951 对。
- 主匹配阶段对 635,951 对进行处理，635,947 对有匹配结果，仅 4 对失败；总匹配点数约 438,829,725。
- Tracks 阶段从 635,343 对构建轨迹，最终主 track 文件约 689 MB。
- 增量 SfM 最终注册全部 3,930 张图像，输出的 Bundler 文件包含 3,930 个相机和 4,142,054 个三维点；`poses.json` 约 1.8 MB，`bundle.out` 约 1.21 GB。
- 迭代期间能看到少量图像 resection trial 因内点数未达到阈值而失败，但流程继续尝试其他候选，最终仍注册全部图像。这些是单个候选的几何筛选失败，不是 pipeline 失败。

## 输出产物与判定依据

- Pipeline 日志：`logs/run_20261130_011548/console.log`
- 结构化事件：`logs/run_20261130_011548/events.ndjson`
- 运行汇总：`sfm_timing.json`
- 相机位姿：`incremental_sfm/poses.json`
- Bundler 模型：`incremental_sfm/bundler/bundle.out`
- COLMAP 稀疏模型：`incremental_sfm/colmap/sparse/0`
- 去畸变图像：`incremental_sfm/colmap/images/`（3,930 张 JPG）

结论依据包括 `pipeline.end`、全部阶段的 `step.end`、状态文件中的 `done` 状态、日志中的 `Registered 3930 / 3930 images`，以及最终输出产物数量。RAM/GPU 指标为轮询采样值，瞬时短峰可能高于采样到的数值。
