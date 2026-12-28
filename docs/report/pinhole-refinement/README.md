# 针孔相机使用鱼眼重建策略的评测报告

| 日期 | 文档 | 内容 |
|---|---|---|
| 2026-12-27 | [完整技术报告](pinhole-refinement-experiments.md) | 固定已知内参和畸变，对比原有针孔流程、新策略增量部分、最终重新注册和高精度优化 |
| 2026-12-27 | [开发日记](../../journal/2026-12-27-pinhole-refinement-evaluation.md) | 耗时、内存和精度对比 |

## 第一手数据

| 数据集 | 影像列表、校验值和内参 | 仅用于评估的真值 | 逐影像精度和资源 | 命令、位姿和最终阶段记录 |
|---|---|---|---|---|
| eth3d-office | [数据集](data/eth3d-office/dataset.json) | [真值](data/eth3d-office/ground_truth.json) | [评估](data/eth3d-office/evaluation.json.gz) | [运行记录](data/eth3d-office/runs.json.gz) |
| eth3d-kicker | [数据集](data/eth3d-kicker/dataset.json) | [真值](data/eth3d-kicker/ground_truth.json) | [评估](data/eth3d-kicker/evaluation.json.gz) | [运行记录](data/eth3d-kicker/runs.json.gz) |
| eth3d-courtyard | [数据集](data/eth3d-courtyard/dataset.json) | [真值](data/eth3d-courtyard/ground_truth.json) | [评估](data/eth3d-courtyard/evaluation.json.gz) | [运行记录](data/eth3d-courtyard/runs.json.gz) |
| eth3d-facade | [数据集](data/eth3d-facade/dataset.json) | [真值](data/eth3d-facade/ground_truth.json) | [评估](data/eth3d-facade/evaluation.json.gz) | [运行记录](data/eth3d-facade/runs.json.gz) |
| euroc-v1-01 | [数据集](data/euroc-v1-01/dataset.json) | [真值](data/euroc-v1-01/ground_truth.json) | [评估](data/euroc-v1-01/evaluation.json.gz) | [运行记录](data/euroc-v1-01/runs.json.gz) |
| euroc-v1-03 | [数据集](data/euroc-v1-03/dataset.json) | [真值](data/euroc-v1-03/ground_truth.json) | [评估](data/euroc-v1-03/evaluation.json.gz) | [运行记录](data/euroc-v1-03/runs.json.gz) |

| 文件 | 内容 |
|---|---|
| [data/summary.csv](data/summary.csv) | 六个数据集、八个主实验组的汇总 |
| [data/supplementary.json.gz](data/supplementary.json.gz)、[data/supplement-summary.json](data/supplement-summary.json) | 阈值、CUDA 几何验证、重复运行和忽略畸变的补充实验 |
| [data/analysis.json](data/analysis.json) | EuRoC V1_03 发散相机和 EuRoC 相对旋转分析 |
| [data/diagnostic.json](data/diagnostic.json)、[data/diagnostic.patch](data/diagnostic.patch) | 回滚诊断数据及只增加记录的诊断补丁 |
| [data/regression.json.gz](data/regression.json.gz) | 默认针孔和鱼眼的回归检查 |
| [data/logs.tar.gz](data/logs.tar.gz) | 各进程日志，路径与原实验目录一致 |
| [data/environment.json](data/environment.json) | 代码版本、机器环境和程序校验值 |

office 的运行记录还包含正式实验前的试运行，位于该文件中 `runs/` 以外的部分目录；报告统计使用正式实验。原始影像、特征和三维点文件保留在 `/home/recon/Git/04jones/insightat-branches/feature-fisheye/pinhole-eval-20261227/`。

## 图片和脚本

| 文件 | 内容 |
|---|---|
| [数据集示例](figures/dataset-samples.png) | 六个数据集的影像 |
| [总体对比](figures/comparison.png) | 精度、耗时和内存 |
| [逐影像误差](figures/per-image-errors.png) | 各影像的位置误差 |
| [几何验证交叉对比](figures/geometry-cross-comparison.png) | 两种重建方法与两种几何验证 |
| [scripts/](scripts/) | 数据准备、编译、实验、评估、绘图和归档脚本 |

[返回文档索引](../../README.md)。
