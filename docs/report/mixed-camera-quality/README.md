# 混合针孔与鱼眼相机重建质量分析

| 日期 | 文档 | 内容 |
|---|---|---|
| 2026-12-28 | [完整分析报告](mixed-camera-quality.md) | 纯鱼眼、纯针孔和混合相机的对照实验，逐阶段检查及改进建议 |
| 2026-12-28 | [实验设置与全部运行数据](experiment-data.md) | 43 次运行的数据构造、相机分配、参数、精度、耗时、内存和逐影像误差 |
| 2026-12-28 | [开发日记](../../journal/2026-12-28-mixed-camera-quality.md) | 对比基准、精度和耗时记录 |
| 2026-12-28 | [评审修复与实验](../calibrated-sfm-review-fixes/README.md) | 本次分析所依据的代码版本及此前评审 |

## 第一手数据

| 文件 | 内容 |
|---|---|
| [summary.csv](data/summary.csv)、[summary.json.gz](data/summary.json.gz) | 全部运行的注册数、精度、共同影像误差和后处理结果 |
| [per_image.csv](data/per_image.csv) | 每次运行的逐影像注册状态和位姿误差 |
| [connectivity.json.gz](data/connectivity.json.gz) | 原已注册影像与未注册影像之间的连接 |
| [historical-fixed.json.gz](data/historical-fixed.json.gz) | 历史混合运行的逐影像对匹配、几何验证和轨迹统计；同目录还有其他对照运行的同类数据 |
| [pnp.json.gz](data/pnp.json.gz)、[matching.json.gz](data/matching.json.gz) | 未注册影像的独立 PnP、独立描述子匹配和视场统计 |
| [dataset.json](data/dataset.json)、[cameras.json](data/cameras.json)、[cameras-wide-pinhole.json](data/cameras-wide-pinhole.json) | 数据集映射和相机参数 |
| [features.json](data/features.json)、[features-wide-pinhole.json](data/features-wide-pinhole.json) | 共享特征的来源和 SHA-256 |
| [ground_truth.json](data/ground_truth.json) | 仅用于评估的动捕位姿 |
| [results.tar.gz](data/results.tar.gz) | 运行命令、位姿、COLMAP 结果、检查点和日志 |
| [historical-performance.json](data/historical-performance.json) | 历史混合运行的命令、耗时和峰值内存 |
| [figures/](figures/) | 逐影像注册结果和位置误差图 |
| [environment.json](data/environment.json) | 代码版本和程序校验值 |
| [scripts/](scripts/) | 实验、分析和归档脚本 |

[返回文档索引](../../README.md)。
