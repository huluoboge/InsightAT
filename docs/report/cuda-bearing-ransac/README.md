# CUDA 基于三维视线的本质矩阵估计

| 日期 | 文档 | 内容 |
|---|---|---|
| 2026-12-27 | [技术报告](cuda-bearing-ransac.md) | 三维视线 CUDA RANSAC 的方法，以及 EuRoC 和 TUM-VI 上的精度、耗时和内存对比 |
| 2026-12-27 | [开发日记](../../journal/2026-12-27-cuda-bearing-ransac.md) | 耗时、内存和精度记录 |

## 使用方法

新模式默认关闭。内参和畸变可信时，可在一键流程中开启，适用于针孔、Brown 畸变针孔、OpenCV 鱼眼以及这些相机的混合项目：

```bash
isat_sfm --existing-task -w work/ --bearing-cuda --fix-intrinsics
```

分步运行时，几何验证和建轨都要传入该开关：

```bash
isat_geo_cuda -i pairs_matched.json -m match/ -o geo/ -l images_all.json -t 16 --bearing-cuda
isat_tracks -i geo/pairs.json -m match/ -g geo/ -l images_all.json -o tracks.isat_tracks --hierarchical-uf --bearing-cuda
```

`--bearing-cuda` 与 `--calibrated-pinhole` 互斥。不传 `--bearing-cuda` 时保留原有路径。`--fix-intrinsics` 单独控制光束法平差。要使用超过 90° 的鱼眼视线，需要在相机参数中设置大于 $\pi/2$ 的 `theta_max`（弧度），并在该设置下提取特征。

## 第一手数据

| 数据集 | 影像列表和内参 | 仅用于评估的真值 | 逐影像及逐影像对精度 | 命令、位姿和几何统计 |
|---|---|---|---|---|
| EuRoC V1_01 | [数据集](data/euroc-v1-01/dataset.json) | [真值](data/euroc-v1-01/ground_truth.json) | [评估](data/euroc-v1-01/evaluation.json.gz) | [运行记录](data/euroc-v1-01/runs.json.gz) |
| EuRoC V1_03 | [数据集](data/euroc-v1-03/dataset.json) | [真值](data/euroc-v1-03/ground_truth.json) | [评估](data/euroc-v1-03/evaluation.json.gz) | [运行记录](data/euroc-v1-03/runs.json.gz) |
| TUM-VI room1（默认视场） | [数据集](data/tumvi-room1/dataset.json) | [真值](data/tumvi-room1/ground_truth.json) | [评估](data/tumvi-room1/evaluation.json.gz) | [运行记录](data/tumvi-room1/runs.json.gz) |
| TUM-VI room1（110°） | [数据集](data/tumvi-room1-wide/dataset.json) | [真值](data/tumvi-room1-wide/ground_truth.json) | [评估](data/tumvi-room1-wide/evaluation.json.gz) | [运行记录](data/tumvi-room1-wide/runs.json.gz) |
| TUM-VI room4（110°） | [数据集](data/tumvi-room4-wide/dataset.json) | [真值](data/tumvi-room4-wide/ground_truth.json) | [评估](data/tumvi-room4-wide/evaluation.json.gz) | [运行记录](data/tumvi-room4-wide/runs.json.gz) |
| TUM-VI room1（重新提取，110°） | [数据集](data/tumvi-room1-rear/dataset.json) | [真值](data/tumvi-room1-rear/ground_truth.json) | [评估](data/tumvi-room1-rear/evaluation.json.gz) | [运行记录](data/tumvi-room1-rear/runs.json.gz) |

| 文件 | 内容 |
|---|---|
| [summary.csv](data/summary.csv)、[summary.json](data/summary.json)、[tables.md](data/tables.md) | 全部重建运行的汇总 |
| [ray-statistics.json](data/ray-statistics.json) | 输入匹配及超过 90° 视线的统计 |
| [repeats.json.gz](data/repeats.json.gz) | 16 像素阈值下三次重复几何验证 |
| [regression.json.gz](data/regression.json.gz) | 兼容性、异常输入、一键流程和单元测试 |
| [fix-verification.json.gz](data/fix-verification.json.gz) | 修正失败影像对和元数据后的复跑结果 |
| [logs.tar.gz](data/logs.tar.gz) | 各进程日志 |
| [environment.json](data/environment.json) | 代码版本、机器环境和程序校验值 |
| [流程图](figures/bearing-pipeline.png)、[对比图](figures/bearing-comparison.png) | 处理流程及精度、耗时和内存对比 |
| [scripts/](scripts/) | 编译、数据准备、实验、评估、回归、绘图和归档脚本 |

完整输出位于 `/home/recon/Git/04jones/insightat-branches/feature-fisheye/cuda-bearing-20261227/`。原始影像、特征和匹配的来源记录在各数据集文件中。

复现时，将 `scripts/` 中的脚本放到上述实验目录。依次运行 `build.py`、`prepare.py`、`experiment.py`、`experiment.py repeats`、`prepare_wide.py`、`run_rear.py`、`regression.py`、`summarize.py`、`plot.py` 和 `archive.py`。这些脚本依赖本机已有的数据和构建目录。

[返回文档索引](../../README.md)。
