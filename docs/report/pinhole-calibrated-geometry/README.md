# 已知内参针孔相机的标定几何验证

| 日期 | 文档 | 内容 |
|---|---|---|
| 2026-12-27 | [技术报告](calibrated-pinhole-geometry.md) | 去畸变映射缓存、CPU 和 CUDA 本质矩阵估计，以及 16、8、4 像素阈值下的对比 |
| 2026-12-27 | [开发日记](../../journal/2026-12-27-pinhole-calibrated-geometry.md) | 耗时、内存和精度对比 |

## 使用方法

新模式默认关闭。内参和畸变可信时，可在一键流程中开启：

```bash
isat_sfm --existing-task -w work/ --calibrated-pinhole --fix-intrinsics
```

分步运行时，几何验证和建轨都要传入该开关：

```bash
isat_geo -i pairs_matched.json -m match/ -o geo/ -l images_all.json --backend poselib --twoview -t 16 --calibrated-pinhole
# 或：isat_geo_cuda -i pairs_matched.json -m match/ -o geo/ -l images_all.json -t 16 --calibrated-pinhole
isat_tracks -i geo/pairs.json -m match/ -g geo/ -l images_all.json -o tracks.isat_tracks --hierarchical-uf --calibrated-pinhole
```

`--fix-intrinsics` 单独控制光束法平差。未知内参的针孔相机和鱼眼相机不传新开关，继续使用原有流程。

## 第一手数据

| 数据集 | 影像列表和内参 | 仅用于评估的真值 | 逐影像精度 | 命令、位姿和逐影像对几何 |
|---|---|---|---|---|
| euroc-v1-01 | [数据集](data/euroc-v1-01/dataset.json) | [真值](data/euroc-v1-01/ground_truth.json) | [评估](data/euroc-v1-01/evaluation.json.gz) | [运行记录](data/euroc-v1-01/runs.json.gz) |
| euroc-v1-03 | [数据集](data/euroc-v1-03/dataset.json) | [真值](data/euroc-v1-03/ground_truth.json) | [评估](data/euroc-v1-03/evaluation.json.gz) | [运行记录](data/euroc-v1-03/runs.json.gz) |
| eth3d-office | [数据集](data/eth3d-office/dataset.json) | [真值](data/eth3d-office/ground_truth.json) | [评估](data/eth3d-office/evaluation.json.gz) | [运行记录](data/eth3d-office/runs.json.gz) |

| 文件 | 内容 |
|---|---|
| [summary.csv](data/summary.csv)、[summary.json](data/summary.json) | 28 次运行的汇总 |
| [diagnostic.json](data/diagnostic.json) | 两种去畸变求逆方法的网格统计 |
| [regression.json.gz](data/regression.json.gz) | 默认流程回归、异常输入和一键流程检查 |
| [logs.tar.gz](data/logs.tar.gz) | 各进程日志 |
| [environment.json](data/environment.json) | 代码版本、机器环境和程序校验值 |
| [阈值对比图](figures/threshold-comparison.png) | 注册数、位置误差和几何验证耗时 |
| [scripts/](scripts/) | 编译、实验、评估、回归、绘图和归档脚本 |

原始影像、特征和匹配保留在 `/home/recon/Git/04jones/insightat-branches/feature-fisheye/pinhole-eval-20261227/`，本次完整输出位于 `/home/recon/Git/04jones/insightat-branches/feature-fisheye/pinhole-calibrated-20261227/`。

复现时，将 `scripts/` 中的脚本放到上述本次实验目录。`common.py` 和 `evaluate.py` 来自上一轮实验，实验脚本从上一轮目录导入它们。依次运行 `build.py`、`experiment.py`、`summarize.py`、`regression.py`、`diagnostic.py`、`plot.py` 和 `archive.py`。

[返回文档索引](../../README.md)。
