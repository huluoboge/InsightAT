# 统一已知内参重建流程

| 日期 | 文档 | 内容 |
|---|---|---|
| 2026-12-27 | [技术报告](calibrated-sfm-pipeline.md) | 默认策略、已知内参策略、混合相机和独立后处理的方法与实验 |
| 2026-12-27 | [开发日记](../../journal/2026-12-27-calibrated-sfm-pipeline.md) | 精度、耗时、内存和兼容性记录 |
| 2026-12-27 | [设计文档](../../design/pipeline-strategies.md) | 命令、相机文件、配置优先级和查询接口 |
| 2026-12-28 | [评审修复与实验](../calibrated-sfm-review-fixes/README.md) | 修复 20 项阻塞问题后，复用相同特征并与 origin/main 对比的结果 |
| 2026-12-28 | [独立复审](../calibrated-sfm-review-fixes/rereview.md) | 确认 20 项阻塞问题均已解决，记录非阻塞遗留问题 |
| 2026-12-28 | [混合相机质量分析](../mixed-camera-quality/README.md) | 混合针孔与鱼眼重建的对照实验和原因分析；[全部实验设置与数据](../mixed-camera-quality/experiment-data.md) |

## 使用方法

```bash
isat_sfm -i /data/images -w /data/work
isat_sfm -i /data/images -w /data/work --camera cameras.json
isat_sfm -i /data/images -w /data/work --refine on
isat_sfm -w /data/work --steps final_refinement --refine on
```

## 第一手数据

| 数据集 | 影像列表和校验值 | 相机输入 | 仅用于评估的真值 |
|---|---|---|---|
| ETH3D office | [数据集](data/eth3d-office/dataset.json) | [相机](data/eth3d-office/cameras.json) | [真值](data/eth3d-office/ground_truth.json) |
| EuRoC V1_01 | [数据集](data/euroc-v1-01/dataset.json) | [相机](data/euroc-v1-01/cameras.json) | [真值](data/euroc-v1-01/ground_truth.json) |
| TUM-VI room1 | [数据集](data/tumvi-room1/dataset.json) | [相机](data/tumvi-room1/cameras.json) | [真值](data/tumvi-room1/ground_truth.json) |
| TUM-VI room1（110°） | [数据集](data/tumvi-room1-wide/dataset.json) | [相机](data/tumvi-room1-wide/cameras.json) | [真值](data/tumvi-room1-wide/ground_truth.json) |
| 混合相机 | [数据集](data/tumvi-mixed/dataset.json) | [相机](data/tumvi-mixed/cameras.json) | [真值](data/tumvi-mixed/ground_truth.json) |

| 文件 | 内容 |
|---|---|
| [summary.csv](data/summary.csv)、[summary.json](data/summary.json)、[tables.md](data/tables.md) | 25 次完整重建的汇总、逐影像误差和后处理前后对比 |
| [results.tar.gz](data/results.tar.gz) | 运行命令、位姿、COLMAP 结果、检查点、后处理报告、被拒绝候选和日志 |
| [supplement.json.gz](data/supplement.json.gz) | 独立后处理、GUI 命令兼容、任务配置、查询和清理 |
| [controlled.json.gz](data/controlled.json.gz) | 使用相同 EuRoC 中间结果比较修改前后的增量重建 |
| [environment.json](data/environment.json) | 代码版本、机器环境、程序和源代码校验值 |
| [流程图](figures/pipeline.png)、[对比图](figures/comparison.png) | 处理流程及精度、耗时、内存和三维点数量 |
| [scripts/](scripts/) | 数据准备、运行、评估、绘图和归档脚本 |

完整输出位于 `/home/recon/Git/04jones/insightat-branches/feature-fisheye/pipeline-strategy-20261227/`。归档不包含原始影像、特征和匹配文件。

重新评估归档数据时，将 `data/results.tar.gz` 解压到一个目录，运行 `python3 scripts/evaluate.py <解压目录>`。完整复现时，将 `scripts/` 中的脚本放到上述实验目录，运行 `python3 run.py prepare`，再按 `batch.sh` 和 `pilot.log` 中的记录运行各配置。`pilot.log` 也保存在压缩包中；前两次运行分别为 `eth3d-office:calibrated` 和 `eth3d-office:default-on`。随后运行 `supplement.py`、`controlled.py`、`evaluate.py`、`tables.py` 和 `archive.py`。绘图脚本从报告目录读取数据，可直接运行 `python3 scripts/plot.py`。这些运行脚本依赖本机已有的数据和构建目录。

[返回文档索引](../../README.md)。
