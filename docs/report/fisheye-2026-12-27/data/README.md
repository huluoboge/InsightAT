# 2026-12-27 鱼眼实验原始数据

[返回本日技术报告索引](../README.md)。压缩包保留原始目录结构和文件内容，原始实验根目录为 `/home/recon/Git/04jones/insightat-branches/feature-fisheye/`。命令中的绝对路径保持原样，便于核对当时的运行方式。

## 原始记录压缩包

| 压缩包 | 内容 | 文件数 | 原始大小 MB | 压缩后 MB |
|---|---|---:|---:|---:|
| [dual-track-out-20261226.tar.xz](dual-track-out-20261226.tar.xz) | 预建轨迹与按需三角化对比（2026-12-26 开始，12-27 完成），以及共用的评估程序 `eval/` | 418 | 243.44 | 20.45 |
| [room2-prebuilt-diag-20261227.tar.xz](room2-prebuilt-diag-20261227.tar.xz) | sub BA 采样对照、观测删除分析、诊断补丁 | 47 | 48.54 | 2.07 |
| [room2-error-cause-20261227.tar.xz](room2-error-cause-20261227.tar.xz) | 大误差原因、几何验证阈值、初始像对和离线重新注册 | 254 | 291.78 | 20.08 |
| [room2-ba-replay-20261227.tar.xz](room2-ba-replay-20261227.tar.xz) | 第 5 张注册影像的全局 BA 重放、单因素对照和废弃的诊断构建 | 853 | 308.67 | 19.31 |
| [fisheye-confidence-20261227.tar.xz](fisheye-confidence-20261227.tar.xz) | 低置信度判断条件的离线分析、陀螺仪分析和合成测试 | 37 | 7.90 | 3.56 |
| [fisheye-final-refinement-20261227.tar.xz](fisheye-final-refinement-20261227.tar.xz) | room1、room2 最终重新注册与高精度优化，包括最初实现和 BA 停滞诊断 | 339 | 105.36 | 10.33 |
| [fisheye-generalization-20261227.tar.xz](fisheye-generalization-20261227.tar.xz) | room4、room6 的抽样列表、预处理、重建、评估、动捕和标定 | 122 | 71.34 | 6.48 |
| [supplemental.tar.xz](supplemental.tar.xz) | 临时目录中未重复保存的分析脚本和数据、构建与测试日志、性能分析结果及实现计划草稿 | 61 | 13.02 | 7.72 |
| [reference.tar.xz](reference.tar.xz) | room1、room2 的动捕数据、相机标定、影像列表和内参 | 7 | 4.86 | 1.43 |
| [previous-day.tar.xz](previous-day.tar.xz) | 2026-12-26 room2 精度分析和轨迹分析所使用的脚本 | 20 | 0.07 | 0.02 |
| 合计 | | 2158 | 1094.99 | 91.46 |

归档包括运行命令、环境变量、`run_config.json`、参数配置、相机位姿、位姿快照、评估结果、运行日志、耗时和内存记录、BA 问题快照、分析脚本，以及当天诊断实验使用的补丁。补充归档只保存其他压缩包中没有相同内容的文件。

## 清单

- [manifest.csv](manifest.csv)：每个归档文件所在的压缩包、包内路径、字节数、SHA-256 和原始路径。
- [excluded.csv](excluded.csv)：未归档的文件、目录和符号链接。未归档内容包括原始影像、特征、匹配图、最终轨迹存储、COLMAP 格式和 Bundler 格式导出、编译产物及符号链接。这些文件体积较大或属于中间输入，仍保存在实验机器上。本目录可以用于重新计算相机位姿误差；重新运行重建或重新计算观测的动捕一致性，还需要原始输入或最终轨迹存储。
- [binaries.csv](binaries.csv)：实验程序的路径和 SHA-256。编译产物本身没有提交。

## 可直接读取的评估数据

| 文件 | 内容 |
|---|---|
| `per-frame-<实验目录>.csv.gz` | 119 次保存了最终位姿的运行，逐影像列出时间、评估状态、位置误差、旋转误差、对齐后的相机中心和动捕相机中心 |
| [per-frame-summary.csv](per-frame-summary.csv) | 上述每次运行的汇总误差，以及与原评估文件的 RMSE 比较；57 次有原评估文件的运行全部一致 |
| [runs.json](runs.json) | 135 条运行记录，包含命令、环境变量、代码版本、精度、耗时、内存和退出状态；可读版本见 [全部运行记录](../runs.md) |
| [consistency-breakdown.json](consistency-breakdown.json) | 四段序列优化前后的动捕一致性细分，定义见 [精度评估口径](../evaluation.md) |

逐影像文件的 `status` 为 `evaluated`（参与评估）、`unregistered`（未注册）、`mocap_gap`（动捕间隔大于 20 ms）或 `outside_mocap`（超出动捕时间范围）。`time_s` 是相对该序列最早影像的采集时间。两次只含 2 张影像的初始化检查无法得到有效的 Sim(3) 误差，汇总中记为 `nan`。

## 解压和重新计算

在仓库根目录执行：

```bash
mkdir -p /tmp/fisheye-extracted
for f in docs/report/fisheye-2026-12-27/data/*.tar.xz; do
  tar -xJf "$f" -C /tmp/fisheye-extracted
done

python3 docs/report/fisheye-2026-12-27/data/export_per_frame.py /tmp/fisheye-extracted
python3 docs/report/fisheye-2026-12-27/data/make_run_index.py /tmp/fisheye-extracted
python3 docs/report/fisheye-2026-12-27/data/plot_results.py
```

上述脚本需要 Python 3、NumPy、SciPy、PyYAML 和 Matplotlib。绘图脚本把图片写入 `docs/assets/fisheye-2026-12-27/`。

校验解压后的文件：

```bash
python3 -c '
import csv, hashlib
from pathlib import Path
root = Path("/tmp/fisheye-extracted")
with open("docs/report/fisheye-2026-12-27/data/manifest.csv") as f:
    rows = list(csv.DictReader(f))
bad = [r["path"] for r in rows
       if hashlib.sha256((root / r["path"]).read_bytes()).hexdigest() != r["sha256"]]
print(len(rows), "files;", len(bad), "mismatches")
raise SystemExit(bool(bad))
'
```

[consistency_breakdown.py](consistency_breakdown.py) 使用实验机器上的原始轨迹存储和评估程序重新计算动捕一致性，其结果已经保存在 `consistency-breakdown.json`。[archive_records.py](archive_records.py) 用于在原实验机器上重新生成压缩包。归档中的原始实验脚本保留了当时的绝对路径，重新运行前需要按本机位置调整。`.pkl` 文件是 Python 序列化的中间分析结果，只应读取可信来源的文件。
