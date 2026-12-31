# 第二批多视图 SfM 整体评测报告

- 日期：2026-12-29（Asia/Shanghai）
- 目标代码：`feature/pinhole`，`c7bca9551874232a951e2cb53ea6622351e4e3fe`（PR #36 合并后的提交）
- 证据范围：ETH3D `delivery_area`、`terrains`；HEIG-VD `drone_heig_2019` 32 图航拍 pilot

## 结论摘要

- 当前 SHA 上，ETH3D `delivery_area` 完整注册 44/44；`terrains` 三次完整运行均为 42/42。详细构建、命令、逐次时间、RSS 轨迹及逐图参考位姿比较见 [ETH3D 分项报告](../eth3d-second-batch-2026-12-29/README.md)。
- HEIG-VD 航拍 pilot 一次运行注册 32/32（100%），形成 55,710 个稀疏点和 172,969 条最终观测；完整重建耗时 32.57 s，峰值 RSS 2,001,528 kB（约 1.91 GiB）。这不是已知内参测试：数据没有正式内参/畸变标定，使用 EXIF 近似初值并由 SfM 细化。
- 航拍的 8 个 GCP 仅用于固定 7-DoF Sim(3) 对齐；22 个 hold-out CP 坐标不参与 SfM、对齐或参数调优，只在变换固定后评估。独立 hold-out 平面 RMSE 为 0.0835 m、高程 RMSE 为 0.4411 m、3D RMSE 为 0.4489 m。
- 航拍评估脚本曾把行向量形式的 SVD 旋转直接用于列向量，造成 Sim(3) 旋转方向错误。脚本已按列向量约定修正并在同一 SfM 结果上重算；错误属于评估脚本，不是 InsightAT 产品问题，也没有因此重跑 SfM。
- 这些结果不覆盖第二批方案的全部矩阵：非 SLAM fisheye、更多 ETH3D 场景、ISPRS Dortmund 多相机/空地组合及航拍重复运行仍待后续工作。

## 评测边界与口径

本报告只把 `feature/pinhole` 的目标提交作为代码结果。2026-10 的 ETH3D `13/13` 来自非目标代码，不计入本批成绩。MH_05 没有纳入主成绩；SLAM/VIO 序列不替代无序摄影测量主测。

ETH3D 的 `scene_meta.json` 位姿是 WAI 转换所得外部 SfM 参考位姿，而非独立测量的相机真值。因此 ETH3D 的精度数值只称为对外部参考位姿的 Sim(3) 对齐误差，不作为独立 survey GT 精度。

航拍评估另用有测量坐标的 GCP/CP。SfM 输入只含图像目录，不含任何 3D 点坐标，也未传入 `opk.txt`。最终对齐只使用 8 个控制点坐标；22 个检查点坐标仅在 Sim(3) 固定后用于独立检查。`opk.txt` 是 Metashape 使用地面点控制后的姿态产物，明确排除为独立位姿真值。航拍结果属于自标定/近似初值 pilot，与有正式标定的已知内参测试不可混为一类。

## ETH3D 结果摘要

| 场景 / run | 注册 | 墙钟 | 峰值 RSS | 对外部参考位置 RMSE | 对外部参考旋转 RMSE |
|---|---:|---:|---:|---:|---:|
| `delivery_area-r2` | 44/44（100%） | 357.5 s | 1.76 GiB | 0.039712 m | 0.136961° |
| `terrains-r1` | 42/42（100%） | 320.8 s | 1.80 GiB | 0.005612 m | 0.218309° |
| `terrains-r2` | 42/42（100%） | 320.5 s | 1.76 GiB | 0.005731 m | 0.217910° |
| `terrains-r3` | 42/42（100%） | 320.3 s | 2.09 GiB | 0.005675 m | 0.217114° |

`terrains` 三次位置 RMSE 中位数 / 范围为 0.005675 m / 0.005612–0.005731 m；旋转 RMSE 中位数 / 范围为 0.217910° / 0.217114–0.218309°。不要把此参考姿态比较解释成独立相机 GT。第一次 `delivery_area-r1` 在 extract 阶段因旧版辅助 CLI 不识别 `--image-list` 失败；全量增量构建后 `delivery_area-r2` 成功，首次失败与修复见分项报告。

## 航拍数据、设置与运行

### 输入和点位分工

来源为 HEIG-VD Geomatics [`heig-vd-geo/scop-datasets`](https://huggingface.co/datasets/heig-vd-geo/scop-datasets)，固定 revision `5f7d2055e75981d829a7bfa5b11b5399d1bbf521`，子目录 `datasets/drone_heig_2019`。下载使用 Python 默认 TLS CA/主机名校验。输入为 32 张 5472×3648 JPG，影像总字节数 280,235,884；5090 worker 报告其目标机本地 46 个文件 SHA 校验通过，32 张图像尺寸/字节数正确，8/22 点位分组哈希一致。recon 后续 SSH 回连在密钥交换前被关闭，但这不改变 5090 本地完整性校验结果。

- 输入 manifest：[`MANIFEST.json`](evidence/aerial-pilot/input/MANIFEST.json)，SHA-256 `c5acf968ee2905208ccafc378a896e096982f2a41c394c59d6ccd3611578a654`。
- 固定点位拆分：[`POINT_SPLIT.json`](evidence/aerial-pilot/input/POINT_SPLIT.json)，SHA-256 `107f9dc920d3b26e579ed08a109114b64b9d06435423508ac654cabf6c65fc9f`。
- 传输包 SHA 列表：[`TRANSFER-SHA256SUMS`](evidence/aerial-pilot/input/TRANSFER-SHA256SUMS)。
- 原始坐标及 2D 观测：[`GCP_MN95.txt`](evidence/aerial-pilot/input/gcp/GCP_MN95.txt)、[`gcp_obs.csv`](evidence/aerial-pilot/input/gcp/gcp_obs.csv)。
- 输入审计确认 206 条观测覆盖 30 个有观测点、31/32 张图；`0075.JPG` 没有检查点观测。坐标点 100 无像素观测且与点 206 重复，排除。

控制点为 `{101, 200, 201, 303, 305, 400, 402, 405}`；hold-out CP 为 `{102, 103, 104, 105, 106, 107, 108, 203, 204, 205, 206, 207, 208, 209, 210, 300, 301, 302, 304, 401, 403, 404}`。两组不交，所有点均有影像观测。协议、逐点观测数及图像映射见 `POINT_SPLIT.json`、[`input-audit.txt`](evidence/aerial-pilot/input-audit.txt)。

### 命令、默认设置与完整性

运行命令（原始副本见 [`run-command.txt`](evidence/aerial-pilot/run-command.txt)）：

```text
/tmp/insightat-second-batch/aerial-pilot/build-c7bca9/isat_sfm \
  -i /tmp/insightat-second-batch/aerial-pilot/input/images \
  -w /tmp/insightat-second-batch/aerial-pilot/work-default-refine-on \
  --refine on --random-seed 42
```

使用 `feature/pinhole` 目标 SHA 构建的 `isat` 0.3.3，构建退出码 0。构建为 Release；GCC/G++ 13.3.0、CUDA Toolkit/NVCC 12.8.93，启用 SiftGPU CUDA，使用 CUDA Ceres/cuDSS，构建配置和逐行日志见 [`build.log`](evidence/aerial-pilot/build.log)。pilot 在 Ubuntu 主机 `jones-5090` 执行；归档未记录该主机的精确发行版和内核版本，不补推断。除上列图像目录外，没有将坐标或姿态文件作为 SfM 输入。命令未指定 `--image-max-dim`；该 SHA 的 `isat_sfm` 实际默认长边 3200。原图长边 5472 的匹配预处理缩至约 3200×2133，低分辨率候选检索缩至长边 1024；特征坐标按比例映回原始 5472×3648 坐标。CLI catalog 的帮助描述仍标示默认 6000，与该 SHA 的实际默认值不同；本报告按运行所用目标 SHA 的实际行为记录。2D CP 观测也使用原始影像像素和最终相机模型，不再乘缩放因子。输入尺寸与坐标单位核查见 [`analysis.md`](evidence/aerial-pilot/analysis.md)。

设置为默认策略、预建 tracks、`--refine on`、seed 42，内参未固定并允许细化；详细配置见 [`pipeline_config.json`](evidence/aerial-pilot/work-default-refine-on/pipeline_config.json)。SfM/arbitrary frame 下以 8 GCP 求 Sim(3)，变换后检查 22 个 CP。没有使用 `opk.txt` 作为参考姿态。

### 注册、耗时和资源

| 指标 | 结果 |
|---|---:|
| 运行窗口（Asia/Shanghai） | 2026-12-29 21:49:22–21:49:55 |
| 完整墙钟（`/usr/bin/time -v`） | 32.57 s |
| 流水线阶段时间合计 | 32.486 s |
| 注册影像 | 32/32（100%），单一连通分量 |
| 稀疏点 / 最终观测 | 55,710 / 172,969 |
| 最终重投影残差 median / RMSE | 0.7769 / 1.1815 px |
| 峰值进程 RSS | 2,001,528 kB（约 1.91 GiB） |
| GPU | RTX 5090 D v2，24,455 MiB 总显存 |
| 1 s 采样到的 GPU 峰值 | 989 MiB，93% 利用率（采样值，非硬件瞬时最大值） |

所有三轮高精度优化均被接受；最终重注册被接受，0 张 flagged/failed/unregistered；没有 pipeline warning。496 对中 484 对达到 16-match 输出门槛，12 对未达到，完整名单见 [`failed-pairs.txt`](evidence/aerial-pilot/failed-pairs.txt)。各阶段时间完整保存在 `sfm_timing.json` 和 `events.ndjson`；进程 RSS 轨迹未做连续采样，归档的 RSS 指标是 `/usr/bin/time -v` 的峰值，GPU 使用率/显存则有 `gpu-samples.csv` 的一秒采样。不能把 GPU 样本误称为进程 RSS 时间序列。运行 JSON、事件流、stderr、采样及构建日志均在 [`evidence/aerial-pilot/`](evidence/aerial-pilot/)。

## 相机内参与自标定限制

输入无正式内参/畸变标定。EXIF 给出的 Brown/OPENCV 近似初值：`fx=fy=4256.0005 px`、`cx=2736`、`cy=1824`、零畸变。最终细化参数（5472×3648 原始像素坐标）为：

| 模型 | `fx=fy` | `cx, cy` | `k1, k2, k3` | `p1, p2` |
|---|---:|---:|---|---|
| OPENCV | 4394.522310 px | 2736, 1824 | -0.016809944, +0.015839231, 0 | 0, 0 |

这是从 EXIF/近似焦距开始的自标定和细化结果，不能宣传为已知内参或实验室标定精度。

## 独立检查点误差与垂直形变诊断

坐标为 LV95（EPSG:2056）/ LN02。下表在仅用 8 个 GCP 拟合的最终 Sim(3) 固定后计算；`H=sqrt(dE²+dN²)`，`dZ` 为有符号高程误差，3D 为三维误差范数，单位均为米。GCP 行是拟合残差，不是独立精度；hold-out 行才是独立 CP 检查。

### 8 个 GCP 拟合残差

| GCP | H | dZ | 3D |
|---:|---:|---:|---:|
| 101 | 0.0789 | -0.5466 | 0.5523 |
| 200 | 0.1362 | +0.3010 | 0.3304 |
| 201 | 0.0872 | -0.2902 | 0.3031 |
| 303 | 0.0914 | +0.4086 | 0.4187 |
| 305 | 0.0779 | -0.2297 | 0.2426 |
| 400 | 0.1338 | +0.1033 | 0.1690 |
| 402 | 0.0297 | +0.2509 | 0.2527 |
| 405 | 0.0267 | +0.0027 | 0.0268 |

8 GCP 的平面 / 高程 / 3D RMSE 分别为 0.0910 / 0.3096 / 0.3228 m。

### 22 个独立 hold-out CP

| CP | H | dZ | 3D | CP | H | dZ | 3D |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 102 | 0.1653 | -0.3574 | 0.3938 | 103 | 0.0972 | -0.3701 | 0.3827 |
| 104 | 0.1084 | -0.4623 | 0.4748 | 105 | 0.1202 | -0.4999 | 0.5142 |
| 106 | 0.0529 | -0.4856 | 0.4885 | 107 | 0.0884 | -0.5678 | 0.5746 |
| 108 | 0.1222 | -0.5298 | 0.5437 | 203 | 0.1091 | -0.3532 | 0.3696 |
| 204 | 0.0605 | -0.5211 | 0.5246 | 205 | 0.0665 | -0.4658 | 0.4706 |
| 206 | 0.0413 | -0.5092 | 0.5108 | 207 | 0.0707 | +0.0061 | 0.0710 |
| 208 | 0.0516 | +0.3293 | 0.3333 | 209 | 0.0797 | +0.9358 | 0.9392 |
| 210 | 0.0928 | +0.0500 | 0.1054 | 300 | 0.0565 | -0.3878 | 0.3919 |
| 301 | 0.0810 | -0.3681 | 0.3770 | 302 | 0.0587 | -0.2400 | 0.2471 |
| 304 | 0.0136 | -0.1838 | 0.1843 | 401 | 0.0642 | +0.1832 | 0.1941 |
| 403 | 0.0263 | +0.4957 | 0.4964 | 404 | 0.0497 | +0.4434 | 0.4461 |

Hold-out 平面 RMSE 0.0835 m、高程 RMSE 0.4411 m、3D RMSE 0.4489 m；3D 中位数 0.4200 m、最大值 0.9392 m（CP 209）。均值分量为 `dE=+0.0332 m`、`dN=-0.0437 m`、`dZ=-0.1754 m`。3D 误差主要由高程分量驱动。

垂直残差具有明显空间结构：22 个 CP 覆盖约 227.6×219.8 m。仅用平面线性趋势拟合 `dZ(E,N)` 时 RMSE 为 0.1731 m、R² 为 0.817；在 CP XY 均值为中心加入径向二次项后，系数为 `+0.3139 m/(100 m)²`，RMSE 降至 0.0379 m、R² 为 0.991。中心偏负、外侧趋正，呈显著碗/穹顶型高程曲率信号。该拟合是检查点上的事后诊断，不参与 SfM、Sim(3) 或参数调优；样本数有限，不能据此认定唯一成因。

图中将 22 个独立 CP 的平面坐标置于其均值局部坐标系，以颜色表示对齐后的有符号高程误差，展示中心偏负、外围偏正的空间分布。绘图由 [`plot_aerial_holdout_residuals.py`](scripts/plot_aerial_holdout_residuals.py) 从归档坐标和评估 JSON 生成，可重复执行。

![独立检查点高程残差平面分布](figures/aerial-holdout-residuals.svg)

### Sim(3) 评估修正记录

首轮评估错误地将适用于行向量 `x @ R` 的 `U D Vᵀ` 旋转用于列向量 `R @ x`。对列向量变换 `y=s R x+t`，正确形式为 `R=V D Uᵀ`。修正后 `det(R)=1`，正交性最大误差 `8.9e-16`，GCP 拟合尺度为 103.9531 m/SfM 单位。首轮错误结果 22 CP 的 3D RMSE 为 7.686 m、最大值 11.702 m；该计算可由 [`reproduce_prefx_evaluation.py`](evidence/aerial-pilot/reproduce_prefx_evaluation.py) 重现，保存在 [`checkpoint-evaluation-pre-fix.json`](evidence/aerial-pilot/checkpoint-evaluation-pre-fix.json)，并明确废弃。修正结果在 [`checkpoint-evaluation.json`](evidence/aerial-pilot/checkpoint-evaluation.json)。修正只影响评估后处理；同一最终 SfM 模型被重评，产品源码没有此项变更。

## 第二批方案覆盖缺口

| 方案层级 / 目标 | 本批覆盖 | 尚未覆盖 / 限制 |
|---|---|---|
| A：ETH3D 非 SLAM 多视图核心 | `delivery_area`、`terrains`；`terrains` 三次重复 | 方案提出的其他室外、纹理/结构候选（如 `meadow`、`terrace`、`relief` 等）未纳入；场景多样性仍有限。 |
| B：航拍、高重叠、多相机/空地组合 | HEIG-VD 2019 单相机组、32 图自标定 pilot，32/32 注册 | 没有正式内参/畸变标定；仅一次运行，尚无重复波动统计；不能替代 ISPRS Dortmund Scenario A/B 的五相机或 UAV+地面 block，也没有覆盖完整航带规模。 |
| C：相机模型与畸变专项 | 本批航拍为 Brown/OPENCV 自标定 | 尚无带独立真值的非 SLAM fisheye 摄影集；已有 TUM-VI 鱼眼结果仍属 SLAM/VIO 专项，不能填补这一空缺。 |
| D：退化与压力案例 | MH_05 不放入主成绩 | 本报告未增加 MH_05 新运行；静止段/暗场仍应作为单独压力项。 |
| 其他候选 | 无 | DTU、NAVI、Strecha、Tanks and Temples 等候选未在本批完成实测；不作结论。 |

因此，本报告证明的是两个新增 ETH3D 场景及一个受限航拍 pilot 在目标 SHA 上的端到端结果，不等同于方案完整数据矩阵，也不构成所有相机模型或航拍标定条件的泛化结论。航拍代表性 pilot 的三次重复、已知标定对照和更多户外/低纹理场景应作为后续候选。

## 一手证据归档

- ETH3D 逐图 manifest、命令、构建日志、阶段计时、完整 RSS/磁盘轨迹和评估结果：见 [ETH3D 分项报告的证据目录](../eth3d-second-batch-2026-12-29/README.md#证据目录) 及其 `evidence/`。
- 航拍 pilot 输入、设置、输出、脚本、检查点误差、首次错误评估、事件日志、构建/run 退出码、`/usr/bin/time -v`、GPU 采样、匹配失败清单和分析报告：[`evidence/aerial-pilot/`](evidence/aerial-pilot/)。
- [`SHA256SUMS`](evidence/aerial-pilot/SHA256SUMS) 有 30 条记录，覆盖除校验表自身外的全部 30 个归档文件（该目录共 31 个文件）；在 `evidence/aerial-pilot/` 目录运行 `sha256sum -c SHA256SUMS` 可复核。
- 航拍原始 JPEG 未复制进 Git；逐图 SHA、尺寸和来源响应元数据均在 [`input/MANIFEST.json`](evidence/aerial-pilot/input/MANIFEST.json)，点分组与像素观测见 `input/POINT_SPLIT.json` 和 `input/gcp/`。报告归档包含重建/评估所需的小型审计材料和原始日志。
