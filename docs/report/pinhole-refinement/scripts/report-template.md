# 针孔相机使用鱼眼重建策略的评测

日期：2026-12-27。[返回报告索引](README.md)。耗时和精度对比见[开发日记](../../journal/2026-12-27-pinhole-refinement-evaluation.md)。

## 1. 结论

当前鱼眼策略可以通过默认关闭的开关用于针孔相机。在本次六个数据集上，主要收益来自增量阶段：直接匹配选图和可拆分的预建轨迹缩短了重建时间，并提高了 ETH3D 多数场景的精度。最终重新注册能纠正个别严重错误的相机，高精度优化在大多数针孔数据上被回滚。建议保留针孔默认流程，将新策略作为可选功能，并搭配针孔默认的 CUDA 几何验证使用。

- **增量阶段：**与原有针孔流程 A 相比，使用 CPU PoseLib 几何验证的新策略 B 在 ETH3D 四个场景的位置 RMSE 分别降低 75.0%、21.2%、12.6% 和 13.3%。EuRoC V1_01 的 RMSE 从 33.53 mm 增至 36.37 mm。六个数据集的重建阶段都更快。
- **几何验证：**CPU PoseLib 几何验证比 CUDA 慢很多。EuRoC V1_03 上，使用 CPU 几何验证的 B 和原有流程 H 都出现了严重发散的相机。新策略搭配 CUDA 几何验证的 G 在该数据集注册了 118/120 张影像，RMSE 为 17.23 mm，原有流程为 20.68 mm。G 在六个数据集上从几何验证到重建结束的总耗时都低于 A。
- **最终重新注册：**五个数据集没有标记任何影像。EuRoC V1_03 标记 5 张，成功重新注册 4 张，RMSE 从 1422.22 mm 降至 29.32 mm，但注册数仍为 97/120。
- **高精度优化：**单独开启时，六个数据集都在第一轮回滚。组合方案只在 EuRoC V1_03 接受了一轮，RMSE 从 29.32 mm 变为 29.26 mm。所有最终阶段都没有增加注册影像。
- **固定内参：**全部主实验输出的内参和畸变与输入一致，最大数值差异不超过 1.2×10⁻¹³。

## 2. 内参和代码适配

“一致畸变内参”理解为使用已知的内参和畸变参数，即很可能是“已知畸变内参”。所有组都输入数据集提供的标定值，使用 `--fix-intrinsics` 固定焦距、主点和畸变，不做自标定。无畸变针孔相机表示为畸变系数为零的 Brown 模型。

内部 Brown 模型的切向畸变系数与 OpenCV 互换：内部 `p1` 等于 OpenCV `p2`，内部 `p2` 等于 OpenCV `p1`。EuRoC 的 OpenCV 系数为 `k1=-0.28340811`、`k2=0.07395907`、`p1=0.00019359`、`p2=0.0000176187114`，写入项目时交换了两个切向系数。用 100 个归一化坐标点检查，交换后的投影与 OpenCV 完全一致。

实验基于 `cursor/fisheye-final-refinement-ef3f` 的 `0fff148`，在独立分支 `cursor/pinhole-refinement-eval-b235` 上提交了适配 `fff80bb`。原实现的最终阶段只接受全鱼眼预建轨迹项目。适配在 `isat_tracks` 和 `isat_incremental_sfm` 中增加了默认关闭的 `--pinhole-direct-match`：

- `isat_tracks` 同时使用 `--hierarchical-uf --pinhole-direct-match`，为针孔项目生成分层轨迹、分量标签和已验证的直接匹配图。
- `isat_incremental_sfm` 使用 `--track-mode prebuilt --logical-tracks --pinhole-direct-match`，启用直接匹配选图、逻辑轨迹拆分合并，并允许最终重新注册和高精度优化。
- 最终阶段的 PnP 对无畸变相机使用 PoseLib 针孔模型，对有畸变相机使用 PoseLib OpenCV 模型；相对位姿重新估计使用支持多种相机模型的标定接口。
- 该开关只接受全部为 Brown 模型的预建轨迹项目。鱼眼项目不传此开关，沿用原有路径。

最终 PnP 使用的 PoseLib OpenCV 模型不包含 `k3`，本次数据的 `k3` 均为零。三角化、重投影检查和 BA 仍使用项目自身的相机模型。开关目前只加入了上述两个命令行程序，没有接入 `isat_sfm` 的一键流程。所有阈值沿用鱼眼实现，没有根据真值调整。

## 3. 数据集

全部数据来自 recon 已有的公开数据集，本次没有下载。共 411 张影像，其中 405 张有真值。

{{datasets}}

![六个数据集的示例影像](figures/dataset-samples.png)

ETH3D office 和 kicker 为室内场景，courtyard 和 facade 为室外场景，影像无时间顺序。使用已去畸变的影像，将长边缩小到 1600 px，内参按实际宽高比例缩放。相同内参的影像共用一个相机。原始数据位于 `/home/recon/data/00scene/sfm/eth3d/raw/`。

EuRoC V1_01_easy 和 V1_03_difficult 使用 cam0 的原始灰度影像，保留径向和切向畸变。按时间顺序在整段序列上均匀抽取 120 张，包括首尾影像。抽样只依据时间。V1_03 的运动更快，影像更模糊。原始数据位于 `/home/recon/vrdata2/000_open_datasets/slam_dataset/EurocDataset/extracted/`。EuRoC 真值由机体位姿经外参转换到 cam0；位置做线性插值，旋转做球面插值，超出真值时间范围或相邻真值间隔大于 20 ms 的影像不参与精度评估。

TUM RGB-D fr1 xyz 未纳入实验，因为无法确定本地影像对应的标定参数。真值单独保存在各数据集的 `evaluation/ground_truth.json`，只在重建结束后用于评估。

## 4. 实验设置

每个数据集的所有组共享影像、特征和描述子匹配。两种几何验证都使用 16 px 阈值和至少 10 个内点。原有针孔流程默认使用 CUDA 几何验证；鱼眼流程使用 CPU 的 `isat_geo --backend poselib`。

| 组别 | 重建方法 | 几何验证 |
|---|---|---|
| A | 原有针孔流程，普通并查集预建轨迹，使用修改前的程序 | CUDA |
| B | 新策略增量部分：直接匹配选图、分层预建轨迹、逻辑拆分合并 | CPU PoseLib |
| C | B 的检查点上只做最终重新注册 | CPU PoseLib |
| D | B 的检查点上只做高精度优化 | CPU PoseLib |
| E | B 的检查点上先重新注册，再做高精度优化 | CPU PoseLib |
| F | B 的检查点上只增加一次全局 BA | CPU PoseLib |
| G | 与 B 相同的新策略增量部分 | CUDA |
| H | 与 A 相同的原有针孔流程 | CPU PoseLib |

C–F 从另一次保存检查点的 B 运行重放。表中的 B 是不保存检查点的独立计时运行。各组自动选择初始像对。ETH3D 四个场景中，各组选择的初始像对相同；EuRoC 两段序列中，不同组选择了不同的初始像对。主实验随机种子为 1，重建阈值使用默认值。

机器为 {{cpu}}（{{cpus}} 个逻辑 CPU）和 {{gpu}}。为与另一个工作区共享机器，所有实验串行运行，限制为 4 个线程，进程优先级为 `nice 10`。主实验每种配置运行一次，另在 office 和 EuRoC V1_01 上重复运行。

### 评估指标

每个结果独立用最小二乘 Sim(3) 将相机中心对齐到真值，计算位置误差。旋转误差先根据相机朝向估计一个全局旋转，再计算各影像的角度差。另在 A–F 共同注册且有真值的影像上重新对齐比较。发散相机保留在主指标中。

重投影误差根据输出的三维点和观测重新计算。耗时为进程墙钟时间，内存为 `/usr/bin/time -v` 记录的最大驻留内存，不包含显存。C–F 的重建耗时为 B 的耗时加重放最终阶段的耗时，内存取两者最大值，因此包含重放进程的启动和读写开销。

CUDA 几何验证与描述子匹配在同一个进程中运行，其耗时取该进程内部记录的几何验证时间。共享前端耗时包括创建项目、特征提取和描述子匹配；描述子匹配耗时为合并进程耗时减去 CUDA 几何验证时间。CUDA 几何验证的内存无法与该合并进程分开，全流程峰值内存使用合并进程的峰值。

## 5. 结果

### 5.1 注册数和位置精度

下表每格为“注册数 / 位置 RMSE（mm）”。

{{overview}}

![精度、耗时和内存对比](figures/comparison.png)

前五个数据集中，所有组注册的影像数量相同。kicker 的 `DSC_6487.png` 在所有组中都未注册。EuRoC V1_03 上，A、G、H 注册 118 张，B–F 注册 97 张。

A–F 共同影像上的位置 RMSE（mm）：

{{common}}

![逐影像位置误差](figures/per-image-errors.png)

图中为各结果独立做 Sim(3) 对齐后的逐影像位置误差。B 与 E 在前五个数据集上基本重合。EuRoC V1_03 的 B 因少数发散相机导致整体对齐偏移。

EuRoC V1_01 所有组的旋转误差中位数都在 1.66°–1.72° 之间，高于 ETH3D。相邻抽样影像之间的相对旋转误差中位数，A 为 0.426°，B 为 0.439°。各组都存在这一现象，本次没有进一步确定其原因。

### 5.2 几何验证的交叉对照

{{cross}}

![两种重建方法与两种几何验证的交叉对比](figures/geometry-cross-comparison.png)

在相同几何验证下，新策略在 office、kicker、courtyard 上降低了位置误差。facade 上，H 的 16.28 mm 与 B 的 16.37 mm 接近，说明 facade 上 B 相对 A 的改善主要与几何验证有关。EuRoC V1_01 上，新策略在两种几何验证下都略差于原有流程。

EuRoC V1_01 的 B 输出 11023 个三维点，A 输出 14335 个；G 输出 14859 个。该序列使用 CPU 几何验证时，原有流程 H 也只有 11128 个三维点。

### 5.3 EuRoC V1_03 的发散相机

B 有 3 张影像（索引 59、73、95）的相机中心严重偏离，H 有 2 张（索引 4、91）。这些相机使最小二乘对齐整体偏移，因此表中大多数影像的误差都显得很大。仅在事后评估中，用稳健对齐找出这些影像并排除后，B 其余 90 张影像的 RMSE 为 21.20 mm，H 其余 112 张为 24.96 mm。这个排除结果只用于分析，主表仍包含全部影像。

B 自动选择的初始像对为 (95, 73)，这两张影像最终都发散了。这与初始化不佳的可能性相符，但本次没有固定初始像对来单独验证。两种重建方法在 CPU 几何验证下都出现了发散，而 CUDA 几何验证下的 A 和 G 都没有出现，说明该问题与这组几何验证结果或由其产生的初始化有关。

C 重新注册了索引 59、73、93、95 的影像。索引 112 的影像两次重新注册都因内点或覆盖不足而失败，E 中该影像的位置误差为 173.74 mm。重新注册后的全局 BA 因留出观测误差增大而回滚，重新注册得到的位姿被保留。在共同的 93 张影像上，A 的 RMSE 为 16.33 mm，仍低于 E 的 29.26 mm。

EuRoC V1_03 的 B 与保存检查点的另一次运行并不完全相同：B 有 6065 个三维点，检查点有 6581 个。因此 D 和 F 虽然回滚，输出的三维点数仍与 B 不同。

### 5.4 最终阶段

{{refinement}}

重新注册次数按尝试累计。EuRoC V1_03 的 C 和 E 中，两次失败都发生在同一张影像上。

为查明回滚原因，另编译了一个只增加记录的诊断程序，从相同检查点重放 D 和 F。诊断程序不改变验收规则，输出位姿与原实验完全一致。留出观测约占 2%，不参与最终阶段的 BA。

{{diagnostic}}

每次检查中，留出观测的平均误差都增大；除 facade 的 D 外，其余共同观测的平均误差都减小。留出观测中没有超过 4 px 的误差，因此回滚不是少数极端值造成的。增量阶段结束时，留出观测已经参与过重建；最终阶段将它们排除在 BA 之外，三维点只根据其余观测拟合。针孔数据中两视图三维点较多：例如 office 的 3104 个三维点中有 2184 个（70.4%）只有两个观测。对于这样的轨迹，排除一个观测会使该点的约束明显减弱。这是留出误差增大的一个可能原因，本次没有按轨迹长度分别统计留出误差。

被回滚的候选结果没有写出，因此无法判断这些候选结果的相机位置是否更准确。可以确定的是，当前验收条件使高精度优化在这些针孔数据上几乎不改变输出，同时增加了耗时。

### 5.5 耗时和内存

{{resources}}

六个数据集上，B 的重建阶段都比 A 快，缩短 28.0%–77.7%。facade 的 CPU 几何验证用时 20.56 s，CUDA 用时 0.62 s，使 B 从几何验证到重建结束的总耗时超过 A。G 保留 CUDA 几何验证，在 facade 上将该总耗时从 24.16 s 降至 10.75 s。

最终阶段重放耗时为 0.42–2.28 s。重建峰值内存约为 421–518 MiB。高精度优化通常增加数十 MiB；facade 上 B 为 458.4 MiB，E 为 517.6 MiB。

共享前端：

{{preprocessing}}

### 5.6 三维点和轨迹

{{structure}}

EuRoC V1_03 的 G 有一个相机后方观测，重投影 RMSE 为 29.750 px，而其中位数为 0.672 px，说明少数观测的重投影误差很大；其相机位置 RMSE 仍是该数据集中最低的。轨迹拆分和合并次数只统计独立运行的 B 和 G。

## 6. 补充实验

{{supplement}}

4 px 方案和 G-final 都开启重新注册和高精度优化。4 px 方案从 B 的检查点重放，表中只列最终阶段耗时；G-final 是使用 CUDA 几何验证的完整重建。除 EuRoC V1_03 的 4 px 方案外，这些运行的高精度优化都在第一轮回滚。EuRoC V1_03 的 G-final 为 20.40 mm，G 为 17.23 mm；两者是独立的增量重建，G-final 的高精度优化已回滚，因此这一差异来自独立运行的增量结果。

### 重复运行

{{repeats}}

重复运行中，E 为不经过单独检查点的完整运行。完整运行的 E 峰值内存高于主实验中分别测量增量阶段和重放阶段所得的最大值，例如 office 上为 449.3 MiB，主实验 E 为 423.5 MiB。office 上各次精度基本不变。EuRoC V1_01 的 A 在主实验中重建用时 19.40 s、峰值内存 496.5 MiB，两次重复分别为 18.45 s、449.1 MiB 和 24.23 s、450.1 MiB，说明共享机器上的耗时和内存存在波动。

### 忽略畸变的对照

保持 EuRoC 原始影像不变，将畸变系数设为零，重新运行 CPU 几何验证、建轨和新策略增量重建。

{{distortion}}

忽略畸变后两段序列都严重退化，说明带畸变的针孔影像需要使用正确的畸变参数。

## 7. 回归检查

{{regression}}

## 8. 建议和局限

1. 针孔项目若要试用新策略，优先使用 CUDA 几何验证加 `--pinhole-direct-match`。这一组合在六个数据集上都减少了总耗时，精度与原有流程相比大多改善或接近。
2. 最终重新注册适合在可能存在错误位姿时开启。它纠正了 EuRoC V1_03 的发散相机，但没有补回未注册影像。
3. 高精度优化用于针孔相机前，应先检查留出观测的处理方式，例如只对观测数足够的轨迹留出观测，或在评估留出观测时使用一致的三维点估计方式。修改后需要重新比较相机精度。
4. 本次只测试了 26–120 张影像的数据集，EuRoC 使用了较稀疏的抽样。结论适用于已知并固定内参的情况，没有测试自标定、混合相机或更大规模的数据。多数配置只运行一次。

## 9. 复现

实验脚本保存在 [scripts/](scripts/)，按原机器上的绝对路径编写。将脚本复制到 `/home/recon/Git/04jones/insightat-branches/feature-fisheye/pinhole-eval-20261227/` 后，可按以下顺序运行。`build.py` 复用原工作区已有构建中的其他目标文件，只编译改动的文件，输出到独立目录。

```bash
python3 prepare.py eth3d-office eth3d-kicker eth3d-courtyard eth3d-facade euroc-v1-01 euroc-v1-03
python3 build.py
python3 experiment.py
python3 evaluate.py
python3 supplement.py regression
python3 supplement.py supplementary
python3 diagnostic.py build
python3 diagnostic.py diagnostics
python3 diagnostic.py fisheye
python3 analysis.py
python3 tables.py
python3 plot.py
```

针孔新策略的主要命令如下，完整命令记录在 [data/](data/) 各数据集的 `runs.json.gz` 中：

```bash
isat_tracks -i geo/pairs.json -m match -g geo -l images_all.json -o tracks.isat_tracks \
  --min-track-length 2 --num-threads 4 --hierarchical-uf --pinhole-direct-match

isat_incremental_sfm -t tracks.isat_tracks -p images_all.json -m geo/pairs.json -g geo \
  -f feat -o out --fix-intrinsics --ba-threads 4 --random-seed 1 \
  --track-mode prebuilt --logical-tracks --pinhole-direct-match \
  --final-reregistration on --high-precision-refinement on
```

## 10. 完整精度数据

{{accuracy}}
