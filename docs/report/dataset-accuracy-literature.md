# InsightAT 相关数据集的公开精度文献

检索日期：2026-12-30（北京时间）。只收录本次读到原文表格、正文或官方评测页的数字。找不到的写“未找到”。不同指标、单位、对齐方式和传感器配置的数字并列列出，不把它们说成同一口径。

本项目已写入 `main` 文档的数字和评分口径见文末对照。对照只引用当前仓库里能找到的报告。

## 检索范围

覆盖数据集：

- TUM RGB-D：`fr1_xyz`、`fr1_desk`、`fr1_room`
- TUM-VI：`room1`、`room2`、`room4`、`room6`
- EuRoC MAV：11 条序列。当前 `main` 文档里有精度数字的是 `V1_01` 抽帧
- ETH3D：文献表覆盖本项目用过的 high-res 场景 `office`、`pipes`、`terrains`、`courtyard`、`facade`、`delivery_area`。当前 `main` 文档里有位姿数字的是 `office`、`courtyard`、`facade`。ETH3D SLAM 基准是另一套序列，单独说明

优先方法：ORB-SLAM、ORB-SLAM2、ORB-SLAM3、DSO、LSD-SLAM、VINS-Mono、COLMAP。同表里常见的对照方法一并收录。

读过的主要来源：

| 来源 | 年份 | 链接 |
| --- | --- | --- |
| Sturm 等，A Benchmark for the Evaluation of RGB-D SLAM Systems | 2012 | https://jsturm.de/publications/data/sturm12iros.pdf |
| TUM RGB-D 评测脚本说明 | 官方页 | https://cvg.cit.tum.de/data/datasets/rgbd-dataset/tools |
| Mur-Artal 等，ORB-SLAM: a Versatile and Accurate Monocular SLAM System | 2015 | https://arxiv.org/abs/1502.00956 |
| Mur-Artal、Tardós，ORB-SLAM2 | 2017 | https://arxiv.org/abs/1610.06475 |
| Mur-Artal、Tardós，Visual-Inertial Monocular SLAM with Map Reuse | 2017 | https://arxiv.org/abs/1610.05949 |
| Campos 等，ORB-SLAM3 | 2021（arXiv 2020） | https://arxiv.org/abs/2007.11898 |
| Engel 等，LSD-SLAM | 2014 | https://jakobengel.github.io/pdf/engel14eccv.pdf |
| Engel 等，Large-Scale Direct SLAM with Stereo Cameras | 2015 | https://jakobengel.github.io/pdf/engel2015_stereo_lsdslam.pdf |
| Engel 等，DSO: Direct Sparse Odometry | 2016/2017 | https://arxiv.org/abs/1607.02565 |
| Gao 等，LDSO | 2018 | https://arxiv.org/abs/1808.01111 |
| Qin、Li、Shen，VINS-Mono | 2018 | https://arxiv.org/abs/1708.03852 ；IEEE TRO 页面表格单元格未能读出 |
| Schubert 等，The TUM VI Benchmark | 2018 | https://arxiv.org/abs/1804.06120 |
| von Stumberg 等，VI-DSO | 2018 | https://arxiv.org/abs/1804.05625 |
| Delmerico、Scaramuzza，A Benchmark Comparison of Monocular Visual-Inertial Odometry Algorithms for Flying Robots | 2018 | https://rpg.ifi.uzh.ch/docs/ICRA18_Delmerico.pdf |
| Whelan 等，ElasticFusion，IJRR | 2016 | https://www.imperial.ac.uk/media/imperial-college/research-centres-and-groups/dyson-robotics-lab/twhelan_etal_ijrr2016.pdf |
| Dai 等，BundleFusion | 2017 | https://arxiv.org/abs/1604.01093 |
| Liu 等，RKD-SLAM（Robust Keyframe-based Dense SLAM） | 2017 预印本 | https://arxiv.org/abs/1711.05166 |
| Schöps 等，BAD SLAM | 2019 | https://openaccess.thecvf.com/content_CVPR_2019/papers/Schops_BAD_SLAM_Bundle_Adjusted_Direct_RGB-D_SLAM_CVPR_2019_paper.pdf |
| Teed、Deng，DROID-SLAM | 2021 | https://arxiv.org/abs/2108.10869 |
| Lösch 等，Converting Depth Images and Point Clouds for Feature-Based Pose Estimation | 2023 | https://arxiv.org/abs/2310.14924 |
| Schönberger、Frahm，Structure-from-Motion Revisited（COLMAP） | 2016 | https://openaccess.thecvf.com/content_cvpr_2016/papers/Schonberger_Structure-From-Motion_Revisited_CVPR_2016_paper.pdf |
| Schöps 等，ETH3D MVS benchmark | 2017 | https://openaccess.thecvf.com/content_cvpr_2017/papers/Schops_A_Multi-View_Stereo_CVPR_2017_paper.pdf |
| ETH3D high-res 排行榜，训练集，accuracy，容差 2 cm | 2026-12-30 读取 | https://www.eth3d.net/high_res_multi_view.php?metric=accuracy&set=training&tolerance_id=2 |
| ETH3D SLAM 排行榜，SE(3) ATE | 2026-12-30 读取 | https://www.eth3d.net/slam_benchmark?metric=se3_ate_rmse |
| Pan 等，Global Structure-from-Motion Revisited（GLOMAP） | 2024 | https://arxiv.org/abs/2407.20219 |
| WebSfM 预印本 | 2026 | https://arxiv.org/abs/2612.31255 |

未采用：第三方排行榜、博客、未能打开表格单元格的转述。搜索摘要里出现过的 VINS-Mono 原表数字彼此矛盾，没有写入。

### 计数规则

一条记录 = 一个方法 × 一条序列 × 一个指标，并且能指到论文表号或官方页。失败（×）和“未找到”不计。后文只转引、数字相同的，记在原始出处，不重复计数。同一方法被另一篇论文重跑、数字不同的，另计。

## 口径先说明

本项目评分：相机中心位置，一次 Sim(3)，单位最后换成 mm。真值只用于评分。

TUM RGB-D 官方 ATE（Sturm 等，2012，第 VII-B 节）：先用 Horn 刚体变换对齐，再取平移 RMSE，单位 m。官方脚本 `evaluate_ate.py` 默认 `--scale 1.0`、`--max_difference 0.02`。单目论文常常另外做 7 自由度相似变换。这两种对齐不能直接当成同一个数。

TUM-VI（Schubert 等，2018，式 6）：ATE 是 SE(3) 对齐后的位置 RMSE，单位 m。room 序列全程有真值；其他多数序列只有开头和结尾。

ORB-SLAM3（第 VII 节）：纯单目用 Sim(3) 对齐，其余传感器配置用 SE(3)。EuRoC 表默认对 processed ground truth、全帧轨迹；脚注标明 raw ground truth、只评关键帧、或由 ORB-SLAM3 作者重跑。

DSO 原文：EuRoC 的 \(e_{ate}\) 是 Sim(3) 对齐后的平移 RMSE，但逐序列数字只在图里，没有数值表。

ETH3D high-res 官方指标是点云 accuracy / completeness / F1，不是位姿 ATE。GLOMAP 在 ETH3D DSLR 上报告的是相对位姿误差的 AUC。WebSfM 报告的是相似变换后的相机中心**中位**误差。这三者和本项目的位置 RMSE 不是同一指标。

## TUM RGB-D

### fr1_xyz、fr1_desk、fr1_room

ORB-SLAM 2015，Table III。单目。关键帧轨迹 ATE RMSE，单位 cm。ORB-SLAM、PTAM、LSD-SLAM 用相似变换（尺度未知）；RGB-D SLAM 括号外是刚体对齐，括号内是 7 自由度。每条序列 5 次取中位。论文写明丢掉了含强旋转、无纹理或无运动的序列，因此本表没有 `fr1_room`。

| 序列 | 方法 | 数值 cm | 单目 | 对齐 |
| --- | --- | ---: | --- | --- |
| fr1_xyz | ORB-SLAM | 0.90 | 是 | Sim(3) / 7 DoF |
| fr1_xyz | PTAM | 1.15 | 是 | Sim(3) / 7 DoF |
| fr1_xyz | LSD-SLAM | 9.00 | 是 | Sim(3) / 7 DoF；丢掉前 10 个关键帧 |
| fr1_xyz | RGB-D SLAM | 1.34（1.34） | 否，RGB-D | 刚体（7 DoF） |
| fr1_desk | ORB-SLAM | 1.69 | 是 | Sim(3) / 7 DoF |
| fr1_desk | PTAM | × | 是 | 跟踪失败，不计 |
| fr1_desk | LSD-SLAM | 10.65 | 是 | Sim(3) / 7 DoF |
| fr1_desk | RGB-D SLAM | 2.58（2.52） | 否，RGB-D | 刚体（7 DoF） |
| fr1_room | 上列方法 | 未找到 | — | 论文未列入该序列 |

ORB-SLAM2，Table III。RGB-D。Translation RMSE，单位 m。表旁没有写 Sim(3) 还是 SE(3)。`fr1/xyz` 不在这张表里，表里有的是 `fr2/xyz`。

| 序列 | ORB-SLAM2 | ElasticFusion | Kintinuous | DVO SLAM | RGB-D SLAM |
| --- | ---: | ---: | ---: | ---: | ---: |
| fr1/desk | 0.016 | 0.020 | 0.037 | 0.021 | 0.026 |
| fr1/room | 0.047 | 0.068 | 0.075 | 0.043 | 0.087 |
| fr1/xyz | 未找到 | 未找到 | 未找到 | 未找到 | 未找到 |

ElasticFusion IJRR 2016，Table 2。RGB-D。ATE RMSE，单位 m。论文写该指标来自 Sturm 等 2012，按时间戳关联。表注写明使用每条序列各自的最佳参数。表内没有再写对齐自由度。

| 序列 | ElasticFusion RMSE |
| --- | ---: |
| freiburg1 xyz | 0.011 |
| freiburg1 desk | 0.020 |
| freiburg1 room | 0.068 |

DROID-SLAM，Table 4。除表注外均为单目视频。ATE，单位 m。论文写主要用 ATE，表注没有写 Sim(3) 或 SE(3)。DeepTAM 用 RGB-D。TartanVO 用真值给相对位姿定尺度。

| 方法 | fr1 xyz | fr1 desk | fr1 room | 单目 |
| --- | ---: | ---: | ---: | --- |
| ORB-SLAM2 | 0.010 | 0.071 | × | 是 |
| ORB-SLAM3 | 0.009 | 0.017 | × | 是 |
| DeepTAM | 0.036 | 0.053 | 0.239 | 否，RGB-D |
| TartanVO | 0.062 | 0.125 | 0.333 | 是，真值定尺度 |
| DeepV2D | 0.064 | 0.166 | 0.246 | 是 |
| DeepV2D（TartanAir） | 0.150 | 0.652 | 0.776 | 是 |
| DeepFactors | 0.035 | 0.170 | 0.364 | 是 |
| DROID-SLAM | 0.012 | 0.018 | 0.049 | 是 |

ORB-SLAM3 原文没有 TUM RGB-D 的 ATE 表。上表 ORB-SLAM3 一行来自 DROID-SLAM 的单目评测，不是 ORB-SLAM3 论文自己的表。

RKD-SLAM，arXiv:1711.05166，Table III。RGB-D。ATE RMSE，单位 cm。表注没有写对齐自由度。对照列转引既有论文，这里只计作者自己的两列。

| 序列 | 全帧 | 关键帧 |
| --- | ---: | ---: |
| fr1_xyz | 1.0 | 0.7 |
| fr1_desk | 2.5 | 2.1 |
| fr1_room | 14.8 | 13.4 |

BundleFusion，Table 4。RGB-D。ATE RMSE。`fr1/desk` 上 BundleFusion 为 1.6 cm。表内没有 `fr1/xyz`、`fr1/room`。对齐自由度表旁未写。链接：https://arxiv.org/abs/1604.01093 。

BAD SLAM，CVPR 2019，Table 2。ATE RMSE，单位 cm。表注说按 Sturm 等的 ATE。该表只有 `fr1/desk`，没有 `fr1/xyz`、`fr1/room`。BAD SLAM 自己的结果是 1.7 cm；ORB-SLAM2 的 1.6 cm 是转引，不另计。论文后文对自己的新基准写明 SE(3) ATE，Table 2 本身没有重复写对齐自由度。

Lösch 等，IROS 2023，Table V。ORB-SLAM3，把彩色图或深度转换图当作输入。ATE RMSE，单位 cm。11 次取中位。论文写使用 Sturm 等评测的默认实现，即默认不做尺度估计的刚体 ATE。下表只计彩色图这一行。

| 序列 | Color，ATE RMSE cm |
| --- | ---: |
| fr1/xyz | 1.04 |
| fr1/desk | 40.68 |
| fr1/room | 7.30 |

这一行和 DROID-SLAM 里单目 ORB-SLAM3 的 `fr1_desk` 0.017 m 不是同一次实验，也不能和 ORB-SLAM2 RGB-D 的 0.016 m 直接比。

LSD-SLAM 原文第 4.2 节称 Table 9，图注写 Fig. 9。只有 `fr2/desk` 4.52 cm（116 个关键帧）、`fr2/xyz` 1.47 cm（38 个关键帧）。用第一张深度图初始化尺度。`fr1_xyz`、`fr1_desk`、`fr1_room`：未找到。`fr1` 上的 LSD-SLAM 数字只来自 ORB-SLAM 2015 的重跑。

DSO 原文没有这三条 TUM RGB-D 序列的 ATE 表：未找到。

VINS-Mono 原文评测的是 EuRoC 视觉惯性，没有这三条 TUM RGB-D 序列：未找到。

COLMAP 2016 论文的位姿精度只在 Quad 数据集上报告中位距离，没有这三条序列：未找到。

## TUM-VI

room 序列全程在动捕房间内，真值覆盖完整轨迹（Schubert 等，第 V-A 节）。评测默认四分之一分辨率 512×512，默认参数。ATE 为 SE(3)，单位 m。

Schubert 等，Table IV。RMSE ATE，单位 m。

| 序列 | OKVIS | ROVIO | VINS | BASALT | 长度 m |
| --- | ---: | ---: | ---: | ---: | ---: |
| room1 | 0.06 | 0.16 | 0.07 | 0.09 | 146 |
| room2 | 0.11 | 0.33 | 0.07 | 0.07 | 142 |
| room4 | 0.03 | 0.09 | 0.04 | 0.05 | 68 |
| room6 | 0.04 | 0.05 | 0.08 | 0.02 | 67 |

同一论文 Table III。1 秒片段的 RPE RMSE，平移 m / 旋转度。BASALT 没有出现在这张 RPE 表里。

| 序列 | OKVIS | ROVIO | VINS |
| --- | --- | --- | --- |
| room1 | 0.013 m / 0.43° | 0.029 m / 0.53° | 0.015 m / 0.44° |
| room2 | 0.015 m / 0.62° | 0.030 m / 0.67° | 0.017 m / 0.63° |
| room4 | 0.012 m / 0.57° | 0.022 m / 0.61° | 0.015 m / 0.41° |
| room6 | 0.012 m / 0.49° | 0.019 m / 0.50° | 0.014 m / 0.44° |

ORB-SLAM3，Table III。RMS ATE，单位 m。其他系统的数字转引 Schubert 等，不另计。ORB-SLAM3 是 3 次中位。单目惯性和双目惯性按论文第 VII 节用 SE(3)。

| 序列 | ORB-SLAM3 单目惯性 | ORB-SLAM3 双目惯性 |
| --- | ---: | ---: |
| room1 | 0.01 | 0.01 |
| room2 | 0.02 | 0.01 |
| room4 | 0.01 | 0.01 |
| room6 | 0.01 | 0.01 |

ORB-SLAM3，Table IV。四种传感器，3 次中位，单位 m。论文写明：纯单目看起来优于双目，是因为单目按 7 自由度对齐，双目按 6 自由度对齐。

| 序列 | 单目 | 双目 | 单目惯性 | 双目惯性 |
| --- | ---: | ---: | ---: | ---: |
| room1 | 0.042 | 0.077 | 0.009 | 0.008 |
| room2 | 0.026 | 0.055 | 0.018 | 0.012 |
| room4 | 0.046 | 0.071 | 0.009 | 0.008 |
| room6 | 0.043 | 0.063 | 0.006 | 0.006 |

这四条 room 序列上：

- ORB-SLAM、ORB-SLAM2、DSO、LSD-SLAM、COLMAP 的原论文数值表：未找到。
- VINS-Mono 的数字来自 Schubert 等的公开评测，不是 VINS-Mono 自己的论文表。

## EuRoC

EuRoC 没有统一官方排行榜。各论文的对齐、真值版本、关键帧或全帧都不相同。

### ORB-SLAM3，Table II

RMS ATE，单位 m。ORB-SLAM3 为 10 次中位。纯单目 Sim(3)，其余 SE(3)。除脚注外，对 processed ground truth、全帧。

脚注：ORB-SLAM 与 ORB-SLAM-VI 用 raw ground truth，且只评关键帧。VINS-Mono 与 VINS-Fusion 双目惯性由 ORB-SLAM3 作者按默认配置重跑。OKVIS、ROVIO、MCSKF 来自 Delmerico 等。BASALT 只评关键帧。

下表收录指定方法和同表常见对照。`-` 表示论文未给出数值。

| 配置 | 方法 | MH01 | MH02 | MH03 | MH04 | MH05 | V101 | V102 | V103 | V201 | V202 | V203 |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 单目 | ORB-SLAM | 0.071 | 0.067 | 0.071 | 0.082 | 0.060 | 0.015 | 0.020 | - | 0.021 | 0.018 | - |
| 单目 | DSO | 0.046 | 0.046 | 0.172 | 3.810 | 0.110 | 0.089 | 0.107 | 0.903 | 0.044 | 0.132 | 1.152 |
| 单目 | ORB-SLAM3 | 0.016 | 0.027 | 0.028 | 0.138 | 0.072 | 0.033 | 0.015 | 0.033 | 0.023 | 0.029 | - |
| 双目 | ORB-SLAM2 | 0.035 | 0.018 | 0.028 | 0.119 | 0.060 | 0.035 | 0.020 | 0.048 | 0.037 | 0.035 | - |
| 双目 | ORB-SLAM3 | 0.029 | 0.019 | 0.024 | 0.085 | 0.052 | 0.035 | 0.025 | 0.061 | 0.041 | 0.028 | 0.521 |
| 单目惯性 | OKVIS | 0.160 | 0.220 | 0.240 | 0.340 | 0.470 | 0.090 | 0.200 | 0.240 | 0.130 | 0.160 | 0.290 |
| 单目惯性 | ROVIO | 0.210 | 0.250 | 0.250 | 0.490 | 0.520 | 0.100 | 0.100 | 0.140 | 0.120 | 0.140 | 0.140 |
| 单目惯性 | VINS-Mono | 0.084 | 0.105 | 0.074 | 0.122 | 0.147 | 0.047 | 0.066 | 0.180 | 0.056 | 0.090 | 0.244 |
| 单目惯性 | VI-DSO | 0.062 | 0.044 | 0.117 | 0.132 | 0.121 | 0.059 | 0.067 | 0.096 | 0.040 | 0.062 | 0.174 |
| 单目惯性 | ORB-SLAM3 | 0.062 | 0.037 | 0.046 | 0.075 | 0.057 | 0.049 | 0.015 | 0.037 | 0.042 | 0.021 | 0.027 |
| 双目惯性 | VINS-Fusion | 0.166 | 0.152 | 0.125 | 0.280 | 0.284 | 0.076 | 0.069 | 0.114 | 0.066 | 0.091 | 0.096 |
| 双目惯性 | ORB-SLAM3 | 0.036 | 0.033 | 0.035 | 0.051 | 0.082 | 0.038 | 0.014 | 0.024 | 0.032 | 0.014 | 0.024 |

ORB-SLAM2 自己的 Table II 给出的双目数字与上表 ORB-SLAM2 行一致，不另计。该表同时转引 Stereo LSD-SLAM：`V1_01` 0.066、`V1_02` 0.074、`V1_03` 0.089，单位 m。Stereo LSD-SLAM 原文写绝对平移 RMSE 为 6.6 cm、7.4 cm、8.9 cm，并去掉每条轨迹开头和结尾各 150 帧；KITTI 表把 \(t_{abs}\) 定义为 6 DoF 对齐后的绝对 RMSE，EuRoC 正文没有再写一遍对齐。原文：https://jakobengel.github.io/pdf/engel2015_stereo_lsdslam.pdf ，第 IV-A 节。

### 其他原论文

VI ORB-SLAM，Table I。关键帧轨迹 RMSE，单位 m。raw ground truth。主列是系统自己的尺度；另有“用真值尺度缩放”的对照列，论文写明那不是真实系统输出，不计。表旁没有写 Sim(3) 或 SE(3)。`V1_03` 为 ×。ORB-SLAM3 Table II 转引的 ORB-SLAM-VI 行与这里“无 full BA”列一致。

| 序列 | 无 full BA | full BA |
| --- | ---: | ---: |
| V1_01 | 0.027 | 0.023 |
| V1_02 | 0.028 | 0.027 |
| V1_03 | × | × |
| V2_01 | 0.032 | 0.018 |
| V2_02 | 0.041 | 0.024 |
| V2_03 | 0.074 | 0.047 |
| MH_01 | 0.075 | 0.068 |
| MH_02 | 0.084 | 0.073 |
| MH_03 | 0.087 | 0.071 |
| MH_04 | 0.217 | 0.087 |
| MH_05 | 0.082 | 0.060 |

VI-DSO，Table I。左相机，10 次中位，RMSE，单位 m。论文把 RMSE 和另列的 gt-scaled RMSE 分开。gt-scaled 是用真值最优尺度，不是系统自己的尺度。RMSE 列与 ORB-SLAM3 Table II 的 VI-DSO 行一致，主计数放在 ORB-SLAM3 表。

| 序列 | VI-DSO RMSE | gt-scaled |
| --- | ---: | ---: |
| MH1 | 0.062 | 0.041 |
| MH2 | 0.044 | 0.041 |
| MH3 | 0.117 | 0.116 |
| MH4 | 0.132 | 0.129 |
| MH5 | 0.121 | 0.106 |
| V11 | 0.059 | 0.057 |
| V12 | 0.067 | 0.066 |
| V13 | 0.096 | 0.095 |
| V21 | 0.040 | 0.031 |
| V22 | 0.062 | 0.060 |
| V23 | 0.174 | 0.173 |

DSO 原文第 5 节和图 10、图 13：EuRoC 逐序列 \(e_{ate}\) 只有图，没有数值表。上表 DSO 数字来自 ORB-SLAM3 的转引，对齐按 ORB-SLAM3 的单目 Sim(3) 理解，但 ORB-SLAM3 没有说明它是否重新计算了 DSO。

LDSO：EuRoC 结果在图 8、图 9，Sim(3) 对齐后的 RMSE。逐序列数值表：未找到。数值表 Table I 是 KITTI。

VINS-Mono。2017 预印本没有 EuRoC 的 RMSE 数值表。IEEE TRO 2018 页面能看到 “TABLE I RMSE in EuRoC Datasets in Meters”，并写明按 ATE 计算，但表格单元格未能从可读文本中抽出。原表数字：未找到。可核对的是后来论文的重跑或公开评测：ORB-SLAM3 Table II 的作者重跑，Schubert 等在 TUM-VI 上的 VINS，以及下面的 Delmerico 表。

Delmerico、Scaramuzza，ICRA 2018，Table I。只用左目和 IMU。正文写每次试验先做 Sim(3) 轨迹对齐，方法为 [36] Umeyama，再对对齐后的位置算 RMSE。绝对平移 RMSE，单位 m。下表是 Laptop 平台。这是第三方实时回放，不是各方法原论文作者的数字。ORB-SLAM3 Table II 的 OKVIS、ROVIO 与这里 Laptop 列四舍五入后相同，计数只记本表一次。

| 序列 | SVO+MSF | MSCKF | OKVIS | ROVIO | VINS-Mono | VINS-Mono + 回环 | SVO+GTSAM |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| MH01 | 0.14 | 0.42 | 0.16 | 0.21 | 0.27 | 0.07 | 0.05 |
| MH02 | 0.20 | 0.45 | 0.22 | 0.25 | 0.12 | 0.05 | 0.03 |
| MH03 | 0.48 | 0.23 | 0.24 | 0.25 | 0.13 | 0.08 | 0.12 |
| MH04 | 1.38 | 0.37 | 0.34 | 0.49 | 0.23 | 0.12 | 0.13 |
| MH05 | 0.51 | 0.48 | 0.47 | 0.52 | 0.35 | 0.09 | 0.16 |
| V101 | 0.40 | 0.34 | 0.09 | 0.10 | 0.07 | 0.04 | 0.07 |
| V102 | 0.63 | 0.20 | 0.20 | 0.10 | 0.10 | 0.06 | 0.11 |
| V103 | × | 0.67 | 0.24 | 0.14 | 0.13 | 0.11 | × |
| V201 | 0.20 | 0.10 | 0.13 | 0.12 | 0.08 | 0.06 | 0.07 |
| V202 | 0.37 | 0.16 | 0.16 | 0.14 | 0.08 | 0.06 | × |
| V203 | × | 1.13 | 0.29 | 0.14 | 0.21 | 0.09 | × |

DROID-SLAM 附录 Table 5。双目。ATE，单位 m。表注没有写对齐自由度。论文写双目可以恢复尺度。

| 序列 | DROID-SLAM 双目 |
| --- | ---: |
| MH01 | 0.015 |
| MH02 | 0.013 |
| MH03 | 0.035 |
| MH04 | 0.048 |
| MH05 | 0.040 |
| V101 | 0.037 |
| V102 | 0.011 |
| V103 | 0.020 |
| V201 | 0.018 |
| V202 | 0.015 |
| V203 | 0.017 |

DROID-SLAM Table 3。单目。ATE，单位 m。表注没有写对齐自由度。下表只计 DROID 自己的行。同表 ORB-SLAM3、DSO 与 ORB-SLAM3 Table II 一致，不另计。

| 序列 | DROID-SLAM 单目 |
| --- | ---: |
| MH01 | 0.013 |
| MH02 | 0.014 |
| MH03 | 0.022 |
| MH04 | 0.043 |
| MH05 | 0.043 |
| V101 | 0.037 |
| V102 | 0.012 |
| V103 | 0.020 |
| V201 | 0.017 |
| V202 | 0.013 |
| V203 | 0.014 |

COLMAP、LSD-SLAM 单目：EuRoC 位姿 RMSE 原论文数值表未找到。Stereo LSD-SLAM 只报告了 `V1_01` 到 `V1_03`。

## ETH3D

ETH3D 2017 论文规定的官方评测是重建点云相对激光扫描的 accuracy 和 completeness。论文把图像配准到激光扫描，训练场景因此有相机位姿，但 high-res 排行榜不公布位姿 RMSE。

### 官方 high-res 排行榜

读取时间：2026-12-30。训练集，accuracy，容差 2 cm。数值是百分比，越大越好。这不是相机位置误差。

| 场景 | COLMAP_ROB accuracy % |
| --- | ---: |
| courtyard | 88.98 |
| delivery_area | 92.86 |
| facade | 72.17 |
| office | 94.11 |
| pipes | 97.77 |
| terrains | 93.60 |

ORB-SLAM、DSO、LSD-SLAM、VINS-Mono 在这些 high-res 场景上的位姿 ATE：未找到。

### GLOMAP，Table 3

ETH3D MVS DSLR。无序图像，指标是图像对相对旋转和平移误差的 AUC，不是位置 RMSE。数值越大越好。

| 场景 | AUC@1° GLOMAP | AUC@1° COLMAP | AUC@3° GLOMAP | AUC@3° COLMAP | AUC@5° GLOMAP | AUC@5° COLMAP |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| courtyard | 87.8 | 87.3 | 95.9 | 95.8 | 97.6 | 97.5 |
| delivery_area | 92.8 | 92.3 | 97.6 | 97.4 | 98.6 | 98.5 |
| facade | 91.1 | 90.3 | 97.0 | 96.7 | 98.2 | 98.0 |
| office | 59.6 | 45.2 | 81.8 | 56.5 | 88.6 | 59.9 |
| pipes | 89.8 | 86.3 | 96.6 | 95.4 | 98.0 | 97.3 |
| terrains | 82.2 | 81.9 | 93.7 | 93.6 | 96.2 | 96.1 |

### WebSfM 预印本，Table 2

2026-12-18。相机中心误差，单位 mm。先做 7 参数相似变换。报告的是各工具多次运行的中位误差的中位数，不是 RMSE。偏离中位误差 5 倍以上的相机不计入该中位数。预印本，开发集场景。

| 场景 | WebSfM | COLMAP | Metashape |
| --- | ---: | ---: | ---: |
| courtyard | 5.18 | 32.9 | 5.06 |
| delivery_area | 2.16 | 27.1 | 1.40 |
| office | 2.29 | 10.4 | 2.56（5 次中 2 次失败，失败次未计入） |
| pipes | 1.45 | 4.73 | 1.08 |

`facade`、`terrains`：该表未找到。

### ETH3D SLAM 基准

官方页使用 SE(3) 或 Sim(3) 对齐后的 ATE RMSE，单位 cm，超过 10 记为 fail。序列是 `table`、`desk`、`cables` 等，没有 `office`、`pipes`、`terrains`、`courtyard`。这些 high-res 场景在 SLAM 基准上：未找到。该排行榜数字不并入本项目场景。

## 与本项目已有数字的口径对照

下面的项目数字来自当前 `main` 上的实验报告。单位写成 mm，便于阅读；文献表保持原文单位。视频流、TUM RGB-D 全帧、`MH_05`、`pipes`、`terrains`、`delivery_area` 的后续评测不在这份 `main` 文档里，这里不引用那些数字。

| 本项目结果 | 项目口径 | 文献里最近的数字 | 口径差异 |
| --- | --- | --- | --- |
| TUM-VI room1 最终位置 RMSE 4.85 mm | 相机中心，一次 Sim(3)，mm。见 [room1/room2 最终优化实验](fisheye-room2/fisheye-final-refinement-experiments.md) | ORB-SLAM3 单目 room1 0.042 m；VINS 0.07 m；ORB-SLAM3 单目惯性 0.01 m | 文献单目 0.042 m 也是 Sim(3)，但是在线 SLAM，不是离线全帧 SfM。VIO 数字是 SE(3)，还用了 IMU |
| TUM-VI room2 最终 4.52 mm | 同上 | ORB-SLAM3 单目 0.026 m；VINS 0.07 m | 同上 |
| TUM-VI room4 隔帧最终 4.82 mm | Sim(3)，mm。见 [room4/room6 报告](fisheye-room4-room6/fisheye-room4-room6-experiments.md) | ORB-SLAM3 单目 0.046 m；OKVIS 0.03 m | 文献是全序列 VIO 或鱼眼 SLAM。项目这次是隔帧输入 |
| TUM-VI room6 隔帧最终 4.44 mm | 同上 | ORB-SLAM3 单目 0.043 m；BASALT 0.02 m | 同上 |
| TUM `fr1_xyz`、`fr1_desk`、`fr1_room` | 当前 `main` 文档没有这三条的位姿 RMSE。12 月 27 日针孔评测写明未纳入 `fr1_xyz` | 上文 TUM RGB-D 表 | 文献数字可以当作以后评测的参照，现在没有本仓库结果可并列 |
| EuRoC `V1_01` 抽 120 张，A 为 33.53 mm，B–F 共同影像为 36.37 mm | 最小二乘 Sim(3)，mm。见 [针孔评测](pinhole-refinement/pinhole-refinement-experiments.md) | ORB-SLAM3 单目全序列 0.033 m；双目 ORB-SLAM2 0.035 m；VINS-Mono 重跑 0.047 m | 项目是抽帧 SfM。文献是全序列 SLAM/VIO |
| ETH3D office，已知内参，相似变换后 5.948–6.505 mm | 见 [评审修复报告](calibrated-sfm-review-fixes/README.md)。较早针孔评测的共同影像 office 为 5.84 mm，输入和流程不同 | WebSfM 预印本 COLMAP 中位误差 10.4 mm | 一个是 RMSE，一个是中位误差 |
| ETH3D courtyard、facade，针孔评测共同影像 B 为 13.52 mm、16.37 mm | Sim(3)，mm。见 [针孔评测](pinhole-refinement/pinhole-refinement-experiments.md) | WebSfM 预印本 courtyard 的 COLMAP 中位 32.9 mm；GLOMAP/COLMAP 的 AUC | 中位误差和 AUC 都不是位置 RMSE |

可以共用的只有很粗的一层：都在比较相机位置和某种参考。对齐自由度、RMSE 还是中位数、是否用深度或 IMU、是否全帧、真值是动捕还是外部参考，这些不同时，数字不能直接说成谁更准。

## 局限

- VINS-Mono TRO 2018 Table I 的逐序列数字没有从原文读出，因此没有收录。后来论文的重跑已经标明出处。
- DSO 和 LDSO 原文的 EuRoC 结果是图，不是数值表。表中的 DSO 数字来自 ORB-SLAM3 的转引。
- 多篇 RGB-D 论文只写 ATE 或 translation RMSE，没有在表旁写 Sim(3) 还是 SE(3)。这些条目按原文保留，没有补写成某一种对齐。
- DROID-SLAM 的 TUM 和 EuRoC 表没有写对齐自由度。
- ORB-SLAM3 论文没有 TUM RGB-D 表。单目 ORB-SLAM3 的 fr1 数字来自 DROID-SLAM。
- ETH3D 官方榜不是位姿榜。能找到的相机位置数字来自论文和一篇 2026 年预印本，指标仍不是本项目的 RMSE。
- WebSfM 是预印本。它的 office 中位数不能和本项目 office RMSE 直接相减。
- 文末对照只覆盖当前 `main` 文档里已有的项目数字。其他分支上的视频和后续评测要另找对应报告。
- 排行榜会更新。文中的 COLMAP_ROB 百分比是 2026-12-30 读取的训练集、2 cm 容差页面。
- 没有重跑任何系统。文献数字是原作者或明确写出的第三方评测，硬件、实时性和运行次数各不相同。

## 有出处的数值记录条数

按上面的计数规则，失败和未找到不计，转引不重复计：

| 数据集 | 条数 |
| --- | ---: |
| TUM RGB-D（fr1_xyz、fr1_desk、fr1_room） | 55 |
| TUM-VI（room1、room2、room4、room6） | 64 |
| EuRoC | 234 |
| ETH3D（上述 6 个 high-res 场景） | 54 |

TUM RGB-D 的 55 条包括：ORB-SLAM 2015 的 9 个数值（含 RGB-D SLAM 的 7 自由度列）、ORB-SLAM2 Table III 的 10 个、ElasticFusion Table 2 的 3 个、DROID-SLAM Table 4 的 22 个、RKD-SLAM 自己的 6 个、BundleFusion 的 1 个、BAD SLAM 自己的 1 个、Lösch 等彩色图 ORB-SLAM3 的 3 个。

TUM-VI 的 64 条包括：Schubert Table IV 的 16 个 ATE、Table III 的 24 个 RPE（平移和旋转分计）、ORB-SLAM3 Table III 自己的 8 个、Table IV 的 16 个。

EuRoC 的 234 条包括：ORB-SLAM3 Table II 上表中除 OKVIS、ROVIO 以外的 106 个数值格；Stereo LSD-SLAM 原文的 3 个；VI ORB-SLAM Table I 无 full BA 与 full BA 的 20 个；VI-DSO gt-scaled 的 11 个；Delmerico Laptop 表的 72 个数值格，其中含 OKVIS、ROVIO；DROID-SLAM 双目 11 个、单目 11 个。OKVIS、ROVIO 在 ORB-SLAM3 表中的转引不重复计。VI-DSO 的 RMSE 列已计入 ORB-SLAM3 表。

ETH3D 的 54 条包括：官方 accuracy 6 个、GLOMAP Table 3 中 GLOMAP 与 COLMAP 的 36 个 AUC、WebSfM Table 2 的 12 个中位误差。
