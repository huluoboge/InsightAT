# 针孔针对性评测：阶段 0、1A 与定向诊断

日期：2026-12-29（Asia/Shanghai）
目标：`feature/pinhole`，commit `4565870fb0caa60f3825175b980c8ea830f9c661`（包含 PR #27 合入提交）
对照：`main`，commit `877d279ba7352458cfec7f22a43df2a7a3d6d75d`
评测机器：recon，Ubuntu 22.04 / Linux 6.8.0-124-generic

## 摘要

本报告整合阶段 0、阶段 1A 的有限同机对照、feature-only 后续诊断，以及针孔相机标定核实。`feature/pinhole` 是被测和后续迭代目标；`main` 仅保留已经执行的有限对照，不再为其分配额外评测资源。本轮没有全量下载，不涉及 ETH3D 全部 13 景或 11 个序列，没有执行阶段 2，没有合并或推送算法改动。

数据代表性边界：主要结论优先依据 WAI office、ETH3D pipes/courtyard 这类非该类 SLAM 序列的图像集。TUM `freiburg1_xyz` 和 EuRoC MH_01/MH_05 均是序列数据；其中 MH_05 另有长静止开头和中段弱光，现将其归为 **SLAM/弱光压力案例**，只用于描述该输入及已有诊断，不用它单独决定通用特征门槛或主要稳定性结论。当前测试没有航拍静态照片数据覆盖，因此对该类输入的泛化仍无证据；这份缺口应由后续提供/指定的数据补齐，不在本任务中下载或启动大规模新数据。

主要结论：

- 主要图像集证据：WAI office 的失败未排序输入在 `main` 上是 7/26，在目标分支上为 26/26；文件名排序时两边均为 26/26。目标分支 ETH3D pipes 14/14、courtyard 38/38 注册。TUM `freiburg1_xyz` 是序列数据，目标分支 798/798 注册；全长与 `main` 相比位置 RMSE 从 0.01156 m 到 0.01251 m、旋转 RMSE 从 2.194° 到 2.108°，仅作为序列结果单列，不构成普遍优劣结论。
- 未知内参 MH_05_difficult cam0 全序列在目标分支只注册 248/2273。固定官方标定后注册 1860/2273（81.8%），评估覆盖 1808 帧时位置 RMSE 0.04021 m、旋转 RMSE 0.579°。固定标定明显改变这一 SLAM 压力案例的结果，但仍有 413 帧未注册；它不代表一般图像集或通用稳定性。
- 对 MH_05 的 413 个漏帧，final-refinement 的隔离插桩记录到全部有有限 PnP pose；然而 4 px 内点仅 4–29 个，没有一帧达到当前 30 个接受条件。中段 1166–1484 的 319 帧中，301 帧低于 8 个内点网格。离线同段比较显示低覆盖组的候选数和网格覆盖更少，但内点比例并不更低；尚不能把问题唯一归因于错配、track 错误、视角几何或绝对门槛，**没有足够证据提交源码修复或降低阈值**。按本轮代表性范围调整，不继续 MH_05 的昂贵根因或阈值试验。
- MH_01_easy 全序列 matcher 内存问题仍未解决。原始全序列运行和唯一变量为 block size 500 的配置诊断都触发 RSS 保护；后者峰值 10,244.6 MiB，未进入 SfM 注册/精度评估。受控小样本把 pair-list/PairTask 常驻集与 block pipeline 分开测量，但不能将 full-run 约 10 GiB 峰值精确分摊至单一数据结构。
- EuRoC MH_05 cam0 是**针孔投影、带非零径向和切向畸变**，不是无畸变 pinhole。官方标定文件完整传入，并以 fixed 模式运行；程序的 Brown/OpenCV 路径能够表达并消费这组系数。本次不是“只固定 K”。
- 所谓“特征预算矩阵”目前仍是待测方案，而非本轮实测矩阵。本轮没有把其候选档位、先前 office 的多旋钮成功跑或配置提案冒充成一个因素隔离的预算评测；未来应在 feature 分支单独安排小范围、明确单变量的预算实验。

## 1. 范围和执行约束

### 1.1 被测目标、对照和评测范围

被测目标为 `feature/pinhole` SHA `4565870fb0caa60f3825175b980c8ea830f9c661`。核对时该提交包含期望的 PR #27 合入；其父 `main` 提交为 `877d279ba7352458cfec7f22a43df2a7a3d6d75d`。原始本地 checkout 当时为 `main`，SHA `0c2492586a029be75ef731465ee4c660bc0e0210`，比当时远端 `main` 落后 49 个提交；评测按远端精确 SHA 在独立 worktree/build 执行，未改动用户工作树。

`main` 对照只包含：

- WAI office，失败未排序与文件名排序两种输入；
- ETH3D WAI pipes 与 courtyard；
- TUM RGB-D `freiburg1_xyz` 前 120 帧冒烟和完整 798 帧。

在用户澄清后没有再启动 MH_01 或 MH_05 的 `main` 运行。EuRoC 序列只评估 `feature/pinhole`。本轮没有扩至 13 景/11 序列，没有启动阶段 2，没有下载新数据、没有删除或覆盖旧数据/结果。

数据代表性与结论边界：

| 类别 | 本轮数据 | 解释边界 |
|---|---|---|
| 非 SLAM 序列的图像集 | WAI office、ETH3D pipes、courtyard | 作为主要注册覆盖和同机对照证据；仍只是少数场景，不能单独确定通用特征门槛或跨域稳定性 |
| 序列数据 | TUM `freiburg1_xyz`、EuRoC MH_01_easy | 单独报告序列注册、GT 和资源结果，不与静态场景图像集混为一类 |
| SLAM/弱光压力案例 | EuRoC MH_05_difficult | 开头长静止段、中段弱光；保留已有结果用于刻画该困难序列，不让它单独决定通用特征门槛或主要稳定性结论 |
| 未覆盖 | 航拍静态照片 | 没有注册率、精度或资源证据；需要后续提供/指定适量、可核验真值与相机信息的数据，本轮不下载或启动大规模新数据 |

因此，本报告对 feature/pinhole 的主要结论限定于已测 WAI/ETH3D 图像集和具体参数；航拍静态照片以及更广采集条件的泛化仍是数据缺口。报告没有把 MH_05 的连续漏帧外推成通用稳定性结论。

### 1.2 recon、worktree、build 与硬件

| 项 | 核验值 |
|---|---|
| 主机 | `recon` |
| OS / kernel | Ubuntu 22.04，Linux 6.8.0-124-generic x86_64 |
| CPU | Intel Core i9-10900X，20 逻辑 CPU |
| RAM | 62 GiB（预检时可用约 26 GiB；swap 3.7 GiB 且近满） |
| GPU | NVIDIA GeForce RTX 3090，24,576 MiB VRAM；driver 595.84 |
| 预检活动 SfM/build 进程 | 0 |
| 输出盘 | `/data2`，预检可用约 990 GiB |
| 编译 | Release，GCC 11.4.0、CMake 3.31.3、CUDA Toolkit 12.8；CUDA SIFT 与 CUDA BA 已启用 |
| `main` binary SHA-256 | `ac592aaa4c3ef8c0cea9fda0e53ff9d0cfef7a46acfd758dd4f73a82d793b8bb` |
| `feature/pinhole` binary SHA-256 | `d968050262e5d01cd6cc7d56b4f2a33be28dda829263a9c9a12aed62a0d7d9bd` |
| main worktree | `/data2/insightat-sfm-benchmark/pinhole-stage0-1a-20261229/worktrees/main` |
| feature worktree | `/data2/insightat-sfm-benchmark/pinhole-stage0-1a-20261229/worktrees/feature-pinhole` |
| 独立 build 根目录 | `/data2/insightat-sfm-benchmark/pinhole-stage0-1a-20261229/build/` |

参数对照默认保持一致：`nfeatures=15000`、SIFT 阈值 `0.0067`、长边上限 `3200`、I/O 线程 `20`、BA 线程 `20`、随机种子 `42`、CUDA device `0`、不复用特征/匹配。运行均分配独立输出目录。每个 run 的 `run-result.json` 记录了 binary SHA、精确 argv、输入清单 SHA、阶段计时、日志路径和资源采样。

## 2. 阶段 0：数据、真值与输入核验

### 2.1 数据与输入快照

原始数据均已存在于 recon，建立评测输入清单/隔离副本或 symlink 集；没有新下载。

| 数据 | 原始数据位置 | 评测输入路径 / 帧数 | 输入清单 SHA-256 |
|---|---|---|---|
| WAI office | `/home/recon/vrdata2/000_open_datasets/ETH3D/wai_eth3d/office` | `/data2/insightat-sfm-benchmark/pinhole-stage0-1a-20261229/inputs/wai-office`，26 张 | `6b62be863e1e6558559107d4ed1d23774e555ffb036ddb2a8b3682c367fc79c3` |
| ETH3D pipes | `/home/recon/vrdata2/000_open_datasets/ETH3D/wai_eth3d/pipes` | `/data2/insightat-sfm-benchmark/pinhole-stage0-1a-20261229/inputs/eth3d-wai-pipes/images`，14 张 | `5bb4ff870bf66a2b1ba55e37b32e3d641df506f3e1e301c5b2983729b12d846a` |
| ETH3D courtyard | `/home/recon/vrdata2/000_open_datasets/ETH3D/wai_eth3d/courtyard` | `/data2/insightat-sfm-benchmark/pinhole-stage0-1a-20261229/inputs/eth3d-wai-courtyard/images`，38 张 | `e6bb5b84ae845bbd6d0167608757d842ef68857adb03d270c26944703fdaa1f7` |
| TUM RGB-D fr1_xyz | `/home/recon/data/00scene/sfm/tum-rgbd/rgbd_dataset_freiburg1_xyz` | `.../inputs/tum-freiburg1-xyz-120/images`（120 张）和 `.../inputs/tum-freiburg1-xyz-full/images`（798 张） | 120：`8a3505ed91d31e9f3bf38db8b6e9b6d8ef24bb2d85dd553cf4cb6163b7819b64`；798：`c18744f02799a14adb148b0b707978111633eca347bc702b80cef0852cbb3ebc` |
| EuRoC MH_01_easy cam0 | `/data2/sspf_paper_data2/extracted/machine_hall/MH_01_easy/mav0` | `.../inputs/euroc-MH_01_easy-cam0/images`，3,682 帧 | `8bec3df8c46257cb254e97dd295b80b475971a3ad37fd4410dde98d394075484` |
| EuRoC MH_05_difficult cam0 | `/data2/sspf_paper_data2/extracted/machine_hall/MH_05_difficult/mav0` | `.../inputs/euroc-MH_05_difficult-cam0/images`，2,273 帧 | `ab4db7606c925ed1d207abdaa6671dce4b45b05dda73f56a482cd716b67d29db` |

WAI office 的未排序顺序由此前失败运行的索引复现，第一张为 `DSC_0228.png`；排序组按文件名升序。pipes/courtyard 对照使用相同影像集合和稳定文件名顺序。原始清单包括逐文件 SHA 与来源，详见 `inputs/` 子目录的 `input-manifest.json`；office 顺序清单为 `inputs/wai-office-orders.json`。

### 2.2 真值与相机模型

- **ETH3D WAI**：元数据确认 camera model 为 `PINHOLE`、OpenCV convention、metric scale。pipes 与 courtyard 在两个分支均通过路径和模型核验。位姿精度通过 ETH3D pose evaluation 对估计相机中心和 GT 做相似变换对齐，报告位置 RMSE（米）和旋转 RMSE（度）。
- **TUM fr1_xyz**：RGB 索引 798 帧、GT 文件存在；按 TUM RGB-D 官方格式核实为 rectified RGB pinhole。本轮没有用 `--camera` 覆盖内参；参考值 `fx=517.306408, fy=516.469215, cx=318.64304, cy=255.313989` 只记录为官方参考，不应理解成被强制传入的相机参数。使用零时间偏移、20 ms 严格差、closest-first one-to-one 关联；全长中 796 帧与 GT 成功关联，未匹配 2 帧，最大观测时间差 7.564 ms。
- **EuRoC MH_01_easy / MH_05_difficult**：官方 cam0 sensor YAML、图像和 GT CSV 均核实。图像是 pinhole 投影加 radial-tangential distortion；GT 是 body/IMU 在 world/reference 中的位姿，camera pose 使用 `T_WC = T_WB @ T_BS`。时间关联对相机时间戳使用位置线性插值与四元数 SLERP，不外推、不调 time offset。MH_01 的 3,638 帧在 GT 时间覆盖内，44 帧在覆盖外；MH_05 对应 2,221 帧，52 帧在覆盖外；最大 GT bracket 约 5.0002 ms。

**MH_05 官方标定准确路径**：
原始数据目录：`/data2/sspf_paper_data2/extracted/machine_hall/MH_05_difficult/mav0`
cam0 图像：`.../mav0/cam0/data`
标定文件：`/data2/sspf_paper_data2/extracted/machine_hall/MH_05_difficult/mav0/cam0/sensor.yaml`
标定源 SHA-256：`191748edddda5d1368188f5b0a3c4bed6c48842c178ef9d83c50cba17d66e819`
评测图像副本：`/data2/insightat-sfm-benchmark/pinhole-stage0-1a-20261229/inputs/euroc-MH_05_difficult-cam0/images`

MH_05 cam0 参数：

| 参数 | 官方值 |
|---|---:|
| 模型 | pinhole 投影，radial-tangential distortion |
| 分辨率 | 752 × 480 |
| `fx, fy, cx, cy` | 458.654, 457.296, 367.215, 248.375 |
| `k1, k2` | -0.28340811, 0.07395907 |
| `p1, p2` | 0.00019359, 0.0000176187114 |

固定标定 run 所用转换文件为 `/data2/insightat-sfm-benchmark/pinhole-stage0-1a-20261229/inputs/euroc-MH_05-difficult-cam0-official-calibration.json`，SHA-256 `199afd40f9d7d16cc38bed7896a9b0a67ee1fd865ccd38d471866c9c660a9ac6`。配置内为 `camera_model: brown`、完整 K 和全部五个 Brown 系数，`intrinsics_mode: fixed`。CLI 实际带 `--camera <该 JSON>`；固定模式锁住内参与畸变参数，不是只固定 K。

feature/pinhole 的相机 JSON 校验/转换代码（`src/cli/pipeline_strategy.cpp`）把公开接口中的 `pinhole` 归一为 `brown`，要求 `fx/fy/cx/cy` 和 `k1/k2/k3/p1/p2`，将其映射到内部 Brown 相机结构，并按 OpenCV convention 生成运行参数；固定模式保持 `allow_refinement=false`。因此，这份配置可以表达已知 K 加已知畸变。官方标定 run 在运行 manifest 和 effective config 中记录了转换文件 SHA、fixed 模式及同一 binary SHA，支持“畸变系数真实进入运行配置”的结论；没有证据表明本轮只是固定 K 而忽略畸变。

对比之下，未提供官方标定的 MH_05 run 使用自动/EXIF 初值路径，初始 EXIF distortion 为零，BA 可优化参数；这与 fixed-calibration run 是不同实验，不应把两者写成仅 K 不同。

## 3. 阶段 1A：同机有限对照

精度表采用位置 RMSE / 旋转 RMSE（GT 对齐）；点数和内部 reprojection RMSE 来自 run manifest。`reprojection RMSE` 是模型内部像素残差，不等同于位姿 GT 精度。墙钟使用相同 recon 主机，不跨机器比较。

| 场景 / 顺序 | 分支 | 注册 | 3D 点 | 墙钟 | 峰值 RSS | GT 位置 RMSE | GT 旋转 RMSE |
|---|---|---:|---:|---:|---:|---:|---:|
| WAI office，未排序 | `main` | 7/26 | 1,197 | 21.565 s | 1,905.2 MiB | 0.013150 m（仅 7 帧） | 1.379°（仅 7 帧） |
| WAI office，未排序 | `feature/pinhole` | 26/26 | 7,668 | 62.560 s | 1,727.2 MiB | 0.010137 m | 0.466° |
| WAI office，文件名排序 | `main` | 26/26 | 8,930 | 36.926 s | 1,823.5 MiB | 0.009731 m | 0.343° |
| WAI office，文件名排序 | `feature/pinhole` | 26/26 | 8,915 | 69.598 s | 1,805.4 MiB | 0.009721 m | 0.343° |
| ETH3D pipes | `main` | 14/14 | 5,589 | 13.209 s | 963.5 MiB | 0.006825 m | 0.271° |
| ETH3D pipes | `feature/pinhole` | 14/14 | 6,712 | 16.094 s | 1,365.0 MiB | 0.004975 m | 0.273° |
| ETH3D courtyard | `main` | 38/38 | 46,918 | 59.286 s | 1,972.5 MiB | 0.212169 m | 0.537° |
| ETH3D courtyard | `feature/pinhole` | 38/38 | 45,083 | 246.245 s | 2,002.4 MiB | 0.071548 m | 0.310° |
| TUM fr1_xyz，前 120 帧 | `main` | 120/120 | 4,681 | 112.169 s | 696.1 MiB | 0.010686 m | 8.746° |
| TUM fr1_xyz，前 120 帧 | `feature/pinhole` | 120/120 | 4,624 | 105.742 s | 674.9 MiB | 0.010473 m | 9.298° |
| TUM fr1_xyz，全 798 帧 | `main` | 798/798 | 8,623 | 1,382.529 s | 3,134.8 MiB | 0.011558 m | 2.194° |
| TUM fr1_xyz，全 798 帧 | `feature/pinhole` | 798/798 | 8,475 | 1,825.367 s | 3,126.1 MiB | 0.012509 m | 2.108° |

所有上述 run 使用共同的基本参数（见 §1.2）和相同输入 manifest SHA。TUM 全长 GT 精度基于 796 个可关联帧。未排序 office 的 `main` 只注册 7 帧，因此其误差不能和完整覆盖的 feature 结果作相同覆盖率比较。各 case 的精确命令和阶段分解可从相应 run 目录中的 `run-result.json`、`sfm_timing.json`、`evaluation/accuracy-summary.json` 与日志复核。

在本次资源优先策略下，WAI office 的版本差异主要体现为未排序输入 7/26 到 26/26 的注册覆盖改善；排序输入的两边覆盖相同。pipes 两边均全注册，feature 点数更多但耗时略长；courtyard 两边均全注册，feature 运行显著更慢而本次位置/旋转误差更低。TUM 全长两边均全注册，feature 本次墙钟更长、点数略少，旋转 RMSE 较低而位置 RMSE略高。每项只有一次运行，不据此宣称跨数据或随机种子的稳定性能排序。

### 3.1 主要阶段耗时

完整 TUM feature run 总计约 1,825.4 s；主要阶段为 extract 133.1 s、retrieval-match 52.5 s、match 20.0 s、geo 29.2 s、tracks 44.9 s、seed-eval 302.6 s、incremental SfM 1,231.6 s。`main` 对应 incremental SfM 840.1 s、seed-eval 250.5 s。
Courtyard feature 的 seed-eval 153.4 s、incremental SfM 84.4 s；`main` 分别 6.0 s、43.2 s。WAI office 排序 feature seed-eval/incremental 分别 39.9/19.8 s，`main` 为 7.2/19.4 s。不同 seed 评估结果和注册数量不同，阶段耗时不应仅按代码微基准解读。

## 4. EuRoC 序列诊断与官方标定（压力案例）

### 4.1 MH_05_difficult：SLAM/弱光压力案例、未知初值与官方 fixed calibration

MH_05_difficult 是具有长静止开头和中间弱光的 SLAM 序列。本节结果完整保留，作为压力案例和标定路径诊断，不作为静态图像集表现的替代，也不单独用于确定通用门槛或主要稳定性判断。

两项均仅使用 feature/pinhole SHA `4565870f…`、相同 2,273 帧输入清单 SHA。基础特征参数、线程数和随机种子相同；差异为是否提供官方 camera JSON 并固定相机参数。

| run | 相机设置 | 注册 | 3D 点 | pipeline elapsed | 峰值 RSS | 系统最低 MemAvailable | GT 位置 RMSE / 旋转 RMSE |
|---|---|---:|---:|---:|---:|---:|---:|
| `euroc-MH_05_difficult-cam0-full-feature-pinhole` | 未知/自动初值 | 248/2,273（10.9%） | 5,029 | 4,764.496 s | 8,487.7 MiB | 6,012.3 MiB | 此 run 未形成可用的完整 GT 精度摘要 |
| `euroc-MH_05_difficult-cam0-full-known-calibration-feature-pinhole` | 官方 K+radial-tangential 全部 fixed | 1,860/2,273（81.8%） | 76,862 | 3,289.020 s | 8,579.6 MiB | 21,017.5 MiB | 0.040212 m / 0.578979°（1,808 帧） |

官方 fixed run 的 GT 总共可关联 2,221 帧；其中 413 个对应图像未注册，另 52 个图像因缺少唯一时间戳匹配而排除。最终模型内部重投影 RMSE 为 0.54483 px，不能代替未注册帧的精度。未知初值与官方 fixed 两 run 中 extractor/feature/match 等共享部分阶段的处理并不意味着“只改变某一个内参数值”；但相同分支/输入上 full fixed run 能运行且结果改善，证明该针孔 Brown 路径可以处理官方 K 与畸变。

### 4.2 MH_05 漏帧：final-refinement 逐帧证据

插桩从已有 official-calibration checkpoint 和已验证 graph 启动，写入独立 diagnostics 输出；未修改估计、阈值或注册决策。它不是原 run 重建，也不覆盖 checkpoint。总耗时 150.140 s，pipeline 135.591 s，其中 `register_remaining` 32.9465 s；峰值进程树 RSS 约 3,865,980 KiB（约 3.69 GiB），最低 MemAvailable 约 26.48 GiB；10 GiB RSS / 12 GiB MemAvailable 保护线未触发。诊断结束仍为 1,860/2,273。

对漏帧阶段需要严格区分状态：

1. 旧的“最终 TrackStore 中漏帧有效 incidence 少于两个注册视图”不能代表 checkpoint 状态，已更正，不在此作为 checkpoint 事实。
2. 在 checkpoint，漏帧每帧都有数百个 active 2D observations 和三角化 track observations，并可连接至少两个已注册视图；例如 1166–1484 区间三角化观察中位数 411、最少 269。
3. 同一 final-refinement 执行的 high-precision-1 rebuild 前后 direct-match 输入有所增加，但到 `register_remaining` 时几何一致的 4 px 内点仍不足。
4. 413 帧全部生成有限 PnP pose，但 4 px 内点数都在 4–29，低于当前至少 30 个内点门槛；90 帧达到至少 8 格，323 帧未达到 8 格；同时满足两条件者为 0。RANSAC PnP 最小/最大迭代数为 100/2,000、`max_error=12 px`、种子 `42 + image_index`；后续在 4 px 做局部 pose refinement/评分。报告中没有直接证据证明这些有限 pose 都是可信相机位姿。

分段聚合：

| 漏帧段 | 帧数 | rebuild 前 direct PnP 中位输入 | rebuild 后中位输入 | register_remaining 中位输入 | RANSAC 中位内点 / 比例 | 4 px 内点中位（最大） | 网格中位；低于 8 格 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 1163 | 1 | 78 | 145 | 175 | 45 / 25.7% | 28（28） | 15；0/1 |
| 1166–1484 | 319 | 23 | 54 | 64 | 18 / 26.2% | 16（28） | 4；301/319 |
| 1486–1578 | 93 | 64 | 154 | 164 | 22 / 13.7% | 16（29） | 11；22/93 |

中段 301 个低覆盖漏帧与同一时间范围内 18 个达到至少 8 格的最终 refinement 成功注册帧，离线聚合对照如下（逐帧内点和 coverage 的统计，不是候选一一配对）：

| 指标 | 中段低覆盖 301 帧 | 中段 coverage≥8 的 18 帧 |
|---|---:|---:|
| direct-match votes 中位数 | 62 | 154 |
| PnP candidates 中位数 | 61 | 147 |
| 4 px inliers 中位数 | 16 | 22 |
| 4 px inlier ratio 中位数 | 26.6% | 20.4% |
| 占用 4 px 内点网格中位数 | 4 | 9 |
| checkpoint target-track 数中位数 | 401 | 556 |
| 支持视图最大夹角（逐 track 中位数，再按帧统计）的中位数 | 73.7° | 50.8° |
| 支持相机最近 baseline（米）的逐帧中位数 | 1.447 | 0.862 |

可重复观察的部分是：低覆盖组候选数更少，4 px 内点中位数相差较小但低于 gate，且空间覆盖中位数明显更低；低覆盖组的内点比例反而更高，故“单纯错配比例更差”不受这组汇总证据支持。成功组 checkpoint 的支持基线中位数更短且最大支持视角反而更小，也不支持“所有漏帧就是支持视角视差普遍不足”的简单结论。注意角度和 baseline 是 track 的已注册支持视图间几何，不包含未注册目标相机，因此不能直接证明目标相机相对 support 的视差充分。

邻近帧 1162、1164、1165、1485、1579 在 checkpoint 也未注册，但都在 final output 注册；checkpoint 各自有 549–727 条三角化 track observations，支持数与漏帧相近。这说明 checkpoint track 总数/多视图计数单独不能预测最终注册成败。它们没有同一 final-refinement 的 per-frame 成功 PnP ledger，所以不是与漏帧在同一 PnP 输入/同阶段的严格配对对照。

对“301/319 空间 coverage 不足帧”的更深入离线计算来自 `mh05-grid-viewpoint-analysis-20261229.json`：低覆盖组候选中位 61、4 px 内点中位 16、网格中位 4；组内成功 coverage 的 18 帧分别为 147、22、9。候选聚合 residual bins 中低覆盖组 22,325 个 candidates 有 4,698 个 ≤4 px（21.0% / candidate；33.2% / 可投影），成功小组 2,783 个候选有 399 个 ≤4 px（14.3% / candidate；21.5% / 可投影）。这不能单独判定错误匹配：残差聚合受候选数和相机点状态影响，报告没有 descriptor distance、match margin、精确 feature/track ID 与完整 per-correspondence residual；success 子组也只有 18 帧，存在筛选偏差。

### 4.3 MH_05 根因结论与修复门槛

**已证事实**

- 几何验证图 2,273 个节点属于同一个连通分量，全部相邻帧边存在；“没有匹配图连通关系”不是已证根因。
- checkpoint 和 final-refinement 插桩时间点的目标帧支持数不为零；rebuild 后 direct-match 输入增加，但4 px内点不足仍然成立。
- 全部 413 个漏帧都未达到当前至少 30 个 4 px 内点要求。中段很多帧同时空间 coverage 不足。
- 官方完整标定能恢复到 1,860/2,273 注册，但残余漏帧具连续区段。

**未证/不可辨识项**

- 尚未区分 feature 错配、track 串接/不一致、三角化点局部质量、未注册目标视角相对三维支持的几何条件、PnP 投影输入错位等原因。
- 同一成功帧的 final-refinement direct-match→PnP逐对应账本缺失，现有邻帧数据不提供严格同阶段成功对照。
- 固定的 30 个内点 gate 是否普遍不适配没有被证实。1163 帧 28 个内点且 15 格属于临界例子；中段绝大多数内点低于 30 且 coverage 不足，后段有更多候选但内点比例偏低。不能据此降门槛。

因此本轮停在**未定因**，不提出可直接实施的产品代码修复，不调阈值。根据代表性范围调整，本轮不再启动新的 MH_05 根因或阈值试验。逐对应 feature ID、track ID、descriptor 质量、目标/支持视角夹角、投影深度等仍是解释既有漏帧所缺的证据；如果用户将来重新决定继续分析，应先明确是否值得把该压力案例重新纳入，而不是把它作为通用门槛判断依据。

## 5. MH_01_easy：matcher 内存保护与安全诊断

### 5.1 全序列运行状态

MH_01 原始 feature run（SHA `4565870f…`、binary `d968050…`）在全 3,682 帧、6,776,721 个 exhaustive image pairs 的级联 matcher 阶段约 1,001.169 s 后被资源保护终止。进程树峰值 RSS 16,287.8 MiB，最低 MemAvailable 2,993 MiB，结果为 safety-stopped；因此无完整 SfM 注册率或精度。

随后按用户要求，只在同一原始 feature/pinhole build 用唯一配置变量 `--cascade-gpu-image-block-size 500` 进行独立输出诊断，未混用 SAX 源码试验 binary。唯一变量外的参数、输入、seed、线程与主运行一致；输入清单 SHA 为 `8bec3df8…`，有序图像内容清单 SHA `e3aef88e64d2ac132ae836dbb6e0787fbd34cb8d450955351f83267cb8e04822`，effective config SHA `4fd0a0a…`。matcher binary SHA `141ce1b55a145b5f36d4f199d8a62e1b9a7d344db16a90a67804d52c1a904a27`。设置 RSS 达 10 GiB 或 MemAvailable 低于 12 GiB 即停止；718.295 s 后 RSS 达 10,244.6 MiB 触发 SIGTERM，exit `-15`。触发时 MemAvailable 约 19,158.5 MiB，全程最低 18,675.4 MiB，因此触发的是进程 RSS 保护线，不是系统余量线。运行完成特征与 retrieval 特征提取，随后在 matcher 中止；没有进入 SfM 注册或精度评估。停止前生成 6,776,721 个 pairs 的 JSON（456,731,138 bytes）和约 243,358 个部分 `.isat_match` 文件（约 951 MB），均留在独立目录。

因此，block size 500 是**配置诊断，不是修复**，也不是完整序列安全通过。用户已明确不要再次运行 MH_01 block500 全序列，本报告不建议重跑。

### 5.2 低资源分阶段采样

所有新样本均从现有 retrieval features 构造，不重跑完整序列；监控线 RSS 2 GiB、MemAvailable 12 GiB。

| 阶段 | 受控输入与命令要点 | 结果 | 资源 |
|---|---|---|---|
| Pair-list/PairTask 载入 | 1,000 个图像索引，499,500 对；JSON 20,369,623 bytes。运行原始 matcher，将 feature path 指向不存在的隔离目录，使其在 pair JSON 解析和 PairTask 构造后按预期失败，未加载 features/建立 block jobs | exit 1（预期）；wall 0.776 s | 峰值进程树 RSS 422.4 MiB；`/usr/bin/time` 438,136 KiB |
| 小 block pipeline | 256 张图，32,640 对；`--threads 4 --image-block-size 64 --sample-images 64 --min-output-matches 2000`；自适应 block=32、8 blocks、36 block-pair jobs | pipeline 14.594 s，wall 15.711 s；min-match 设置高于样本特征数，无匹配文件写出 | 峰值 RSS 213.5 MiB；最低 MemAvailable 29,291.4 MiB |

受控输入 SHA-256：1,000-image pair-list `c26cc8b0655bb16709803b847d57ea0f71a59c5033760346e6bfbb0174e942ff`；256-image pair-list `6f273c179760b9760e7893167fe0291358153dd61788f3d3c7019b81aae3c9e9`。

静态代码读取显示可能的常驻/峰值组成：

- `load_pairs_json()` 把整个 JSON 解析为 nlohmann DOM，随后每个 pair 形成 `PairTask`，并重复保存 feature 路径；
- `block_jobs` 预先保存 pair indices；单个 job 执行时同时涉及 image features/hash indices、`MatchResult` 和 scales；
- Load/GPU/Write queue 深度分别 3/2/6，但队列深度不能直接等价为 RAM 限额，因为 block-job 数据与工作缓存仍存在；
- 500k-pair parse-only 样本显示 DOM 和 PairTask 合并工作集随 pair 数显著增长；按 pair 数线性外推到 6.78M 会是数 GiB 级候选量，但该外推未经 full parse-only 实测。

因此，可以将 10 GiB 峰值定位到**exhaustive matcher 持续处理阶段**，而不是单纯“刚读完 pair-list”或后续 BA；但缺少 allocator 分阶段采样和 queue high-water 指标，不能从现有资料定量断言峰值由 JSON、重复路径、pair indices、features/hash、result queue 中的某一个单独造成。小样本峰值不得线性外推为全序列预测。

隔离源码 SAX 试验及其他 matcher prefix 结果并非此次 block500 原始构建运行；不会混写成同一 binary 的效果。那些历史试验不能取代此处的原始构建证据。

## 6. “特征预算矩阵”的状态

仓库与 recon 上可查到的方案文件 `worktrees/feature-pinhole/docs/todo/2026-12-29-pinhole-feature-budget.md` 状态标注为“想法”，尚未实测或实现。其候选旋钮包括特征上限、阈值和图像长边分辨率，提出按稀疏度探测后决定是否二次提取。此前 WAI office 的 0.00067 / `nfeatures=80000` / 6,221 px 成功实验同时改了多个变量，不是完整因子矩阵，不能分离各项的单独因果贡献。

本轮阶段 0/1A 统一使用 15,000 / 0.0067 / 3,200，没有执行一组预算档位扫描，也没有修改默认值。因此该方案仍待测。后续如果用户决定扩展，应先限定一个或两个 feature/pinhole 数据集，以隔离输出、保留低资源保护，并一次改变一个旋钮；本报告不把 proposal 计作阶段 1A 完成项。

## 7. 命令、精度口径与可复现产物

### 7.1 主评测命令模板

多数新建任务 run 的基础形式如下，具体 binary/input/work 路径以每个 run manifest 中完整 argv 为准：

```bash
/data2/insightat-sfm-benchmark/pinhole-stage0-1a-20261229/build/feature-pinhole/isat_sfm \
  -i <isolated-input-images> -w <unique-run-output> \
  --image-max-dim 3200 --sift-threshold 0.0067 \
  --io-threads 20 --ba-threads 20 --random-seed 42 -v
```

已有任务的 office 对照使用 `--existing-task -w <unique-run-output>` 与同一提取/线程/seed 参数；每个分支使用各自独立任务和 output。MH_05 fixed calibration 命令增加：

```bash
--camera /data2/insightat-sfm-benchmark/pinhole-stage0-1a-20261229/inputs/euroc-MH_05-difficult-cam0-official-calibration.json
```

MH_01 block500 命令仅追加：

```bash
--cascade-gpu-image-block-size 500
```

具体完整命令，包括参数解析后的 effective config、启动结束时间、退出码、阶段时长、采样 RSS 与 MemAvailable，均记录在以下 raw manifests。评测摘要以 run-result 为主，精度对齐结果与下游指标以 `final-analysis/accuracy-index.json`、各 run 的 `evaluation/accuracy-summary.json`、ETH3D `pose_evaluation.json` 为证据。

### 7.2 数据/代码/构建和报告口径

- **分支 SHA**：main `877d279ba7352458cfec7f22a43df2a7a3d6d75d`；feature/pinhole `4565870fb0caa60f3825175b980c8ea830f9c661`。
- **目标 binary SHA**：feature `isat_sfm` `d968050262e5d01cd6cc7d56b4f2a33be28dda829263a9c9a12aed62a0d7d9bd`；main `isat_sfm` `ac592aaa4c3ef8c0cea9fda0e53ff9d0cfef7a46acfd758dd4f73a82d793b8bb`。feature 的 cascade matcher SHA `141ce1b55a145b5f36d4f199d8a62e1b9a7d344db16a90a67804d52c1a904a27`。
- **MH_05 标定 SHA**：源 YAML `191748edddda5d1368188f5b0a3c4bed6c48842c178ef9d83c50cba17d66e819`；运行用 JSON `199afd40f9d7d16cc38bed7896a9b0a67ee1fd865ccd38d471866c9c660a9ac6`。
- **精度口径**：WAI/ETH3D 使用相似变换对齐后位置/旋转 RMSE；TUM 使用官方 RGB/GT 时间关联策略；EuRoC 使用图像时间戳 GT 插值/SLERP 和 `T_WC=T_WB@T_BS`，输出注册覆盖和对已注册帧的误差。对齐只在被估计且具备唯一 GT 的影像上统计。
- **代码范围**：没有产品源码改动。最终-refinement 临时 instrumentation 位于另一个独立诊断 worktree，且只记录不改变算法决策。此前 SAX matcher 实验 binary 不用于原构建的 block500 结论。
- **时间单位**：run wall-clock、pipeline elapsed 均以秒记录。这里只进行同一主机比较，不跨机器比较；feature/main runs 顺序执行，文件缓存热度可能不同，细小耗时差不作性能结论。

## 8. 第一手产物索引

评测总根目录（recon 本机，未随本报告复制大体积数据）：
`/data2/insightat-sfm-benchmark/pinhole-stage0-1a-20261229/`

重要原始文件：

- `run-manifest.json`：阶段 0 预检与基线 manifest；`final-analysis/run-manifest.json`：汇总状态、数据范围、硬件和所有运行入口。
- `runs/<run-id>/run-result.json`：逐次运行的 SHA、输入、命令、参数、退出/停止状态、资源和精度摘要。
- `runs/<run-id>/isat_sfm.log`、`resource-usage.txt`、`sfm_timing.json`：日志、RSS 采样和阶段耗时。
- `runs/<run-id>/evaluation/accuracy-summary.json`；ETH3D 的 `evaluation/eth3d/pose_evaluation.json` 与 CSV。
- `final-analysis/accuracy-index.json`、`final-analysis/run-index.json`：运行汇总索引。
- `diagnostics/mh05-finalref-instrumented-replay-20261229-1819/`：MH_05 插桩的输入清单、逐帧 report、summary、日志、资源轨迹和独立输出。
- `diagnostics/mh05-checkpoint-neighbor-compare-20261229.json`：checkpoint 同状态与相邻帧离线对照。
- `diagnostics/mh05-grid-viewpoint-analysis-20261229.json` 和对应 `.py`：grid / viewpoint 离线统计；不能提供缺失的 per-correspondence ID/descriptor 数据。
- `diagnostics/mh01-matcher-memory-staged-20261229/`：pair-list/pair-task 与小 block 阶段采样、CSV、日志及汇总。
- `diagnostics/mh01-cascade-block500-full/summary.json` 与 `summary.md`：全序列 block500 保护停止结论。
- `diagnostics/mh01-cascade-memory-prefix-1200/root-cause-summary.md`：既有 prefix 试验；其源码/配置结果不能混入原始 block500 binary。

由于 raw 产物位于本机 `/data2`，跨机器阅读本报告时不会自动获得这些目录。报告本身保留关键指标、manifest/input SHA、命令模板、限制和路径，避免把临时目录误作仓库内永久数据。

## 9. 尚未完成与建议

1. **MH_05**：根因仍未定，保持 30 个内点等门槛不变；根据代表性调整，停止为 MH_05 做进一步昂贵根因或阈值试验。已有诊断只作为 SLAM/弱光压力案例留档，不据此提出通用源码修复。
2. **MH_01**：不重跑全序列 block500。若后续继续，先加窄范围计数/采样：隔离 pair parse、task vector、全量 block job 索引、每级队列中实际 job bytes / high-water；RSS 与 MemAvailable 保持硬保护。没有足够数据前不做容器级归因。
3. **预算矩阵**：不是已完成实验。若用户之后授权，再用少量场景安排单变量扫描；不先扩数据、不改默认。
4. **数据缺口与范围**：当前没有航拍静态照片覆盖。后续需要用户提供或指定适量、带可核验真值/相机信息的该类输入；在此之前不推断其效果、不擅自下载或启动大规模数据。阶段 2 和全量数据扩展待 pilot 决策；没有把未跑的 main EuRoC 或完整 13 景/11 序列写成完成。
5. 本报告及日记只记录实验和证据；不修改产品默认参数，不合并 main。
