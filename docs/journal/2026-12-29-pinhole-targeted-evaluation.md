# 针孔针对性评测阶段 0/1A 与定向诊断

日期：2026-12-29（Asia/Shanghai）
目标：`feature/pinhole`，`4565870fb0caa60f3825175b980c8ea830f9c661`；有限对照 `main`，`877d279ba7352458cfec7f22a43df2a7a3d6d75d`。
完整报告：[针孔针对性评测：阶段 0、1A 与定向诊断](../report/pinhole-targeted-evaluation-2026-12-29/README.md)。

## 目标与约束

把阶段 0 的数据、真值、标定、build、硬件和进程核验，与阶段 1A 同机有限对照、MH_05 官方标定和漏帧诊断、MH_01 matcher 内存保护及小规模采样整合成一个仓库内可审阅记录。`feature/pinhole` 是被测和迭代目标，`main` 只作为已完成有限基线；不执行阶段 2、不扩成 ETH3D 13 景/11 序列、不混入临时源码试验 binary。

本轮按用户对数据代表性的澄清，将 WAI office、ETH3D pipes/courtyard 作为主要非 SLAM 序列图像集证据；TUM `freiburg1_xyz` 与 EuRoC 均单独归类为序列数据。MH_05_difficult 开头有长静止段、中间有弱光，作为 SLAM/弱光压力案例保留，不再让它单独决定通用特征门槛或主要稳定性结论；停止进一步昂贵的 MH_05 根因/阈值试验。当前无航拍静态照片数据覆盖，这一泛化缺口留待后续提供/指定数据，本轮不下载、不扩跑。

评测在 recon 的独立 worktree/build/output 中进行，主工作树和已有数据未覆盖或清理；本日文档变更从 feature SHA 建立独立分支。没有修改产品源码、阈值或运行默认参数，没有合并 main。

## 摘要结果

- branch SHA：feature `4565870fb0caa60f3825175b980c8ea830f9c661`（包含 PR #27 合入）；main `877d279ba7352458cfec7f22a43df2a7a3d6d75d`。
- feature/main `isat_sfm` binary SHA-256：`d968050262e5d01cd6cc7d56b4f2a33be28dda829263a9c9a12aed62a0d7d9bd` / `ac592aaa4c3ef8c0cea9fda0e53ff9d0cfef7a46acfd758dd4f73a82d793b8bb`。
- 主要非序列图像集结果：WAI office 未排序 feature 26/26、main 7/26；排序两边 26/26。ETH3D pipes、courtyard feature 均全注册。TUM fr1_xyz 798/798 是序列结果，单列报告。GT 精度、时耗、资源和覆盖率逐项见完整报告及 raw manifests。
- MH_05 未知初值 run 248/2273；官方固定 K+完整 radial-tangential calibration run 1860/2273，GT 评估 1808 帧位置 RMSE 0.040212 m、旋转 RMSE 0.578979°。未注册 413 帧均有有限 PnP pose，但 4 px 内点仅 4–29；中段 319 帧有 301 帧低于 8 格。低网格组候选数量和网格数比同段成功组少，然而 inlier ratio 并不低。根因未定；此结果仅作为 SLAM/弱光压力案例，不降阈值、不进一步做昂贵根因/阈值试验、不据此提出通用修复。
- MH_05 是 pinhole 投影但具有非零 radial-tangential 畸变。官方标定 sensor.yaml 路径和 SHA、752×480、fx/fy/cx/cy 与全部畸变系数均写入报告；本轮实际输入固定 Brown 相机 JSON，程序支持并传递完整参数，不是只固定 K。
- MH_01 full block500 仅配置改变、不使用 SAX binary，峰值 RSS 10,244.6 MiB 后按 10 GiB 保护线停止；exit `-15`、未进入 SfM/精度评估。受控小样本分别测得 pair-list/PairTask 阶段峰值 422.4 MiB、小 block pipeline 峰值 213.5 MiB。只能把主要压力定位到 exhaustive matcher 阶段，不能精确分摊至单一数据结构。
- “特征预算矩阵”文档仍是 proposal；本轮没有执行完整单变量预算矩阵，未改默认值。

## 第一手证据与命令位置

recon raw 根目录：`/data2/insightat-sfm-benchmark/pinhole-stage0-1a-20261229/`。

- 总体预检与基线：`run-manifest.json`
- 所有运行索引：`final-analysis/run-manifest.json`、`final-analysis/run-index.json`、`final-analysis/accuracy-index.json`
- 每个 run 的 branch/input/binary SHA、精确 argv、参数、退出状态、耗时、资源与摘要：`runs/<run-id>/run-result.json`
- 阶段日志/资源/耗时：每个 run 的 `isat_sfm.log`、`resource-usage.txt`、`sfm_timing.json`
- MH_05 fixed 标定：`inputs/euroc-MH_05-difficult-cam0-official-calibration.json`（SHA `199afd40f9d7d16cc38bed7896a9b0a67ee1fd865ccd38d471866c9c660a9ac6`）以及 run 目录。
- MH_05 final-refinement 插桩：`diagnostics/mh05-finalref-instrumented-replay-20261229-1819/`
- MH_05 checkpoint/邻帧离线分析：`diagnostics/mh05-checkpoint-neighbor-compare-20261229.json`、`diagnostics/mh05-grid-viewpoint-analysis-20261229.json`
- MH_01 matcher 内存：`diagnostics/mh01-matcher-memory-staged-20261229/`、`diagnostics/mh01-cascade-block500-full/summary.json`。

默认命令模板：

```bash
<isolated-build>/isat_sfm -i <isolated-input> -w <unique-output> \
  --image-max-dim 3200 --sift-threshold 0.0067 \
  --io-threads 20 --ba-threads 20 --random-seed 42 -v
```

MH_05 fixed run 在其后传 `--camera <official-calibration.json>`；MH_01 block500 诊断只额外传 `--cascade-gpu-image-block-size 500`。每个 run 的 manifest 保留完整绝对路径 argv，不以本模板取代原始命令。

主机：Intel Core i9-10900X / 20 logical CPUs / 62 GiB RAM / RTX 3090 24 GiB / driver 595.84 / Ubuntu 22.04 / Linux 6.8.0-124-generic；GCC 11.4、CMake 3.31.3、CUDA 12.8。完整评测配置、输入 manifest SHA、逐场景阶段耗时、精度口径及限制均见技术报告。

## 结论与后续边界

报告区分了注册覆盖、GT pose 精度和内部重投影 RMSE，避免把内部 pixel residual 当作轨迹真值误差。阶段 1A 只说明已覆盖的 pilot；没有宣称整个公开场景清单完成。主要结论受限于当前 WAI/ETH3D 图像集，不支持对航拍静态照片的泛化判断；需要后续提供/指定带可核验真值和相机信息的航拍照片数据。MH_05 保持未定因并停止进一步昂贵试验；MH_01 不再跑 full block500。

该日记和报告是文档记录；未复制 `/data2` 的大体积原始影像或重建产物进仓库。
