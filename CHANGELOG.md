# Changelog

This is a user-facing changelog for quick scanning.
For the current implementation, see the
[living design notes](docs/design/README.md),
[English technical status](docs/TECHNICAL_STATUS_EN.md) and
[Chinese technical status](docs/TECHNICAL_STATUS.md).
Development records, including dated copies of notes through 2026-09-28, are kept in the
[development journal](docs/journal/README.md).

## 0.3.3 - 2026-12-24 (Pre-release)

### 中文（要点）

- **Linux AppImage 目录权限**：重新打包后把目录恢复为 `755`，`AppRun` 保持 `755`。这样非文件主人启动时也能进入 AppImage，例如沙箱或目录测试环境。用户直接运行不受影响。
- **版本对齐**：仓库根 `VERSION`、GUI / Viewer 的 `package.json` 与 lockfile、CLI 工程版本都以 `0.3.3` 为准。Git 标签使用 `v0.3.3`。
- **下载**：Linux `InsightAT-desktop-0.3.3-cuda12.8-linux-x86_64.AppImage`；Windows `InsightAT-desktop-0.3.3-cuda12.8-windows-x64.zip`。说明见 [`packaging/RELEASE_ASSETS.md`](packaging/RELEASE_ASSETS.md) 和 [`packaging/README.md`](packaging/README.md)。

### English (highlights)

- **Linux AppImage directory permissions:** after repacking, directories are restored to `755` and `AppRun` stays `755`. Non-owner launchers, such as a sandbox or catalog test, can then enter the AppImage. Direct launches by the user are unchanged.
- **Version alignment:** repo `VERSION`, GUI / Viewer package metadata, and the CMake CLI project version all use `0.3.3`. The Git tag is `v0.3.3`.
- **Downloads:** Linux `InsightAT-desktop-0.3.3-cuda12.8-linux-x86_64.AppImage`; Windows `InsightAT-desktop-0.3.3-cuda12.8-windows-x64.zip`. See [`packaging/RELEASE_ASSETS.md`](packaging/RELEASE_ASSETS.md) and [`packaging/README.md`](packaging/README.md).

## 0.3.2 - 2026-12-23 (Pre-release)

### 中文（要点）

- **Linux AppImage 命令入口**：无参数启动 GUI；`-h` / `--help` 打印用法；`ls` 列出 GUI、Viewer 和 CLI；第一个参数为 `isat_*` 时直接运行对应命令，包括 `isat_sfm_gui` 和 `isat_sfm_viewer`。
- **GUI / Viewer 启动**：AppImage 启动图形程序时自动加上 `--no-sandbox`，避免 Electron 在 AppImage 挂载环境中因 sandbox 配置失败而退出。
- **版本对齐**：仓库根 `VERSION`、GUI / Viewer 的 `package.json` 与 lockfile、CLI 工程版本都以 `0.3.2` 为准。Git 标签使用 `v0.3.2`。
- **下载**：Linux `InsightAT-desktop-0.3.2-cuda12.8-linux-x86_64.AppImage`；Windows `InsightAT-desktop-0.3.2-cuda12.8-windows-x64.zip`。说明见 [`packaging/RELEASE_ASSETS.md`](packaging/RELEASE_ASSETS.md) 和 [`packaging/README.md`](packaging/README.md)。

### English (highlights)

- **Linux AppImage command entry:** no arguments launch the GUI; `-h` / `--help` prints usage; `ls` lists the GUI, Viewer, and CLI tools; a first argument of `isat_*` runs that command, including `isat_sfm_gui` and `isat_sfm_viewer`.
- **GUI / Viewer launch:** the AppImage starts the graphical programs with `--no-sandbox`, so Electron does not abort when the AppImage mount cannot provide a usable Chromium sandbox.
- **Version alignment:** repo `VERSION`, GUI / Viewer package metadata, and the CMake CLI project version all use `0.3.2`. The Git tag is `v0.3.2`.
- **Downloads:** Linux `InsightAT-desktop-0.3.2-cuda12.8-linux-x86_64.AppImage`; Windows `InsightAT-desktop-0.3.2-cuda12.8-windows-x64.zip`. See [`packaging/RELEASE_ASSETS.md`](packaging/RELEASE_ASSETS.md) and [`packaging/README.md`](packaging/README.md).

## 0.3.1 - 2026-12-23 (Pre-release)

### 中文（要点）

- **去掉遗留 Qt 桌面程序**：产品界面只保留 Electron GUI 与 Viewer；求解和 CLI 继续走无界面路径。
- **统一桌面包**：Linux 发布一个集成 AppImage，Windows 发布一个集成 zip，两者都包含 GUI、Viewer 和 CLI。
- **Windows CUDA 12.8 打包**：发布包只捆绑 CLI 实际依赖的运行库 DLL（含 `popsift.dll` 以及按 PE 导入解析到的 CUDA / vcpkg 依赖），MSVC 链接统一走共享 CUDA runtime。解压后即可启动；CUDA 计算仍需要 NVIDIA 驱动和 GPU。GitHub Release 单文件上限是 2 GiB；若 zip 仍超过该上限，会改发 `.zip.001` 分卷，下载后用 `copy /b` 拼回完整 zip。
- **Linux AppImage**：在 usrmerge Ubuntu 上补齐 CLI 依赖库；冒烟测试改为提取后检查，不启动图形界面。
- **版本对齐**：仓库根 `VERSION`、GUI / Viewer 的 `package.json` 与 lockfile、CLI 工程版本都以 `0.3.1` 为准。Git 标签使用 `v0.3.1`。
- **下载**：Linux `InsightAT-desktop-0.3.1-cuda12.8-linux-x86_64.AppImage`；Windows `InsightAT-desktop-0.3.1-cuda12.8-windows-x64.zip`。说明见 [`packaging/RELEASE_ASSETS.md`](packaging/RELEASE_ASSETS.md) 和 [`packaging/README.md`](packaging/README.md)。

### English (highlights)

- **Removed the legacy Qt desktop apps:** the product UI is Electron GUI plus Viewer. Solvers and CLI tools stay headless.
- **Unified desktop packages:** Linux ships one integrated AppImage and Windows ships one integrated zip. Each contains the GUI, Viewer, and CLI.
- **Windows CUDA 12.8 packaging:** the zip bundles only the runtime DLLs required by the CLI, including `popsift.dll` and the CUDA / vcpkg dependencies found by walking PE imports. MSVC links against the shared CUDA runtime. CUDA execution still needs an NVIDIA driver and GPU. GitHub Releases reject files of 2 GiB or larger; if the zip is still over that limit, the release publishes numbered `.zip.001` parts that reassemble with `copy /b`.
- **Linux AppImage:** CLI libraries are bundled on usrmerge Ubuntu, and the smoke test extracts the image instead of launching the GUI.
- **Version alignment:** repo `VERSION`, GUI / Viewer package metadata, and the CMake CLI project version all use `0.3.1`. The Git tag is `v0.3.1`.
- **Downloads:** Linux `InsightAT-desktop-0.3.1-cuda12.8-linux-x86_64.AppImage`; Windows `InsightAT-desktop-0.3.1-cuda12.8-windows-x64.zip`. See [`packaging/RELEASE_ASSETS.md`](packaging/RELEASE_ASSETS.md) and [`packaging/README.md`](packaging/README.md).

## 0.3.0 - 2026-12-02 (Pre-release)

### 中文（要点）

- **新增 CUDA-BA 全局优化后端**：在 CUDA 可用时使用 FP32 + CUDA Graph；CUDA 不可用或求解失败时回退 Ceres。
- **加速重定位与全局 BA 外点过滤**：PoseLib 将 PnP 假设批量送到 CUDA 评分；全局 BA 的重投影统计以及重投影误差、角度和深度过滤可在 GPU 上执行，并保留 CPU 回退。
- **降低大规模 BA 构造开销**：并行构造全局 BA 输入和网格子集，按需构造局部 BA 轨迹，复用 BA 输入、重投影结果和 CUDA 缓冲区，减少临时分配与数据复制。
- **优化 CUDA Schur 点消元**：按轨迹观测数打包雅可比，使 warp 访问更连续；保留原累加和求解顺序。
- **基准结果**：在同一 3,930 张图场景上，增量 SFM 主流程计时依次为旧 Ceres 版 50 分 22.3 秒、初版 CUDA-BA 43 分 24.7 秒、最初 bal-fast 24 分 47.8 秒、当前 15 分 06.6 秒。相对最初 bal-fast 缩短 9 分 41.1 秒（约 39.1%）；相对旧 Ceres 版缩短 35 分 15.7 秒（约 70.0%）。这些历史版本使用的代码和参数不完全相同，反映累计进展，不是单一变量的后端 A/B。最后一次点消元内核对照将 16 分 34.1 秒降到 15 分 06.6 秒（87.5 秒，约 8.8%），位姿、轨迹和 COLMAP 点云校验一致。计时采用 `run_incremental_sfm_pipeline`，不含结果导出。
- **自动选择计算后端**：CUDA 构建且设备可用时启用已验证的 GPU 加速；不支持或运行失败时使用 CPU 路径。

### English (highlights)

- **Added a CUDA-BA global optimization backend:** uses FP32 and CUDA Graphs when CUDA is available, with Ceres fallback if CUDA initialization or solving fails.
- **Accelerated resection and global BA outlier filtering:** PoseLib batches PnP hypothesis scoring on CUDA. Global BA reprojection statistics and reprojection, angle, and depth filtering can run on the GPU, with CPU fallback.
- **Reduced large-scene BA construction overhead:** parallelized global BA input and grid-subset construction, builds local BA from selected tracks, and reuses BA inputs, reprojection results, and CUDA buffers to reduce temporary allocations and copies.
- **Optimized CUDA Schur point elimination:** packs point Jacobians by track degree for more coalesced warp access while preserving the original accumulation and solve order.
- **Benchmark:** on the same 3,930-image scene, incremental SfM pipeline time progressed from 50m22.3s with the older Ceres build, to 43m24.7s with the first CUDA-BA build, 24m47.8s with the first bal-fast build, and 15m06.6s in the current build. This is 9m41.1s (about 39.1%) faster than the first bal-fast run and 35m15.7s (about 70.0%) faster than the older Ceres run. Those historical runs used different code and settings, so they show cumulative progress rather than an isolated backend A/B. In the controlled point-elimination comparison, time fell from 16m34.1s to 15m06.6s (87.5s, about 8.8%), with matching pose, track, and COLMAP point-cloud checksums. Timings use `run_incremental_sfm_pipeline` and exclude result export.
- **Automatic backend selection:** verified GPU acceleration is selected when the build and runtime support CUDA; unsupported or failed CUDA operations use the CPU path.

## 0.2.5 - 2026-09-29

### 中文（要点）

- **新增 Electron 产品界面**：`sfm-gui/` 提供项目/任务工作流、阶段续跑与重建、日志和进度跟踪；`sfm-viewer/` 提供 COLMAP 稀疏成果浏览。打包覆盖 AppImage、deb 和 Windows Electron。
- **新增稳定的焦距估计**：`isat_focal_from_geo` 与 `isat_sfm --focal-from-geo auto` 由视图图 F 矩阵估计 `fx` 并回写输入清单，在 EXIF 先验不可靠或出现 `f35=35` 兜底时减少错误内参对重建的影响。
- **SfM 更稳定**：Resection 采用 trial-and-pick，避免早期位姿翻转；结合种子评估、渐进内参解锁、可恢复观测与稳健外点剔除，提升弱纹理和困难初始对场景的收敛稳定性。
- **重建链路增强**：新增可选去畸变图像 + COLMAP 稀疏导出，支持点云 RGB，改进工作目录布局、日志、进度事件和跨阶段续跑。
- **平台与后端**：适配 CUDA 12.8；SiftGPU 通过 `cudaTextureObject` 适配 CUDA 12.x，同时保持 CUDA 11.8 兼容。

### English (highlights)

- **Added the Electron product UI:** `sfm-gui/` provides project/task workflows, stage continuation and rebuild controls, log/progress tracking, and packaged AppImage / deb / Windows Electron builds. `sfm-viewer/` provides a COLMAP sparse-result viewer.
- **Added stable focal estimation:** `isat_focal_from_geo` and `isat_sfm --focal-from-geo auto` estimate `fx` from view-graph F matrices and write it back to the input manifest, reducing the impact of unreliable EXIF priors or `f35=35` fallback intrinsics.
- **More stable SfM:** trial-and-pick resection avoids early pose flips. Combined with seed evaluation, progressive intrinsics unlock, restorable observations, and robust outlier rejection, this improves convergence on weak-texture scenes and difficult initial pairs.
- **Reconstruction workflow improvements:** optional undistortion plus COLMAP sparse export, point RGB support, cleaner work-directory layout, better logging/progress events, and cross-stage continuation.
- **Platform and backends:** CUDA 12.8 support. SiftGPU is ported to CUDA 12.x through `cudaTextureObject` while remaining CUDA 11.8 compatible.

## 0.2.4 - 2026-05-19

### 中文（要点）

- 新增 `isat_seed_eval` 初始像对策略评估框架，并接入 `isat_sfm` 自动选择初始化门限。
- 稳定化 initial pair 与 resection，减少困难数据集上的早期重建失败。
- 大规模场景优化：BA 角度外点剔除最高约 8x 加速，full-scan 重三角化最高约 6x 加速。
- 修复未三角化 track 的 epoch gate，使新注册图像带来的可三角化机会能在 full-scan 中被及时利用。

### English (highlights)

- Added the `isat_seed_eval` initial-pair strategy framework and wired `isat_sfm` to propagate the best initialization gates.
- Stabilized initial-pair selection and resection for difficult datasets.
- Large-scene performance: BA angle-based outlier rejection up to ~8x faster and full-scan retriangulation up to ~6x faster.
- Fixed the epoch gate for non-triangulated tracks so newly triangulable tracks are retried during full scans.

Release notes: [`docs/journal/2026-05-19-release-v0-2-4.md`](docs/journal/2026-05-19-release-v0-2-4.md).

## 0.2.3 - 2026-05-17

### 中文（要点）

- 改进初始像对选择，使初始化过程在困难数据集上更稳定。

### English (highlights)

- Improved initial-pair selection for more stable initialization on difficult datasets.

## 0.2.2 - 2026-05-16

### 中文（要点）

- 修复了多项 BUG：IDC 序列化问题、GPU 内存泄漏、几何验证边界条件等。
- 大幅优化 I/O 性能：IDC 文件读写并行化、特征点批量加载、异步磁盘写入。
- 整体效率提升：GPU 调度优化、内存重用策略、特征匹配缓存改进。
- 改进 CLI 工具的错误提示和日志输出。
- 增强 Windows CUDA 12.8 构建稳定性。

### English (highlights)

- Fixed critical bugs: IDC serialization issues, GPU memory leaks, edge cases in geometric verification.
- Major I/O performance improvements: parallelized IDC file I/O, batch feature loading, asynchronous disk writes.
- Overall efficiency gains: GPU scheduling optimization, memory reuse strategies, enhanced feature matching cache.
- Improved CLI error messages and logging verbosity.
- Enhanced Windows CUDA 12.8 build stability.

## 0.2.1-rc.1 - 2026-05-08

### English (pre-release highlights)

- This pre-release supersedes `v0.2.0`, which was found to have major issues shortly after release.
- `v0.2.1` is intended to be both faster and more reliable than `v0.2.0` in practical SfM runs.
- The SfM pipeline now distinguishes candidate pairs, matched pairs, and geometry-verified pairs explicitly, reducing mismatch between matching outputs and geometry inputs.
- `isat_match`, `isat_cpu_cascade_hashing_match`, and `isat_gpu_cascade_hashing_match` can now emit a matched-pairs JSON for downstream stages.
- `isat_retrieval_match` and `isat_sfm` now consume that explicit matched-pairs output instead of relying on implicit directory scans or candidate-pair assumptions.
- `isat_sfm` now exposes `--sift-threshold` for full-resolution extraction and a separate retrieval-stage minimum output threshold.
- Logging was improved to print the candidate / matched / verified pair JSON paths directly for easier debugging.
- BA and PoseLib tuning were updated with larger iteration budgets and revised observation weighting based on pixel-domain standard deviations.

Pre-release notes: [`docs/journal/2026-05-08-release-v0-2-1.md`](docs/journal/2026-05-08-release-v0-2-1.md).

## 0.2.0 - 2026-05-06

### 中文（要点）

- 支持 `CUDA 12.8` 构建：默认移除/不启用 `SiftGPU`（上游未适配 CUDA 12）；需要时可在 `CUDA 11.8` 环境单独构建 `SiftGPU`。
- 支持 Ceres `CUDA_SPARSE`（cuDSS / cuSPARSE）求解：全局 BA 更快。
- 支持 `cpu_cascade_hash` / `gpu_cascade_hash`：默认使用 `gpu_cascade_hash`，匹配更快。
- 修复 `at_bundler_viewer` 的部分渲染/加载问题。
- 整体效率优化（包含几何验证/IDC 写入/GPU cascade 调度等路径）。

### English (highlights)

- Added a `CUDA 12.8` build path. By default `SiftGPU` is disabled (upstream has no CUDA 12 support). You can still build it on `CUDA 11.8` if needed.
- Enabled Ceres `CUDA_SPARSE` (cuDSS / cuSPARSE) for faster sparse BA.
- Added `cpu_cascade_hash` / `gpu_cascade_hash` matchers; default is `gpu_cascade_hash`.
- Fixed issues in `at_bundler_viewer` rendering/loading.
- Overall performance improvements across geometry verification / IDC writing / GPU cascade scheduling.

Release notes: [`docs/journal/2026-05-06-release-v0-2-0.md`](docs/journal/2026-05-06-release-v0-2-0.md).
