> 历史开发记录，原文来自 `docs/archive/2026-09-28/dev-notes/2026-05-05.md`。
> 下文是当时原文，不描述当前系统。现状以 [`docs/design/`](../design/README.md) 为准。

# 2026-05-05 开发总结（SfM效率、12.8链路、可复用分析）

## 一句话结论

今天的核心产出不是“多做了几个点优化”，而是把 **SfM提速闭环**做完整了：  
**策略实现（降BA规模） -> 运行日志可量化 -> 对比脚本可复用 -> 12.8构建/打包链路可重复**。

## 当日三次提交在整体中的角色

- `6b2cabe`（09:24）  
  聚焦 `pipeline/triangulation` 热路径，属于“先清理基础开销”的阶段。
- `6a849a6`（10:25）  
  聚焦 `render/at_bundler_viewer` 体验与展示，属于“结果可观察性”阶段。
- `fc638e5`（16:13）  
  聚焦 BA 观测采样、12.8链路脚本、日志分析工具，属于“性能闭环收口”阶段。

这三次提交组合起来，才构成今天完整工作面：前两次铺路，最后一次把“算法提速 + 工程可复现”收束为可验证方案。

## 今日真正解决的问题

### 1) BA规模过大、收益不稳定

问题本质：global BA 在中后期观测规模膨胀，导致单次求解时间重。  
今日方案：在 `incremental_sfm_pipeline` 引入 per-track 观测上限（默认 8）与质量导向采样（误差/视角/相机多样性），并对 local required 观测做硬约束保留，避免“加速后失稳”。

结果不是“盲目裁点”，而是“有约束的降规模”。

### 2) 提速效果难复盘、难横向比较

问题本质：过去靠人工读大日志，主观且耗时。  
今日方案：新增 `scripts/analyze_sfm_logs.py`，直接对 baseline/candidate 输出：
- `[timing]`、`[PERF]` 总量
- BA 迭代分布
- `run_global_ba` 观测规模
- 新增采样日志（`kept_ratio` / `required_kept_ratio`）统计

这使后续每次调参都能“同口径复盘”，不是只看感觉。

### 3) CUDA 12.8 实际可用链路

问题本质：12.8环境下 SiftGPU CUDA API 不兼容，Ceres/cudss 与环境变量污染易踩坑。  
今日方案：
- `compile-12.8-1060.sh` 固化 12.8 + cuDSS 路径与环境顺序。
- 显式 `SIFTGPU_ENABLE_CUDA=OFF`，把特征/匹配路径切到 PopSift + GPU Cascade Hash。
- 增加 `compile_appimage-11.8.sh` / `compile_appimage-12.8.sh` 两个入口，降低打包误配风险。

注意：`at_bundler_viewer` 的 Qt 部署核心修复在历史提交 `21289fc`（2026-04-26），不属于今日新增；今日是把 12.8 打包入口补齐，减少回归时的人为配置误差。

## 日志对比后的实际收益（基于两份运行日志）

对比：
- baseline：`sfm_cuda_sparse.log`
- candidate：`sfm_cuda_sparse_reduce_track.log`

关键指标：
- `[timing]` 总耗时：`5262953 ms -> 4558813 ms`（约 `-13.38%`）
- `[PERF]` 总耗时：`136104 ms -> 128686 ms`（约 `-5.45%`）
- `run_global_ba` 平均 obs：`560571.66 -> 424972.60`
- 采样统计（candidate）：
  - `global` kept：`62.39%`
  - `local-batch-neighbor` kept：`99.38%`
  - `required_kept_ratio`：`100%`

解释：
- 主要收益来自 global BA 观测规模下降；  
- local 侧仍以稳约束为优先，压缩幅度小，符合“先稳后快”的策略设定。

## 今天的工程收益（比算法收益更重要的部分）

- 形成了“可复用分析脚本 + 统一日志口径”，后续迭代不再重复人工读日志。
- 把 12.8 构建链路中的高频坑（Ceres_DIR、CUDAToolkit_ROOT、cuDSS、LD_LIBRARY_PATH 顺序）固化进脚本。
- 将“性能优化”从一次性调参，转成可持续回归流程。

## 下一步（明确可执行）

- 给分析脚本补 `--json/--csv` 输出，接入批量回归表。
- 增加分阶段统计（前100 / 100-300 / 300+ 图像），定位收益区间。
- 继续压 global BA 规模时，维持 `required_kept_ratio` 作为质量护栏。

## 补充修复（match scale 生产链路）

现象（来自 `sfm_20260505_162403.log`）：  
`isat_tracks` 批量报错 `Blob 'scales' not found in *.isat_match`。

根因：  
`match-impl=cascade-gpu`（以及 `cascade`）路径生成 `.isat_match` 时仅写入了
`indices/coords_pixel/distances`，未写入 `scales`；而 tracks 阶段会读取 `scales` 用于后续加权。

修复：
- `src/algorithm/tools/isat_gpu_cascade_hashing_match.cpp`
  - 在 GPU 匹配结果写盘前，按 `matches.indices` 从左右图 `keypoints[:,2]` 组装 `[s1,s2]`。
  - 写入 IDC blob：`scales`（`float32`, shape=`[num_matches, 2]`）。
- `src/algorithm/tools/isat_cpu_cascade_hashing_match.cpp`
  - 同步补齐 `scales` 写入，保证两条 cascade 路径产物一致。

说明：
- 本次修复目标是“补齐数据生产”，不是在读取端吞错。
- 需要重跑 match 生成新的 `.isat_match` 后，tracks 阶段才不会再出现 `scales` 缺失报错。
