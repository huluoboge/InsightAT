# 2026-12-26 room1 直接匹配策略评估

## 目标

评估鱼眼直接匹配选图和试验 PnP，加上逻辑 track 分裂，在 TUM-VI room1 上的效果、速度和内存。对照默认流程、仅 `twoview_ok` 建 track、分层 Union-Find 加逻辑分裂，以及分裂后再按 `twoview_ok` 做 PnP。精度口径与 [`2026-12-26-room1-direct-match-baseline.md`](2026-12-26-room1-direct-match-baseline.md) 相同。不重跑特征、匹配、几何和 room1 重建，不做 COLMAP，不改透视路径。

## 当时的问题

baseline 只记下这一次直接匹配自己的数字。要判断这套策略能不能留下，还要和旧方案比注册是否完整、缺口外 ATE、后段耗时，以及匹配图会不会把内存抬上去。旧报告里的全序列 ATE 含动捕缺口插值，不能直接当精度。

## 决定

1. 精度只采用排除动捕相邻间隔大于 20 ms 后、在剩余已注册帧上重新拟合的 ATE。全序列含插值的数字只作说明。
2. 对照方案的注册数、点数、最终 BA 像素 RMSE 从已有日志和 `jsonl` 核对。缺口外 ATE 原先没有按同一口径保存，本次用已有 `poses.json` 按 baseline 同一套插值和 Sim(3) 复算，没有重跑重建。
3. 特征、匹配、几何对所有方案都复用 2025-12-25 的 `/tmp/isat-tumvi-room1-full/`。直接匹配的 tracks 和增量是 2026-12-26 实测。
4. 代码以 worktree `InsightAT-direct-match` 为准。当前 `direct_match_support.cpp` 的修改时间晚于当时二进制，按同一编译选项重编后，目标文件与当时用于 room1 的目标文件逐字节相同。

## 效果

结果目录：`/home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/`。日志：`Registered 2821 / 2821`，`[unregistered_diag] All 2821 images registered.`，`points3D.bin (20128 points)`，最后一条 `raw pixel RMSE=0.407495 px`。

缺口外 ATE 的复算输入是各方案已有位姿。影像列表与 `/tmp/isat-tumvi-room1-full/run/images_all.json` 一致。

| 方案 | 注册 | 点数 | 最终 BA px | 缺口外帧数 | 中位 mm | RMSE mm | p95 mm | 最大 mm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 默认流程 | 1104/2821 | 5529 | 0.430004 | 1099 | 5.720 | 9.604 | 18.876 | 54.493 |
| 仅 `twoview_ok` 建 track | 2813/2821 | 26030 | 0.406894 | 2753 | 5.615 | 7.875 | 15.155 | 35.854 |
| 分层 UF + 逻辑分裂 | 2510/2821 | 24058 | 0.421173 | 2465 | 4.402 | 6.517 | 12.137 | 43.734 |
| 分裂后只认 `twoview_ok` 做 PnP | 2649/2821 | 23735 | 0.420147 | 2603 | 4.670 | 6.782 | 13.008 | 43.977 |
| 直接匹配 + 逻辑分裂 | 2821/2821 | 20128 | 0.407495 | 2756 | 4.361 | 5.553 | 9.456 | 29.388 |

直接匹配是唯一注册完整的方案。缺口外中位、RMSE、p95 和最大都低于四组对照。点数少于仅 `twoview_ok` 和两种分裂方案。最终 BA 像素 RMSE 接近仅 `twoview_ok` 的 0.406894 px，低于默认流程的 0.430004 px。

全序列含缺口插值的数字只说明评估脚本会把缺口连成直线。直接匹配全序列中位 7.803 mm、RMSE 36.721 mm，见 baseline。这组不作为精度。

直接匹配没有未注册帧。排除 65 张缺口帧后，最大误差 29.388 mm，出现在时间序号 1395、影像 1614，时间戳 `1520530377951410925`。同一集合里大于 2 cm 的有 6 帧，大于 5 cm 的有 0 帧。baseline 已记录：全序列大于 10 cm 的 33 帧都落在两段动捕长缺口里。

对照方案的最终 BA 来源：

- 默认：`/tmp/isat-tumvi-room1-full/run/logs/run_20261225_023540/detail.log` 最后一条 `0.430004 px`，`Registered 1104 / 2821`
- 仅 `twoview_ok`：`/tmp/isat-tumvi-room1-full/twoview/incremental_sfm.log` 最后一条 `0.406894 px`，`Registered 2813 / 2821`
- 分层分裂：`full-split-sfm.log` 最后一条 `0.421173 px`，`Registered 2510 / 2821`
- 分裂后 `twoview_ok` PnP：`/tmp/isat-tumvi-room1-full/split-twoview-ok-pnp-20261225/sfm.log` 最后一条 `0.420147 px`，`Registered 2649 / 2821`

点数与注册数也和 `baselines.jsonl`、`full-split.jsonl` 以及分裂后 PnP 报告一致。默认流程缺口外仍有 1 帧超过 5 cm。

## 速度

能比的是 tracks 和增量。特征 473.381 s、第二次提取 9.08062 s、检索匹配 1572.58 s、全分辨率匹配 697.052 s、正式几何 5036.71 s 都是复用，各方案相同。

| 方案 | tracks | 增量 | 来源 |
|---|---:|---:|---|
| 默认流程 | 1041.8 s | 365.71 s | `/tmp/isat-tumvi-room1-full/isat_sfm.log` 的 `Step [tracks]`、`Step [incremental-sfm]`。增量只注册 1104 张，不能和全长增量直接比快慢 |
| 仅 `twoview_ok` | 日志跨度 280.045 s | 日志跨度 730.570 s | 两份日志没有 `/usr/bin/time`，用首末 glog 时间戳相减 |
| 分层 UF + 逻辑分裂 | 14:34.31 | 17:06.35 | association `tracks.log`；`full-split-sfm.log` |
| 分裂后 `twoview_ok` PnP | 复用上一行 tracks | 18:41.20 | `split-twoview-ok-pnp-20261225/sfm.log` |
| 直接匹配 | 22:02.24 | 15:28.82 | `room1-full/tracks.log`、`sfm.log` |

直接匹配 tracks 为 22:02.24，长于分层 UF 的 14:34.31，因为这次还写出 `room.isat_cg`。`tracks.log` 里 Phase 0+1 为 1076.837 s，写出验证匹配在 00:05:16。增量 15:28.82，短于分层分裂的 17:06.35 和分裂后 `twoview_ok` PnP 的 18:41.20。

直接匹配增量内部拆分，来自 2819 条 `[timing][iter]`：选图 `choose` 264.879 s，试验 PnP `resect` 138.579 s，三角化 18.778 s，局部 BA 64.645 s，迭代内全局 BA 177.292 s，再三角化 96.821 s。对照日志没有按同一格式留下这组分段，因此选图和试验 PnP 只报直接匹配自己的数。

120 张子集的直接匹配增量日志写着 `elapsed=12.32`，只作规模参照，不进入 room1 对照表。

## 内存和磁盘

| 项目 | 数值 | 来源 |
|---|---:|---|
| 直接匹配 tracks 峰值 RSS | 17,069,108 KiB | `room1-full/tracks.log` |
| 直接匹配增量峰值 RSS | 6,832,368 KiB | `room1-full/sfm.log` |
| 分层 UF tracks 峰值 RSS | 15,533,872 KiB | association `tracks.log` |
| 分层分裂增量峰值 RSS | 6,832,104 KiB | `full-split-sfm.log` |
| 分裂后 `twoview_ok` PnP 增量峰值 RSS | 6,832,780 KiB | `split-twoview-ok-pnp-20261225/sfm.log` |
| `room.isat_cg` | 2,273,743,020 B | 结果目录文件大小 |
| `room.isat_tracks` | 1,191,363,697 B | 与分层 UF 产物同为 1,191,363,697 B |
| 120 张 `room.isat_cg` | 7,956,584 B | `room1-120/room.isat_cg` |
| 120 张 tracks 峰值 RSS | 76,208 KiB | `room1-120/tracks.log` |
| 120 张增量峰值 RSS | 470,960 KiB | `room1-120/sfm.log` 的 `rss_kb=470960` |

默认流程和仅 `twoview_ok` 的日志没有峰值 RSS，这里不补数字。

`room.isat_cg` 记录 2821 张影像、141,679,373 条无向边、283,358,746 条有向边。读取端 `VerifiedMatchIndex` 只保留 32 张影像的 CSR，按 `pread` 取块。`DirectMatchSupport` 按影像和特征保存支持计数，不把整张匹配图放进内存。增量峰值 RSS 与分层分裂、分裂后 `twoview_ok` PnP 都在 6,832,104–6,832,780 KiB，没有随 2.2 GB 匹配图一起涨上去。tracks 峰值比不写 `.isat_cg` 的分层 UF 高 1,535,236 KiB。120 张到 2821 张，tracks RSS 和增量 RSS 都明显上升；room1 这一档的增量峰值仍与另外两组完整增量重建同一量级。

## 质量和风险

选图和试验 PnP 不再使用未注册影像上的 Union-Find track。对应来自验证匹配：未注册特征连到已注册、且已挂到逻辑 track 并有三维点的观测，同一 track 只留票数最高的特征。PnP 成功后，内点再挂到对应逻辑 track。`sfm.log` 中 2819 张增量影像都有 `picked`，可接受试验 22,524 次，没有 `resection image` 失败行。可接受试验的最小内点数 35，最小内点率 0.272059。错误匹配仍可能进入候选；RANSAC 内点才会挂上。日志没有单独统计被拒绝的错误对应条数。

逻辑分裂按各次 `logical tracks:` 行相加：直接匹配 split 10,877，merged 2。唯一一次非零合并是 `merged=2`，当时 `n_reg=1805`。最后一行 `split_groups=2320`。同一计数方法下，分层分裂 split 15,756、merged 0，最后 `split_groups=2372`；分裂后 `twoview_ok` PnP split 15,067、merged 0，最后 `split_groups=2384`。合并在 room1 上只成功 2 次，合并规则是否足够，这次全量没有给出更多成功样本。合成测试 `SplitAndMergePreserveOwnersAndReuseSlot` 通过。

相对旧策略，直接匹配把注册从 2510、2649、2813 补到 2821，缺口外 RMSE 从 6.517–9.604 mm 降到 5.553 mm，增量墙钟短于两组分裂方案。代价是 tracks 多写 2.2 GB 匹配图，tracks 峰值 RSS 高于不写该文件的分层 UF。点数 20128，少于对照里注册较多的方案。

透视路径用 diff 核对。worktree 相对 `250627e`，`choose_resection_candidates` 和 `resection_single_image` 文本相同。`incremental_sfm_pipeline.cpp` 在非鱼眼分支仍调用 `choose_resection_candidates` 和 `resection_single_image`。鱼眼分支改为直接匹配选图和 `resection_direct_match`。

本次重编后运行：`test_direct_match_support`、`test_resection_candidate_cache`、`test_incremental_triangulation_fisheye`、`test_track_store_idc`、`test_resection_fisheye`，全部通过。

## 留下的限制

- 没有 COLMAP 对照。
- 默认流程和仅 `twoview_ok` 缺少峰值 RSS；仅 `twoview_ok` 的墙钟是日志时间戳跨度。
- 缺口外仍有 6 帧误差大于 2 cm，最大 29.388 mm。
- 逻辑合并在 room1 全量上只成功 2 次。
- 主检出 `feature/fisheye` 里另有未提交的关联补丁，不是这次直接匹配提交的内容。直接匹配代码在 worktree。
