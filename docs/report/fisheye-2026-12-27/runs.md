# 全部运行的命令、代码版本、精度、耗时和内存

日期：2026-12-27。[返回本日技术报告索引](README.md)。本页由 [data/make_run_index.py](data/make_run_index.py) 从原始归档生成，完整命令和环境变量也保存在 [data/runs.json](data/runs.json)。

耗时为进程墙钟时间（room4 和 room6 使用启动脚本记录的时间，其余使用 `/usr/bin/time -v`），内存为 `/usr/bin/time -v` 记录的最大驻留内存。预处理和重建分别列出。最终优化实验大多从保存的增量结果开始，其耗时只包含重放过程。诊断实验有部分并行运行，耗时不能直接用于性能比较。

位置误差由保存的位姿重新计算，每个结果独立做 Sim(3) 对齐，口径见 [精度评估口径](evaluation.md)。“代码版本”照录 `run_config.json`；`dirty` 表示构建时记录的工作区有未提交修改，具体说明见 [代码版本](overview.md#代码版本)。“—”表示该次运行没有保存相应记录。

## 预建轨迹与按需三角化对比

原始目录：`dual-track-out-20261226/`，归档：[data/dual-track-out-20261226.tar.xz](data/dual-track-out-20261226.tar.xz)。

| 运行 | 代码版本 | 注册 / 评估 | 中位数 mm | RMSE mm | P95 mm | 最大 mm | >50 mm | 耗时 s | 用户 CPU s | 峰值内存 GiB | 退出状态 |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `phase1-init` | — | 2 / 2 | nan | nan | nan | nan | 0 | 22.41 | 19.83 | 5.33 | 0 |
| `phase1-shared` | — | 2 / 2 | nan | nan | nan | nan | 0 | 21.82 | 19.41 | 5.33 | 0 |
| `room1-diag-B` | 589b93d | 60 / 60 | 2.63 | 2.80 | 3.91 | 6.32 | 0 | 78.66 | 319.66 | 6.52 | 0 |
| `room1-full-A` | 8c6f77c | 2821 / 2756 | 4.24 | 5.41 | 9.50 | 20.28 | 0 | 1109.34 | 2055.26 | 6.52 | 0 |
| `room1-full-B` | 8c6f77c | 2821 / 2756 | 4.20 | 5.07 | 8.70 | 19.82 | 0 | 2050.83 | 3613.58 | 6.52 | 0 |
| `room1-full-B3-4` | 8c6f77c | 2821 / 2756 | 3.93 | 4.75 | 8.13 | 14.50 | 0 | 1986.95 | 3412.62 | 6.52 | 0 |
| `room2-diag-A` | 589b93d | 60 / 60 | 15.86 | 19.40 | 37.34 | 40.59 | 0 | 54.70 | 275.09 | 5.33 | 0 |
| `room2-diag-B` | 589b93d | 60 / 60 | 15.58 | 19.84 | 38.81 | 44.09 | 0 | 75.43 | 455.71 | 5.33 | 0 |
| `room2-diag-B-refine` | 0ee5870 (dirty) | 600 / 599 | 696.70 | 808.04 | 1194.42 | 1475.12 | 598 | 327.20 | 1427.27 | 5.33 | 0 |
| `room2-diag-B3` | 589b93d | 60 / 60 | 16.10 | 19.37 | 36.00 | 47.09 | 0 | 80.21 | 505.05 | 5.33 | 0 |
| `room2-diag-B4` | 589b93d | 60 / 60 | 5.58 | 8.63 | 15.15 | 28.94 | 0 | 65.76 | 308.79 | 5.33 | 0 |
| `room2-full-A` | 8c6f77c | 2882 / 2573 | 9.71 | 15.91 | 21.76 | 208.09 | 35 | 964.67 | 2168.61 | 5.33 | 0 |
| `room2-full-A-589b93d` | 589b93d | 2882 / 2573 | 6.58 | 18.86 | 19.11 | 284.35 | 38 | 837.34 | 1901.79 | 5.33 | 0 |
| `room2-full-B` | 8c6f77c | 2882 / 2573 | 22.45 | 33.14 | 66.77 | 170.79 | 266 | 2122.31 | 4207.93 | 5.35 | 0 |
| `room2-full-B-0ee5870-aborted` | — | — | — | — | — | — | — | — | — | — | — |
| `room2-full-B-589b93d-aborted` | — | — | — | — | — | — | — | — | — | — | — |
| `room2-full-B-default` | 8c6f77c | 2876 / 2567 | 1245.25 | 1210.42 | 1575.55 | 1725.90 | 2566 | 2401.39 | 5303.37 | 5.37 | 0 |
| `room2-full-B3-4` | 8c6f77c | 2882 / 2573 | 21.79 | 28.25 | 55.10 | 84.99 | 181 | 1751.96 | 3345.20 | 5.35 | 0 |
| `room2-s250-A` | 589b93d | 250 / 250 | 5.70 | 31.49 | 49.30 | 194.18 | 12 | 105.16 | 552.29 | 5.33 | 0 |
| `room2-s250-A-R` | 589b93d | 250 / 250 | 5.93 | 28.73 | 53.37 | 200.97 | 14 | 109.86 | 586.54 | 5.33 | 0 |
| `room2-s250-A-seed2` | 589b93d | 250 / 250 | 7.22 | 35.30 | 55.00 | 236.15 | 19 | 106.02 | 510.60 | 5.33 | 0 |
| `room2-s250-A-seed3` | 589b93d | 250 / 250 | 6.53 | 26.76 | 38.20 | 176.67 | 10 | 103.61 | 492.56 | 5.33 | 0 |
| `room2-s250-B` | 589b93d | 250 / 250 | 525.14 | 601.21 | 1102.18 | 1197.97 | 249 | 183.67 | 845.31 | 5.33 | 0 |
| `room2-s250-B-R` | 589b93d | 250 / 250 | 5.76 | 11.76 | 23.64 | 57.51 | 1 | 180.41 | 629.30 | 5.33 | 0 |
| `room2-s250-B-default` | 589b93d | 241 / 241 | 521.76 | 590.18 | 1082.47 | 1157.77 | 240 | 182.10 | 764.62 | 5.33 | 0 |
| `room2-s250-B-seed2` | 589b93d | 250 / 250 | 489.90 | 561.44 | 1054.94 | 1175.45 | 249 | 185.35 | 710.28 | 5.33 | 0 |
| `room2-s250-B-seed3` | 589b93d | 250 / 250 | 506.40 | 578.26 | 1093.01 | 1175.27 | 249 | 190.48 | 841.70 | 5.33 | 0 |
| `room2-s250-B1` | 589b93d | 250 / 250 | 8.39 | 43.99 | 63.54 | 282.89 | 34 | 176.07 | 639.23 | 5.33 | 0 |
| `room2-s250-B2-1` | 589b93d | 250 / 250 | 529.90 | 603.16 | 1092.88 | 1154.10 | 249 | 182.21 | 837.32 | 5.33 | 0 |
| `room2-s250-B2-2` | 589b93d | 250 / 250 | 541.07 | 608.85 | 1086.36 | 1178.77 | 249 | 172.74 | 749.16 | 5.33 | 0 |
| `room2-s250-B3` | 589b93d | 250 / 250 | 482.93 | 557.22 | 1063.99 | 1194.77 | 249 | 161.36 | 690.69 | 5.33 | 0 |
| `room2-s250-B3-4` | 589b93d | 250 / 250 | 7.58 | 24.92 | 46.75 | 153.02 | 12 | 173.61 | 583.21 | 5.33 | 0 |
| `room2-short-A-dev30` | — | 30 / 30 | 6.50 | 7.50 | 12.83 | 17.11 | 0 | 31.96 | 197.36 | 5.33 | 0 |
| `room2-short-A0` | — | 250 / 250 | 7.62 | 55.46 | 166.28 | 282.47 | 42 | 97.39 | 486.11 | 5.33 | 0 |
| `room2-short-A0-repeat` | — | 250 / 250 | 8.33 | 53.45 | 146.69 | 282.53 | 40 | 108.23 | 681.66 | 5.33 | 0 |
| `room2-short-B-dev1` | — | 30 / 30 | 6.98 | 8.11 | 14.05 | 18.01 | 0 | 46.15 | 291.26 | 5.33 | 0 |
| `room2-short-B-dev2` | — | 30 / 30 | 5.89 | 8.15 | 16.18 | 21.08 | 0 | 45.89 | 285.17 | 5.33 | 0 |
| `room2-short-B-dev3` | — | 30 / 30 | 7.36 | 8.43 | 14.28 | 20.46 | 0 | 42.90 | 298.84 | 5.33 | 0 |
| `room2-short-B-devpixel` | — | 30 / 30 | 11.20 | 13.26 | 22.85 | 24.73 | 0 | 36.06 | 187.28 | 5.33 | 0 |
| `room2-short-phase1` | — | 250 / 250 | 8.12 | 42.26 | 68.19 | 232.01 | 20 | 94.16 | 516.55 | 5.33 | 0 |
| `room2-short-phase2` | — | 250 / 250 | 6.54 | 33.12 | 52.23 | 239.78 | 15 | 96.93 | 560.32 | 5.33 | 0 |

### 预建轨迹与按需三角化对比：完整命令

**`phase1-init`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT/build/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/phase1-init/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --logical-tracks --max-registered-images 2 --initial-pair 2114\,2324 --save-initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-prebuilt.json --random-seed 1 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/phase1-init/poses.jsonl
```

**`phase1-shared`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT/build/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/phase1-shared/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --logical-tracks --max-registered-images 2 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-prebuilt.json --save-initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-shared-check.json
```

**`room1-diag-B`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room1-diag-B/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --track-mode incremental --initial-pair 1560\,1631 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room1-initial-direct.json --random-seed 1 --max-registered-images 60 --weak-image-recovery off --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room1-diag-B/snapshots.jsonl
```

**`room1-full-A`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_8c6f77c -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room1-full-A/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 1560\,1631 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room1-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off
```

**`room1-full-B`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_8c6f77c -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room1-full-B/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 1560\,1631 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room1-initial-direct.json --random-seed 1 --track-mode incremental --weak-image-recovery off
```

**`room1-full-B3-4`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_8c6f77c -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room1-full-B3-4/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 1560\,1631 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room1-initial-direct.json --random-seed 1 --track-mode incremental --weak-image-recovery off --track-mode-config /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/configs/B3-4px.json
```

**`room2-diag-A`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-diag-A/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --track-mode prebuilt --logical-tracks --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --max-registered-images 60 --weak-image-recovery off --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-diag-A/snapshots.jsonl
```

**`room2-diag-B`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-diag-B/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --track-mode incremental --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --max-registered-images 60 --weak-image-recovery off --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-diag-B/snapshots.jsonl
```

**`room2-diag-B-refine`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_refine_dev -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-diag-B-refine/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --track-mode incremental --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --max-registered-images 600 --weak-image-recovery off
```

**`room2-diag-B3`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-diag-B3/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --track-mode incremental --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --max-registered-images 60 --weak-image-recovery off --track-mode-config /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/configs/B3-pixel.json --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-diag-B3/snapshots.jsonl
```

**`room2-diag-B4`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-diag-B4/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --track-mode incremental --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --max-registered-images 60 --weak-image-recovery off --track-mode-config /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/dev-pixel.json --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-diag-B4/snapshots.jsonl
```

**`room2-full-A`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_8c6f77c -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off
```

**`room2-full-A-589b93d`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off
```

**`room2-full-B`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_8c6f77c -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-B/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode incremental --weak-image-recovery off
```

**`room2-full-B-0ee5870-aborted`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_0ee5870 -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-B/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode incremental --weak-image-recovery off
```

**`room2-full-B-589b93d-aborted`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-B/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode incremental --weak-image-recovery off
```

**`room2-full-B-default`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_8c6f77c -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-B-default/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode incremental
```

**`room2-full-B3-4`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_8c6f77c -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-B3-4/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode incremental --weak-image-recovery off --track-mode-config /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/configs/B3-4px.json
```

**`room2-s250-A`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-s250-A/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --max-registered-images 250 --track-mode prebuilt --logical-tracks --weak-image-recovery off
```

**`room2-s250-A-R`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-s250-A-R/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --max-registered-images 250 --track-mode prebuilt --logical-tracks --weak-image-recovery weak
```

**`room2-s250-A-seed2`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-s250-A-seed2/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 2 --max-registered-images 250 --track-mode prebuilt --logical-tracks --weak-image-recovery off
```

**`room2-s250-A-seed3`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-s250-A-seed3/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 3 --max-registered-images 250 --track-mode prebuilt --logical-tracks --weak-image-recovery off
```

**`room2-s250-B`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-s250-B/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --max-registered-images 250 --track-mode incremental --weak-image-recovery off
```

**`room2-s250-B-R`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-s250-B-R/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --max-registered-images 250 --track-mode incremental --weak-image-recovery weak
```

**`room2-s250-B-default`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-s250-B-default/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --max-registered-images 250 --track-mode incremental
```

**`room2-s250-B-seed2`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-s250-B-seed2/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 2 --max-registered-images 250 --track-mode incremental --weak-image-recovery off
```

**`room2-s250-B-seed3`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-s250-B-seed3/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 3 --max-registered-images 250 --track-mode incremental --weak-image-recovery off
```

**`room2-s250-B1`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-s250-B1/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --max-registered-images 250 --track-mode incremental --weak-image-recovery off --track-mode-config /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/configs/B1-voted.json
```

**`room2-s250-B2-1`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-s250-B2-1/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --max-registered-images 250 --track-mode incremental --weak-image-recovery off --track-mode-config /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/configs/B2-depth1.json
```

**`room2-s250-B2-2`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-s250-B2-2/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --max-registered-images 250 --track-mode incremental --weak-image-recovery off --track-mode-config /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/configs/B2-depth2.json
```

**`room2-s250-B3`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-s250-B3/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --max-registered-images 250 --track-mode incremental --weak-image-recovery off --track-mode-config /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/configs/B3-pixel.json
```

**`room2-s250-B3-4`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_589b93d -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-s250-B3-4/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114\,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --max-registered-images 250 --track-mode incremental --weak-image-recovery off --track-mode-config /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/configs/B3-4px.json
```

**`room2-short-A-dev30`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_dev3 -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-short-A-dev30/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --track-mode prebuilt --logical-tracks --initial-pair 2114\,2324 --max-registered-images 30 --weak-image-recovery off
```

**`room2-short-A0`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_baseline -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-short-A0/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --logical-tracks --max-registered-images 250
```

**`room2-short-A0-repeat`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_baseline -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-short-A0-repeat/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --logical-tracks --max-registered-images 250
```

**`room2-short-B-dev1`**

```bash
../InsightAT/build/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-short-B-dev1/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --track-mode incremental --initial-pair 2114\,2324 --max-registered-images 30 --weak-image-recovery off
```

**`room2-short-B-dev2`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_dev2 -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-short-B-dev2/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --track-mode incremental --initial-pair 2114\,2324 --max-registered-images 30 --weak-image-recovery off
```

**`room2-short-B-dev3`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_dev3 -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-short-B-dev3/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --track-mode incremental --initial-pair 2114\,2324 --max-registered-images 30 --weak-image-recovery off
```

**`room2-short-B-devpixel`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_dev3 -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-short-B-devpixel/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --track-mode incremental --initial-pair 2114\,2324 --max-registered-images 30 --weak-image-recovery off --track-mode-config /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/dev-pixel.json
```

**`room2-short-phase1`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT/../dual-track-out-20261226/bin/phase1 -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-short-phase1/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --logical-tracks --max-registered-images 250 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT/../dual-track-out-20261226/room2-short-phase1/poses.jsonl
```

**`room2-short-phase2`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/phase2 -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-short-phase2/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --logical-tracks --max-registered-images 250
```

## sub BA 采样对照

原始目录：`room2-prebuilt-diag-20261227/`，归档：[data/room2-prebuilt-diag-20261227.tar.xz](data/room2-prebuilt-diag-20261227.tar.xz)。

| 运行 | 代码版本 | 注册 / 评估 | 中位数 mm | RMSE mm | P95 mm | 最大 mm | >50 mm | 耗时 s | 用户 CPU s | 峰值内存 GiB | 退出状态 |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `room2-no-obs-cap` | 8c6f77c | 250 / 250 | 5.80 | 25.09 | 40.80 | 189.74 | 7 | 160.67 | 769.55 | 5.33 | 0 |
| `room2-no-sampling` | 8c6f77c | 250 / 250 | 6.94 | 38.05 | 58.64 | 219.61 | 17 | 151.05 | 607.44 | 5.33 | 0 |
| `room2-no-track-sampling` | 8c6f77c | 250 / 250 | 5.64 | 22.46 | 31.43 | 159.47 | 10 | 119.43 | 526.61 | 5.33 | 0 |
| `room2-s250` | 8c6f77c | 250 / 250 | 6.17 | 30.20 | 49.77 | 194.07 | 13 | 103.92 | 512.83 | 5.33 | 0 |

### sub BA 采样对照：完整命令

**`room2-no-obs-cap`**

```bash
/tmp/room2-prebuilt-diag/isat_diag_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /tmp/room2-prebuilt-diag/room2-no-obs-cap/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --max-registered-images 250 --track-mode prebuilt --logical-tracks --weak-image-recovery off --pose-snapshots /tmp/room2-prebuilt-diag/room2-no-obs-cap/snapshots.jsonl --ba-threads 6
```

**`room2-no-sampling`**

```bash
/tmp/room2-prebuilt-diag/isat_diag_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /tmp/room2-prebuilt-diag/room2-no-sampling/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --max-registered-images 250 --track-mode prebuilt --logical-tracks --weak-image-recovery off --pose-snapshots /tmp/room2-prebuilt-diag/room2-no-sampling/snapshots.jsonl --ba-threads 6 --skip-2degree-tracks 0 --ba-grid-subset 0
```

**`room2-no-track-sampling`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_8c6f77c -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /tmp/room2-prebuilt-diag/room2-no-track-sampling/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --max-registered-images 250 --track-mode prebuilt --logical-tracks --weak-image-recovery off --pose-snapshots /tmp/room2-prebuilt-diag/room2-no-track-sampling/snapshots.jsonl --skip-2degree-tracks 0 --ba-grid-subset 0 --ba-threads 6
```

**`room2-s250`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_8c6f77c -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /tmp/room2-prebuilt-diag/room2-s250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --max-registered-images 250 --track-mode prebuilt --logical-tracks --weak-image-recovery off --pose-snapshots /tmp/room2-prebuilt-diag/room2-s250/snapshots.jsonl
```

## 大误差原因与几何验证阈值

原始目录：`room2-error-cause-20261227/`，归档：[data/room2-error-cause-20261227.tar.xz](data/room2-error-cause-20261227.tar.xz)。

| 运行 | 代码版本 | 注册 / 评估 | 中位数 mm | RMSE mm | P95 mm | 最大 mm | >50 mm | 耗时 s | 用户 CPU s | 峰值内存 GiB | 退出状态 |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `altpair-250` | — | — | — | — | — | — | — | 37.73 | 34.22 | 5.33 | 1 |
| `altpair-557-1562-250` | 8c6f77c | 250 / 250 | 1.49 | 1.84 | 3.33 | 5.07 | 0 | 106.88 | 263.44 | 5.33 | 0 |
| `altpair-557-1562-250-repeat` | 8c6f77c | 250 / 250 | 1.49 | 1.84 | 3.33 | 5.07 | 0 | 105.32 | 277.78 | 5.33 | 0 |
| `altpair-repeat-250` | — | — | — | — | — | — | — | 37.53 | 34.58 | 5.33 | 1 |
| `baseline-250` | 8c6f77c | 250 / 250 | 21.38 | 92.44 | 248.57 | 359.22 | 71 | 166.37 | 327.05 | 5.33 | 0 |
| `baseline-repeat-250` | 8c6f77c | 250 / 250 | 8.10 | 51.10 | 120.08 | 310.97 | 24 | 172.94 | 314.51 | 5.33 | 0 |
| `defer-250` | 8c6f77c | 250 / 250 | 4.39 | 16.79 | 35.95 | 152.91 | 2 | 147.90 | 272.60 | 5.33 | 0 |
| `defer-repeat-250` | 8c6f77c | 250 / 250 | 4.35 | 32.10 | 40.00 | 295.08 | 5 | 147.09 | 395.49 | 5.33 | 0 |
| `geo-4 [geo]` | — | — | — | — | — | — | — | 1653.14 | 18229.28 | 9.95 | 0 |
| `geo-4 [tracks]` | — | — | — | — | — | — | — | 1306.31 | 255.25 | 12.49 | 0 |
| `geo-sample/16 [geo]` | — | — | — | — | — | — | — | 8.68 | 14.63 | 0.04 | 0 |
| `geo-sample/2 [geo]` | — | — | — | — | — | — | — | 3.33 | 12.95 | 0.04 | 0 |
| `geo-sample/4 [geo]` | — | — | — | — | — | — | — | 3.42 | 13.16 | 0.04 | 0 |
| `geo-sample/8 [geo]` | — | — | — | — | — | — | — | 3.50 | 13.54 | 0.04 | 0 |
| `geo4-250` | 8c6f77c | 250 / 250 | 6.04 | 32.73 | 51.25 | 215.63 | 15 | 124.76 | 328.86 | 5.20 | 0 |
| `geo4-repeat-250` | 8c6f77c | 250 / 250 | 7.91 | 56.34 | 162.81 | 250.52 | 27 | 116.06 | 314.38 | 5.20 | 0 |
| `official-250` | 8c6f77c | 250 / 250 | 6.28 | 32.45 | 52.50 | 219.48 | 14 | 138.98 | 352.53 | 5.33 | 0 |
| `pnp4-250` | 8c6f77c | 250 / 250 | 6.13 | 27.47 | 47.47 | 249.59 | 12 | 138.93 | 238.07 | 5.33 | 0 |
| `reversepair-250` | 8c6f77c | 250 / 250 | 17.05 | 92.47 | 248.28 | 363.97 | 66 | 115.02 | 323.34 | 5.33 | 0 |
| `reversepair-repeat-250` | 8c6f77c | 250 / 250 | 6.65 | 35.56 | 54.63 | 240.85 | 15 | 123.06 | 350.77 | 5.33 | 0 |
| `scale-fix-250` | 8c6f77c | 250 / 250 | 7.03 | 37.49 | 63.82 | 258.83 | 18 | 114.49 | 313.49 | 5.33 | 0 |
| `scale-weight-250` | 8c6f77c | 250 / 250 | 15.52 | 79.84 | 185.62 | 645.14 | 54 | 163.26 | 323.66 | 5.33 | 0 |
| `scale-weight-repeat-250` | 8c6f77c | 250 / 250 | 20.25 | 96.42 | 268.99 | 364.95 | 70 | 147.81 | 250.83 | 5.33 | 0 |

### 大误差原因与几何验证阈值：完整命令

**`altpair-250`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/altpair-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2298,2515 --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/altpair-250/snapshots.jsonl --max-registered-images 250
```

**`altpair-557-1562-250`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/altpair-557-1562-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 557,1562 --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/altpair-557-1562-250/snapshots.jsonl --max-registered-images 250
```

**`altpair-557-1562-250-repeat`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/altpair-557-1562-250-repeat/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 557,1562 --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/altpair-557-1562-250-repeat/snapshots.jsonl --max-registered-images 250
```

**`altpair-repeat-250`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/altpair-repeat-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2298,2515 --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/altpair-repeat-250/snapshots.jsonl --max-registered-images 250
```

**`baseline-250`**

```bash
ISAT_DIAG_MAPS=1 /tmp/room2-cause/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/baseline-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/baseline-250/snapshots.jsonl --max-registered-images 250
```

**`baseline-repeat-250`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/baseline-repeat-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/baseline-repeat-250/snapshots.jsonl --max-registered-images 250
```

**`defer-250`**

```bash
ISAT_DIAG_DEFER_FILE=/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/defer-bad.txt ISAT_DIAG_DEFER_UNTIL=200 /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/defer-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/defer-250/snapshots.jsonl --max-registered-images 250
```

**`defer-repeat-250`**

```bash
ISAT_DIAG_DEFER_FILE=/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/defer-bad.txt ISAT_DIAG_DEFER_UNTIL=200 /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/defer-repeat-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/defer-repeat-250/snapshots.jsonl --max-registered-images 250
```

**`geo-4 [geo]`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT/build/isat_geo -i /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/match/pairs_matched.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/match -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo-4/geo --image-list /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -t 4 --min-inliers 10 --backend poselib --estimate-h --twoview --camera-model opencv_fisheye -j 12
```

**`geo-4 [tracks]`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT/build/isat_tracks -i /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo-4/geo/pairs.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/match -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo-4/geo -l /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo-4/room.isat_tracks --min-track-length 2 --hierarchical-uf -v
```

**`geo-sample/16 [geo]`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT/build/isat_geo -i /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo-sample/pairs.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/match -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo-sample/16/geo --image-list /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -t 16 --min-inliers 10 --backend poselib --estimate-h --twoview --camera-model opencv_fisheye -j 4
```

**`geo-sample/2 [geo]`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT/build/isat_geo -i /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo-sample/pairs.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/match -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo-sample/2/geo --image-list /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -t 2 --min-inliers 10 --backend poselib --estimate-h --twoview --camera-model opencv_fisheye -j 4
```

**`geo-sample/4 [geo]`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT/build/isat_geo -i /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo-sample/pairs.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/match -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo-sample/4/geo --image-list /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -t 4 --min-inliers 10 --backend poselib --estimate-h --twoview --camera-model opencv_fisheye -j 4
```

**`geo-sample/8 [geo]`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT/build/isat_geo -i /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo-sample/pairs.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/match -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo-sample/8/geo --image-list /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -t 8 --min-inliers 10 --backend poselib --estimate-h --twoview --camera-model opencv_fisheye -j 4
```

**`geo4-250`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo-4/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo-4/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo-4/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo4-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo4-250/snapshots.jsonl --max-registered-images 250
```

**`geo4-repeat-250`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo-4/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo-4/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo-4/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo4-repeat-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/geo4-repeat-250/snapshots.jsonl --max-registered-images 250
```

**`official-250`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_8c6f77c -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/official-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/official-250/snapshots.jsonl --max-registered-images 250
```

**`pnp4-250`**

```bash
ISAT_DIAG_PNP=4 /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/pnp4-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/pnp4-250/snapshots.jsonl --max-registered-images 250
```

**`reversepair-250`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/reversepair-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2324,2114 --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/reversepair-250/snapshots.jsonl --max-registered-images 250
```

**`reversepair-repeat-250`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/reversepair-repeat-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2324,2114 --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/reversepair-repeat-250/snapshots.jsonl --max-registered-images 250
```

**`scale-fix-250`**

```bash
ISAT_DIAG_SCALE=fix /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/scale-fix-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/scale-fix-250/snapshots.jsonl --max-registered-images 250
```

**`scale-weight-250`**

```bash
ISAT_DIAG_SCALE=1000000 /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/scale-weight-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/scale-weight-250/snapshots.jsonl --max-registered-images 250
```

**`scale-weight-repeat-250`**

```bash
ISAT_DIAG_SCALE=1000000 /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/scale-weight-repeat-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/scale-weight-repeat-250/snapshots.jsonl --max-registered-images 250
```

## 全局 BA 重放与单因素对照

原始目录：`room2-ba-replay-20261227/`，归档：[data/room2-ba-replay-20261227.tar.xz](data/room2-ba-replay-20261227.tar.xz)。

| 运行 | 代码版本 | 注册 / 评估 | 中位数 mm | RMSE mm | P95 mm | 最大 mm | >50 mm | 耗时 s | 用户 CPU s | 峰值内存 GiB | 退出状态 |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `auto-250` | 8c6f77c | 250 / 250 | 6.69 | 35.69 | 56.58 | 215.35 | 18 | 222.21 | 780.33 | 5.33 | 0 |
| `baseline-250` | 8c6f77c | 250 / 250 | 22.63 | 94.38 | 253.16 | 356.35 | 71 | 132.94 | 455.20 | 5.33 | 0 |
| `baseline-region-250` | 8c6f77c | 250 / 250 | 6.21 | 36.92 | 65.03 | 237.04 | 19 | 154.08 | 468.11 | 5.33 | 0 |
| `baseline-repeat-250` | 8c6f77c | 250 / 250 | 79.47 | 189.03 | 451.14 | 577.48 | 174 | 149.24 | 427.04 | 5.33 | 0 |
| `capture5` | 8c6f77c | 5 / 5 | 2.05 | 1.90 | 2.21 | 2.22 | 0 | 37.47 | 44.57 | 5.33 | 0 |
| `cpu-250` | 8c6f77c | 250 / 250 | 7.67 | 36.58 | 66.78 | 233.64 | 19 | 133.25 | 272.40 | 5.33 | 0 |
| `discarded-build-flags/baseline-250` | — | — | — | — | — | — | — | — | — | — | — |
| `discarded-build-flags/nosampling-250` | — | — | — | — | — | — | — | — | — | — | — |
| `discarded-build-flags/parallax-250` | — | — | — | — | — | — | — | — | — | — | — |
| `double-250` | 8c6f77c | 250 / 250 | 8.60 | 61.21 | 181.75 | 285.53 | 45 | 143.80 | 314.44 | 5.33 | 0 |
| `expand-250` | 8c6f77c | 250 / 250 | 306.26 | 408.61 | 729.30 | 900.81 | 249 | 140.91 | 347.33 | 5.33 | 0 |
| `filter1-250` | 8c6f77c | 250 / 250 | 6.65 | 41.51 | 66.61 | 241.11 | 18 | 148.63 | 366.51 | 5.33 | 0 |
| `near-250` | 8c6f77c | 250 / 250 | 6.82 | 13.51 | 30.55 | 64.60 | 1 | 128.48 | 230.83 | 5.33 | 0 |
| `near-repeat-250` | 8c6f77c | 250 / 250 | 6.82 | 13.51 | 30.55 | 64.60 | 1 | 109.71 | 245.72 | 5.33 | 0 |
| `nonormalize-250` | 8c6f77c | 250 / 250 | 7.40 | 38.87 | 58.31 | 238.65 | 21 | 141.41 | 370.38 | 5.33 | 0 |
| `nosampling-250` | 8c6f77c | 250 / 250 | 6.41 | 26.49 | 47.42 | 167.79 | 10 | 132.75 | 422.66 | 5.33 | 0 |
| `nosampling-repeat-250` | 8c6f77c | 250 / 250 | 6.70 | 40.88 | 79.77 | 233.16 | 15 | 140.74 | 387.36 | 5.33 | 0 |
| `parallax-250` | 8c6f77c | 250 / 250 | 2.30 | 3.28 | 5.20 | 24.52 | 0 | 120.11 | 287.28 | 5.33 | 0 |
| `parallax-region-250` | 8c6f77c | 250 / 250 | 4.41 | 6.04 | 10.71 | 27.64 | 0 | 143.23 | 308.06 | 5.33 | 0 |
| `parallax-region-repeat-250` | 8c6f77c | 250 / 250 | 2.65 | 4.05 | 6.98 | 24.98 | 0 | 131.04 | 300.05 | 5.33 | 0 |
| `parallax3-250` | 8c6f77c | 250 / 250 | 5.08 | 23.43 | 49.16 | 149.40 | 12 | 140.50 | 339.93 | 5.33 | 0 |
| `parallax5-250` | 8c6f77c | 250 / 250 | 6.26 | 10.08 | 20.19 | 26.38 | 0 | 115.76 | 441.10 | 5.33 | 0 |
| `skip5-250` | 8c6f77c | 250 / 250 | 12.32 | 79.08 | 217.65 | 313.70 | 63 | 137.89 | 343.59 | 5.33 | 0 |

### 全局 BA 重放与单因素对照：完整命令

**`auto-250`**

```bash
ISAT_REPLAY_DIFF=auto /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/auto-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/auto-250/snapshots.jsonl --max-registered-images 250
```

**`baseline-250`**

```bash
ISAT_D_DUMP=/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/baseline-250/dump /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/baseline-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/baseline-250/snapshots.jsonl --max-registered-images 250
```

**`baseline-region-250`**

```bash
ISAT_D_PREFER_FILE=/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/original_region_images.txt ISAT_D_PREFER_FROM=20 /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/baseline-region-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/baseline-region-250/snapshots.jsonl --max-registered-images 250
```

**`baseline-repeat-250`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/baseline-repeat-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/baseline-repeat-250/snapshots.jsonl --max-registered-images 250
```

**`capture5`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/bin/isat_incremental_sfm_8c6f77c -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/capture5/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/capture5/snapshots.jsonl --max-registered-images 5 --ba-snapshot-dir /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/capture5/ba
```

**`cpu-250`**

```bash
ISAT_REPLAY_SOLVER=cpu /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/cpu-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/cpu-250/snapshots.jsonl --max-registered-images 250
```

**`discarded-build-flags/baseline-250`**

```bash
ISAT_D_DUMP=/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/baseline-250/dump /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/baseline-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/baseline-250/snapshots.jsonl --max-registered-images 250 --ba-snapshot-dir /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/baseline-250/ba
```

**`discarded-build-flags/nosampling-250`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/nosampling-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/nosampling-250/snapshots.jsonl --max-registered-images 250 --skip-2degree-tracks 0 --ba-grid-subset 0
```

**`discarded-build-flags/parallax-250`**

```bash
ISAT_D_SELECT=parallax ISAT_D_DUMP=/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/parallax-250/dump /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/parallax-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/parallax-250/snapshots.jsonl --max-registered-images 250 --ba-snapshot-dir /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/parallax-250/dump_ba
```

**`double-250`**

```bash
ISAT_D_DOUBLE=1 /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/double-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/double-250/snapshots.jsonl --max-registered-images 250
```

**`expand-250`**

```bash
ISAT_D_SELECT=expand /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/expand-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/expand-250/snapshots.jsonl --max-registered-images 250
```

**`filter1-250`**

```bash
ISAT_D_BA=filter1 /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/filter1-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/filter1-250/snapshots.jsonl --max-registered-images 250
```

**`near-250`**

```bash
ISAT_D_BA=near /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/near-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/near-250/snapshots.jsonl --max-registered-images 250
```

**`near-repeat-250`**

```bash
ISAT_D_BA=near /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/near-repeat-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/near-repeat-250/snapshots.jsonl --max-registered-images 250
```

**`nonormalize-250`**

```bash
ISAT_D_NO_NORMALIZE=1 /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/nonormalize-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/nonormalize-250/snapshots.jsonl --max-registered-images 250
```

**`nosampling-250`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/nosampling-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/nosampling-250/snapshots.jsonl --max-registered-images 250 --skip-2degree-tracks 0 --ba-grid-subset 0
```

**`nosampling-repeat-250`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/nosampling-repeat-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/nosampling-repeat-250/snapshots.jsonl --max-registered-images 250 --skip-2degree-tracks 0 --ba-grid-subset 0
```

**`parallax-250`**

```bash
ISAT_D_SELECT=parallax ISAT_D_DUMP=/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/parallax-250/dump /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/parallax-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/parallax-250/snapshots.jsonl --max-registered-images 250
```

**`parallax-region-250`**

```bash
ISAT_D_SELECT=parallax ISAT_D_PREFER_FILE=/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/original_region_images.txt ISAT_D_PREFER_FROM=20 /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/parallax-region-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/parallax-region-250/snapshots.jsonl --max-registered-images 250
```

**`parallax-region-repeat-250`**

```bash
ISAT_D_SELECT=parallax ISAT_D_PREFER_FILE=/home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/original_region_images.txt ISAT_D_PREFER_FROM=20 /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/parallax-region-repeat-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/parallax-region-repeat-250/snapshots.jsonl --max-registered-images 250
```

**`parallax3-250`**

```bash
ISAT_D_SELECT=parallax ISAT_D_SELECT_UNTIL=3 /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/parallax3-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/parallax3-250/snapshots.jsonl --max-registered-images 250
```

**`parallax5-250`**

```bash
ISAT_D_SELECT=parallax ISAT_D_SELECT_UNTIL=5 /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/parallax5-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/parallax5-250/snapshots.jsonl --max-registered-images 250
```

**`skip5-250`**

```bash
ISAT_D_BA=skip ISAT_D_FROM=5 ISAT_D_TO=5 /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/isat_cause_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/skip5-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 4 --pose-snapshots /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-ba-replay-20261227/skip5-250/snapshots.jsonl --max-registered-images 250
```

## room1 和 room2 最终重新注册与高精度优化

原始目录：`fisheye-final-refinement-20261227/`，归档：[data/fisheye-final-refinement-20261227.tar.xz](data/fisheye-final-refinement-20261227.tar.xz)。

| 运行 | 代码版本 | 注册 / 评估 | 中位数 mm | RMSE mm | P95 mm | 最大 mm | >50 mm | 耗时 s | 用户 CPU s | 峰值内存 GiB | 退出状态 |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `debug-250` | 533f1fb (dirty) | 250 / 250 | 6.28 | 32.45 | 52.50 | 219.48 | 14 | 37.81 | 38.49 | 5.33 | 0 |
| `initial-implementation/room1-combined` | — | — | — | — | — | — | — | — | — | — | — |
| `initial-implementation/room2-ba` | 338366e (dirty) | 2882 / 2573 | 9.71 | 15.91 | 21.76 | 208.09 | 35 | 98.54 | 105.97 | 5.33 | 0 |
| `initial-implementation/room2-combined` | 338366e (dirty) | 2882 / 2573 | 9.80 | 11.78 | 19.70 | 31.54 | 0 | 345.38 | 587.81 | 6.69 | 0 |
| `initial-implementation/room2-rereg` | 338366e (dirty) | 2882 / 2573 | 9.80 | 11.85 | 19.82 | 33.15 | 0 | 172.86 | 235.01 | 6.63 | 0 |
| `room1-ba` | 533f1fb (dirty) | 2821 / 2756 | 4.14 | 4.96 | 8.55 | 18.77 | 0 | 120.00 | 128.11 | 6.52 | 0 |
| `room1-combined` | 533f1fb (dirty) | 2821 / 2756 | 3.96 | 4.85 | 8.53 | 15.87 | 0 | 338.60 | 606.27 | 8.01 | 0 |
| `room1-high` | 533f1fb (dirty) | 2821 / 2756 | 3.96 | 4.85 | 8.53 | 15.87 | 0 | 320.39 | 499.31 | 8.00 | 0 |
| `room1-rereg` | 533f1fb (dirty) | 2821 / 2756 | 4.24 | 5.41 | 9.50 | 20.28 | 0 | 50.65 | 70.69 | 7.89 | 0 |
| `room2-250` | 338366e (dirty) | 2156 / 2126 | 9.10 | 20.39 | 42.21 | 137.86 | 78 | 129.56 | 413.32 | 6.60 | 0 |
| `room2-2px` | 533f1fb (dirty) | 2882 / 2573 | 3.27 | 4.00 | 6.87 | 16.08 | 0 | 637.13 | 959.25 | 6.69 | 0 |
| `room2-4px` | 533f1fb (dirty) | 2882 / 2573 | 3.60 | 4.48 | 7.78 | 17.64 | 0 | 446.64 | 699.37 | 6.68 | 0 |
| `room2-ba` | 533f1fb (dirty) | 2882 / 2573 | 4.49 | 11.80 | 11.38 | 216.25 | 17 | 386.01 | 432.90 | 5.33 | 0 |
| `room2-coincident` | 533f1fb (dirty) | 2882 / 2573 | 4.33 | 5.23 | 8.96 | 15.69 | 0 | 128.54 | 185.82 | 6.63 | 0 |
| `room2-combined` | 533f1fb (dirty) | 2882 / 2573 | 3.67 | 4.52 | 7.72 | 17.17 | 0 | 457.01 | 707.97 | 6.69 | 0 |
| `room2-combined-repeat2` | 533f1fb (dirty) | 2882 / 2573 | 3.65 | 4.52 | 7.86 | 15.66 | 0 | 484.54 | 744.55 | 6.69 | 0 |
| `room2-combined-repeat3` | 533f1fb (dirty) | 2882 / 2573 | 3.71 | 4.55 | 7.82 | 17.68 | 0 | 476.45 | 734.75 | 6.69 | 0 |
| `room2-count` | 533f1fb (dirty) | 2882 / 2573 | 9.71 | 15.91 | 21.76 | 208.09 | 35 | 43.73 | 63.88 | 6.58 | 0 |
| `room2-e2e-direct` | 533f1fb (dirty) | 100 / 100 | 22.09 | 36.68 | 65.43 | 136.73 | 9 | 97.18 | 274.11 | 6.66 | 0 |
| `room2-e2e-disabled` | 533f1fb (dirty) | 100 / 100 | 22.21 | 36.68 | 65.50 | 136.79 | 9 | 79.79 | 232.32 | 5.33 | 0 |
| `room2-e2e-replay` | 533f1fb (dirty) | 100 / 100 | 2.91 | 3.72 | 6.68 | 9.03 | 0 | 64.90 | 105.80 | 6.59 | 0 |
| `room2-e2e-save` | 533f1fb (dirty) | 100 / 100 | 22.18 | 36.62 | 65.56 | 136.85 | 9 | 72.77 | 209.64 | 5.33 | 0 |
| `room2-gain10` | 533f1fb (dirty) | 2882 / 2573 | 4.30 | 5.25 | 8.90 | 21.39 | 0 | 411.61 | 506.65 | 6.63 | 0 |
| `room2-gain20` | 533f1fb (dirty) | 2882 / 2573 | 4.25 | 5.41 | 9.22 | 29.88 | 0 | 296.83 | 378.36 | 6.63 | 0 |
| `room2-high` | 533f1fb (dirty) | 2882 / 2573 | 3.95 | 11.48 | 9.74 | 215.66 | 17 | 602.40 | 881.37 | 6.69 | 0 |
| `room2-no-rebuild` | 533f1fb (dirty) | 2882 / 2573 | 3.92 | 4.82 | 8.34 | 19.66 | 0 | 557.43 | 792.30 | 6.63 | 0 |
| `room2-no-reverify` | 533f1fb (dirty) | 2882 / 2573 | 3.64 | 4.50 | 7.79 | 20.74 | 0 | 429.95 | 606.41 | 6.70 | 0 |
| `room2-no-supplement` | 533f1fb (dirty) | 2882 / 2573 | 3.79 | 4.74 | 8.24 | 18.31 | 0 | 412.55 | 682.96 | 6.69 | 0 |
| `room2-obs24` | 533f1fb (dirty) | 2882 / 2573 | 3.19 | 3.96 | 6.94 | 16.70 | 0 | 551.72 | 916.43 | 6.71 | 0 |
| `room2-record` | 533f1fb (dirty) | 2882 / 2573 | 9.71 | 15.91 | 21.76 | 208.09 | 35 | 42.52 | 60.55 | 6.57 | 0 |
| `room2-rereg` | 533f1fb (dirty) | 2882 / 2573 | 4.32 | 5.34 | 9.04 | 27.35 | 0 | 278.85 | 359.00 | 6.63 | 0 |

### room1 和 room2 最终重新注册与高精度优化：完整命令

**`debug-250`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT/build/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/debug-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --max-registered-images 250 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/room2-error-cause-20261227/official-250/sfm --final-refinement-ba-only on
```

**`initial-implementation/room1-combined`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room1-combined/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 1560,1631 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room1-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room1-full-A/sfm --final-reregistration on --high-precision-refinement on
```

**`initial-implementation/room2-ba`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-ba/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --final-refinement-ba-only on
```

**`initial-implementation/room2-combined`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-combined/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --final-reregistration on --high-precision-refinement on
```

**`initial-implementation/room2-rereg`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-rereg/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --final-reregistration on
```

**`room1-ba`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room1-ba/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 1560,1631 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room1-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room1-full-A/sfm --final-refinement-ba-only on
```

**`room1-combined`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room1-combined/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 1560,1631 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room1-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room1-full-A/sfm --final-reregistration on --high-precision-refinement on
```

**`room1-high`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room1-high/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 1560,1631 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room1-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room1-full-A/sfm --high-precision-refinement on
```

**`room1-rereg`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room1-rereg/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 1560,1631 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room1-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room1-full-A/sfm --final-reregistration on
```

**`room2-250`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT/build/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-250/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume ../room2-error-cause-20261227/official-250/sfm --final-reregistration on --high-precision-refinement on
```

**`room2-2px`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-2px/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --final-reregistration on --high-precision-refinement on --refinement-schedule 2px
```

**`room2-4px`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-4px/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --final-reregistration on --high-precision-refinement on --refinement-schedule 4px
```

**`room2-ba`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-ba/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --final-refinement-ba-only on
```

**`room2-coincident`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-coincident/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --final-reregistration on --reregistration-criterion coincident
```

**`room2-combined`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-combined/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --final-reregistration on --high-precision-refinement on
```

**`room2-combined-repeat2`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-combined-repeat2/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --final-reregistration on --high-precision-refinement on
```

**`room2-combined-repeat3`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-combined-repeat3/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --final-reregistration on --high-precision-refinement on
```

**`room2-count`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-count/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --final-reregistration on --reregistration-criterion count
```

**`room2-e2e-direct`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-e2e-direct/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --max-registered-images 100 --final-reregistration on --high-precision-refinement on
```

**`room2-e2e-disabled`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-e2e-disabled/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --max-registered-images 100
```

**`room2-e2e-replay`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-e2e-replay/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --max-registered-images 100 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-e2e-save/checkpoint --final-reregistration on --high-precision-refinement on
```

**`room2-e2e-save`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-e2e-save/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --max-registered-images 100 --final-refinement-save /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-e2e-save/checkpoint --final-refinement-stop-after-save on
```

**`room2-gain10`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-gain10/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --final-reregistration on --reregistration-gain 0.10
```

**`room2-gain20`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-gain20/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --final-reregistration on --reregistration-gain 0.20
```

**`room2-high`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-high/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --high-precision-refinement on
```

**`room2-no-rebuild`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-no-rebuild/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --final-reregistration on --high-precision-refinement on --refinement-rebuild-tracks off
```

**`room2-no-reverify`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-no-reverify/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --final-reregistration on --high-precision-refinement on --refinement-reverify off
```

**`room2-no-supplement`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-no-supplement/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --final-reregistration on --high-precision-refinement on --refinement-supplement-ba off
```

**`room2-obs24`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-obs24/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --final-reregistration on --high-precision-refinement on --refinement-max-observations 24
```

**`room2-record`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-record/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --final-reregistration record
```

**`room2-rereg`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/room2-rereg/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --initial-pair 2114,2324 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-initial-direct.json --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/dual-track-out-20261226/room2-full-A/sfm --final-reregistration on
```

## room4 和 room6 测试

原始目录：`fisheye-generalization-20261227/`，归档：[data/fisheye-generalization-20261227.tar.xz](data/fisheye-generalization-20261227.tar.xz)。

| 运行 | 代码版本 | 注册 / 评估 | 中位数 mm | RMSE mm | P95 mm | 最大 mm | >50 mm | 耗时 s | 用户 CPU s | 峰值内存 GiB | 退出状态 |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `room4/baseline` | 533f1fb (dirty) | 1114 / 1086 | 6.82 | 14.09 | 17.53 | 212.94 | 6 | 205.09 | 534.25 | 1.12 | 0 |
| `room4/baseline-refined` | 533f1fb (dirty) | 1114 / 1086 | 3.83 | 5.01 | 8.85 | 24.88 | 0 | 76.74 | 162.64 | 1.36 | 0 |
| `room4/combined` | 533f1fb (dirty) | 1114 / 1086 | 3.94 | 4.82 | 8.29 | 18.08 | 0 | 230.34 | 562.82 | 1.39 | 0 |
| `room4/high-precision` | 533f1fb (dirty) | 1114 / 1086 | 3.94 | 4.82 | 8.29 | 18.08 | 0 | 32.80 | 72.20 | 1.36 | 0 |
| `room4/input [frontend]` | — | — | — | — | — | — | — | 842.94 | 2419.22 | 2.31 | 0 |
| `room4/input [tracks]` | — | — | — | — | — | — | — | 29.26 | 26.11 | 2.19 | 0 |
| `room4/reregistration` | 533f1fb (dirty) | 1114 / 1086 | 7.02 | 9.54 | 19.05 | 33.24 | 0 | 8.69 | 14.33 | 1.23 | 0 |
| `room6/baseline` | 533f1fb (dirty) | 1318 / 1269 | 5.96 | 7.18 | 12.23 | 16.52 | 0 | 210.14 | 409.45 | 1.63 | 0 |
| `room6/combined` | 533f1fb (dirty) | 1318 / 1269 | 3.85 | 4.44 | 7.51 | 12.23 | 0 | 261.97 | 546.90 | 2.07 | 0 |
| `room6/high-precision` | 533f1fb (dirty) | 1318 / 1269 | 3.85 | 4.44 | 7.51 | 12.23 | 0 | 56.89 | 114.09 | 2.02 | 0 |
| `room6/input [frontend]` | — | — | — | — | — | — | — | 1454.65 | 4333.38 | 2.70 | 0 |
| `room6/input [tracks]` | — | — | — | — | — | — | — | 57.61 | 47.08 | 3.84 | 0 |
| `room6/reregistration` | 533f1fb (dirty) | 1318 / 1269 | 5.91 | 7.08 | 11.95 | 20.89 | 0 | 12.97 | 20.32 | 1.94 | 0 |

### room4 和 room6 测试：完整命令

**`room4/baseline`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/baseline/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --save-initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/initial.json --final-reregistration off --high-precision-refinement off
```

**`room4/baseline-refined`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/baseline-refined/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --initial-pair 1088,1111 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/initial.json --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/baseline/sfm --final-reregistration on --high-precision-refinement on
```

**`room4/combined`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/combined/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --initial-pair 1088,1111 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/initial.json --final-reregistration on --high-precision-refinement on
```

**`room4/high-precision`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/high-precision/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --initial-pair 1088,1111 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/initial.json --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/combined/sfm/final_refinement/checkpoint --final-reregistration off --high-precision-refinement on
```

**`room4/input [frontend]`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT/build/isat_sfm -i /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/images/data -w /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input --steps create,extract,match --camera-model opencv_fisheye --from-k /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/K.json --fix-intrinsics -v
```

**`room4/input [tracks]`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT/build/isat_tracks -i /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/geo/pairs.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/match -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/geo -l /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/images_all.json -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/room.isat_tracks --min-track-length 2 --hierarchical-uf -v
```

**`room4/reregistration`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/input/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/reregistration/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --initial-pair 1088,1111 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/initial.json --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room4/combined/sfm/final_refinement/checkpoint --final-reregistration on --high-precision-refinement off
```

**`room6/baseline`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/baseline/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --save-initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/initial.json --final-reregistration off --high-precision-refinement off
```

**`room6/combined`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/combined/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --initial-pair 1094,669 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/initial.json --final-reregistration on --high-precision-refinement on
```

**`room6/high-precision`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/high-precision/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --initial-pair 1094,669 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/initial.json --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/combined/sfm/final_refinement/checkpoint --final-reregistration off --high-precision-refinement on
```

**`room6/input [frontend]`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT/build/isat_sfm -i /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/images/data -w /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input --steps create,extract,match --camera-model opencv_fisheye --from-k /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/K.json --fix-intrinsics -v
```

**`room6/input [tracks]`**

```bash
/home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT/build/isat_tracks -i /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/geo/pairs.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/match -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/geo -l /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/images_all.json -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/room.isat_tracks --min-track-length 2 --hierarchical-uf -v
```

**`room6/reregistration`**

```bash
OMP_NUM_THREADS=6 /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-final-refinement-20261227/isat_incremental_sfm -t /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/room.isat_tracks -p /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/images_all.json -m /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/geo/pairs.json -g /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/geo -f /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/input/feat -o /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/reregistration/sfm --init-min-inliers 100 --init-max-forward-motion 0.95 --init-min-angle-deg 2 --init-min-median-angle-deg 20 --resection-min-inliers 30 --fix-intrinsics -v --random-seed 1 --track-mode prebuilt --logical-tracks --weak-image-recovery off --ba-threads 6 --initial-pair 1094,669 --initial-poses /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/initial.json --final-refinement-resume /home/recon/Git/04jones/insightat-branches/feature-fisheye/fisheye-generalization-20261227/room6/combined/sfm/final_refinement/checkpoint --final-reregistration on --high-precision-refinement off
```
