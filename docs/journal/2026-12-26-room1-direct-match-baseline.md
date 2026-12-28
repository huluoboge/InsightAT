# 2026-12-26 room1 直接匹配 baseline

## 目标

把 TUM-VI room1 直接匹配这一次的耗时和精度记成后续对比的 baseline。本次只核对已有日志和评估结果，不重跑重建，不改代码，不提交，也不继续 COLMAP。

## 当时的问题

直接匹配已经在 room1 全量上注册 2821/2821。全序列 ATE 仍按动捕插值计算，缺口内的直线插值会把 RMSE 抬高。后续如果改选图、逻辑 track 或评估口径，需要有一份能对上的数字：哪些阶段是复用，哪些是这次实测，精度用哪一组帧。

## 范围

- 数据集：TUM-VI `dataset-room1_512_16`，只用 `cam0`，2821 张 512×512。场景目录：`/home/recon/data/00scene/sfm/tumvi/dataset-room1_512_16`。
- 方法：鱼眼直接匹配选图和试验 PnP，并保留逻辑 track 分裂。增量命令带 `--logical-tracks` 和 `--fix-intrinsics`。
- 代码只在 worktree `/home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT-direct-match`。HEAD 为 `250627e`，工作树有未提交改动。主检出 `feature/fisheye` 不是这次重建用的二进制来源。
- 结果目录：`/home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261225/room1-full/`。其中 `feat`、`match`、`geo` 是符号链接，指向 `/tmp/isat-tumvi-room1-full/run/`。

## 决定

1. 后续比精度时，用排除动捕相邻间隔大于 20 ms 之后的 2756 帧。全序列含插值的 ATE 单独保留，并标明它含缺口插值。
2. 特征、匹配、几何的墙钟记为 2025-12-25 流水线复用。tracks 和增量重建记为 2026-12-26 实测。
3. COLMAP 对照没有做成。本篇不写 COLMAP 精度或耗时。
4. 报告和日志不一致时以日志为准。最终 BA 用 `sfm.log` 最后一条 `raw pixel RMSE=0.407495 px`，不用更早报告里的 0.808 px。

## 精度

评估沿用 `/home/recon/Git/04jones/InsightAT/build/fisheye-assoc-20261225/evaluate_room1.py`：动捕位置线性插值，旋转 SLERP，再用 `T_cam_imu` 得到相机中心，然后做 Sim(3) 对齐。该脚本不丢弃缺口里的影像。

| 项目 | 数值 |
|---|---:|
| 注册 | 2821 / 2821 |
| 点数 | 20128 |
| 最终 BA 像素 RMSE | 0.407495 px |

全序列 ATE，含动捕缺口插值。这组不能当作缺口内的真实位置误差：

| 项目 | 数值 |
|---|---:|
| 帧数 | 2821 |
| 中位 ATE | 7.803 mm |
| ATE RMSE | 36.721 mm |
| p95 | 14.943 mm |
| 最大 | 514.728 mm |
| Sim(3) 尺度 | 2.354556 |
| 误差大于 10 cm | 33 帧 |

33 帧都落在这两段动捕长缺口里：

| 缺口 | 动捕起止时间戳 | 时长 | 两端位移 |
|---|---|---:|---:|
| 中段 | `1520530372748012288`–`1520530373614678272` | 866.666 ms | 712.797 mm |
| 后段 | `1520530406531345408`–`1520530407589678336` | 1058.333 ms | 1049.646 mm |

排除规则：影像时间戳所在的动捕括号区间大于 20 ms，则该影像不参与。排除的 65 帧不只有上面两段长缺口。在剩下的帧上重新拟合 Sim(3)：

| 项目 | 数值 |
|---|---:|
| 保留帧数 | 2756 |
| 排除帧数 | 65 |
| 中位 ATE | 4.361 mm |
| ATE RMSE | 5.553 mm |
| p95 | 9.456 mm |
| 最大 | 29.388 mm |
| Sim(3) 尺度 | 2.367618 |
| 大于 5 cm | 0 |

## 耗时

| 阶段 | 墙钟 | 来源 |
|---|---:|---|
| 特征提取，2821 张 | 473.381 s | 复用，`/tmp/isat-tumvi-room1-full/isat_sfm.log` |
| 检索用第二次提取 | 9.08062 s | 复用 |
| 检索匹配 | 650.394 s | 复用，已含在 retrieval-match 内 |
| 检索几何 | 910.568 s | 复用，已含在 retrieval-match 内 |
| 检索匹配合计 | 1572.58 s | 复用 |
| 全分辨率匹配 | 697.052 s | 复用 |
| 正式几何 | 5036.71 s | 复用 |
| tracks，含写出 `room.isat_cg` | 22:02.24 | 实测，`room1-full/tracks.log` |
| 增量重建 | 15:28.82 | 实测，`room1-full/sfm.log` |

复用五段相加：473.381 + 9.08062 + 1572.58 + 697.052 + 5036.71 = 7788.80362 s。本次实测 tracks 加增量：1322.24 + 928.82 = 2251.06 s。两段加在一起约 10039.86 s，这不是一次连续墙钟。

本次内部拆分：选图 `choose` 264.879 s，试验 PnP `resect` 138.579 s，三角化 18.778 s，局部 BA 64.645 s，迭代内全局 BA 177.292 s，再三角化 96.821 s。`tracks.log` 峰值 RSS 17,069,108 KiB。`sfm.log` 峰值 RSS 6,832,368 KiB。

## 留下的限制

- 代码仍在 direct-match worktree，没有提交到 `feature/fisheye`。
- 特征、匹配、几何没有为这次 baseline 重跑。
- COLMAP 没有跑成，不能拿本篇数字去做 COLMAP 对比。
- 全序列 36.721 mm 含缺口插值。后续对比精度时用 2756 帧那一组。
- `docs/journal/README.md` 的近期记录已补上这一条。
