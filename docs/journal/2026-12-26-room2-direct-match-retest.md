# 2026-12-26 room2 直接匹配复测

## 目标

在 `feature/fisheye` 已落到 `a8f24794` 之后，用与 room1 直接匹配相同的流程复测 TUM-VI room2 cam0。对照是 [`2026-12-26-room1-direct-match-baseline.md`](2026-12-26-room1-direct-match-baseline.md)。本次不改策略，不删旧的鱼眼选图和 track 实验代码，不改透视路径，不做 COLMAP，不推送。

## 当时的问题

room1 上直接匹配注册了 2821/2821。排除动捕相邻间隔大于 20 ms 后，2756 帧的中位 ATE 是 4.361 mm，RMSE 是 5.553 mm。计划要求第二个同相机序列也按同一口径复测。只有注册完整，且缺口外精度能和 room1 已有对照比较时，才考虑收敛默认策略。

## 范围

- 代码：主检出 `/home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT`，分支 `feature/fisheye`，HEAD `a8f24794c9e8516f3836911954c9c84e64c7ed7a`。复测前工作区干净。`choose_resection_candidates` 和 `resection_single_image` 与 `250627e` 相同。
- 二进制：从该主检出重编。tracks 使用 `--hierarchical-uf`，增量使用 `--logical-tracks`、`--fix-intrinsics`，鱼眼选图和试验 PnP 走直接匹配。
- 数据：TUM-VI `dataset-room2_512_16`，只用 cam0。tar 放到 `/home/recon/data/00scene/sfm/tumvi/dataset-room2_512_16.tar`，解压到 `/home/recon/data/00scene/sfm/tumvi/dataset-room2_512_16/`。官方 md5：`412ec1596f2973a5cefac6a351a43486`，`md5sum -c` 为 OK。文件大小 1,759,395,840 字节。
- 标定：已有 `pinhole-equi-512`。room2 的 `dso/camchain.yaml` 中 cam0 与该标定的内参、畸变和 `T_cam_imu` 相同。没有改用 omni。
- 图像：cam0 共 2882 张，512×512，16-bit PNG。提取仍走流水线默认的 `--uint8`，由已有的 16 位读图路径按每张图的实际范围拉伸。2882 张都提出特征，最少 322，中位数 632，0 特征张数为 0。
- 结果目录：`/home/recon/Git/04jones/insightat-branches/feature-fisheye/direct-match-out-20261226/room2-full/`。没有覆盖 room1 的 `direct-match-out-20261225/room1-full/`。
- room1 日志里的数字本次没有改。

## 决定

1. 特征、匹配、几何这次是新跑的，阶段墙钟标成实测。
2. 精度口径与 room1 baseline 相同：动捕位置线性插值，旋转 SLERP，用 `T_cam_imu` 得到相机中心，再做 Sim(3)。排除影像时间戳所在动捕括号区间大于 20 ms 的帧，然后在剩余帧上重新拟合。全序列含缺口插值的数字只作说明。
3. 最后一张 cam0 影像时间戳 `1520530875454345641` 比动捕末样本晚 5.047 ms。SLERP 不能外推。全序列 ATE 用仍落在动捕时间范围内的 2881 帧。这张影像已注册，但不进入 ATE。
4. 第一次增量重建在写出 `poses.json` 之前退出码为 1，原因是输出目录 `sfm/` 当时不存在。日志已经写了 `Registered 2882 / 2882`。随后只补建该目录，用同一 tracks 和同一命令重跑增量。下面的注册、点数、BA 和 ATE 以这次写出成功的重跑为准。
5. 通过标准只记录。注册完整，但缺口外精度差于 room1 对照，因此不改策略，也不进入收敛。

## 命令

前端与 room1 完整序列相同，只跑到几何：

```
isat_sfm -i .../dataset-room2_512_16/mav0/cam0/data -w .../room2-full \
  --steps create,extract,match --camera-model opencv_fisheye \
  --from-k .../room2-full/K.json --fix-intrinsics -v
```

`K.json` 使用 pinhole-equi-512 的 cam0：`fx=190.97847715128717`，`fy=190.9733070521226`，`cx=254.93170605935475`，`cy=256.8974428996504`，`k1..k4` 为 `0.0034823894022493434`、`0.0007150348452162257`、`-0.0020532361418706202`、`0.00020293673591811182`。

tracks 和增量与 room1 直接匹配相同：

```
isat_tracks --min-track-length 2 --hierarchical-uf
isat_incremental_sfm --init-min-inliers 100 --init-max-forward-motion 0.95 \
  --init-min-angle-deg 2 --init-min-median-angle-deg 20 \
  --resection-min-inliers 30 --fix-intrinsics --logical-tracks
```

增量日志写明 `fisheye resection uses verified direct matches`。最终内参保持用户初值。

## 精度

| 项目 | room2 | room1 baseline |
|---|---:|---:|
| 注册 | 2882 / 2882 | 2821 / 2821 |
| 点数 | 21357 | 20128 |
| 最终 BA 像素 RMSE | 0.47827 px | 0.407495 px |

最终 BA 取成功重跑的 `sfm.log` 最后一条 `raw pixel RMSE=0.47827 px`。

全序列 ATE 含动捕缺口插值，只作说明。room2 动捕有 49 段相邻间隔大于 20 ms，其中最长 2491.667 ms。这组不能当作缺口内的真实位置误差：

| 项目 | room2，2881 帧 | room1，2821 帧 |
|---|---:|---:|
| 中位 ATE | 36.307 mm | 7.803 mm |
| ATE RMSE | 100.183 mm | 36.721 mm |
| p95 | 116.711 mm | 14.943 mm |
| 最大 | 674.462 mm | 514.728 mm |
| Sim(3) 尺度 | 2.328944 | 2.354556 |

排除规则与 room1 相同。room2 排除 308 张缺口帧，并去掉上面那张超出动捕范围的影像，保留 2573 帧后重新拟合：

| 项目 | room2 | room1 baseline |
|---|---:|---:|
| 保留帧数 | 2573 | 2756 |
| 中位 ATE | 7.716 mm | 4.361 mm |
| ATE RMSE | 16.914 mm | 5.553 mm |
| p95 | 19.752 mm | 9.456 mm |
| 最大 | 286.394 mm | 29.388 mm |
| Sim(3) 尺度 | 2.389961 | 2.367618 |
| 大于 5 cm | 24 | 0 |

缺口外最大误差出现在影像 1406，时间戳 `1520530736650343764`，所在动捕括号是 8.333 ms。大于 5 cm 的 24 帧时间戳都落在 `1520530731400018325` 到 `1520530747100689238`，也就是序列开头约 15.7 s。按时间顺序把这 2573 帧分成 10 段后，第一段 RMSE 是 42.472 mm，后面各段 RMSE 在 8.810 mm 到 15.091 mm 之间。

## 耗时

前端、tracks 和增量都是 2026-12-26 实测。

| 阶段 | 墙钟 | 来源 |
|---|---:|---|
| 特征提取，2882 张 | 472.927 s | 实测，`isat_sfm.log` |
| 检索用第二次提取 | 9.40515 s | 实测 |
| 检索匹配 | 642.432 s | 实测，已含在 retrieval-match 内 |
| 检索几何 | 748.602 s | 实测，已含在 retrieval-match 内 |
| 检索匹配合计 | 1402.18 s | 实测 |
| 全分辨率匹配 | 738.257 s | 实测 |
| 正式几何 | 4297.9 s | 实测 |
| tracks，含写出 `room.isat_cg` | 15:30.63 | 实测，`tracks.log` |
| 增量重建，写出成功的重跑 | 16:52.98 | 实测，`sfm.log` |

前端 `create,extract,match` 合计 1:56:12。成功重跑的增量内部拆分：选图 `choose` 236.780 s，试验 PnP `resection` 92.895 s，三角化 18.291 s，局部 BA 58.766 s，全局 BA 337.607 s，再三角化 179.971 s。

第一次增量墙钟 14:03.40，退出码 1，没有写出位姿。这个墙钟不作为正式增量耗时。

## 内存和匹配图

| 项目 | room2 | room1 baseline |
|---|---:|---:|
| tracks 峰值 RSS | 13,395,648 KiB | 17,069,108 KiB |
| 增量峰值 RSS | 5,586,048 KiB | 6,832,368 KiB |
| `room.isat_cg` | 1,964,445,444 B | 2,273,743,020 B |

成功重跑的增量峰值 RSS 是 5,586,048 KiB。第一次未写出的增量峰值 RSS 是 5,585,352 KiB。tracks 写出 `images=2882`，`directed_edges=244716016`，`undirected=122358008`。tracks 为 10688 条，观测 1620691。正式几何 `pairs_with_E=1956890`，`pairs_with_F=0`，`pairs_with_H=0`。

## 通过标准

计划要求先按原口径记录，不因为结果改策略。

- 注册完整：达到。2882/2882。
- 缺口外精度可与 room1 对照：没有达到。缺口外 RMSE 16.914 mm，高于 room1 baseline 的 5.553 mm，也高于 room1 已测四组对照的缺口外 RMSE：默认流程 9.604 mm，仅 `twoview_ok` 建 track 7.875 mm，分层 UF 加逻辑分裂 6.517 mm，分裂后只认 `twoview_ok` 做 PnP 6.782 mm。中位、p95 和最大也都高于这四组。

因此这次复测只记录。旧策略保留，透视路径不改，不把鱼眼默认策略收成直接匹配。

## 留下的限制

- 缺口外大误差集中在序列开头，不是动捕长缺口插值造成的。本次没有改选图、初始化或逻辑 track。
- 最后一张影像超出动捕时间范围 5.047 ms，没有进入 ATE。
- 第一次增量因为输出目录不存在而没有落盘。正式数字来自同一输入上的重跑。
- COLMAP 没有跑。
- `docs/journal/README.md` 的近期记录已补上这一条。
