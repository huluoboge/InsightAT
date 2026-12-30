# 视频精度实验交接

2026-12-30。精度实验暂停。本文只记录当前保留结果、复现方法和已经撤回的试验，不改算法。

## 当前保留点

- 检出：`/home/jones/Git/01jones/insight-at/feat-video/InsightAT`
- 分支：`feature/video`
- 最优提交：`8640732ad79513913936110c05db59b97145e911`（`fix(video): run unified BA on fisheye and rebuild a disconnected bridge`）
- 上一提交：`300fced0c3233b49704feb180942c005313f1625`
- 机器：jones-5090，RTX 5090 D v2
- 序列和父图：`/home/jones/.codex/worktrees/1454/InsightAT/build/video-data`
- 评分：`benchmarks/video/trajectory.py --submaps`，相机中心位置，一次 Sim(3)，单位 mm。真值只用于评分。

`8640732` 让统一 BA 支持 OpenCV 鱼眼。第一轮 BA 后若原有的“至少 6 条共同轨迹”检查判定观察图断开，才用当前相机重三角化，像素门槛和 0.00012 强度门槛保持不变。每轮都重三角化的版本把 fr1_room 逐帧 RMSE 升到 67.135 mm、仅关键帧升到 75.220 mm，已撤回。

## 当前保留结果

|序列|已解 / 输入|有真值样本|位置 RMSE|和单目在线结果对照|
|---|---|---:|---:|---|
|fr1_room 逐帧|1362/1362|1362|62.946 mm|高于 DROID-SLAM 单目 0.049 m。DROID 表中的 ORB-SLAM3 单目在该序列失败|
|fr1_room 仅关键帧|1362/1362|1362|64.881 mm|同上，仍高于 49 mm|
|fr1_xyz|798/798|796|9.013 mm|低于 DROID-SLAM 单目 0.012 m。和 ORB-SLAM 2015 关键帧 0.90 cm 相差 0.013 mm，还不能写成已经更低|
|fr1_desk|613/613|613|15.698 mm|低于 ORB-SLAM 关键帧 1.69 cm、DROID 单目 0.018 m，以及 DROID 表中的 ORB-SLAM3 单目 0.017 m|
|room1|2814/2821|2749|5.096 mm|低于 ORB-SLAM3 单目 0.042 m。覆盖还不是 2821/2821|
|room2|2873/2882|2564|4.542 mm|低于 ORB-SLAM3 单目 0.026 m。覆盖还不是 2882/2882|

文献数字的出处、对齐方式和传感器差异见项目外的实测记录所引用的文献表。RGB-D 和带 IMU 的数字不和这张表排名。fr1_room 的两组结果都还高于 DROID-SLAM 单目 49 mm。

同一次 `8640732` 复测的其余误差：

|序列|P95|最大|旋转 RMSE|
|---|---:|---:|---:|
|fr1_room 逐帧|113.080 mm|164.623 mm，帧 574|2.690°|
|fr1_room 仅关键帧|134.522 mm|170.333 mm，帧 807|2.939°|
|fr1_xyz|17.087 mm|27.248 mm|1.768°|
|fr1_desk|28.851 mm|46.737 mm|2.204°|
|room1|8.799 mm|17.145 mm|0.342°|
|room2|8.697 mm|16.471 mm|0.482°|

仅关键帧初值触发了窗口恢复 `[851,1151)`，形状变化 0.0477，该窗残差改善 0.0136。其余序列和 fr1_room 逐帧初值没有触发恢复。room1、room2 未解帧停在原有的 `too_few_tracks` 或 `pnp_rejected`。

## 复现五条序列评分

不要重新下载数据。已有评分文件与上表一致，位于 `/tmp/insightat-video-eval/var/fallback/`：`room-tiles.json`、`room-kf.json`、`xyz.json`、`desk.json`、`room1.json`、`room2.json`。对应统一地图目录是同名的 `room-tiles`、`room-kf`、`xyz`、`desk`、`room1`、`room2`。

在仓库根目录评分：

```bash
DATA=/home/jones/.codex/worktrees/1454/InsightAT/build/video-data
OUT=/tmp/insightat-video-eval/var/fallback
python3 benchmarks/video/trajectory.py "$DATA/rgbd_dataset_freiburg1_room" "$OUT/room-tiles" --submaps
python3 benchmarks/video/trajectory.py "$DATA/rgbd_dataset_freiburg1_room" "$OUT/room-kf" --submaps
python3 benchmarks/video/trajectory.py "$DATA/rgbd_dataset_freiburg1_xyz" "$OUT/xyz" --submaps
python3 benchmarks/video/trajectory.py "$DATA/rgbd_dataset_freiburg1_desk" "$OUT/desk" --submaps
python3 benchmarks/video/trajectory.py "$DATA/dataset-room1_512_16" "$OUT/room1" --submaps
python3 benchmarks/video/trajectory.py "$DATA/dataset-room2_512_16" "$OUT/room2" --submaps
```

若要从已有父图重做统一地图，窗口参数是长度 300、重叠 120、视差 0.8°、`bearing-cuda`、`--repair --close-loop`。fr1_room 逐帧初值用父图 `room-flow` 和窗口 `room-tiles`。仅关键帧初值用 `room-rejected` 合并窗口，统一 BA 仍从 `room-flow` 取观测。xyz、desk、room1、room2 的父图分别是 `fr1-final`、`desk-flow`、`room1-final`、`room2-final`。时间单位：前四条为秒，room1 和 room2 为纳秒。这次鱼眼 BA 用的程序是 `/tmp/insightat-feat-video-build/isat_video_ba`。`build/isat_video_ba` 仍指向 1454 工作树里的旧程序。

```bash
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=2
python3 scripts/video_global.py "$PARENT" "$TILES" "$OUTPUT" --binary /tmp/insightat-feat-video-build/isat_video_ba
```

`300fced` 的统一 BA 还不接受鱼眼，所以 room1、room2 在 `8640732` 之前没有位置 RMSE。

## 本轮试验

下列改动都复测过，没有留在 `feature/video` 上。匹配比率 0.78、互为最近邻、MAGSAC 至少 15 个内点、PnP 至少 30 个内点且 4 px、三角化强度大于 0.00012、增量注册至少 30 条对应，都没有降低。300fced 的 3% 形状变化和 5% 残差改善没有按真值改。

|试验|结果|处理|
|---|---|---|
|漂移重叠改用后一窗位姿|逐帧 52.882 mm；仅关键帧先 85.035 mm，再跑 84.486 mm|仅关键帧回退，撤回|
|完整拟合失败时，重叠外的帧改用离窗口边界更远的那一窗|逐帧 61.705 mm；仅关键帧 69.199 mm|仅关键帧回退，撤回|
|模糊逐渐加重时改选更清晰的桥接关键帧，并重跑 `[360,660)`、`[540,840)`|两窗 238.60 mm、362.68 mm|窗口本身变差，撤回|
|当前结果上再重三角化并跑三轮 BA|逐帧 62.517 mm；仅关键帧 62.453 mm|逐帧变化只有复跑噪声量级，未提交|
|最终地图上再收敛一轮 BA|位置 RMSE 69.348 mm，重投影从 0.728 px 降到 0.700 px|位置变差，撤回|
|统一地图去掉父图轨迹|166.585 mm|明显变差，撤回|
|统一地图去掉未完成窗口的轨迹|观察图断开|撤回|
|另建 `[480,720)` 窗口|该窗 82.87 mm|没有补上弱段，撤回|
|转角达到 10° 时仍要求残余视差达到 0.8°，否则不收成关键帧|fr1_room 合并断开；xyz 9.178 mm；desk 16.153 mm；room1、room2 统一 BA 断开|图断开且其余序列回退，撤回|
|保留转角关键帧，初始化和早期注册只用残余视差达到该窗门槛的像对|fr1_room 逐帧 1360/1362、68.028 mm；仅关键帧统一 BA 断开；xyz 9.024 mm；desk 15.683 mm；room1 2813/2821、4.937 mm；room2 2872/2882、4.396 mm|fr1_room 逐帧变差，仅关键帧没有统一地图，撤回|

后一窗位姿那次，接缝步长升到邻近步长的十倍以上。用接缝连续性拒绝写入后，两组都会回到 62.946 mm 和 64.881 mm。

`300fced` 当日复测是 fr1_room 逐帧 61.978 mm、仅关键帧 63.626 mm。`8640732` 这轮落在当日复测和更早复跑的范围内：更早复跑是逐帧 63.82 mm 和 63.17 mm，仅关键帧 64.11 mm 和 63.69 mm。当前保留数字以 `8640732` 这轮的 62.946 mm 和 64.881 mm 为准。

## 未解决问题

- fr1_room 相邻窗口 `[360,660)` 与 `[540,840)` 的完整重叠拟合失败。共享 120 帧，角度内点 120/120，最后一档 0.15 只留下 71 个位置内点，门槛是 72。前半段尺度约 0.894，后半段约 0.559。已有 `fit()` 改用后半段 600–659。
- `[540,840)` 与 `[720,1020)` 的完整重叠拟合也失败。角度内点 24/120，需要 72。中位朝向差约 7°，帧 839 附近约 12°。
- 逐帧结果的最大误差仍在帧 574，164.623 mm。该帧落在第一对失败重叠的被拒前缀里。窗口单独评分时，`[360,660)` 为 119.2 mm，`[540,840)` 为 132.1 mm。
- `[720,1020)` 选出 55 个关键帧，只登记了前 30 个，最后登记帧 848。`growth.json` 的 `min_3d2d_count` 是 30，`remaining_expandable_images` 是 0。帧 853 能对上已三角化观测的轨迹只有 25 条，低于 30。该窗只解出 132/300 帧。继续登记需要降低这条已有的 30 条对应门槛。
- 修复窗 `[732,1020)` 把视差门槛降到一半 0.4° 后，登记了 69/69 个关键帧，只解出 247 帧，并且和 `[540,840)` 拟合失败，没有进入合并。
- room1、room2 仍分别缺 7 帧和 9 帧。补这些帧不能靠降低 PnP 门槛。

## 约束

- 不要降低匹配、PnP、三角化和 30 条对应门槛。
- 不要按单条序列的真值调门槛，包括 300fced 的 3% 和 5%，以及窗口视差 0.8°。
- 不要为 `feature/video` 开 PR。
- 不要改文献记录所在分支，也不要改 `feat-video-flow-window`。
- 精度实验已暂停。恢复工作前先核对本节的提交和上表数字。
