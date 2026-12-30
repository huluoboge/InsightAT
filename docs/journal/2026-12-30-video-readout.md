# 视频逐行曝光补偿实验

从 feature/video 的 5677d16 开始。核对[交接](2026-12-30-video-accuracy-handoff.md)中的 8640732 和六份缓存评分后，只运行新实验。使用 jones-5090 的 RTX 5090 D v2 主机，重建复用历史 bearing-cuda 特征匹配与窗口产物，本轮 OpenCV 和 Ceres 求解走 CPU。未重跑原基线。详细的[全帧误差、计时与位姿文件](../report/video-readout/README.md)已归档。

## 读出时间假设

先在两张历史统一地图上取原始轨迹，估计运动并纠正行时间，再三角化、BA。16.67 与 33.33 ms 分别近似 30 Hz 视频的半帧与一帧。下表仅对 458 个关键帧独立对齐，不能和全帧结果混用。

|模型|逐帧初值 RMSE mm|仅关键帧初值 RMSE mm|末轮重投影中位数 px，逐帧 / 仅关键帧|
|---|---|---|---|
|仅旋转 16.67 ms|35.81|38.69|0.706 / 0.705|
|旋转加平移 16.67 ms|32.68|39.43|0.697 / 0.696|
|旋转加平移 33.33 ms|30.78|36.31|0.702 / 0.702|

全帧实验统一用两组像素残差中位数最低的 16.67 ms。没有用真值选择运行参数。与交接基线相比，fr1_room 两种输入首次运行从 62.946、64.881 降至 32.398、35.739 mm。fr1_xyz 和 fr1_desk 从 9.013、15.698 降至 6.021、10.029 mm。记录的是缓存后单个任务的墙钟时间，期间有并行实验，不能据此评价端到端速度。

## 复现

在本工作树根目录运行。每次换新的输出目录。room-flow 两组都只提供选帧、特征、轨迹及图像路径。初始化来自各自窗口目录。

```bash
cmake --build build --target isat_video_ba -j6
build/isat catalog
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
d=build/video-data
m=/tmp/insightat-video-eval/multi
out=build/readout-test
mkdir -p "$out"
run_readout() {
  python3 scripts/video_global.py "$d/$1" "$2" "$out/$3" --readout-ms 16.67 &&
  python3 benchmarks/video/trajectory.py "$d/rgbd_dataset_freiburg1_$4" "$out/$3" \
    --submaps --per-frame "$out/$3.csv.gz" >"$out/$3.json"
}
run_readout room-flow "$d/room-tiles" room room
run_readout room-flow "$d/p0-kf" kf room
run_readout fr1-final "$m/xyz-tiles" xyz xyz
run_readout desk-flow "$m/desk-tiles" desk desk
```

## 稳定性

六线程复测位置 RMSE 为 33.786 和 55.035 mm，覆盖均完整。仅关键帧组的重投影中位数从 0.6963 变为 0.6960 px，无法从该指标识别位置退化。把补偿提前至第二组 BA 时为 38.430 和 53.457 mm。补偿阶段每轮 BA 前额外删除过近点时为 35.988 和 32.291 mm。两项探索没有纳入流程。

在上述命令的 `--readout-ms 16.67` 后加 `--serial-ba`，两次分别在新目录运行两组 fr1_room。第一次由包装脚本调用同一 worker 的 `--serial`，第二次直接通过 Python 参数传入。两次模型和逐帧位姿分别逐字节相同，位置 RMSE 为 31.148 与 38.854 mm。缓存后用时分别为 59.54 / 58.32 s 和 60.13 / 58.60 s。完整 CTest 48/48 通过。新增合成测试覆盖正负行时间、零行时间、纯旋转、平移、时序异常和原始观测到中间行的变换。

## 第二步，用首次定位更新行运动

在 7db8a07 的单线程统一地图上固定同一批原始观测，比较额外一组三轮 BA 的三种速度来源。全程位置 RMSE 单位为 mm，均为 1362/1362。运动估计只影响行观测校正，未平滑输出轨迹。

|速度来源|逐帧初值|仅关键帧初值|
|---|---|---|
|继续按关键帧间隔差分|30.277|37.494|
|按逐帧时间差分，速度按 1、2、1 加权平均|27.806|35.583|
|按逐帧时间差分|27.014|35.240|

使用第一轮 PnP 提供的前后最近已解帧，能缩短角速度和线速度估计的时间跨度。第二轮仍用原始观测和三角化距离重新计算中间行坐标，避免重复叠加修正。新参数默认关闭。复现时在上面四次调用的统一重建命令中使用 `--readout-ms 16.67 --serial-ba --dense-readout`，在新工作目录运行。保留相同的原始帧、匹配、门槛和评分方式。

四组完整流程复核均全覆盖。逐帧、仅关键帧、xyz、desk 的位置 RMSE 分别为 27.014、35.240、5.792、9.292 mm，缓存后并发单任务耗时分别为 84.57、84.88、55.61、42.07 s。xyz 只有 796 个真值样本。详细评分与局限见[报告](../report/video-readout/README.md#首次定位后更新运动估计)。新增缺帧时的观测索引与速度测试，完整 CTest 48/48 通过。
