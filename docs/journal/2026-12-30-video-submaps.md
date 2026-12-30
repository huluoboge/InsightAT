# 从失败的单图恢复全局轨迹

2026-12-30，基于 feature/video 的 cfb8481。详见[设计](../design/video.md#重叠子图与全局轨迹)、[完整分析与逐窗数据](../report/video-submaps/README.md)。复用[原有下载、校验值和配置](2026-12-30-video-validation.md)，没有重跑基线。RTX 5090 D v2，CUDA 12.8，Release，固定内参，bearing-cuda，鱼眼 BA 回退到 Ceres，OpenCV 4.13，NumPy 2.4.5。仅用 RGB 或 cam0，不使用 IMU、深度或真值建图。

## 计时与精度参考

|输入|已记录的单图结果|本次子图结果|
|---|---|---|
|fr1_room|74.10 s，1281/1362，位置 RMSE 632.20 mm|1362/1362，123.29 mm，9 次局部流程合计 458.91 s，缓存合并 0.54 s|
|corridor1|密集版建图流程 130.83 s、重放定位 10.08 s，1089/5990，起点对齐后终点 5.30 mm|5990/5990，终点 10.63 mm，19 次局部流程合计 1177.84 s，前向重试与定位另计 20.37 s，缓存合并 2.08 s|

局部时间为子任务耗时相加，包含失败的常规尝试。三个并发任务加上部分诊断运行会争用 GPU，合计不代表实际墙钟时间。计时未含下载和真值评测。已存的父图提供闭环，首尾均参与图优化。两组数据都参与参数调试，不作留出集结论。

## 复现

在原工作树根目录运行。父目录 room-flow 和 corridor1-dense 分别来自前次实验的默认失败图和软预算 1100 的地图。此次先以三个并发进程调用 video_sfm.py 的 frame-range 建立各窗，再用合并入口复用这些缓存。以下命令可自动执行相应阶段。合并复测添加 `--merge-only`。窗口参数均按输入序号解释。前向重试使用原匹配与轨迹，独立写入 forward。启动并发时设置 OPENBLAS_NUM_THREADS=1 和 OMP_NUM_THREADS=2。

```bash
build/isat catalog
cd build/video-data
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
python3 ../../scripts/video_submaps.py room-flow -w room-tiles --time-unit s \
 --length 300 --overlap 120 --parallax 0.8 --geometry-backend bearing-cuda --jobs 3 --repair --close-loop
python3 ../../scripts/video_submaps.py corridor1-dense -w corridor1-tiles --time-unit ns \
 --length 480 --overlap 160 --geometry-backend bearing-cuda --jobs 3 --repair --close-loop
python3 ../../benchmarks/video/trajectory.py rgbd_dataset_freiburg1_room room-tiles \
 --submaps --per-frame room-tiles.csv.gz
python3 ../../benchmarks/video/trajectory.py dataset-corridor1_512_16 corridor1-tiles \
 --submaps --endpoints --per-frame corridor1-tiles.csv.gz
```

父图若因新版尺度检查而没有逐帧位姿，fr1_room 可用原生关键帧建立闭环。用同一批子图去掉父图逐帧输入的复测仍解出 1362 帧，位置 RMSE 180.73 mm。该条件与本次使用旧缓存的主结果不同。
