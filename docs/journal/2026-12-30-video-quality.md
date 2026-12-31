# P0 质量诊断与错误闭环回退

2026-12-30，基于 feature/video 8e0b8fc。沿用 [#40 的硬件、软件、输入与标定](2026-12-30-video-submaps.md)。只重放合并与新质量评测。旧基线取自[子图报告](../report/video-submaps/README.md)。[本次报告](../report/video-quality/README.md)含全部五组记录。旧版 fr1_room 合并 0.54 s，位置 RMSE 123.29 mm；corridor1 合并 2.08 s，首尾联合 RMSE 6.14 mm。此次缓存合并分别为 0.53、2.06 s，只作单次记录，不据此计算提速。

在 build/video-data 运行。为隔离输出，每组使用单独工作目录，将原 room-tiles 或 corridor1-tiles 的数字区间子目录符号链接到新目录。父图及缓存原件不写入。关键帧组复制 room-flow 的 result.json、pipeline_config.json、video/frames.json，链接原 incremental_sfm，省略 video/poses.json。错误闭环组以同样方式构造 corridor1-dense 的副本，另复制逐帧位姿，只对序号 3000 起的已解相机中心 X 增加 200 个父图尺度单位。该组再次写入时核验备份。

```bash
export OPENBLAS_NUM_THREADS=1
python3 ../../scripts/video_submaps.py room-flow -w p0-room --time-unit s \
  --length 300 --overlap 120 --parallax .8 --merge-only --repair --close-loop
python3 ../../scripts/video_submaps.py corridor1-dense -w p0-corridor1 \
  --time-unit ns --merge-only --repair --close-loop
python3 ../../benchmarks/video/trajectory.py rgbd_dataset_freiburg1_room p0-room --submaps
python3 ../../benchmarks/video/trajectory.py dataset-corridor1_512_16 p0-corridor1 --submaps --endpoints
```

另三组按上文替换父图和输出目录，无闭环组去掉 --close-loop，预期非零退出。测试命令为 python3 scripts/test_video_submaps.py 与 ctest --test-dir build --output-on-failure -j3。自动测试包含错位、错尺度、短基线、纯旋转、时间间断、急停、切镜头、回退备份、相对误差及独立路径。
