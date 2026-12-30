# Rig 项目导入（P0）

P0 将多设备拍摄记录导入现有项目，支持标定校验、图像分组、缺图记录和特征准备。Rig 联合位姿求解、曝光延迟和读出时间估计安排在后续阶段。需要 Python 3.9+ 和 Python OpenCV。多路视频还需要 PATH 中的 ffprobe 和 ffmpeg。构建 isat_sfm 时将 rig_import.py 和 decode_video.py 放在可执行文件旁。

```bash
build/isat catalog
build/isat_sfm --rig rigs.json --captures captures.csv -w work
build/isat_sfm --rig rigs.json --videos videos.csv -w work-video
build/isat_sfm -w work --steps extract --dry-run
```

每次建项指定空工作目录。先用 [双鱼眼标定样例](../../benchmarks/rig/rigs.json) 替换成实际标定。内参使用 isat camera-schema 的固定 Brown 或 OpenCV 鱼眼字段。相机通过 id 引用，多个槽位可共享同一标定。相机与 IMU 外参统一使用主体到传感器的单位四元数 q_body_to_sensor_xyzw、以米表示的传感器中心 center_in_body_m。投影前计算 X_sensor = R (X_body - center)。body_frame 可以选择 IMU 原点。reference_slot 的 offset_ms 固定为零。offset_ms 和 readout_ms 支持有限数值和 auto，缺省为零。读出方向沿存储像素行，向下为正，向上为负。

## 图片清单

```csv
session_id,rig_id,group_id,slot_id,timestamp_ns,path
run1,A,10,front,1000000000,front/001.jpg
run1,A,10,rear,1001000000,rear/001.jpg
run1,A,11,rear,1051000000,rear/002.jpg
run1,A,12,front,1100000000,front/003.jpg
```

每行描述一张图像，前四列共同唯一。允许跨设备、跨次采集复用组号。无序照片时间戳留空。显式分组按原组号导入，槽位缺图可以省略行，文件丢失会记录 missing。参考相机全程缺失且其余可见槽位偏移全为 auto 时，需要指定一项已知偏移。相对路径以清单目录为起点。输入支持 UTF-8、带引号的路径和带逗号的文件名。

## 视频清单

```csv
session_id,rig_id,slot_id,path,start_time_ns
run1,A,front,front.mp4,1000000000
run1,A,rear,rear.mp4,1001000000
```

每路至少两帧。使用首帧起始纳秒数加相对首帧的实际 PTS，忽略显示旋转。按 session_id 和 rig_id 分别配组，优先参考槽，容差为两路较短中位帧周期的 45%。剩余帧从最早时间补组，保留每张图的实际时刻。P0 逐路完整解码为 PNG，需为 work/rig/decoded 预留空间。

单目视频可在帧目录提供 frames.csv。列为 frame,path,timestamp_ns,segment,keyframe，只有 path 必填。keyframe 接受 0、1、false、true，显式选择时步长为 1。与 frames.json 共存时用 --video-manifest 指定来源。沿用视频的时间顺序、缺帧检查和选帧逻辑，时间戳转成双精度秒。

## 项目索引和校验

每个设备槽位在 work/rig/images 下对应一个目录，优先创建原文件的符号链接，系统拒绝链接时复制。原图需持续可读。驱动调用已有 create 流程批量建立相机组，导出 project.iat、images_all.json 和 result.json。导出后按完整项目路径回填项目组、图像 ID、相机下标和 image_index，检查一一对应。运行时按槽位展开相机记录，原始共享关系保存在 rig/calibration.json。

- 在 result.json 的 artifacts 中查找 rig_calibration 和 rig_captures。rig/captures.csv 保留原始键、绝对路径、纳秒时间和状态，missing 行的索引留空。再次导入时取前六列作为输入。
- pipeline_config.json 保存标定、关联表和 images_all.json 的 SHA-256。恢复时验证这三个文件，校验失败需在新工作区重新导入。当前保护范围限于这些元数据文件。Rig 模式提供建项与特征准备，联合求解入口待 P1。
- 使用 `python3 benchmarks/video/rig.py truth.json estimate.json` 按单张连通地图评测主体位姿。两份 JSON 都包含 poses 数组，每项给出 session_id、rig_id、group_id、C（三维米制中心）和 R（世界到主体的行主序旋转）。估计文件另含 scale_status。metric 同时报 SE(3) 与 Sim(3)，scale_unknown 仅报 Sim(3)。至少需要三个非共线已解组。位置误差单位为 mm。
