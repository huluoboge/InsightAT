# Rig 导入与多设备重建

同步双目建图后可做[离线 IMU 融合](imu.md)。

P0 将多设备拍摄记录导入现有项目，支持标定校验、图像分组、缺图记录和特征准备。P1 支持重叠同步双目联合求解。P4 支持多设备和无序照片的同步几何求解。时序估计工具独立运行。需要 Python 3.9+ 和 Python OpenCV。多路视频还需要 PATH 中的 ffprobe 和 ffmpeg。构建 isat_sfm 时将 rig_import.py 和 decode_video.py 放在可执行文件旁。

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
- pipeline_config.json 保存标定、关联表和 images_all.json 的 SHA-256。恢复时验证这三个文件，校验失败需在新工作区重新导入。当前保护范围限于这些元数据文件。已建项的双目数据使用独立的 rig_sfm 步骤求解。
- 使用 `python3 benchmarks/video/rig.py truth.json estimate.json` 按单张连通地图评测主体位姿。两份 JSON 都包含 poses 数组，每项给出 session_id、rig_id、group_id、C（三维米制中心）和 R（世界到主体的行主序旋转）。估计文件另含 scale_status。metric 同时报 SE(3) 与 Sim(3)，scale_unknown 仅报 Sim(3)。至少需要三个非共线已解组。位置误差单位为 mm。

## 同步双目重建

```bash
cmake --build build --target isat isat_sfm isat_project -j6
build/isat catalog
python3 benchmarks/rig/tumvi.py /data/dataset-room1_512_16 inputs
build/isat_sfm --rig inputs/rigs.json --captures inputs/captures.csv -w work
OPENBLAS_NUM_THREADS=1 build/isat_sfm -w work --steps rig_sfm
python3 benchmarks/video/rig_truth.py /data/dataset-room1_512_16 work
```

转换器另支持含 mav0/cam0 和 cam1 标定文件的 EuRoC 序列，依赖 PyYAML。评测脚本按转换器写入的纳秒组号插值主体真值，最大间隔 20 ms。

每次求解输入一个 session、一套双目设备，两个槽位时间戳相同，offset_ms 和 readout_ms 取零或缺省。需要已知米制基线、重叠视场和足够视差。P0 的背靠背设备示例适用于测试导入。参考相机缺图时跳过该组，副相机缺图时沿用已建三维点定位。

前端在原图做双向 KLT 和已知基线三角化，靠跨时间 PnP 注册新组，低覆盖时重试局部对比度增强。Ceres 内部以参考相机参数化刚体，每组一个位姿，内外参固定。第一轮 BA 后按视点邻近性搜索非相邻帧，用双向跟踪和 PnP 内点补充长轨迹，再进行全图 BA。输出主体原点和每槽位光心的世界坐标，旋转矩阵从世界指向对应传感器或主体。

结果位于 result.json 的 artifacts。rig/body_poses.json 仅列出已解组，rig/camera_poses.json 按 image_index 给出相机位姿。rig/model.npz 包含米制 xyz、拍摄组 keys 和观测 observations，列依次为 keys 下标、槽位（参考为 0）、点下标、原始像素 u、v。组内相机位姿由主体外参推导。使用 summary 中的 solved / groups 评估覆盖率。特征跟踪与稀疏 BA 在 CPU 运行。

## 多设备、多次采集和无序照片

沿用同一个建项命令和 `isat_sfm -w work --steps rig_sfm`。多个 rig、多个 session、非双槽位或时间戳留空时自动进入 P4。单设备单次带时间戳的双目仍走 P1。组标识为 (session_id, rig_id, group_id)，各组有独立的主体位姿。相机内参、畸变及相对主体的外参固定。组内已导入图片的时间戳须相同或全部留空，曝光偏移和读出为零，暂不联合求解时序。

组内用已知基线和有效视差三角化。跨组用 RootSIFT 词频检索，分别保留同批次和跨批次候选，用 PnP 和原始像素重投影验证。每个连通分量用最大支持生成树初始化，在同一个坐标系联合优化主体位姿和共享点，剔除超过 2.5 像素的观测后重算并检查连通和尺度支持。缺图组可通过其他组的三维点定位。完全无重叠的镜头仍需其他途径建立尺度，当前不会自动调用独立的 P2 对齐工具。

以 result.json 的 artifacts.rig_components 指向的 rig/components.json 为准。maps 中每项的 path 相对于工作区，含 body_poses.json、camera_poses.json 和 model.npz。每张图的世界坐标独立，模型的 keys 为三列组标识，slots 为 (rig_id, slot_id)，observations 依次存组下标、槽位下标、点下标和原图 u、v。unresolved 列出无解组，rejected 记录未通过验证的分量。全部无解时命令失败，不发布新结果。示例与限制见 [P4 实验](../journal/2026-12-31-rig-p4.md)。

P4 在 OpenCV 支持时开启 SIFT 精确上采样。若同一批次出现多个分量，每视图再检索最多 4 个该批其他分量的候选，沿用相同的几何门槛。components.json 的 recovery_edges 为新增的已验证视图对数。BA 后每个点以首个观测组为锚，连接到其他观测组，同一组的多个相机只计一次。只用有至少 6 个共享点的连接检查连通性，孤立的误匹配无法单独支撑合图。未通过时该分量不发布。

评测可用 `rig_truth.py --reference path.csv` 显式提供纳秒、米制 xyz 和 qw qx qy qz 主体参考轨迹，默认仍用数据集原始文件。输出包含 reference_csv；比较不同版本时固定同一参考。详见[缺图及参考轨迹实验](../journal/2026-12-31-rig-p4-accuracy.md)。

有序重叠双目对 Brown 相机使用 11 像素双目跟踪窗口，含鱼眼时采用 19 像素。时间跟踪仍用 19 像素。重访通过地图投影初始化双向光流，随后验证 PnP。评测输出 metric.relative，按纳秒组号排序，统计 1、5、10 秒间隔的相对位姿误差，使用米制原尺度。

弱重叠独立轨迹仍通过 [rig_align.py](../journal/2026-12-31-rig-alignment.md) 输入。拼接按共有位置对的距离比中位数初始化，剔除不一致重叠位姿后重估。跨槽尺度使用固定随机种子的四组采样和稳健重加权，保留独立留出与分窗一致性判定。见[长序列与弱重叠验证](../journal/2026-12-31-rig-long.md)。
