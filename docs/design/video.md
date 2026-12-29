# 离线视频流重建

面向已标定、固定焦距、无电子防抖的单目针孔和 OpenCV 鱼眼视频。后端沿用已有标定 SfM。光流前端依次处理帧，建图和逐帧定位需要等待关键帧选完。没有实时输出、IMU 融合、滚动快门校正或多段地图合并。

## 入口

构建原生 CLI 后先运行 `build/isat catalog`。仓库中的 Python 3 入口需要 NumPy 和带 SIFT 的 OpenCV 4。文件输入还需要 PATH 中的 ffmpeg 和 ffprobe，指定第一路视频流，关闭自动旋转，按原始像素方向解码。帧目录可以绕过解码。

```bash
python3 scripts/video_sfm.py clip.mp4 --camera cameras.json -w work --pairing retrieval
build/isat inspect-result --work work
```

给每次新重建一个空工作目录。文件输入会在 `work/video/decoded` 保存全分辨率 PNG，需要预留磁盘空间。相机使用 `isat camera-schema` 的版本 1 格式，内参模式为 fixed，标定必须与帧尺寸匹配。示例见 [fr1](../../benchmarks/video/cameras/fr1.json) 和 [TUM-VI](../../benchmarks/video/cameras/tumvi.json)。使用自己的视频时请替换为对应标定。

|选项|行为|
|---|---|
|`--time-unit manifest`|默认读帧目录的 [frames.json](agent.md#已标定视频帧序列)。没有清单时按文件名字典序，不猜帧率，也不用速度初值。|
|`--time-unit s` / `ns`|将文件名主干解释为秒或纳秒，需要排序后时间戳递增。视频文件直接使用显示时间。|
|`--parallax 1.25`|跟踪参考帧的去旋转残余角度门槛，单位度。|
|`--budget 200`|建图帧数软目标。急转、跟踪中断或长距离运动可以超过目标。|
|`--pairing temporal`|默认仅时序，每帧最多向后连 8 对。适合先检查大规模输入。|
|`--pairing retrieval`|在时序边上合并低分辨率检索候选。室内重访实验使用此项，候选生成仍有平方开销。|
|`--geometry-backend auto`|可指定 bearing-cuda 或 cpu。光流和非关键帧 PnP 使用 CPU。|
|`--keyframes-only`|只生成关键帧地图。|
|`--localize-only -w work`|使用已有视频项目的最终地图重算定位，覆盖 video/poses.json 和 video/summary.json，无须重复 SfM。需保留原图、清单及 COLMAP 二进制模型。|
|`--sfm PATH`|指定 isat_sfm 所在位置，默认 build/isat_sfm。|

## 数据流

1. 逐帧读灰度图。在有效区域的 5×4 网格保留长轨迹，刷新参考帧时补 Shi–Tomasi 角点。金字塔 LK 反向检查要求往返误差小于 1 px。鱼眼仅在前半球 1.45 rad 以内跟踪，仍由原生后端使用完整标定域建图。
2. 对单位视线迭代估计纯旋转，使用匹配视线的中位剩余夹角衡量非旋转运动。这是运动代理量，平移的一部分可能被旋转拟合吸收。先排除静止，再检查剩余角度、10° 旋转和跟踪点保留率。突然模糊或丢失时优先使用较清晰的前一帧。亮度、清晰度和触发原因写入 `video/selection.json`。
3. 跟踪参考帧超过预算时，累计每段的 `max(残余角度, 旋转角度 / 5)`。累计门槛为全程累计值除以预算减一，上限 12°。保留首末候选和断点桥接帧。通过 `isat_sfm --video DIR --video-manifest FILE` 将布尔字段 `keyframe` 交给项目导入器。外部清单需逐行提供选择标志，不能再叠加非 1 的固定间隔。工作目录保存规范化清单及摘要供续跑检查。
4. 关键帧经 SIFT 匹配、几何验证、建轨、增量重建和最终优化。光流不直接建轨。初始化和关键帧注册沿用原有标定流程。
5. 从最终地图读取关键帧二维观测及固定三维点。分别从左右已注册关键帧跟踪，重复点只计一次，双向位置差达到 2 px 则丢弃。按实际时间在两端位姿间插值作为候选初值，同时跑归一化坐标 EPNP RANSAC。在原图投影模型下迭代，收敛半径从 8、6 缩到 4 px。最终只接受正深度且误差小于 4 px 的至少 30 个内点。优先内点多的结果，平局时比较 RMSE。
6. 低支持帧可用相邻已解帧的运动初值重试。仍失败才重新提取 SIFT，对齐到已建图观测后再做 PnP。失败时保留状态，不把插值写成测量结果。非关键帧不进入 BA。

## 结果约定

- `video/frames.json` 映射源帧和项目编号。原生 `incremental_sfm/poses.json` 只统计注册的关键帧。
- `video/poses.json` 按输入顺序逐帧记录路径、帧号、时间戳、状态和来源。成功时 `R` 为行主序世界到相机旋转，`C` 为世界坐标系相机中心，投影前坐标为 `R (X - C)`。尺度与单目 SfM 一致。来源为 sfm、pnp 或 none。PnP 附带内点数、像素 RMSE 和初值。失败帧没有 R、C。
- `video/summary.json` 记录覆盖率计数和耗时。以 `video.complete` 作为 Python 流程完成事件。原生 `pipeline.end` 仅表示建图完成。`isat inspect-result` 通过 run_id 检查结果归属，返回 video 摘要和 artifacts.video_poses。重建地图后需重新定位。
- [真实序列实验与误差](../report/video-flow/README.md)。原生固定抽帧和接入其他选帧器参见 [Agent 接口](agent.md#已标定视频帧序列)。

## 尺度异常与片段重建

Python 入口在建图后、重定位前检查按时间排列的已注册相机中心。相邻距离中位数必须为正，距离必须有限。某步超过中位数 10 倍，且这一步之前或之后最多 10 步中至少 6 步小于中位数的 1%，则拒绝传播位姿，返回非零退出码。此时看 `video/summary.json` 的 rejected 和 suggested_ranges。原生 SfM 结果保留用于诊断。旧版输出重放失败后可能仍有旧 poses 文件，以新摘要为准。

分段建议取相邻有效锚点的地图点距离中位数之比超过 √10 的位置，每帧至少需要 10 个有效观测。切点位于左锚点与其后首个入选关键帧的中间。使用 `--frame-range START STOP` 从原输入单独重建，每次指定新工作目录。范围为从零开始、左闭右开的输入序号，保留原帧号。必要时扩大区间以提供初始化基线。各段尺度和坐标系独立。该启发式检查可能漏掉缓慢漂移，静止后跳切也可能触发拒绝。[扩展验证](../report/video-validation/README.md)

连续漏注册超过两个关键帧时，停止跨缺口合并。仅从两侧各跟踪到第三个漏注册关键帧之前，其余帧保留 no_anchor。摘要的 registered 和 longest_gap 分别记录注册数量和连续未定位帧数最大值。完成事件 ok 表示处理结束，仍需检查 status 是否为 partial。只建图时按关键帧覆盖率判定，定位后按所有输入帧判定。
