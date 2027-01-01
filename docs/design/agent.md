# Agent 原生接口

本文件描述当前代码已经落地的 Agent 接口。Agent 通过路径、参数和结构化数据操作软件，不打开窗口、不点击按钮、不读取屏幕像素。

## 原则

1. **无屏幕操作。** 输入是路径、参数和 JSON；输出是 `ISAT_EVENT`、产物文件和退出码。
2. **软件自描述。** 先运行 `isat catalog` / `isat describe <tool>`，再决定调用哪条命令。
3. **一份能力，两个客户端。** GUI 和 Viewer 给人用；Agent 用同一套 CLI 和工作目录文件。
4. **先查询，再执行。** 用 `inspect-dataset`、`inspect-work`、`inspect-result`、`inspect-edit` 判断数据、进度、结果和 Viewer 工程。
5. **文件是阶段边界。** 每个算法是独立 CLI，状态写在工作目录。
6. **机器通道稳定。** 真正执行任务时，stdout 只出 `ISAT_EVENT` 行；日志走 stderr。`--help` 仍是给人看的 stdout 文本。
7. **默认可跑。** `isat_sfm -i DIR -w DIR` 仍是默认重建路径。
8. **新功能同时交付 Agent 面。** 没有自描述、结构化输出和查询方式的公开能力，不算完成。

控制点刺点提交的是影像上的 `(image_id, u, v)`，不是 Viewer 屏幕坐标。

## 入口

构建后，在 CLI 目录找到 `isat`：

```bash
isat --help
isat --version
isat catalog
isat describe isat_sfm
isat describe isat_edit
isat inspect-dataset --input /data/images
isat inspect-work --work /data/work
isat inspect-result --work /data/work
isat inspect-edit --project /data/work/scene.iat_view.json
isat_sfm -i /data/images -w /data/work
```

`catalog`、`describe` 和四个 `inspect-*` 的 stdout 是 `ISAT_EVENT` 行。事件形状是 `{"type","ok","data"}`，失败时带 `error` 和稳定 `code`。

退出码：

| 码 | 含义 |
|----|------|
| 0 | 成功 |
| 1 | 运行失败，或查询发现产物缺失 |
| 2 | 用法或参数错误 |

## 默认重建怎么验收

1. `isat inspect-dataset --input DIR`：确认影像数量和可疑空文件。
2. `isat_sfm -i DIR -w WORK`：跑默认流水线。失败时会发 `pipeline.end` 且 `ok:false`。
3. `isat inspect-result --work WORK`：读取 `images_all.json` 作为分母，结合 `poses.json` 或 COLMAP `.bin`/`.txt` 统计注册数、注册率、未注册影像、稀疏点数、模型路径和耗时。

不要把打开 Viewer 当作验收步骤。Viewer 的 `--help` 只给人看。

## 控制点编辑怎么给 Agent 用

人继续用 Viewer 窗口刺点。Agent 走同一份 Viewer 工程和 `isat_edit`：

1. `isat inspect-work --work WORK` 列出已有的 `*.iat_view.json` / `*.isat_edit.json`。
2. `isat inspect-edit --project FILE` 读取控制点、σ、`xyz_recon`、逐观测残差、`ba_rmse_px`，以及影像文件名到 COLMAP `image_id` 的对照。观测字段是 `image_id`、`u`、`v`。
3. `isat_edit add-gcp --sparse DIR --project FILE --name NAME --x X --y Y --z Z [--sx SX --sy SY --sz SZ]` 新建控制点。
4. `isat_edit update-gcp` / `delete-gcp` 改名称、类型、测量坐标和 σ，或删除控制点。
5. `isat_edit observe --sparse DIR --project FILE --gcp-id ID --image-id ID --u U --v V` 写入影像像素观测。`delete-obs` 删除一条观测。
6. `isat_edit import-csv --csv FILE` 导入 CSV。`isat_edit import-project --from-project project.iat` 导入 `gcp_database`，包括已有像素观测和协方差。
7. 需要时再调用 `isat_edit assist|triangulate|refine|align|ba`。这些命令的 stdout 仍是 `ISAT_EVENT`。

`image_id` 是 COLMAP 稀疏模型里的影像编号。`u`、`v` 是该影像的像素坐标。不要提交窗口坐标、屏幕坐标或截图像素。检查点不参与对齐，也不给 BA 加控制约束。

## 工作目录里的权威文件

- `project.iat`
- 任务快照与 `images_all.json`
- `incremental_sfm/`
- `logs/run_*/events.ndjson`
- `isat_pipeline_options.json`：GUI 写入的 `fix_intrinsics` 等求解选项
- `*.iat_view.json`：Viewer 工程；旧版 `*.isat_edit.json` 仍可打开

`insightat-simple-project.json` 仍可保存界面偏好。仅有 `project.iat` 的工作目录，GUI 也能打开。

`isat_sfm --dry-run` 只检查输入并报告将运行的阶段和产物路径。`isat_sfm --rebuild` 或 `--clean-from features|matching|sfm` 按与 GUI 相同的规则清理旧产物。`--params job.json` 可提供 `input`、`work`、`steps`、`existing_task`、`undistort`、`fix_intrinsics`、`rebuild`、`dry_run`。

## 已知内参重建与后处理

```bash
isat camera-schema
isat inspect-dataset --input /data/images
isat validate-camera --input /data/images --camera cameras.json
isat_sfm -i /data/images -w /data/work --camera cameras.json --dry-run
isat_sfm -i /data/images -w /data/work --camera cameras.json
isat inspect-result --work /data/work --images unregistered --limit 100 --offset 0
```

`isat catalog` 和 `isat describe isat_sfm` 返回策略、相机模型能力和同目录 `isat_sfm` 注册的全部参数。
`inspect-dataset` 返回影像分组和分辨率。`inspect-work` 返回实际策略、相机来源、检查点和可续跑阶段，
并支持按需轨迹模式的输出目录。`inspect-result` 返回最终相机、实际后端、后处理状态和警告；
`--images all|registered|unregistered|flagged` 配合 `--limit`、`--offset` 分页读取影像。
`isat_project inspect` 返回完整相机参数，畸变使用 OpenCV 约定。

完整格式见 [重建策略与已知内参输入](pipeline-strategies.md)。

## 本层先不做

- 不把 Viewer 做成远程桌面
- 不先做 MCP 服务
- 不要求 Agent 打开 GUI 或 Viewer

## 已标定视频帧序列

多相机项目使用 `isat_sfm --rig rigs.json --captures captures.csv -w work` 或 `--videos videos.csv`。同步重叠双目、多设备、多次拍摄或无序照片组建项后可运行 `isat_sfm -w work --steps rig_sfm`。清单格式和输出见 [Rig 导入](rig.md)。

需要自适应选帧、直接读取视频文件或逐帧位姿时，使用[离线视频流入口](video.md)。原生驱动接受 `--video-manifest FILE`，对包含逐帧布尔值 `keyframe` 的外部清单按显式选择导入。`isat inspect-result` 的 `video` 字段提供本次运行的逐帧覆盖计数，`artifacts.video_poses` 指向对应的位姿文件。

先运行 `isat catalog` 和 `isat describe isat_sfm`。已解码的平铺帧目录可直接用于第二条命令。若输入为视频文件，先在仓库根目录用 Python 3、ffmpeg 和 ffprobe 生成一个新目录。解码工具使用第一路视频流，保留原始像素方向和显示时间，不按平均帧率补帧。

```bash
python3 scripts/decode_video.py clip.mp4 frames --camera cameras.json
isat_sfm --video frames --camera cameras.json --video-stride 5 -w work --dry-run
isat_sfm --video frames --camera cameras.json --video-stride 5 -w work
isat inspect-work --work work
isat inspect-result --work work
```

- 输入为单相机。针孔和鱼眼提供一个已标定的 `brown` 或 `opencv_fisheye` 相机，并走 `calibrated`。等距柱状全景提供一份只有 `camera_model`、`width`、`height` 的 2:1 相机文件，保持默认球面路径和 `--refine off`。分辨率必须匹配。针孔和鱼眼假设固定焦距、无电子防抖和全局快门。工作目录放在帧目录外。视频模式与 `-i`、`--existing-task`、`--exhaustive-match` 互斥。第一切片的全景入口是原生 `isat_sfm --video`，不要走 `scripts/video_sfm.py`。
- 标定对应实际存储的像素排列。视频文件抽帧忽略显示旋转元数据，外部帧目录也应保留相同方向。播放器中的竖屏显示不要求交换标定宽高或反转读出时间。详见[像素方向与标定](video.md#像素方向与标定)。
- 有 `frames/frames.json` 时按数组顺序导入，文件名仅用于定位。没有清单时按文件名字典序生成从零开始的帧号，建议数字补零。此时没有时间戳。清单示例如下。

```json
{"schema_version":1,"frames":[
  {"segment":0,"frame":0,"timestamp":0.0,"path":"z.png"},
  {"segment":0,"frame":1,"timestamp":0.04,"path":"a.png"},
  {"segment":0,"frame":2,"timestamp":0.12,"path":"b.png"}
]}
```

- `segment` 默认 0 且不递减，`frame` 默认数组下标。段内帧号严格增加，`timestamp` 单位为秒，段内全缺或严格增加。`path` 只能是当前目录内文件名。每段从第一条记录起按原帧号差取模，`--video-stride` 默认为 1。缺失文件标记为 `missing`，不改变抽取相位。至少需选中两帧。
- 默认 `--video-pairing temporal`，在同段已选帧中向后连接 1、2、3、4、5、8、16、32。可用 `--video-pairing retrieval` 合并低分辨率检索的候选对。检索成本可能随帧数平方增长。两种模式都关闭少图穷举、弱特征全连接和注册不足时整段 seed 重试。段号用于隔离候选对，目前仅支持单段重建。
- `work/video/frames.json` 记录每帧的 `status`、`keyframe` 和 `image_index`，未选帧编号为空。用编号关联 `incremental_sfm/poses.json`，入选不代表注册成功。`match/pairs_retrieve.json` 的 `temporal` 和 `retrieval` 可同时为真。最终产物在 `result.json` 的 `artifacts` 查询。独立工具 `isat_retrieve -i work/video/frames.json -f work/feat -s sequential -w 5 -o pairs.json` 提供连续窗口，和驱动中的多跨度规则不同。
- 续跑传 `-w work --steps ...`，读取保存的输入、标定、抽帧间隔和配对方式。改变清单或间隔后从 create 重跑，开启检索需重新提取小图特征。原图内容发生变化时主动加 `--rebuild`，现有文件检查依赖路径和字节数。
