# 端到端流水线

`isat_sfm` 是驱动器。它按顺序启动同目录的 `isat_*` 子进程，记录阶段耗时，写出 `sfm_timing.json`。默认阶段：

```text
create, extract, match, tracks, seed_eval, incremental_sfm
```

可选阶段是 `undistort`。`-s/--steps` 可指定子集；`--existing-task` 复用已有 `images_all.json` 续跑。
独立后处理使用 `--steps final_refinement`。`--camera`、`--strategy` 和 `--refine` 见
[重建策略与已知内参输入](pipeline-strategies.md)。以下默认流程描述不使用这些选项时的行为。

![isat_sfm CLI 流水线](../assets/pipeline/isat_sfm_pipeline.svg)

## 各阶段

### create

把项目准备成一次可复现任务：

1. `isat_project create -p <work>/project.iat`
2. `add-group` / `add-images` 导入影像目录。非递归导入按文件名排序后再编号；递归导入按规范化相对路径排序。同一目录每次得到同一套 `image_index`
3. 按 `--camera-model` 写入逐组内参：Brown 走 `isat_camera_estimator -p project.iat -a`；`equirectangular` 走 `isat_project set-camera`；`opencv_fisheye` 必须用 `--from-k` 或组级 `fx, fy, cx, cy, k1..k4` 调用 `set-camera`，缺初值直接失败
4. `isat_project create-at-task` 冻结为任务快照
5. `isat_project extract -t <id>` 只从该快照导出 `images_all.json`

GUI 续跑走同一契约：`create-at-task` → `extract -t <id>` → `isat_sfm --existing-task`。

### extract

`isat_extract` 先做全分辨率提取，再做候选对发现用的低分辨率提取。

| 用途 | 关键默认值 |
|------|------------|
| 全分辨率 | `--nfeatures 10000`，`isat_sfm` 传入 `--image-max-dim 3200`，`--sift-threshold 0.0067` |
| 候选对发现 | `--nfeatures-retrieval 1500`，`--resize-retrieval 1024` |

独立运行 `isat_extract` 时 `--image-max-dim` 默认是 6000。默认提取器是 PopSift；`--use-sift-gpu` 可改用 SiftGPU。彩色图默认把逐特征 RGB 写入 `.isat_feat` 的可选 `colors` blob。

SIFT 仍在原图提取，特征坐标保持原图像素。`isat_sfm` 的 extract 会把 `images_all.json` 作为 `--image-list` 传给提取器。提供该清单后，OpenCV fisheye 只保留有效像素上的特征：若相机写了成像圆，点必须落在圆内；同时 `pixel_to_bearing` 必须成功。未提供成像圆时，有效域退化为“图像边界内且反投影成功”，并在日志中标明这是估计值。Brown 与全景跳过该 mask。独立运行且未给 `--image-list` 时，提取行为与原来相同。

### match

候选对、特征匹配和几何验证在这一阶段完成。

- 图像数不超过 `--auto-exhaustive-max-images`（默认 60）时，直接穷举全分辨率匹配。
- 更大场景走 `isat_retrieval_match`：低分辨率 SIFT 穷举匹配 + F 验证，再给邻居不足的图像补边。默认流水线不调用 VLAD / GPS 检索。
- 默认匹配实现是 `--match-impl cascade-gpu`。
- `isat_sfm` 匹配会把 `images_all.json` 传给 `isat_match`、CPU/GPU cascade 以及 `isat_retrieval_match`。鱼眼旧特征文件会再过滤一次圆外点，对应匹配被丢掉；写出的特征下标仍指向原始 `.isat_feat`。独立匹配且未给 `--image-list` 时保持原来行为。Brown 跳过该过滤。
- 几何验证默认 `--geo-backend cuda`，Brown 项目调用 `isat_geo_cuda`；该二进制缺失时回退 `isat_geo --backend gpu-gl`，再回退 PoseLib。全景或全鱼眼项目放弃 CUDA，改走 `isat_geo --backend poselib`。鱼眼还要求 `images_all.json` 里每组都有通过检查的用户初值，并传入 `--camera-model opencv_fisheye`。Brown+鱼眼混合项目不用 `isat_geo_cuda`，改走 `isat_geo --backend gpu --camera-model auto`，按边分流：Brown/Brown 仍估 F/H，涉及鱼眼的边走原图像素模型 E。
- 几何默认写出 geopack：`geo/pairs.json`、`geo/*.isat_geopack`、`geo/geopack_index.isat_gpkx`。
- `--focal-from-geo auto`：Brown 项目在内参先验不可靠时，用 `isat_focal_from_geo` 从视图图 F 矩阵估计 `fx` 并回写 `images_all.json`。全鱼眼和全景项目跳过该回写。混合项目只根据 Brown/Brown 的 F 回写 Brown 焦距，不改鱼眼初值。

![match 阶段决策](../assets/pipeline/isat_sfm_match_detail.svg)

### tracks

`isat_tracks` 读取 `geo/pairs.json`、匹配文件和几何结果，用 union-find 构建 `tracks/tracks.isat_tracks`，默认 `--min-track-length 2`。

两阶段都使用几何内点。Brown/Brown 边优先非空 `E_inliers`，否则 `F_inliers`。鱼眼边和 Brown/鱼眼混合边只吸收该边 `E_inliers`；E 失败就丢边，不回退像素 F。第一阶段合并内点对应，第二阶段为内点写入观测。轨迹 XYZ 由增量 SfM 三角化。格式见 [data.md](data.md)。

### seed_eval

`isat_seed_eval` 评估四种初始对策略，写出 `seed_eval_all/best_seed.json`。图像数大于 60 时使用短窗口，默认 `--max-eval-images 6`；图像数不超过 60 时评估到全部影像。分数先看注册数，再看尚未注册但仍有足够 3D-2D 的影像数，最后看三角化点数。增量 SfM 读取胜出策略的初始化门限；评估失败时回退默认值并告警。完整增量若注册数小于输入影像数，`isat_sfm` 按 seed-eval 排名重试其余策略，并保留注册数更多、点数更多的结果。

### incremental_sfm

`isat_incremental_sfm` 完成增量重建，输出到 `<work>/incremental_sfm/`：

- `poses.json`
- `bundler/bundle.out`。任一相机为鱼眼或全景时跳过 Bundler，并删除可能残留的误导文件
- `colmap/sparse/0`。默认二进制与文本都按真实相机模型写出，鱼眼为 `OPENCV_FISHEYE`
- `tracks.isat_tracks`

算法细节见 [sfm.md](sfm.md)。

### undistort

`--undistort` 按相机模型分流下游出口，供 3DGS / MVS 使用。Brown 中等视场继续调用 `isat_undistort`，整图去畸变后写出同尺寸 `PINHOLE`。项目里只要有鱼眼，就调用 `isat_export_pinhole_tiles`：每张已注册鱼眼图切成重叠透视虚拟相机，默认 `--tile-fov-deg 90 --overlap 0.2`，虚拟相机与原相机共享投影中心，相对旋转已知，观测映射到切片像素。切片结果写到 `incremental_sfm/pinhole_tiles/`，原生 `incremental_sfm/colmap/sparse/0` 仍保留 `OPENCV_FISHEYE`。`isat_undistort` 遇到鱼眼默认失败，只有显式 `--full-frame-pinhole` 才走旧的整图针孔。切针孔不是 SfM 内部表示，也不替代原图 BA。

## 多模型流水线现状

`isat_sfm --camera-model` 接受 `brown`、`opencv_fisheye`/`fisheye` 和 `equirectangular`。已拼接全景会写入 equirectangular，并在几何阶段改走 CPU PoseLib。鱼眼 create 必须提供用户初值：`--from-k K.json`，或组级 `--fx --fy --cx --cy --k1 --k2 --k3 --k4`。畸变可以为 0，但必须显式给出。缺初值或初值检查失败时项目直接失败，不会调用 `isat_camera_estimator` 或 bootstrap。未声明 `--allow-refinement` 时固定这些初值；`--fix-intrinsics` 继续有效。可选 `--fov-deg` 或成像圆会写入项目和 `images_all.json`；未提供时不假装已知 `θ_max`。

create 之后，或 `--existing-task` 续跑时，驱动器读取 `images_all.json`：全鱼眼项目必须每组都有通过单调性和反投影检查的用户/导入初值；Brown+鱼眼混合按边分流；全景与中心相机不能放进同一默认工程。通过检查的全鱼眼项目走 CPU `isat_geo --backend poselib --camera-model opencv_fisheye`，几何按原图像素相机感知 E 验证，two-view 不再要求 `F_ok`，`pairs.json` 按 `E_ok` 保留鱼眼边。混合项目走 `isat_geo --backend gpu --camera-model auto`：Brown/Brown 保持 F/H，鱼眼/鱼眼走 T09 模型 E，Brown/鱼眼两端各自 `pixel_to_bearing`，残差回到各自原图像素。鱼眼端缺通过检查的用户初值时，该混合边不进入正式几何。增量 SfM 使用这些初值和模型几何 tracks，全鱼眼缺初值失败，不再调用 `bootstrap_fisheye_intrinsics_graph`。鱼眼和混合 BA 在 CUDA BA 拒绝非 Brown 后回退 Ceres；未允许细化或指定 `--fix-intrinsics` 时保持初值，`--allow-refinement` 时从初值出发优化。`--from-k` 写入的 `imported` 初值与 `user` 一样，未允许细化时固定。

Brown-only 项目继续走 CUDA `isat_geo_cuda` 和 `focal_from_geo`。全鱼眼和全景项目跳过普通 F 焦距回写。混合项目可对 Brown 相机做焦距回写。CPU 增量重建里，鱼眼三角化、初始对前向检查、PnP 和外点剔除已按观测射线深度接受超半球点；GPU 针孔 PnP 仍不用于鱼眼。T13 已验收带用户初值的全鱼眼默认管线、缺初值失败、Brown 回归、混合按边分流和鱼眼切针孔出口。自标定后移。完整分流见 [fisheye.md](fisheye.md)。

## 工作目录

```text
<work>/
├── project.iat
├── images_all.json
├── camera_estimate_meta.json
├── pipeline_config.json   # 使用新策略选项时保存
├── result.json            # 本次运行的结果清单
├── feat/
├── feat_retrieval/
├── match/
│   ├── pairs_retrieve.json
│   ├── pairs_matched.json
│   └── *.isat_match
├── geo/
│   ├── pairs.json
│   ├── geopack_index.isat_gpkx
│   └── geo_block_*.isat_geopack
├── tracks/tracks.isat_tracks
├── seed_eval_all/
├── incremental_sfm/
│   ├── poses.json
│   ├── tracks.isat_tracks
│   ├── bundler/bundle.out
│   ├── colmap/sparse/0
│   └── pinhole_tiles/     # 鱼眼 --undistort 的下游 PINHOLE 切片
├── sfm_interval/          # 可选迭代快照
├── logs/
│   ├── current.json
│   └── run_<timestamp>/
│       ├── meta.json
│       ├── console.log
│       ├── detail.log
│       └── events.ndjson
└── sfm_timing.json
```

## CLI 清单

| 工具 | 职责 |
|------|------|
| `isat` | 发现目录、工具描述、数据集/工作目录/结果查询 |
| `isat_sfm` | 流水线驱动器 |
| `isat_project` | 项目、任务快照、输入清单导出 |
| `isat_camera_estimator` | 基于 EXIF 的逐组内参估计 |
| `isat_extract` | SIFT 特征提取 |
| `isat_retrieval_match` | 默认候选对发现 |
| `isat_match` | 特征匹配 |
| `isat_cpu_cascade_hashing_match` | CPU 级联哈希匹配 |
| `isat_gpu_cascade_hashing_match` | CUDA 级联哈希匹配 |
| `isat_geo` | 两视图几何验证 |
| `isat_geo_cuda` | CUDA 几何流水线 |
| `isat_focal_from_geo` | 由视图图估计焦距 |
| `isat_tracks` | 构建轨迹 IDC |
| `isat_seed_eval` | 初始像对评估 |
| `isat_incremental_sfm` | 增量 SfM 与 BA |
| `isat_undistort` | Brown 去畸变与 COLMAP 导出；鱼眼需 `--full-frame-pinhole` |
| `isat_export_pinhole_tiles` | 鱼眼/超广角重叠 PINHOLE 切片导出 |
| `isat_ba_replay` | 重放 BA 快照 |
| `isat_edit` | Viewer 旁路：深度辅助、控制点增删改、CSV / `project.iat` 导入、写入或删除影像观测、单点三角化 / BA、控制点 Sim3 对齐、全局 GCP BA |
| `isat_retrieve` | 独立检索工具；默认流水线不调用 |
| `isat_train_vlad` | 为独立 VLAD 检索训练码本 |

`isat_calibrate` 未编入默认构建目标。

## CLI 约定

- 退出码 `0` 表示成功，`2` 表示用法错误，`1` 表示运行失败。
- stderr 承载 glog 日志、警告和错误。
- stdout 只输出 `ISAT_EVENT ` 前缀的单行 JSON，供 GUI 和脚本解析。

每条机器可读行的格式是：

```text
ISAT_EVENT {"type":"...","ok":true,"data":{...}}
```

建议字段包括 `type`、`ok`、`data`，失败时再加 `error`。

### 日志级别

全部 `isat_*` 共用 `src/cli/cli_logging.*`：

| 选项 | 行为 |
|------|------|
| `--log-level=LEVEL` | `error` / `warn` / `info` / `debug`，优先级最高 |
| `-q` / `--quiet` | 等同 `error` |
| `-v` / `--verbose` | 等同 `info` |

优先级：`--log-level` > `-q` > `-v` > 默认 `warn`。`debug` 把 glog 提到 INFO，并打开 `VLOG(1)`。

### 进度

进度以 stdout 的 `ISAT_EVENT` 报告。

`type=progress` 的 `data` 可含：

| 字段 | 含义 |
|------|------|
| `step` | `create`、`extract`、`match`、`tracks`、`seed_eval`、`incremental_sfm`、`undistort` |
| `step_index` / `step_count` | 本次运行中的 1-based 阶段序号 |
| `fraction` | 当前阶段进度，范围 `[0, 1]` |
| `overall` | 整条流水线进度。驱动器用 `(step_index - 1 + fraction) / step_count` 填写 |
| `current` / `total` / `unit` / `message` | 可选细粒度计数和短标签 |

阶段和流水线边界使用 `step.start`、`step.end`、`pipeline.start`、`pipeline.end`。

### 运行日志

每次 `isat_sfm` 运行写入：

```text
<work>/logs/current.json
<work>/logs/run_YYYYMMDD_HHMMSS/
  meta.json
  console.log
  detail.log
  events.ndjson
```

`current.json` 指向当前 `run_id` 和目录。`events.ndjson` 只保存 `ISAT_EVENT`，是进度的权威来源。GUI 和脚本应 tail 这些文件。
