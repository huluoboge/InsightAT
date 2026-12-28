# 数据契约

阶段之间只通过文件交接。项目状态、任务输入、中间二进制和最终模型各自有稳定格式。

## 项目与任务快照

`project.iat` 是 Cereal JSON 项目文件，根节点名为 `project`。`isat_project` 管理项目、图像组、相机和任务。

任务快照是当前流水线的输入契约：

1. `create-at-task` 把当时的图像组、内参、测量和输入 CRS 冻结为 `ATTask`。
2. `extract -t <task-id>` 与 `intrinsics -t <task-id>` 只从这份快照导出数据。
3. 快照创建之后对项目的修改，不会改变这次重建的输入。

`CameraModel` 在项目和任务快照中保存 `type`、`k4`，以及鱼眼可选的 `fov_deg`、成像圆和 `theta_max`。Brown、OpenCV fisheye、equirectangular 三种模型经 Cereal JSON 往返后这些字段保持不变。

`--parent-task-id` 写入 `initialization.prev_task_id`，供 GUI 渲染任务树。父任务位姿播种见 [roadmap.md](roadmap.md)。

SfM 真正读取的项目信息很薄：`images_all.json` 加上逐图相机内参。CRS 只作为项目元数据保存，默认求解不做坐标变换。

## 数据模型边界

类型在 `src/database/database_types.h`。模型比求解链路更大：多数类型能序列化，但增量 SfM 并不读取它们。

| 模型 | 存在 | 默认求解是否使用 |
|------|------|------------------|
| `Project`、`ImageGroup`、`Image`、`CameraModel`、`CameraRig` | 是 | 只经 `isat_project` / `isat_camera_estimator` 产出图像清单和内参 |
| `ATTask`、`ATTask::InputSnapshot`、`ATTask::Initialization` | 是 | 是。快照是流水线输入契约 |
| `Measurement`（GNSS / IMU / SLAM）与 `gcp_database` | 是 | 否。测量不进入求解 |
| `CoordinateSystem`（local / ENU / EPSG / WKT） | 是 | 否。只作项目元数据 |

`Project` 保存元数据、输入 CRS、测量、图像组、GCP 库、相机库和扁平的 `at_tasks`。任务之间用 `prev_task_id` 表示父子关系。

`ImageGroup` 有三种相机模式：组级共享、图像级独立、Rig 挂载。默认导入按目录分组，并按分辨率再拆组。

`ATTask` 的关键字段：

- `task_id`、`task_name`、`working_directory`
- `input_snapshot`：冻结的 CRS、测量和图像组
- `initialization`：`prev_task_id` 与 `initial_poses`
- `output_coordinate_system`
- `optimized_poses`
- `optimization_config`，其中 `enable_gnss_constraint` 默认为 `true`，但 `src/algorithm/` 不消费这个开关

GCP 集中存放在 `Project.gcp_database`。`Measurement::Type::kGCP` 只保留兼容含义。

Viewer 工程使用可读 JSON `isat_viewer_project_v1`（`*.iat_view.json`）。它记录源 sparse 路径、影像目录、相对源模型的连接点增删改，以及控制点。控制点字段包括名称、测量坐标 `xyz`、协方差、类型 `full|horizontal|vertical|check` 和像素观测。旧版 `*.isat_edit.json`（`isat_edit_session_v1`）仍可打开，保存后写成新格式。CSV 只做控制点交换；`project.iat` 只用于从 GUI 工程导入 GCP。编辑窗口的 `assist` / 单点 `triangulate` / `refine` 只更新工程；主窗口的全局对齐和 BA 成功后可写出 `result_sparse_dir` 指向更新后的 COLMAP 文本模型，并把已写入该模型的连接点增删改从工程中清空。默认求解仍不读取该工程。Agent 通过 `isat inspect-edit` 读取该工程、残差和影像编号对照，并通过 `isat_edit` 新增、修改、删除、导入控制点，以及写入或删除影像像素观测 `(image_id, u, v)`。用户说明见 [`../help/viewer.html`](../help/viewer.html) 与 [`../help/viewer.zh.html`](../help/viewer.zh.html)。

## 图像身份

图像身份就是 `images_all.json` 中 `images[]` 的数组下标 `0 .. n-1`。后续阶段共用同一套 `image_index`。相机身份是 `cameras[]` 的下标，由 `image_to_camera_index[i]` 给出。

一次重建中，`isat_match`、`isat_geo` / `isat_geo_cuda`、`isat_tracks` 和 `isat_incremental_sfm` 必须共用同一份图像清单，否则下标对不齐。

## 序列化

| 内容 | 格式 | 写出者 |
|------|------|--------|
| `project.iat` | Cereal JSON | `isat_project`、`isat_camera_estimator` |
| `.isat_feat` / `.isat_match` / `.isat_geo` / `.isat_geopack` / `.isat_tracks` / `.isat_ba` | IDC | 各阶段 CLI |
| `images_all.json`、`pairs_*.json`、`geo/pairs.json`、`poses.json`、`sfm_timing.json` | 普通 JSON | 各阶段 CLI |
| 数据模型单测 | Cereal 二进制 | `src/database/test_serialization*` |

规则：

- 核心类型带 `CEREAL_CLASS_VERSION`。新增字段走版本分支，不静默删除旧字段。
- JSON 归档使用 `CEREAL_NVP`，保证字段名可读。
- 读取失败应报告版本或解析错误，而不是直接崩溃。
- IDC 不是 Cereal。二进制流水线产物走 `IDCReader` / `IDCWriter`。

## IDC

IDC（InsightAT Data Container）是贯穿流水线的二进制容器：

```text
┌────────┬─────────┬───────────┬────────────────┬──────────┬─────────┐
│ "ISAT" │ version │ json_size │ JSON 描述符    │ padding  │ payload │
│  4 B   │  u32    │    u64    │    UTF-8       │ 对齐到 8B │ 二进制  │
└────────┴─────────┴───────────┴────────────────┴──────────┴─────────┘
```

当前格式版本是 `1`。每个 blob 必须声明 `name`、`dtype`、`shape`、`offset`、`size`。`IDCReader::get_blob_descriptor` 返回原始描述符，保留 `dtype` 等全部字段。读写实现见 `src/algorithm/io/idc_reader.*` 与 `idc_writer.*`。

### 特征 `.isat_feat`

| blob | dtype | shape | 说明 |
|------|-------|-------|------|
| `keypoints` | `float32` | `[N, 4]` | `x, y, scale, orientation` |
| `descriptors` | `uint8` 或 `float32` | `[N, 128]` | SIFT 描述子 |
| `colors` | `uint8` | `[N, 3]` | 可选。彩色图默认写入；`--no-store-colors` 关闭。读取方必须当作可选 |

元数据可含 `has_colors`。匹配和几何阶段保存像素坐标；需要内参时再归一化。

鱼眼 mask 不新增 blob。提供相机清单后，圆外、裁切无效区和反投影失败的特征不会写入 `.isat_feat`；留下的 `x, y` 仍是原图像素。匹配阶段若读到旧特征文件，会丢掉这些点及其匹配，`.isat_match` 的 `indices` 仍指向原始特征编号。

### 匹配 `.isat_match`

| blob | dtype | shape | 说明 |
|------|-------|-------|------|
| `indices` | `uint16` | `[M, 2]` | 左右特征下标 |
| `coords_pixel` | `float32` | `[M, 4]` | `x1, y1, x2, y2` |
| `scales` | `float32` | `[M, 2]` | 两端特征尺度，供 BA 加权 |
| `distances` | `float32` | `[M]` | 描述子距离 |

### 几何 `.isat_geo` 与 geopack

默认几何输出是分块 geopack：

- `geo/pairs.json`：验证后的像对清单
- `geo/geo_block_XXXXXX.isat_geopack`：一块里打包多个像对
- `geo/geopack_index.isat_gpkx`：像对到 pack / blob 的索引

`--output-format geo` 写逐对 `<i>_<j>.isat_geo`。`--output-format both` 同时写两种。`isat_tracks` 优先读 geopack，否则读逐对 `.isat_geo`。

逐对文件和 pack 内每个像对使用同一套 blob 名。pack 内 blob 带像对前缀：

| blob | dtype | 说明 |
|------|-------|------|
| `F_matrix` / `E_matrix` / `H_matrix` | `float32` `[3, 3]` | 估计成功时写出 |
| `F_inliers` / `E_inliers` / `H_inliers` | `uint8` `[M]` | 内点掩码 |
| `R_matrix` / `t_vector` / `points3d` | `float32` | 两视图重建成功时写出 |

`isat_tracks` 使用几何内点：有非空 `E_inliers` 时优先用 E。Brown/Brown 边在 E 缺失或全零时仍可回退 `F_inliers`。鱼眼边和 Brown/鱼眼混合边只吸收该边 `E_inliers`；E 失败就丢边，不回退像素 F。轨迹的 XYZ 由增量 SfM 三角化。见 [fisheye.md](fisheye.md)。

### 轨迹 `.isat_tracks`

`save_track_store_to_idc` / `load_track_store_from_idc` 使用下列 blob：

| blob | dtype | 说明 |
|------|-------|------|
| `track_xyz` | `float32` `[T, 3]` | 轨迹坐标 |
| `track_flags` | `uint8` `[T]` | 轨迹标志 |
| `track_obs_offset` | `uint32` `[T+1]` | 观测区间 |
| `obs_image_index` / `obs_feature_id` | `uint32` | 观测所属图像与特征 |
| `obs_u` / `obs_v` / `obs_scale` | `float32` | 像素坐标与尺度 |
| `obs_flags` | `uint8` | 观测标志 |
| `pose_R` / `pose_C` / `registered` / `cam_idx` / `intrinsics` | 见 schema `1.3` | 仅 SfM 结果可选内嵌 |

schema：

| 版本 | 内容 |
|------|------|
| `1.0` | 基础轨迹 |
| `1.1` | JSON 头内嵌 `view_graph_pairs` |
| `1.2` | SfM 结果：`is_sfm_result` 与统计量，轨迹可带 `kHasTriangulated` |
| `1.3` | 再内嵌 pose 与内参；`has_pose_data=true`。`intrinsics` 为 `[C, 11]`：`fx, fy, cx, cy, w, h, k1, k2, k3, p1, p2` |
| `1.4` | 再附带可选 `intrinsics_k4` 与 `camera_model` |

schema `1.4` 的两个 blob 对读取方是可选的：

| blob | dtype | 说明 |
|------|-------|------|
| `intrinsics_k4` | `float32` `[C]` | 每相机一个 OpenCV fisheye `k4` |
| `camera_model` | `uint8` `[C]` | `0` Brown，`1` OpenCV fisheye，`2` equirectangular |

旧轨迹文件若缺少这两个 blob，加载后按 Brown 且 `k4=0` 填齐。三种模型写出后再读回时，模型和 `k4` 保持原值。

`images_all.json` 的 `cameras[]` 写出 `camera_model`、`k1..k4`、`allow_refinement` 和用户标定来源。鱼眼 create 若提供了视场、成像圆或 `theta_max`，这些字段也会写入。`project_loader` 读回同一组字段；缺省模型仍是 Brown，缺省 `k4` 为 `0`。完整字段目标见 [fisheye.md](fisheye.md)。

`track_flags`：

| 位 | 常量 | 含义 |
|----|------|------|
| `0x01` | `kAlive` | 轨迹存活。读入时必须识别这一位 |
| `0x02` | `kNeedsRetriangulation` | SfM 过程中的瞬时标志 |
| `0x04` | `kHasTriangulated` | 已有有效三维坐标 |
| `0x08` | `kSkipFromBA` | 本轮 BA 子集排除 |

观测删除若因重投影外点，可带 `kRestorable`。几何原因删除的观测不会自动恢复。读取方忽略未知标志位。

## Viewer 读取 COLMAP

Viewer 按官方 COLMAP 模型 ID 读文本和二进制：`OPENCV_FISHEYE=5`，`EQUIRECTANGULAR=17`。全景相机参数个数是 `2`（`w h`）。文本缓存转换与二进制加载使用同一套 ID。未知模型 ID 直接报错，避免把后续相机记录读偏。本路径只保证读取，不改全景或鱼眼的渲染策略。原生稀疏模型与下游切片模型分开：鱼眼原生导出仍是 `OPENCV_FISHEYE`，给 3DGS/MVS 的切针孔结果是标准 `PINHOLE`。T13 验收时，全鱼眼文本和二进制都写出模型 ID 5，切片模型 ID 为 1。

## BA 快照

增量 SfM 可以把一次 BA 问题写成求解器无关的 `problem.isat_ba`。格式说明见 [ba-snapshot.md](ba-snapshot.md)。
