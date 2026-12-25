# 端到端流水线

`isat_sfm` 是驱动器。它按顺序启动同目录的 `isat_*` 子进程，记录阶段耗时，写出 `sfm_timing.json`。默认阶段：

```text
create, extract, match, tracks, seed_eval, incremental_sfm
```

可选阶段是 `undistort`。`-s/--steps` 可指定子集；`--existing-task` 复用已有 `images_all.json` 续跑。

![isat_sfm CLI 流水线](../assets/pipeline/isat_sfm_pipeline.svg)

## 各阶段

### create

把项目准备成一次可复现任务：

1. `isat_project create -p <work>/project.iat`
2. `add-group` / `add-images` 导入影像目录
3. `isat_camera_estimator -p project.iat -a` 按 EXIF 估计逐组内参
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

### match

候选对、特征匹配和几何验证在这一阶段完成。

- 图像数不超过 `--auto-exhaustive-max-images`（默认 60）时，直接穷举全分辨率匹配。
- 更大场景走 `isat_retrieval_match`：低分辨率 SIFT 穷举匹配 + F 验证，再给邻居不足的图像补边。默认流水线不调用 VLAD / GPS 检索。
- 默认匹配实现是 `--match-impl cascade-gpu`。
- 几何验证默认 `--geo-backend cuda`，调用 `isat_geo_cuda`；该二进制缺失时回退 `isat_geo --backend gpu-gl`，再回退 PoseLib。
- 几何默认写出 geopack：`geo/pairs.json`、`geo/*.isat_geopack`、`geo/geopack_index.isat_gpkx`。
- `--focal-from-geo auto`：内参先验不可靠时，用 `isat_focal_from_geo` 从视图图 F 矩阵估计 `fx` 并回写 `images_all.json`。

![match 阶段决策](../assets/pipeline/isat_sfm_match_detail.svg)

### tracks

`isat_tracks` 读取 `geo/pairs.json`、匹配文件和几何结果，用 union-find 构建 `tracks/tracks.isat_tracks`，默认 `--min-track-length 2`。

两阶段都使用几何内点：优先 `F_inliers`，否则 `E_inliers`。第一阶段合并内点对应，第二阶段为内点写入观测。轨迹 XYZ 由增量 SfM 三角化。格式见 [data.md](data.md)。

### seed_eval

`isat_seed_eval` 用短窗口评估四种初始对策略，写出 `seed_eval_all/best_seed.json`。增量 SfM 读取胜出策略的初始化门限；评估失败时回退默认值并告警。

### incremental_sfm

`isat_incremental_sfm` 完成增量重建，输出到 `<work>/incremental_sfm/`：

- `poses.json`
- `bundler/bundle.out`
- `colmap/sparse/0`
- `tracks.isat_tracks`

算法细节见 [sfm.md](sfm.md)。

### undistort

`--undistort` 调用 `isat_undistort`，基于轨迹和位姿输出去畸变图像与 PINHOLE COLMAP 稀疏模型，供 3DGS / MVS 使用。

## 工作目录

```text
<work>/
├── project.iat
├── images_all.json
├── camera_estimate_meta.json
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
│   └── colmap/sparse/0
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
| `isat_undistort` | 去畸变与 COLMAP 导出 |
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
