# 重建策略与已知内参输入

`isat_sfm` 提供两种重建策略。不提供相机文件时使用 `default`，针孔相机沿用 EXIF 或几何估计内参、原有几何验证和增量重建。提供 `--camera cameras.json` 时自动使用 `calibrated`。

```bash
isat_sfm -i /data/images -w /data/work
isat_sfm -i /data/images -w /data/work --camera cameras.json
isat_sfm -i /data/images -w /data/work --refine on
isat_sfm -i /data/images -w /data/work --camera cameras.json --refine off
isat_sfm -w /data/work --steps final_refinement --refine on
isat_sfm -i /data/images -w /data/work --camera cameras.json --dry-run
isat_sfm -w /data/work --existing-task --strategy calibrated
```

`isat_sfm --help` 显示常用参数，`isat_sfm --help-all` 显示全部参数。原有 `--from-k`、`--camera-model` 和逐项相机参数继续可用。

## 策略

| 项目 | `default` | `calibrated` |
|------|-----------|--------------|
| 内参 | 沿用原有估计或旧式鱼眼输入 | 读取相机文件或已有任务中的用户/导入标定，默认固定 |
| 几何验证 | 原有路由 | CUDA 可用时使用 `--bearing-cuda`；不可用时使用 CPU `--calibrated-mixed` |
| 建轨 | 原有建轨 | 分层并查集，只使用标定本质矩阵的内点 |
| 增量重建 | 原有选图和 PnP | 预建轨迹、逻辑轨迹，以及基于直接匹配的选图 |
| 最终后处理 | 默认关闭 | 默认开启重新注册和高精度优化 |

`--geometry-backend auto|bearing-cuda|cpu|legacy-cuda` 只用于 `calibrated`。自动选择时，CUDA 不可用会回退到 CPU，并在 `result.json` 中记录原因。显式指定不可用的后端会报错。`legacy-cuda` 是原有的已知内参 CUDA 路径，只支持 Brown 相机。

| 相机模型 | `default` | `calibrated` | 最终后处理 |
|----------|-----------|--------------|------------|
| `brown` | 支持 | 支持 | 支持 |
| `opencv_fisheye` | 支持 | 支持，包括超过 90° 的视线 | 支持 |
| `brown` 与 `opencv_fisheye` 混合 | 支持 | 支持 | 支持 |
| `equirectangular` | 支持 | 不支持，返回明确错误 | 不支持 |

能力表位于 `src/cli/pipeline_strategy.cpp`，CLI 和 `isat` 共用。鱼眼自动估计内参尚未实现；`--strategy auto` 或 `intrinsics_mode: auto` 会返回尚未支持。

## 相机文件

`isat camera-schema` 返回 JSON Schema 和各模型示例。

```json
{
  "schema_version": 1,
  "cameras": [
    {
      "images": "cam0",
      "camera_model": "opencv_fisheye",
      "width": 512,
      "height": 512,
      "fx": 190.98,
      "fy": 190.97,
      "cx": 254.93,
      "cy": 256.90,
      "distortion": {"k1": 0.0035, "k2": 0.0007, "k3": -0.0021, "k4": 0.0002},
      "theta_max": 1.91986,
      "intrinsics_mode": "fixed"
    },
    {
      "images": "front",
      "camera_model": "brown",
      "width": 752,
      "height": 480,
      "fx": 458.65,
      "fy": 457.30,
      "cx": 367.22,
      "cy": 248.38,
      "distortion": {"k1": -0.2834, "k2": 0.07396, "k3": 0.0, "p1": 0.00019, "p2": 0.000017},
      "intrinsics_mode": "fixed"
    }
  ]
}
```

- `images` 是相对输入目录的子目录，输入目录本身写作 `"."`。只有一个相机条目时可以省略，该相机用于全部影像。
- 焦距、主点和成像圆使用原始影像的像素坐标，原点为左上角。每张影像的分辨率必须与相机一致。
- 畸变统一使用 OpenCV 约定，所有系数必须显式给出。无畸变针孔使用 `brown`，系数全部为 0。Brown 使用 `k1, k2, k3, p1, p2`；鱼眼使用 `k1, k2, k3, k4`。内部项目数据使用 ContextCapture 的切向畸变顺序，写入和读取时自动转换。
- 鱼眼可选 `theta_max`（弧度）、`fov_deg` 和 `image_circle`（`cx`、`cy`、`radius`）。
- `intrinsics_mode` 为 `fixed`（默认）或 `refine`。
- 未知字段、重复字段、重复或遗漏的影像组、非有限数值和不可逆的鱼眼畸变都会被拒绝。

## 后处理

`--refine off` 不运行后处理；`--refine on` 先重新注册不稳定影像，再重新验证匹配、重建轨迹并进行全局优化；`--refine record` 只记录低置信度影像。`--final-reregistration off|record|on` 和 `--high-precision-refinement off|on` 可分别控制两个阶段。同一优先级下不能把 `--refine` 与这两个单独开关同时使用。

默认针孔流程开启后处理时，增量阶段仍使用原有选图和 PnP，并记录注册时的 PnP 内点。后处理先固定增量重建结束时的内参；最后一轮按原有内参优化规则继续优化自动估计的内参，并加入先验约束。用户提供且未允许细化的内参保持固定。

包含 Brown 相机的项目优先从三个及以上视图的轨迹中选择留出观测，每个轨迹最多留出一个。若直接比较的留出误差超限，会用相同的其余观测重新三角化，再对优化前后的结果做对称比较。被拒绝的候选保存为 `incremental_sfm/final_refinement/rejected_candidate_*.json`。候选未通过验收时回滚到上一阶段，流水线仍可成功结束，并记录警告。

`--steps final_refinement` 从 `incremental_sfm/final_refinement/checkpoint` 重新运行后处理。旧工作目录没有检查点时，会保存已有位姿和轨迹作为起点。缺少已验证匹配图时，从保存的匹配和几何结果重建匹配图。后处理要求预建轨迹，`--track-mode incremental` 不支持后处理。

## 配置优先级与续跑

优先级从高到低：显式命令行、`--params` 任务文件、工作目录中的 `pipeline_config.json`、GUI 的 `isat_pipeline_options.json`、策略默认值。GUI 默认界面不变；普通 GUI 任务继续使用默认流程。

新格式任务文件包含 `camera`、`cameras`、`strategy`、`refine`、`geometry_backend` 或 `schema_version` 之一：

```json
{
  "input": "/data/images",
  "work": "/data/work",
  "camera": "cameras.json",
  "strategy": "calibrated",
  "refine": "on",
  "undistort": false
}
```

新格式任务文件支持 `isat_sfm` 的其余参数，键名使用下划线，例如 `ba_threads`。可以用 `cameras` 内嵌相机数组代替 `camera`。相对路径按任务文件所在目录解析，未知字段会报错。旧格式任务文件保持原有解析方式。

使用新选项或新格式任务文件后，解析结果、相机哈希和影像清单哈希写入 `pipeline_config.json`。续跑可以只指定 `-w`。修改相机或输入影像需要从特征提取重新运行；修改策略或几何后端需要从匹配重新运行；修改轨迹选项需要从建轨重新运行。只修改后处理时，使用 `--steps final_refinement`。配置冲突或试图复用不兼容结果时，在清理文件之前报错。`--rebuild` 和 `--clean-from` 会清理结果清单和后处理产物。

## 结果清单

每次开始执行的流水线都会原子写入 `<work>/result.json`。状态为 `running`、`completed`、`partial` 或 `failed`；只运行了前面几个阶段时为 `partial`。文件包含策略、几何后端、注册影像数、未注册影像、稀疏点数、输入和最终相机、后处理状态、产物相对路径及警告。失败时还包含错误码和失败阶段。

相机使用 OpenCV 畸变约定。位姿为 `x_cam = R · (X_world − C)`，`R` 按行主序存储。单目重建的尺度标记为 `arbitrary`。`calibrated` 策略请求去畸变而缺少输入时，流水线失败；默认策略跳过该阶段并记录警告。

## 查询

```bash
isat camera-schema
isat validate-camera --input /data/images --camera cameras.json
isat inspect-dataset --input /data/images
isat inspect-work --work /data/work
isat inspect-result --work /data/work --images flagged --limit 100 --offset 0
```

实验数据见 [统一已知内参重建流程报告](../report/calibrated-sfm-pipeline/README.md)。
