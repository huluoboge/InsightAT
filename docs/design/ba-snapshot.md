# BA Snapshot 格式与使用说明（schema v2）

BA snapshot 把 InsightAT 增量 SfM 中**每一次 BA 求解**完整记录成一个与求解器无关的文件
`problem.isat_ba`，并附带 Ceres 的参考解。它的用途是：在其他软件（cuda-ba、GTSAM、g2o、
自研求解器、Python 原型……）里**原样复现同一个 BA 问题**，并与 Ceres 结果对比。

schema v2 采用**按类型分表的因子图**描述：

- **变量表**：内参、位姿、三维点；每个变量自带固定标志 / 逐参数固定掩码 / 上下界。
- **因子表**：每类约束一张列式表（重投影、焦距先验、相机中心距离先验、Tikhonov），
  写明连接的变量、测量值、噪声与鲁棒核。
- 目标函数完全由文件内容决定，**不需要了解 InsightAT 或 Ceres 的任何隐式规则**。

参考实现：`scripts/isat_ba_snapshot.py`（只依赖 numpy，可读取文件并按本文公式重算目标函数）。

---

## 1. 生成快照

快照默认关闭。`isat_sfm`、`isat_incremental_sfm`、`isat_seed_eval` 都支持：

| 参数 | 含义 |
|---|---|
| `--ba-snapshot` | 开启，输出到 `<工作目录或输出目录>/ba_snapshot/` |
| `--ba-snapshot-dir <dir>` | 指定输出根目录（隐含开启） |
| `--ba-snapshot-max-cases N` | 最多写 N 个（0 = 不限） |
| `--ba-snapshot-capture-failures 1` | 求解失败的问题也保存（无参考解） |

目录结构（每次运行一个新的 run 目录，不会覆盖旧数据；编号在整次运行内单调递增）：

```text
ba_snapshot/
  run_20261128_224039_781409/        # run_<本地时间>_<pid>
    ba_000001/problem.isat_ba        # 两视图 BA
    ba_000002/problem.isat_ba        # 全局 BA（含外点剔除的每一轮）
    ...
```

每个 `problem.isat_ba` 对应一次求解，种类由描述符中的 `problem_kind` / `pipeline_stage` 区分：

| problem_kind | pipeline_stage | 说明 |
|---|---|---|
| `two_view` | `initial_pair_candidate` | 初始像对候选的两视图 BA（被拒绝的候选也会记录） |
| `global` | `incremental_global_ba` | 全局 BA，外点剔除的每次求解各记一个 |
| `local` | `local_ba_window` / `local_ba_colmap` / `local_ba_batch_neighbor` | 局部 BA（注册影像 > 100 后启用），窗口外的位姿/点为固定变量 |
| `fixed_pose_points` | `fixed_pose_skipped_tracks` | 位姿与内参全部固定、只优化三维点（网格抽样跳过的航迹，注册影像 > 50 后出现） |

---

## 2. 文件容器（IDC）

`problem.isat_ba` 是项目通用的 IDC 容器，所有数值均为**小端**：

| 偏移 | 类型 | 内容 |
|---|---|---|
| 0 | `uint32` | 魔数 `0x54415349`（ASCII `"ISAT"`） |
| 4 | `uint32` | 容器版本，= 1 |
| 8 | `uint64` | JSON 描述符字节数 `J` |
| 16 | `J` 字节 | UTF-8 JSON 描述符 |
| 16+J | 0–7 字节 | 填充，使 payload 起点 8 字节对齐 |
| payload | 二进制 | 各 blob 依次拼接 |

描述符的 `blobs` 数组列出每个 blob：`name`、`dtype`（`float64` / `int32` / `uint32` / `uint8`）、
`shape`、`offset`（**相对 payload 起点**）、`size`（字节）。数组按行主序（C order）存储。
blob 之间**不保证**对齐，读取时请按偏移拷贝（numpy 的 `np.frombuffer(..., offset=...)` 可直接用）。

最小 Python 读取：

```python
import json, struct, numpy as np
data = open("problem.isat_ba", "rb").read()
magic, ver, J = struct.unpack_from("<IIQ", data, 0)
desc = json.loads(data[16:16 + J])
payload = 16 + J + (8 - (16 + J) % 8) % 8
blob = {b["name"]: np.frombuffer(data, np.dtype(b["dtype"]).newbyteorder("<"),
                                 int(np.prod(b["shape"])), payload + b["offset"]).reshape(b["shape"])
        for b in desc["blobs"]}
```

---

## 3. 描述符 JSON

```jsonc
{
  "format": "isat_ba_problem", "schema_version": 2,
  "task_type": "bundle_adjustment_problem", "container": "isat_idc",

  // 检索用元数据
  "snapshot_id": "ba_000111", "run_id": "run_20261128_224039_781409",
  "problem_kind": "fixed_pose_points", "pipeline_stage": "fixed_pose_skipped_tracks",
  "sfm_iteration": 48, "registered_images": 51, "ba_call": 111, "outlier_round": -1,
  "reference_is_ceres": true,
  "tags": { "backend": "ceres", "only_points_variable": "true", "run_id": "..." },

  // 变量与因子定义（数组本身在 blob 中）
  "variables": {
    "intrinsics": { "count": 1, "parameters": ["fx","aspect","cx","cy","k1","k2","k3","p1","p2","k4"], "model": "per_camera", ... },
    "poses":      { "count": 51, "convention": "x_cam = R * (X_world - C)", "gauge_anchor_added": false },
    "points":     { "count": 81234 }
  },
  "factors": {
    "reprojection":          { "count": 325840, "residual_dim": 2, "loss": {"type": "huber", "delta": 4.0}, ... },
    "focal_prior":           { "count": 0, "residual_dim": 1, "loss": {"type": "none"}, ... },
    "center_distance_prior": { "count": 0, ... },
    "tikhonov_pose":         { "count": 0, "lambda": 0.0, ... },
    "tikhonov_intrinsics":   { "count": 0, "lambda": 0.0, ... }
  },
  "objective": "0.5 * sum(loss(||r||^2))",

  // 参考解（仅当 reference_present = true）
  "reference_present": true,
  "reference": { "rmse_px": 0.733918, "num_residuals": 651680, "rmse_definition": "..." },

  "blobs": [ ... ]
}
```

`tags` 中常见键：`backend`、`run_id`、`image_a`/`image_b`（两视图）、`strategy`（局部 BA）、
`solve_call_in_outlier_pass`、`force_rebuild`、`only_points_variable`、`solve=failed`（失败问题）。

---

## 4. 变量

下表 C = 内参组数，N = 位姿数，P = 三维点数。

| blob | dtype | shape | 含义 |
|---|---|---|---|
| `variables/intrinsics/values` | float64 | (C, 10) | `[fx, aspect, cx, cy, k1, k2, k3, p1, p2, k4]`，`aspect = fy / fx` |
| `variables/intrinsics/image_size` | int32 | (C, 2) | 宽、高（不参与优化） |
| `variables/intrinsics/camera_model` | uint8 | (C,) | `0` Brown，`1` OpenCV fisheye，`2` equirectangular |
| `variables/intrinsics/theta_max` | float64 | (C,) | 鱼眼有效域上限；`0` 表示缺省前半球 |
| `variables/intrinsics/fixed_mask` | uint32 | (C,) | 第 i 位为 1 表示第 i 个参数固定；`0x3FF` = 整组固定 |
| `variables/intrinsics/lower` | float64 | (C, 10) | 下界，`-inf` 表示无界 |
| `variables/intrinsics/upper` | float64 | (C, 10) | 上界，`+inf` 表示无界 |
| `variables/poses/rotation` | float64 | (N, 3, 3) | 世界到相机的旋转 R |
| `variables/poses/center` | float64 | (N, 3) | 相机中心 C（世界坐标） |
| `variables/poses/camera` | int32 | (N,) | 该位姿使用的内参组 |
| `variables/poses/fixed` | uint8 | (N,) | 1 = 常量 |
| `variables/points/xyz` | float64 | (P, 3) | 三维点 |
| `variables/points/fixed` | uint8 | (P,) | 1 = 常量 |

固定掩码位：`0 fx, 1 aspect, 2 cx, 3 cy, 4 k1, 5 k2, 6 k3, 7 p1, 8 p2, 9 k4`。

旧 schema v2 快照若内参仍是 9 列，读取时补 `k4 = 0`、固定 `k4`，缺 `camera_model` 时按 Brown，缺 `theta_max` 时按 `0`。

要点：

- **固定就是常量**，不是零权重变量；求解器应把它们从参数中移除（或设为常量块）。
- **规范（gauge）已显式化**：文件里固定的位姿就是全部规范约束。若原始问题没有固定任何位姿，
  InsightAT 会把位姿 0 固定，并在描述符中标记 `gauge_anchor_added = true`。
  求解器不应再自行添加锚点；如果需要额外的尺度/相似变换约束，由因子表提供。
- **上下界**只对未固定的参数有意义；整组固定的内参上下界为 ±inf。
- 没有被任何因子引用的位姿/点/内参可能存在于数组中，对目标函数无影响，可忽略。

### 相机模型与投影

位姿约定 `x_cam = R · (X − C)`，像素坐标与 `cx, cy` 同一坐标系（左上角为原点）。回放必须按 `camera_model` 选择投影，不能把鱼眼问题当成 Brown。

Brown：

```text
[xc, yc, zc] = R · (X − C)
x = xc / zc,  y = yc / zc,  r² = x² + y²
radial = 1 + k1·r² + k2·r⁴ + k3·r⁶
dx = x·radial + 2·p2·x·y + p1·(r² + 2x²)
dy = y·radial + 2·p1·x·y + p2·(r² + 2y²)
u  = fx · dx + cx
v  = aspect · fx · dy + cy
```

注意切向畸变采用 Bentley 约定（`p1`/`p2` 与 OpenCV 的位置互换）：
对应 OpenCV 时 `p1_opencv = p2`、`p2_opencv = p1`。

OpenCV fisheye：

```text
ρ = hypot(xc, yc)
θ = atan2(ρ, zc)
θd = θ · (1 + k1·θ² + k2·θ⁴ + k3·θ⁶ + k4·θ⁸)
u  = fx · (θd/ρ) · xc + cx
v  = aspect · fx · (θd/ρ) · yc + cy
```

有效域由同一相机的 `theta_max` 决定；`0` 仍表示缺省前半球。

---

## 5. 因子

M = 重投影因子数。所有索引都是 0 起始，指向第 4 节的变量数组。

### 5.1 重投影 `reprojection`（鲁棒核：Huber）

| blob | dtype | shape | 含义 |
|---|---|---|---|
| `factors/reprojection/variables` | int32 | (M, 3) | `[内参组, 位姿, 点]`，内参组恒等于 `poses/camera[位姿]` |
| `factors/reprojection/measurement` | float64 | (M, 2) | 观测像素 `u, v` |
| `factors/reprojection/sigma_px` | float64 | (M,) | **目标函数实际使用的**像素噪声 |
| `factors/reprojection/source_sigma_px` | float64 | (M,) | 流水线估计的特征噪声，仅供参考，不参与目标函数 |
| `factors/reprojection/observation_id` | int32 | (M,) | InsightAT TrackStore 观测 ID（追溯用） |

```text
r = (project(intrinsics, pose, point) − [u, v]) / sigma_px            # 2 维
cost = 0.5 · ρ(‖r‖²),   ρ(s) = s                  (s ≤ δ²)
                         ρ(s) = 2δ·√s − δ²        (s > δ²)
δ = factors.reprojection.loss.delta（单位与白化后的 r 相同）
```

Huber 作用在**二维残差的平方范数**上（与 Ceres `HuberLoss` 一致），不是 u、v 分别作用。
当前 Ceres 流水线不按观测噪声加权，因此现有数据中 `sigma_px` 全为 1；以后若开启加权，
该列会写入实际值，读取方无需改动。

### 5.2 焦距先验 `focal_prior`（无鲁棒核）

| blob | dtype | shape | 含义 |
|---|---|---|---|
| `factors/focal_prior/variables` | int32 | (K, 1) | 内参组 |
| `factors/focal_prior/values` | float64 | (K, 2) | `[target_fx, weight]` |

```text
r = sqrt(weight) · (fx − target_fx)          # 像素单位，不除以 target_fx
```

以 Ceres 实现为准：残差**没有**按 `target_fx` 归一化，`weight` 的含义是 fx 的先验标准差
`σ_fx = 1 / sqrt(weight)`（像素）。取值随调用方不同：`isat_incremental_sfm` 为 1（σ_fx = 1 px），
选项默认值（`isat_sfm` 等）为 100（σ_fx = 0.1 px）；以每个快照中存储的 `weight` 为准。
`target_fx` 是本次 BA 输入时的 fx（每次 BA 重新取当前值，而不是相机的原始标称焦距）。
只有 fx 未固定的内参组才有该因子。

### 5.3 相机中心距离先验 `center_distance_prior`（无鲁棒核）

| blob | dtype | shape | 含义 |
|---|---|---|---|
| `factors/center_distance_prior/variables` | int32 | (K, 2) | `[位姿 a, 位姿 b]` |
| `factors/center_distance_prior/values` | float64 | (K, 2) | `[distance, weight]` |

```text
r = sqrt(weight) · (‖C_a − C_b‖ − distance) / distance     # 无量纲
```

### 5.4 Tikhonov 正则 `tikhonov_pose` / `tikhonov_intrinsics`（无鲁棒核）

| blob | dtype | shape | 含义 |
|---|---|---|---|
| `factors/tikhonov_pose/variables` | int32 | (K, 1) | 位姿 |
| `factors/tikhonov_intrinsics/variables` | int32 | (K, 1) | 内参组 |

`lambda` 在描述符 `factors.tikhonov_pose.lambda`（两表相同）。中心 `x_initial` 就是文件中变量的取值。

```text
r = sqrt(lambda) · (x − x_initial)
位姿参数化  x = [qx, qy, qz, qw, Cx, Cy, Cz]        # 7 维
内参参数化  x = [fx, aspect, cx, cy, k1, k2, k3, p1, p2, k4]   # 10 维
```

位姿四元数 `q_initial` 由 R 按 Eigen `Quaterniond(R)` 的方式得到，当前四元数取与
`q_initial` 同半球的符号（`q · q_initial ≥ 0`）。

Tikhonov 在正常流程中**不开启**（λ 默认 0，CLI 未暴露）。它只出现在全局 BA 的失败恢复链末端：
联合 BA 失败 → 两次按交会角剔除观测后重试仍失败 → 交替 BA 也失败 → 依次用 λ = 1e-4、1e-2 重试。
因此实际快照中这两张表几乎总为空（209town 110 张影像的 290 个快照中为 0 个）；
只有恢复成功（或开启 `--ba-snapshot-capture-failures`）时才会出现带 Tikhonov 的快照。

---

## 6. 目标函数与参考解

```text
F(x) = Σ_reprojection 0.5·ρ(‖r‖²) + Σ_其他因子 0.5·‖r‖²
```

受约束于：固定变量不变；未固定的内参参数满足 `lower ≤ x ≤ upper`。

参考解 blob（`reference_present = true` 时存在，结构与变量相同）：

| blob | dtype | shape |
|---|---|---|
| `reference/success` | uint8 | (1,) |
| `reference/intrinsics/values` | float64 | (C, 10) |
| `reference/poses/rotation` | float64 | (N, 3, 3) |
| `reference/poses/center` | float64 | (N, 3) |
| `reference/points/xyz` | float64 | (P, 3) |

描述符中的参考指标：

```text
num_residuals = 所有因子的残差维数之和（重投影每个 2 维，先验按各自维数）
rmse_px       = sqrt(2 · F(x_ref) / num_residuals)
```

`rmse_px` 是**整个目标函数**（含 Huber 与各项先验）的 RMS，不是纯几何重投影误差。
对比其他求解器时，请按同一定义在其解上计算 `F`，`scripts/isat_ba_snapshot.py` 中的
`objective()` 即为参考实现。参考解是在 Ceres 迭代上限、收敛阈值下得到的局部最优，
不同求解器的结果在收敛容差内一致即可，不要求逐位相同。

---

## 7. 在其他软件中使用

接入步骤：

1. 按第 2 节解析容器，按第 4、5 节读取变量和因子表。
2. 建立参数块：每组内参 10 维、每个位姿（旋转 + 中心）、每个点 3 维。按该相机的模型投影。
   旋转可用任何流形参数化（四元数、李代数）；只有 Tikhonov 位姿因子规定了四元数形式。
3. 应用约束：`fixed` → 常量块；`fixed_mask` → 子集固定（如 Ceres `SubsetManifold`）；
   `lower/upper` 中的有限值 → 盒约束。
4. 按第 5 节添加因子；重投影因子挂 Huber(δ)，其余因子不挂鲁棒核。
5. 求解后按第 6 节计算 `F` 和 `rmse_px`，与 `reference` 对比；
   同时可比较位姿/点相对参考解的偏差（注意固定位姿已定义规范，可直接逐元素比较）。

结构信息（便于 Schur 消元 / GPU 求解）：

- 重投影因子只连接 `内参–位姿–点`，点只出现在重投影因子中，可整体边缘化。
- 一组内参可能被很多位姿共享（同一台相机），`poses/camera` 给出映射。
- `fixed_pose_points` 问题中位姿与内参全部固定，每个点独立，问题完全可分。
- `local` 问题中窗口外的位姿、旧点被标为固定，求解器应排除它们而不是给零步长。

与常见格式的关系：BAL（Bundle Adjustment in the Large）每个相机自带 `f, k1, k2`，
没有共享内参、主点、k3/p1/p2、固定掩码、先验和鲁棒核信息，因此只能作为降级导出；
本格式是完整描述。

---

## 8. 工具

```bash
# Python：查看快照并按文件内容重算参考解的目标函数（验证读取方实现是否正确）
python3 scripts/isat_ba_snapshot.py <ba_snapshot 根目录 | case 目录 | problem.isat_ba> [--limit N]

# 自动回放：CUDA Toolkit 12.4+ 且 GPU 可用时使用 cuda-ba FP32 + Graph，失败回退 Ceres
isat_ba_replay --snapshot <case 目录> [--max-iterations 500]
isat_ba_replay --snapshot-root <ba_snapshot 根目录>
isat_ba_replay --snapshot <case 目录> --refresh-reference   # 用当前 backend 结果重写参考解
```

`isat_ba_replay` 默认不改写快照。`--refresh-reference` 会覆盖所选快照中的参考结果；
只在明确需要更新基线时使用。

C++ 接口（`src/algorithm/modules/sfm/ba_snapshot.h`）：

- `read_ba_factor_graph()`：读取任意版本为显式因子图 `BAFactorGraph`（推荐给新求解器使用）。
- `read_ba_snapshot()`：读取为 `BAProblem` / `BAInput`，可直接交给 `global_bundle_analytic`。
- `build_ba_factor_graph()` / `ba_factor_graph_to_problem()`：两种表示互转；
  后者对 Ceres 无法表达的图（任意边界、无规范、不完整的先验覆盖）会返回错误原因。

---

## 9. 版本兼容

- `schema_version = 2`：本文描述的因子图格式，当前写出的版本。
- `schema_version = 1`：早期 IDC 格式（`problem/*` blob，按 `BAProblem` 字段原样保存，
  边界、规范、先验覆盖范围需按 Ceres 规则推导）。仍可通过上述 C++ 接口读取，
  `read_ba_factor_graph()` 会把它转换为显式因子图。
- 更早的 `manifest.json + problem.bin` 目录格式同样只读兼容。

新增约束类型（如 GPS 位置先验、控制点）时会新增因子表并在描述符 `factors` 中声明；
读取方遇到不认识的因子表应拒绝求解，而不是静默忽略。
