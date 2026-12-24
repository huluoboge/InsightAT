# 鱼眼完整支持：任务拆分

本文把 [`../fisheye.md`](../fisheye.md) 拆成可单独执行、单独验收的任务。架构裁定仍以 `fisheye.md` 为准；这里只规定执行顺序、范围和完成标准。

状态：T01、T02、T03、T04、T05、T06、T07、T09、T10、T11、T12、T13 已完成。T08 自标定后移。每完成一项，把该任务文首状态改成“已完成”，并回写 `fisheye.md` 第 12 节基线，以及 `sfm.md` / `pipeline.md` / `data.md` 的现行能力。

本轮策略：**鱼眼只接受用户初值。** BA 可以选择固定或细化这些初值。自标定整段后移到 T08，等基础能力验收后再决定和实验。

## 怎么执行一项任务

1. 先读对应 `tXX-*.md` 的“前置”“不做”“复现缺口”。
2. 按“步骤”改代码和测试，不要把后项的默认管线切换提前做完。
3. 用该任务列出的命令验收。Brown-only 默认路径必须回归通过。
4. 回写该任务列出的文档，再把任务状态改成已完成。
5. 一项任务一次做完。不要在同一改动里顺手做下一项。

公共构建与回归：

```bash
./build.sh
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```

二进制一般在 `build/` 下。先迭代聚焦测试，再跑完整 CTest。JavaScript 改动执行对应包的 `npm run check`。

## 执行规则

1. 残差保持原图像素域。bearing 只作中间量。
2. 鱼眼项目必须有用户初值 `fx, fy, cx, cy, k1..k4`。缺初值直接失败。
3. 未完成 T09 之前，不宣称默认流水线已经支持鱼眼。
4. T11 已按边打开 Brown+鱼眼混合；全景与中心相机仍不能默认同工程。
5. CUDA 鱼眼 geo / CUDA 鱼眼 BA 不在本轮任务内。鱼眼项目必须走 CPU/Ceres。
6. 针孔继续用 Brown 零畸变表示。
7. 本轮不实现、不接入自标定。T08 不阻塞 T09–T13。

## 依赖

```text
T01 用户初值契约 ──┐
T02 超半球内核 ────┼─ T03 成像圆 ── T09 用户初值几何 ── T10 默认管线
                   ├─ T04 BA 固定/细化与快照 ────────────┘
                   └─ T05 三角化/PnP 深度 ──────────────┘
T06 原生导出 ────────────────────────────────────────── T12 切针孔
T07 数据往返 ── T01
T09 + T10 ──────────────────────────────────────────── T11 混合相机
T01..T07 + T09..T12 ────────────────────────────────── T13 本轮验收
T13 之后 ───────────────────────────────────────────── T08 自标定实验
```

建议开工顺序：T02 → T01 → T03 → T06 → T07 → T04 → T05 → T09 → T10 → T11 → T12 → T13。T08 放在 T13 之后。

T01、T02、T06、T07 可以并行。T03 依赖 T02。T09 依赖 T01+T02。T10 依赖 T04+T05+T09，并且最好等 T06/T07 完成后再宣称导出可用。T11 依赖 T09+T10。T12 依赖 T06，且最好在 T05 之后。T13 验收本轮基础能力。T08 不进入本轮验收。

## 与架构阶段的对应

| 架构阶段 | 任务 |
|----------|------|
| A 模型与用户初值契约 | T01、T02、T03 |
| B BA 与可逆畸变 | T04 |
| C 算法适配清单 | T01、T05、T06、T07，以及 T10 的默认入口 |
| D 用户初值几何与管线重接 | T09、T10 |
| E 混合相机 | T11 |
| F 下游切针孔 | T12 |
| 本轮验收 | T13 |
| G 自标定实验 | T08，后移 |

## 任务清单

| ID | 计划 | 对应架构 | 完成标志 |
|----|------|----------|----------|
| T01 | [t01-cli-contract.md](t01-cli-contract.md) | 清单 1、决策 5 | 已完成：`isat_sfm --camera-model opencv_fisheye` 能建项，且必须写入用户初值 |
| T02 | [t02-projection-domain.md](t02-projection-domain.md) | 决策 1.2、决策 3 | 已完成：可逆 `θ_max` 可超过 90°，非单调模型被拒绝 |
| T03 | [t03-image-circle-mask.md](t03-image-circle-mask.md) | 清单 2、决策 3.1 | 已完成：圆形鱼眼圆外点不进入特征和匹配 |
| T04 | [t04-ba-observability-snapshot.md](t04-ba-observability-snapshot.md) | 决策 2、决策 5.2 | 已完成：鱼眼 BA 可固定或细化用户初值，快照保存模型/`k4`/有效域 |
| T05 | [t05-triangulation-pnp-depth.md](t05-triangulation-pnp-depth.md) | 清单 8–10 | 已完成：`θ > 90°` 时按射线深度检查，不再只用全体 `z > 0` |
| T06 | [t06-native-export.md](t06-native-export.md) | 清单 12 | 已完成：默认 COLMAP 二进制写出 `OPENCV_FISHEYE`；Bundler 不再假装鱼眼是 Brown |
| T07 | [t07-data-roundtrip.md](t07-data-roundtrip.md) | 清单 13 | 已完成：项目 JSON、轨迹 IDC、Viewer 对模型与 `k4` 往返一致 |
| T09 | [t09-calibrated-geometry.md](t09-calibrated-geometry.md) | 决策 4 清单 4–6、第 7 节 | 已完成：有用户初值的鱼眼边以模型几何为准，E 失败不回退像素 F |
| T10 | [t10-default-pipeline.md](t10-default-pipeline.md) | 决策 4 清单 3、11；阶段 D | 已完成：默认 `isat_sfm` 对有用户初值的全鱼眼项目走 CPU 模型几何，缺初值失败 |
| T11 | [t11-mixed-brown-fisheye.md](t11-mixed-brown-fisheye.md) | 决策 6.1 | 已完成：Brown+鱼眼按边分流；Brown/Brown 仍走 F/H |
| T12 | [t12-pinhole-tiles.md](t12-pinhole-tiles.md) | 决策 6.2 | 已完成：超广角/鱼眼默认下游出口是重叠切针孔 |
| T13 | [t13-acceptance.md](t13-acceptance.md) | 第 10 节 | 已完成：用户初值鱼眼端到端验收通过，文档已按现行能力回写 |
| T08 | [t08-self-calibration.md](t08-self-calibration.md) | 决策 5.4、阶段 G | 后移。基础能力验收后再决定和实验自标定 |

## 本轮明确不做

- 鱼眼自标定
- 原始双鱼眼刚体
- Kannala-Brandt 等多公式
- CUDA 鱼眼 geo / CUDA 鱼眼 BA
- 全景与鱼眼默认同工程混合
- 学习标定或直线检测作为默认必经步骤
