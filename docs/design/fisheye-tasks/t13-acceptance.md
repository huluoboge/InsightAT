# T13 本轮验收与文档回写

状态：已完成。

对应架构：[fisheye.md](../fisheye.md) 第 10 节。

## 目标

用同一套验收清单确认“用户初值鱼眼”是否真正落地，并把现行文档改到与代码一致。自标定不在本轮验收范围。

## 前置

T01–T07、T09–T12 全部完成。T08 后移，不作为前置。若某项明确延期，必须在验收记录里单列，不能假装通过。

## 不做

- 不在本任务补做前面未完成的算法
- 不验收自标定
- 不把原始双鱼眼纳入本轮验收

## 验收清单

对照 `fisheye.md` 第 10 节：

1. 能创建 `opencv_fisheye` 项目，并提供 `fx, fy, cx, cy, k1..k4` 初值
2. 缺初值的鱼眼项目明确失败，不走错误像素 F，也不调用自标定填内参
3. BA 可以固定用户初值，也可以在用户允许时从初值细化
4. Brown-only 默认路径、F/H 几何和导出回归通过
5. 鱼眼 BA、PnP、三角化、外点剔除都在原图像素域，域失效回滚
6. 默认 COLMAP 文本和二进制都写出正确鱼眼模型；Bundler 不再假装鱼眼是 Brown
7. 超广角/鱼眼给 3DGS/MVS 的默认出口是切针孔
8. Brown+鱼眼混合有按边测试
9. 文档中的“现行能力”和“计划”不互相冒充

## 步骤

1. 跑 C++ 单测和 JS 检查：

```bash
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
npm --prefix sfm-gui run check
npm --prefix sfm-viewer run check
```

2. 准备四套小数据：Brown-only、全鱼眼有用户初值且固定 BA、全鱼眼有用户初值且允许细化、全鱼眼缺初值。有条件再加一套 Brown+鱼眼。
3. 分别跑默认 `isat_sfm`，保存日志、geo 后端、内参是否被改写、COLMAP 模型 ID。
4. 记录用户初值与 BA 细化后的焦距/畸变变化、射线角误差、分半径带像素极线误差、最终像素重投影误差。
5. 回写文档：
   - `docs/design/fisheye.md` 第 12 节基线
   - `docs/design/sfm.md` / `pipeline.md` / `data.md` / `roadmap.md`
   - 新开一篇 `docs/journal/` 日记
6. 未通过的条目回到对应 Txx，不在本任务里临时打补丁而不改计划。

建议保留验收记录，至少包括：

| 数据 | 命令 | geo 后端 | 内参 | COLMAP 模型 | 结果 |
|------|------|----------|------|-------------|------|
| Brown-only | `isat_sfm ...` | CUDA 或既有回退 | Brown 现流程 | OPENCV / FULL_OPENCV | 回归通过 |
| 全鱼眼有初值、固定 BA | `isat_sfm --camera-model opencv_fisheye --from-k ... --fix-intrinsics` | CPU 模型几何 | 保持用户初值 | OPENCV_FISHEYE | 重建成功 |
| 全鱼眼有初值、允许细化 | 同上，加 `--allow-refinement` | CPU 模型几何 | 从初值细化 | OPENCV_FISHEYE | 重建成功 |
| 全鱼眼缺初值 | `--camera-model opencv_fisheye` 且不提供 K | 不进入正式几何 | 无 | 不导出正式模型 | 明确失败 |
| Brown+鱼眼 | 混合项目，鱼眼端有用户初值 | 按边 | 鱼眼端用用户初值 | 各相机真实模型 | 按边测试通过 |

## 本轮记录

工作目录：`/tmp/isat-t13/`。CTest 27/27 通过。`sfm-gui` 与 `sfm-viewer` 的 `npm run check` 通过。

| 数据 | 命令 | geo 后端 | 内参 | COLMAP 模型 | 结果 |
|------|------|----------|------|-------------|------|
| Brown-only | 默认 `isat_sfm`，8 张 | `[cuda_geo]`，`focal_from_geo` 把 fx 从 1244.3/1243.85 更新到 1195.62/1387.44 | BA 后 1019.37（`k1=0.045`）/ 1387.44 | 二进制 `OPENCV`，模型 ID 4 | 注册 8/8，Bundler 写出。原图像素重投影中位数 0.43 px，最大 3.98 px |
| 全鱼眼有初值、固定 BA | `--camera-model opencv_fisheye --from-k /tmp/isat-t10-K.json --fix-intrinsics --undistort` | `poselib`，`camera-model opencv_fisheye`，66 对均为 `calibrated_fisheye_e`，`F_inliers=0` | 保持 `fx=256.21`，`k1..k4=0` | 文本 `OPENCV_FISHEYE`，二进制模型 ID 5 | 注册 12/12。Bundler 跳过。原图像素重投影中位数 0.94 px，最大 3.99 px |
| 全鱼眼有初值、允许细化 | `--from-k /tmp/isat-t10-K-refine.json --allow-refinement` | 同上，`pairs_with_E=66`，`F=0`，`H=0` | 初值 `fx=230`，细化后 `fx=219.21`，`k1=-0.053` | 二进制模型 ID 5 | 注册 12/12。原图像素重投影中位数 0.59 px，最大 4.00 px |
| 全鱼眼缺初值 | create 不提供 K；以及 `--existing-task` 且 `fx=fy=0` | 不进入正式几何 | 无 | 不导出 | create 失败：`opencv_fisheye create requires --from-k or explicit --fx`。续跑失败：`fisheye camera 0 is missing usable user initials` |
| Brown+鱼眼 | 混合项目，鱼眼组 `set-camera --from-k` 后重建 AT 快照 | `isat_geo --backend gpu --camera-model auto` | 鱼眼保持 256.21 | 已注册相机为 `OPENCV` | 默认几何：`brown_f` 28 对，`calibrated_fisheye_e` 66 对，鱼眼边 `F_inliers=0`。强制跨模型匹配后 40 对写成 `calibrated_mixed_e`，这些边 `F_inliers=0`。本次庭院 Brown 与 VFR 鱼眼不是同一场景，默认重建注册 8 张 Brown 图 |

第 10 节逐条：

1. 通过。create 写入 `opencv_fisheye` 与 `fx, fy, cx, cy, k1..k4`。
2. 通过。缺初值在 create 和 `--existing-task` 都失败；全鱼眼几何没有像素 F。
3. 通过。固定 BA 保持 256.21；允许细化后焦距和 `k1` 改变。
4. 通过。Brown 仍走 CUDA geo、F/H 和 `OPENCV` 导出。
5. 通过。鱼眼 BA/PnP/三角化/外点剔除的原图像素与超半球测试在 CTest 中通过；本轮重建原图像素重投影最大约 4 px。域失效回滚由既有 BA 快照与鱼眼单测覆盖。
6. 通过。文本和二进制都是 `OPENCV_FISHEYE`；含鱼眼时跳过 Bundler。
7. 通过。全鱼眼 `--undistort` 写出 72 台 `PINHOLE` 切片；原生稀疏模型仍是 ID 5。
8. 通过。混合默认按边分流，强制跨模型边走 `calibrated_mixed_e`，单测 `CalibratedFisheyeGeometryTests` 7 项、`ViewGraphGeometryTests` 9 项通过。
9. 通过。现行能力写在 `sfm.md` / `pipeline.md` / `data.md`；`fisheye.md` 继续标明自标定和 CUDA 鱼眼 geo 未完成。

建议指标：

| 数据 | 射线角误差 | 分半径带像素极线误差（geo 内点，换算到像素） | 原图像素重投影 |
|------|------------|-----------------------------------------------|----------------|
| Brown-only | 中位数 0.021°，最大 0.221° | 中位数 0.30 px；半径 0–80 / 80–160 / 160–240 / 240+ 的中位数为 0.88 / 0.35 / 0.21 / 0.31 px | 中位数 0.43 px，最大 3.98 px |
| 全鱼眼固定 BA | 中位数 0.201°，最大 0.885° | 中位数 1.14 px；各半径带中位数 0.75 / 1.22 / 1.02 / 1.44 px | 中位数 0.94 px，最大 3.99 px |
| 全鱼眼允许细化 | 中位数 0.162°，最大 1.406° | 中位数 0.71 px；各半径带中位数 0.48 / 0.59 / 0.63 / 1.08 px | 中位数 0.59 px，最大 4.00 px |

切片像素残差：T12/T13 文档要求切片观测重投影能在像素域核对，最终验收用原图像素或局部 Jacobian 换算。本轮 72 张切片、9408 条切片观测，切片像素重投影中位数 1.13 px，最大 8.18 px。把同一观测映回原图后，中位数 0.88 px，最大 3.98 px，没有超过 4 px。最大切片残差 8.18 px 对应原图 3.45 px，来自虚拟针孔相对原图的局部尺度放大。该数字留在切片像素域，不把它写成原图像素验收失败，也不改 T12 映射。

## 验收

- 第 10 节各条全部有证据，或明确列为未完成
- Brown 回归没有被鱼眼改动破坏
- 文档读者能区分已实现能力、本轮计划和后移的自标定
- 通过后可以启动 T08，重新决定自标定怎么做

本轮第 10 节 9 条均有证据。自标定、CUDA 鱼眼 geo / CUDA 鱼眼 BA、原始双鱼眼仍后移或另案。T08 仍不在本轮执行。

## 完成后回写

本任务本身就是文档回写任务。完成后把 `fisheye-tasks/README.md` 中对应项标为已完成。`fisheye.md` 继续标明自标定后移，直到 T08 真正做完。
