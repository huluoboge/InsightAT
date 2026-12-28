# 2026-12-24 鱼眼 create 强制用户初值

## 目标

完成 T01：让 `isat_sfm` 能创建 `opencv_fisheye` 项目，并且必须写入用户初值 `fx, fy, cx, cy, k1..k4`。畸变可以为 0，但必须显式给出。本任务只打通输入契约，不切换默认几何。

## 当时的问题

`isat_sfm --camera-model` 只接受 `brown|equirectangular`。Brown create 走 `isat_camera_estimator`。`isat_project set-camera` 已经能写鱼眼和 `k4`，但默认驱动器没有对应分支，也没有强制完整初值。

## 决定

1. `isat_sfm --camera-model` 接受 `opencv_fisheye` 和别名 `fisheye`。
2. 鱼眼 create 按组调用 `isat_project set-camera --camera-model opencv_fisheye`，不走 estimator，也不调用 bootstrap。
3. 初值来自 `--from-k`，或组级 `--fx --fy --cx --cy --k1 --k2 --k3 --k4`。缺任一必填项直接失败。
4. `--from-k` 的鱼眼 JSON 也必须显式包含这 8 个键。`isat_project set-camera` 在不用 `--from-k` 时仍保留原来的可选默认，以便单独调试。
5. 未声明 `--allow-refinement` 时固定初值。`--fix-intrinsics` 会覆盖允许细化。
6. 可选 `--fov-deg`、成像圆和 `--theta-max` 写入项目；未提供时不发明 `θ_max`。若只给了视场，则用 `fov_deg * π / 360` 作为 `theta_max`。
7. 非法组合直接失败：Brown 带 `k4`、鱼眼带 `p1/p2`、全景带畸变。鱼眼 create 还会检查正焦距、单调 `θ_d` 和主点可反投影。
8. GUI 手动相机可选 OpenCV fisheye，提交 `camera-model` 和 `k4`，并提供是否允许细化。
9. 不改默认 CUDA geo、两视图或三角化。验收只跑 `--steps create`。

## 验证

- `cmake --build build -j$(nproc)` 成功。
- `./build/isat_sfm --help` 写出 `opencv_fisheye|fisheye`、`--from-k` 和初值开关。
- 缺初值的 `--camera-model opencv_fisheye --steps create` 失败。
- `--from-k` 和组级 8 参数都能写出 `images_all.json` 的 `camera_model=opencv_fisheye` 与 `k4`。
- 不完整 `--from-k`、非单调畸变、Brown+`k4`、鱼眼+`p1` 均失败。
- Brown `--steps create` 仍走 `isat_camera_estimator`。
- `ProjectSerializationTests|SerializationTests` 通过；完整 CTest 24/24 通过。
- `npm --prefix sfm-gui run check` 通过。

## 留下的限制

- 鱼眼项目 create 之后，默认 `isat_sfm` 几何仍可能走 CUDA 针孔 F。T10 再切。
- 成像圆 mask、用户初值几何、BA 固定/细化快照、默认二进制导出都不在本任务内。
- `isat_project set-camera` 文档里的 `-g 0` 与当前驱动器从 1 起编号的组不一致；手工 `set-camera` 需要用实际 `group_id`。
