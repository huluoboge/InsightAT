# T01 项目与 CLI 输入契约

状态：已完成。

对应架构：[fisheye.md](../fisheye.md) 第 5 节清单 1、第 6 节决策 5。

## 目标

用户能创建单中心 OpenCV fisheye 项目，并且必须提供完整初值 `fx, fy, cx, cy, k1, k2, k3, k4`。畸变可以为 0，但必须显式给出。本任务只打通输入契约，不切换默认几何。

## 前置

无。可与 T02、T06、T07 并行。

## 不做

- 不改 geo / BA 算法
- 不实现自标定
- 不把 `isat_sfm` 默认几何改成鱼眼路径。本任务结束后，鱼眼项目仍可能走错误的默认 CUDA geo；T10 再切
- 不支持原始双鱼眼
- 不新增 pinhole 模型
- 验收只跑 `--steps create`，不要用本任务的结果宣称重建已支持

## 复现缺口

```bash
./build/isat_sfm -i <images> -w /tmp/isat-t01 --camera-model opencv_fisheye --steps create
# 当前会打印：Error: --camera-model must be brown|equirectangular
```

`isat_project set-camera --camera-model opencv_fisheye --k4 ...` 已经可用。缺口在默认驱动器、强制用户初值、以及是否允许 BA 细化。

## 现行缺口

- [`src/cli/isat_sfm.cpp`](../../../src/cli/isat_sfm.cpp) 只接受 `--camera-model brown|equirectangular`
- create 阶段：全景走 `set-camera --camera-model equirectangular`；Brown 走 `isat_camera_estimator`。鱼眼没有对应分支
- [`src/cli/isat_project.cpp`](../../../src/cli/isat_project.cpp) 的 `set-camera` 已接受 `opencv_fisheye` 和 `k4`，并拒绝鱼眼 `p1/p2`、Brown `k4`、全景畸变
- `set-camera` 已有 `--allow-refinement`；`isat_sfm` 已有 `--fix-intrinsics`
- 创建阶段没有写入有效成像圆 / 视场
- Electron GUI 的 `buildSetCameraArgs` 只写 Brown 焦距和畸变，没有 `camera_model` / `k4`

## 要改的文件

- `src/cli/isat_sfm.cpp`
- `src/cli/isat_project.cpp`
- `src/cli/project_loader.h`，若 `images_all.json` 需要新字段
- `src/database/database_types.h` / `.cpp`，仅当需要新增视场或成像圆字段
- `sfm-gui/src/pipeline.js`、`sfm-gui/src/renderer.js`：手动相机能选鱼眼并提交 `k4`

## 步骤

1. 让 `isat_sfm --camera-model` 接受 `opencv_fisheye` / `fisheye`。help 同步改写。
2. create 阶段对鱼眼按组调用 `isat_project set-camera --camera-model opencv_fisheye`。不要走 `isat_camera_estimator`，也不要调用 bootstrap。
3. 鱼眼 create 必须拿到用户初值。至少支持 `--from-k K.json`，并允许组级 `fx, fy, cx, cy, k1, k2, k3, k4`。缺任一必填项直接失败。
4. 增加 `--allow-refinement`。默认按现有用户标定语义：未声明允许细化时固定初值。`--fix-intrinsics` 继续有效。
5. 增加可选输入：`--fov-deg` 或成像圆圆心与半径。缺省时不要假装已知 `θ_max`。这些字段写入项目和 `images_all.json`。
6. `images_all.json` 的 `cameras[]` 必须写出 `camera_model`、`k4`、`allow_refinement`，以及若已提供的视场/成像圆。
7. 非法组合直接失败：Brown 带 `k4`、鱼眼带切向畸变、equirectangular 带畸变。`set-camera` 已有的检查保留。
8. GUI 手动相机增加模型选择；选鱼眼时提交 `camera-model` 和 `k4`，并提供是否允许细化。隐藏或忽略 `p1/p2`。

## 测试

```bash
cmake --build build -j$(nproc)
./build/isat_sfm --help | head
./build/isat_sfm -i <images> -w /tmp/isat-t01-fe --camera-model opencv_fisheye --steps create \
  --from-k /path/to/K.json
# 缺 --from-k 且没有组级初值时必须失败
./build/isat_sfm -i <images> -w /tmp/isat-t01-missing --camera-model opencv_fisheye --steps create
# 检查 /tmp/isat-t01-fe/images_all.json 的 cameras[].camera_model 与 k4
./build/isat_project set-camera -p /tmp/isat-t01-fe/project.iat -g 0 \
  --camera-model opencv_fisheye --fx 800 --k1 -0.05 --k4 0.0001
ctest --test-dir build -R 'ProjectSerializationTests|SerializationTests' --output-on-failure
```

至少覆盖：

- `--camera-model opencv_fisheye` 不再被拒绝
- 用户 `k1..k4` 能写进项目和 `images_all.json`
- 缺初值的鱼眼 create 失败
- Brown 项目创建行为不变
- GUI 若改了，执行 `npm --prefix sfm-gui run check`

## 验收

- 用户可以不用手工绕过 `isat_sfm` 来声明鱼眼项目
- 用户初值能完整进入任务快照
- 缺初值不能创建可重建的鱼眼任务
- 只跑 `--steps create` 就能核对契约
- 文档只把“能创建带用户初值的鱼眼项目”标成现行能力，不把默认重建标成已支持

## 完成后回写

- `docs/design/pipeline.md` 的 `--camera-model`
- `docs/design/fisheye.md` 第 12 节
- `docs/design/fisheye-tasks/README.md` 中 T01 状态
