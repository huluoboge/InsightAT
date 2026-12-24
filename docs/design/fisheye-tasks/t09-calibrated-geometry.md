# T09 用户初值上的鱼眼几何、two-view 与 tracks

状态：已完成。

对应架构：[fisheye.md](../fisheye.md) 第 5 节清单 4–6、第 7 节。

## 目标

鱼眼相机已有通过检查的用户初值后，相关边改走模型感知几何。残差回到原图像素。E 失败不得回退像素 F 掩码。

## 前置

T01、T02。没有用户初值时，本任务的正式几何不得启动。T08 后移，不作为前置。

## 不做

- 不改 Brown/Brown 的 F/H 路径
- 不实现自标定
- 不在本任务打开 Brown+鱼眼混合默认支持，那是 T11
- 不实现 CUDA 鱼眼 geo
- 不把虚拟针孔 F 当作已标定鱼眼边的准入条件
- 不在本任务重接默认 `isat_sfm`，那是 T10

## 复现缺口

实现前：

- CPU [`isat_geo.cpp`](../../../src/cli/isat_geo.cpp) 在 `--camera-model auto` 发现鱼眼后，把整次运行标成 radial-F
- 无用户初值时走 radial-F；有初值时仍可能用虚拟针孔坐标的普通 F
- 非全景 two-view 仍要求 `F_ok`
- [`isat_tracks.cpp`](../../../src/cli/isat_tracks.cpp) 的 `select_inlier_mask` 优先非空 E，E 为空时回退 F
- `isat_geo` help 仍写鱼眼从不需要 E
- `ViewGraph` 在 `E_ok` 时已可放行，无 E 时仍看 `F_ok`

完成后：全鱼眼且用户初值可用时，CPU `isat_geo` 走原图像素相机感知 E；缺初值直接失败；鱼眼 two-view 不再要求 `F_ok`；tracks 对鱼眼边只吸收 E 掩码。默认 `isat_sfm` 仍未切换，那是 T10。

## 要改的文件

- `src/cli/isat_geo.cpp`
- `src/cli/isat_tracks.cpp`
- `src/algorithm/modules/sfm/view_graph.cpp` / `.h`
- `src/algorithm/modules/sfm/view_graph_loader.cpp`
- `src/algorithm/modules/geometry/` 中 PoseLib 相机感知相对位姿

## 步骤

1. 对至少一端为鱼眼、且两端都有可用用户初值的边：两端分别 `pixel_to_bearing`，估 E 和相对位姿。
2. 内点门限用原图像素尺度，必要时用局部 Jacobian 把射线误差换算到像素。
3. 无效射线不进入 RANSAC 分母。
4. 鱼眼边的 two-view 不再强制 `F_ok`。准入看模型几何是否成功。
5. 视图图对这类边用模型几何内点和位姿证据排序。
6. tracks 对鱼眼边只吸收该边 E / 模型几何内点。E 失败就丢边，不回退 F。Brown/Brown 仍可按现有 F 路径。
7. 像素 F / 虚拟针孔 F 最多保留为诊断字段。
8. 修正 `isat_geo` help，使其与分流后行为一致。
9. 本任务先把“全鱼眼 + 用户初值”做对。缺初值的鱼眼边明确失败，不走 radial-F 正式掩码。

独立验收时手动跑：

```bash
./build/isat_geo -i pairs_matched.json -m match -o geo --image-list images_all.json \
  --camera-model opencv_fisheye --backend poselib --twoview --estimate-h
./build/isat_tracks -i geo/pairs.json -m match -g geo -o tracks
```

`images_all.json` 必须已含用户初值。

## 测试

```bash
cmake --build build --target isat_geo isat_tracks test_view_graph_loader test_calibrated_fisheye_geometry -j$(nproc)
ctest --test-dir build -R 'ViewGraphGeometryTests|CalibratedFisheyeGeometryTests' --output-on-failure
```

合成用例：

- 有用户初值的鱼眼对：像素 F 失败但模型几何成功的边仍能进入 two-view
- 模型几何失败的边不得靠 F 掩码进入 tracks
- 缺用户初值的鱼眼边不得产出正式 E 掩码
- Brown/Brown 回归

## 验收

- 有用户初值的全鱼眼 CPU geo 不再以像素 F 为准入
- tracks 不再对鱼眼边静默回退 F
- 残差定义仍是原图像素
- 默认驱动器可以仍未切换；那是 T10

## 完成后回写

- `docs/design/pipeline.md`
- `docs/design/data.md` tracks 内点规则
- `docs/design/fisheye.md` 第 12 节
- `docs/design/fisheye-tasks/README.md` 中 T09 状态
