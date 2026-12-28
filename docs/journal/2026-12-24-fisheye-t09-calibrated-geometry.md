# 2026-12-24 用户初值上的鱼眼几何、two-view 与 tracks

## 目标

完成 T09：鱼眼相机已有通过检查的用户初值后，相关边改走模型感知几何。残差回到原图像素。E 失败不得回退像素 F 掩码。

## 当时的问题

CPU `isat_geo --camera-model auto` 只要发现鱼眼，就把整次运行标成 radial-F。有用户初值时仍可能估虚拟针孔坐标上的普通 F。非全景 two-view 仍要求 `F_ok`，并且把鱼眼 bearing 除以 `z`。`isat_tracks` 在 E 为空时回退 F。视图图在无 E 时仍看 `F_ok`。help 仍写鱼眼从不需要 E。

## 决定

1. 全鱼眼且用户初值可用时，两端 `pixel_to_bearing`，用 PoseLib 相机感知相对位姿估 E。无效射线不进入 RANSAC 分母。内点门限用原图像素尺度。
2. 缺用户初值、非单调或不可反投影时，正式几何直接失败，不写 radial-F 正式掩码。
3. 鱼眼 two-view 不再要求 `F_ok`，改用 E 内点和 bearing 交会。`pairs.json` 按 `E_ok` 保留这类边。
4. 视图图把 `calibrated_fisheye_e` 当作模型几何边：像素 F 失败不能否决 E 成功，E 失败也不能靠 F 准入。
5. tracks 对鱼眼边只吸收 `E_inliers`。Brown/Brown 仍可回退 F。
6. 不改默认 `isat_sfm`，不实现 CUDA 鱼眼 geo，不打开 Brown+鱼眼混合。混合项目在 CPU `isat_geo` 上直接失败，留给 T11。

## 验证

- `cmake --build build --target isat_geo isat_tracks test_view_graph_loader test_calibrated_fisheye_geometry -j$(nproc)` 成功。
- `ViewGraphGeometryTests` 与 `CalibratedFisheyeGeometryTests` 通过。
- 完整 `ctest --test-dir build --output-on-failure`：26 通过，0 失败。
- 无 `--image-list` 的 `--camera-model opencv_fisheye` 直接失败。
- 合成鱼眼对在像素 F 被当作失败时，只要模型几何 E 成功仍能进入视图图；E 失败的鱼眼边不会靠 F 掩码进入 tracks。

## 留下的限制

- 默认 `isat_sfm` 仍走 CUDA 针孔 F，切换留给 T10。
- Brown+鱼眼混合默认支持留给 T11。
- CUDA 鱼眼 geo 不在本轮。
- 历史 radial-F 实现仍留在 `isat_geo.cpp`，但不再作为正式鱼眼路径。
