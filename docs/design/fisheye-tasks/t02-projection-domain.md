# T02 超半球投影内核与双射有效域

状态：已完成。

对应架构：[fisheye.md](../fisheye.md) 决策 1.2、决策 3。

## 目标

把 OpenCV fisheye 投影、反投影、Jacobian 和有效域检查扩到模型可逆的最大入射角。允许 `θ_max > π/2`，同时保持映射双射。

## 前置

无。可与 T01 并行。T03、T05、T09 依赖本任务。T08 后移，不阻塞本轮。

## 不做

- 不改默认流水线
- 不在本任务重写 BA 求解器。BA 使用的投影函数随内核一起变，但可观测性留给 T04
- 不把虚拟针孔当成全图表示
- 不改 Brown 与 equirectangular 路径

## 复现缺口

当前内核把鱼眼限制在前半球：

- `project_camera_point_with_jacobian` 在 `point_camera.z() <= 0` 时直接失败
- `fisheye_undistort_normalized` 把 `θ` 卡在 `< π/2`，并用 `tan(θ)` 回到归一化平面
- `pixel_to_bearing` 最后要求 `bearing.z() > 0`
- `is_valid_fisheye_domain` 拒绝 `θ_max >= π/2`

超半球点即使模型可逆，也会被判无效。

## 要改的文件

- `src/algorithm/modules/camera/camera_types.h`
- `src/algorithm/modules/camera/camera_utils.h`
- `src/algorithm/modules/camera/camera_utils.cpp`
- `src/algorithm/modules/camera/camera_utils_test.cpp`

## 步骤

1. 给鱼眼内参增加有效域：`theta_max`。缺省仍可用 `π/2 − ε`，但 API 必须允许大于 `π/2`。
2. 正向投影：用入射角 `θ = atan2(hypot(x, y), z)` 判断是否在 `[0, θ_max]`，再用 `θ_d` 映射到畸变归一化坐标。`z` 可以为负，只要 `θ <= θ_max` 且模型单调。
3. 反向：在 `[0, θ_max]` 的单调区间上求唯一 `θ`。由 `θ` 和方位角直接构造单位射线，不要再经过 `tan(θ)` 和 `z > 0`。失败则像素无效。
4. Jacobian 与正向投影使用同一有效域。`z <= 0` 时不要再用针孔的 `1/z` 公式。
5. `is_valid_fisheye_domain` 改为检查 `[0, θ_max]` 上 `θ_d` 严格递增，允许 `θ_max > π/2`。
6. `bearing_to_pixel` 对鱼眼走同一投影，不要继续要求 `bearing.z() > 0`。
7. `pixel_to_virtual_pinhole` 对 `θ >= π/2` 失败是允许的，因为它只用于局部辅助，不能反过来把超半球射线判无效。
8. 更新 `camera_utils_test.cpp`：保留现有 OpenCV 对照，新增超半球可逆、非单调拒绝、域外像素失败。

## 测试

```bash
cmake --build build --target test_camera_utils -j$(nproc)
ctest --test-dir build -R CameraProjectionTests --output-on-failure
```

至少覆盖：

- 现有前半球 OpenCV 对照继续通过
- `θ = 1.7` 一类超半球点在合法 `θ_max` 下可逆，往返像素误差足够小
- 非单调 `k1..k4` 被拒绝
- 域外像素 `pixel_to_bearing` 失败
- Brown 零畸变回归

## 验收

- 同一 `θ_max` 贯穿投影、反投影、Jacobian、有效域
- 非双射模型不能进入后续几何
- 现有 CameraProjectionTests 通过
- Brown / equirectangular 行为不变

## 完成后回写

- `docs/design/sfm.md` 多模型现状
- `docs/design/fisheye.md` 第 12 节
- `docs/design/fisheye-tasks/README.md` 中 T02 状态
