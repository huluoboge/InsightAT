# 2026-12-24 鱼眼投影内核扩到可逆 θ_max

## 目标

完成 T02：把 OpenCV fisheye 的投影、反投影、Jacobian 和双射有效域扩到模型可逆的最大入射角。允许 `θ_max > π/2`，同时保持映射双射。

## 当时的问题

内核把鱼眼限制在前半球：正向投影要求 `z > 0`，反投影用 `tan(θ)` 回到归一化平面，`pixel_to_bearing` 还要求 `bearing.z() > 0`，`is_valid_fisheye_domain` 拒绝 `θ_max >= π/2`。超半球点即使模型可逆也会被判无效。

## 决定

1. `Intrinsics` 增加 `theta_max`。`<= 0` 表示缺省前半球 `π/2 − 1e-9`。
2. 正向投影用 `θ = atan2(hypot(x, y), z)`，只要 `θ <= θ_max` 且局部导数为正即可，`z` 可以为负。
3. 反向在 `[0, θ_max]` 上求唯一 `θ`，再用方位角直接构造单位射线，不再经过 `tan(θ)`。
4. Jacobian 按相机坐标系 `(x, y, z)` 求导，`z <= 0` 时不再用 `1/z`。
5. 有效域检查允许 `θ_max <= π`，前提是 `θ_d` 严格递增。
6. `pixel_to_virtual_pinhole` 对 `θ >= π/2` 仍然失败；这不影响超半球射线本身有效。
7. 不改默认流水线，不把 `theta_max` 写入项目 JSON / CLI，也不改三角化深度规则。

## 验证

- `cmake --build build --target test_camera_utils -j$(nproc)`
- `ctest --test-dir build -R CameraProjectionTests --output-on-failure` 通过。覆盖：前半球 OpenCV 对照、`θ = 1.7` 往返、超半球 Jacobian、非单调拒绝、域外像素失败、Brown 零畸变回归。
- `ctest --test-dir build --output-on-failure`：24/24 通过。

## 留下的限制

- 未设置 `theta_max` 时，行为仍限制在前半球，现有测试不需要改夹具。
- 三角化、PnP、外点剔除仍要求各视 `z > 0`，超半球点即使投影成功也可能被后续阶段丢掉。
- 项目持久化还没有 `theta_max` 字段。
