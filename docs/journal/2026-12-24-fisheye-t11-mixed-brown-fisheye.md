# 2026-12-24 Brown 与鱼眼混合项目按边分流

## 目标

完成 T11：同一项目里同时有 Brown 和单中心鱼眼时，按边分流。Brown/Brown 仍走 F/H。涉及鱼眼的边在用户初值可用后走模型几何。不打开全景与中心相机混合，不改原始双鱼眼，不把整个项目因为出现一台鱼眼就改成 radial-F。

## 当时的问题

项目 JSON 已能混用模型，但默认管线和 CPU `isat_geo` 在发现 Brown 与鱼眼混用时直接失败。bootstrap 和默认驱动器没有按边分流。T10 明确拒绝混合。如果整次运行切到鱼眼模型开关，Brown/Brown 边会丢掉未知焦距 F/H。

## 决定

1. 按边分类：Brown/Brown、鱼眼/鱼眼、Brown/鱼眼。Brown/Brown 继续 F/H，不等待鱼眼标定，不要求 E 成功。
2. 鱼眼/鱼眼走 T09 的原图像素模型 E。Brown/鱼眼两端各自 `pixel_to_bearing`，残差回到各自原图像素。几何类型写成 `calibrated_mixed_e`。
3. 混合项目必须提供 `--image-list`。显式 `--camera-model opencv_fisheye` 仍只服务全鱼眼。混合默认使用 `--camera-model auto`。
4. 鱼眼端缺通过检查的用户初值时，该混合边不进入正式几何和 tracks。全鱼眼缺初值仍让项目失败。
5. 默认混合 `isat_sfm` 不用 `isat_geo_cuda`，改走 `isat_geo --backend gpu --camera-model auto`。Brown/Brown 仍可在 GPU 上估 F/H；涉及鱼眼的边跳过 F/H。
6. 混合 tracks 对涉及鱼眼的边只吸收 `E_inliers`。`focal_from_geo` 只根据 Brown/Brown 的 F 回写 Brown 焦距。
7. 全景与中心相机混用仍失败。全鱼眼路径保持 T10 的 CPU PoseLib 契约。

## 验证

- `cmake --build build -j$(nproc)` 成功。
- `CalibratedFisheyeGeometryTests` 覆盖混合契约：有初值的 Brown+鱼眼通过，混合位姿用各端 bearing，缺鱼眼初值拒绝，全景+中心相机失败。
- `ViewGraphGeometryTests` 覆盖 `calibrated_mixed_e` 的 E-only 准入。
- 完整 `ctest --test-dir build --output-on-failure`：26 通过，0 失败。
- 纯 Brown 小项目默认 `isat_sfm` 注册 8/8，几何仍走 `[cuda_geo]`。
- 纯鱼眼小项目 `--from-k` 注册 12/12，几何为 `--camera-model opencv_fisheye`，COLMAP 模型 ID 为 5，未允许细化时 `fx` 保持 256.21。
- 混合项目默认几何：Brown/Brown 为 `brown_f` 共 28 对，鱼眼/鱼眼为 `calibrated_fisheye_e` 共 66 对，`F_radial=0`。默认 `isat_sfm --existing-task` 走 `isat_geo --backend gpu --camera-model auto`，没有调用 `isat_geo_cuda`。Brown/Brown 对在混合清单上仍按 F 进入 tracks，本次得到 4809 条轨迹。
- 强制混合匹配后，两端内参可用的混合边写成 `calibrated_mixed_e`：96 对里 89 对为混合 E，7 对未估出模型，`min-inliers=8` 时保留 81 对正式边并生成 464 条轨迹。鱼眼端缺初值时正式 `pairs.json` 为空，tracks 因无正式边失败且不生成轨迹。
- 无畸变 Brown 对没有因为项目里出现鱼眼而被改成 radial-F。显式 `--camera-model opencv_fisheye` 遇到混合项目直接失败。
- 混合 `focal_from_geo` 只更新 Brown 焦距，鱼眼保持 256.21。默认混合重建注册了 8/8 张 Brown 图；本次庭院 Brown 与 VFR 鱼眼不是同一场景，默认匹配没有留下跨模型边。

## 留下的限制

- 默认 cascade 匹配的 `min-output-matches=16` 可能丢掉弱的跨模型对。本次 Brown 庭院与 VFR 鱼眼不是同一场景，默认匹配没有保留混合边。
- 混合项目不能走 `isat_geo_cuda`。
- 自标定后移到 T08。
- CUDA 鱼眼 geo / CUDA 鱼眼 BA 不在本轮。
- 切针孔导出留给 T12。
- 全景与中心相机仍不能默认同工程。
