# 2026-12-24 默认流水线重接全鱼眼项目

## 目标

完成 T10：默认 `isat_sfm` 能跑带用户初值的全鱼眼项目。缺初值必须失败。Brown-only 保持原默认路径。不打开 Brown+鱼眼混合，不接入自标定。

## 当时的问题

`isat_sfm` 只在 equirectangular 时放弃 CUDA geo。鱼眼项目默认仍跑针孔 `isat_geo_cuda`。`isat_focal_from_geo` 仍按普通 F 回写焦距。增量 SfM 在缺初值时仍可能 bootstrap。`--from-k` 把初值写成 `imported`，而 BA 只冻结 `source=user`，默认 `--from-k` 运行会在未声明 `--allow-refinement` 时改掉初值。

## 决定

1. create 之后或 `--existing-task` 续跑时读取 `images_all.json`。全鱼眼必须每组通过用户/导入初值、单调性和反投影检查。Brown+鱼眼混合失败并提示等待 T11。全景与鱼眼不能同工程。
2. 发现鱼眼后禁用 `isat_geo_cuda`，改走 `isat_geo --backend poselib --camera-model opencv_fisheye`。
3. 鱼眼项目跳过 `focal_from_geo`。独立运行该工具遇到鱼眼或全景时失败，不写回。
4. 增量 SfM 和初始对缺初值直接失败，不再调用 `bootstrap_fisheye_intrinsics_graph`。
5. 鱼眼 BA 继续在 CUDA BA 拒绝后回退 Ceres。未允许细化时固定 `user` 和 `imported` 初值；`--allow-refinement` 从初值出发优化。
6. Brown-only 的 CUDA geo、`focal_from_geo` 和阶段顺序保持不变。

## 验证

- `cmake --build build -j$(nproc)` 成功。
- `CalibratedFisheyeGeometryTests` 覆盖默认契约：有初值的全鱼眼通过，缺初值、Brown+鱼眼、全景+鱼眼失败。
- `ba_analytic_contracts` 覆盖 `user` 与 `imported` 在未允许细化时保持初值。
- 完整 `ctest --test-dir build --output-on-failure`：26 通过，0 失败。
- Brown-only 小项目默认 `isat_sfm` 注册 8/8，几何仍走 `[cuda_geo]`，并运行了 `focal_from_geo`。
- 全鱼眼小项目 `--from-k` 注册 12/12，几何为 `isat_geo --backend poselib --camera-model opencv_fisheye`，日志无 `isat_geo_cuda`，COLMAP 模型 ID 为 5，未允许细化时内参保持 `fx=256.21`。
- `--fix-intrinsics` 保持用户初值。`--allow-refinement` 从 `fx=230` 细化到约 `219.21`。
- 缺初值 create、缺初值 `--existing-task`、混合 `--existing-task` 均失败，没有写出正式模型。

## 留下的限制

- Brown+鱼眼混合默认支持留给 T11。
- 自标定后移到 T08。
- CUDA 鱼眼 geo / CUDA 鱼眼 BA 不在本轮。
- 切针孔导出留给 T12。
