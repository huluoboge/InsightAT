# 2026-12-24 鱼眼原生 COLMAP 与 Bundler 导出

## 目标

完成 T06：默认 COLMAP 文本和二进制都写出真实鱼眼/全景模型。Bundler 不能表达这些模型时跳过，不再把鱼眼写成 Brown。

## 当时的问题

`isat_incremental_sfm` 文本路径已经写 `OPENCV_FISHEYE` / `EQUIRECTANGULAR`，默认二进制仍按 Brown 写 `model_id = k3≠0 ? 6 : 4`，参数也是 Brown 的 8 个数。`write_bundler` 只在全景时跳过。

## 决定

1. 抽出 `colmap_camera_model`，统一模型 ID、参数个数和数值。鱼眼 `model_id=5`，参数 `fx fy cx cy k1 k2 k3 k4`。全景 `model_id=17`，参数 `w h`。
2. `isat_incremental_sfm` 的 `cameras.txt` / `cameras.bin` 都走这套打包。Brown 继续 `OPENCV` / `FULL_OPENCV`，并保持切向系数交换。
3. 任一相机为鱼眼或全景时跳过 Bundler，打明确日志，并删除可能残留的 `bundle.out` / `list.txt`。
4. `ColmapExporter` 文本相机行改用同一套打包。不改 SfM 求解，不做切针孔。`isat_undistort` 仍从 `poses.json` 读模型，本任务没有改它的输入契约。
5. T03 任务文档没有把 cascade 均值描述子过滤列为完成标准，本任务不扩大范围去改匹配。

## 验证

- `cmake --build build --target test_colmap_exporter isat_incremental_sfm -j$(nproc)` 成功。
- `ColmapExporterTests` 通过：文本鱼眼参数、二进制鱼眼 `model_id=5` 与 8 参数、二进制全景 `model_id=17`、Brown 回归、Bundler 跳过判定。
- 完整 CTest 25/25 通过。

## 留下的限制

- Viewer 二进制加载全景模型和往返一致性留给 T07。
- 切针孔出口留给 T12。
- cascade 均值描述子仍可能读到未过滤的旧特征；T03 验收标准没有要求改这一点。
- 默认几何仍不是鱼眼模型几何。
