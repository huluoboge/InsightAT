# T06 原生 COLMAP 与 Bundler 导出契约

状态：已完成。

对应架构：[fisheye.md](../fisheye.md) 第 5 节清单 12、决策 6.2 第一条。

## 目标

默认 COLMAP 文本和二进制都写出真实鱼眼/全景模型。Bundler 不能表达这些模型时跳过或明确失败，不再把鱼眼写成 Brown。

## 前置

无。可与 T01 并行。T12 依赖本任务先把物理相机模型写对。

## 不做

- 不做切针孔，那是 T12
- 不改 SfM 求解
- 不把物理鱼眼相机改写成 PINHOLE 来兼容 COLMAP

## 复现缺口

[`src/cli/isat_incremental_sfm.cpp`](../../../src/cli/isat_incremental_sfm.cpp)：

- 文本路径已写 `OPENCV_FISHEYE` / `EQUIRECTANGULAR`
- 默认二进制仍写 `model_id = k3≠0 ? 6 : 4`，参数也按 Brown `fx fy cx cy k1 k2 p2 p1`
- `write_bundler` 只在全景时跳过，鱼眼仍按 Brown 写 `f k1 k2`

COLMAP 官方模型 ID：`OPENCV=4`，`OPENCV_FISHEYE=5`，`FULL_OPENCV=6`，`EQUIRECTANGULAR=17`。

## 要改的文件

- `src/cli/isat_incremental_sfm.cpp`
- `src/algorithm/export/ColmapExporter.cpp`，若该骨架导出仍会写出错误模型
- `src/algorithm/export/colmap_exporter_test.cpp`
- 如现有测试只覆盖文本，新增二进制读回测试
- `src/cli/isat_undistort.cpp`：只保证它读取的模型不被本任务改坏；整图去畸变留给 T12 降级

## 步骤

1. 二进制 `cameras.bin` 按模型写 ID、参数个数和数值。鱼眼写 `model_id=5` 和 `fx fy cx cy k1 k2 k3 k4`。全景写 `model_id=17` 和官方参数个数。
2. 文本与二进制对同一重建必须一致。
3. 任一相机为鱼眼或全景时，Bundler 跳过或失败，并打明确日志。不要写一份看起来成功的 Brown Bundler。
4. Brown 导出保持 `OPENCV` / `FULL_OPENCV` 与切向系数交换。
5. 补测试：从写出的 `cameras.bin` 读回 model id 与 8 个鱼眼参数。

## 测试

```bash
cmake --build build --target test_colmap_exporter isat_incremental_sfm -j$(nproc)
ctest --test-dir build -R ColmapExporterTests --output-on-failure
```

至少覆盖：

- 文本鱼眼参数
- 二进制鱼眼 model id 与 8 参数
- 二进制全景 model id
- Brown 导出回归
- 含鱼眼时 Bundler 不再生成误导文件，或文件明确标记跳过

## 验收

- 默认 `isat_incremental_sfm` 二进制结果能被识别为 `OPENCV_FISHEYE`
- 文本与二进制不再一个是鱼眼、一个是 OPENCV
- Brown 导出不变

## 完成后回写

- `docs/design/sfm.md` 输出小节
- `docs/design/fisheye.md` 第 12 节
- `docs/design/fisheye-tasks/README.md` 中 T06 状态
