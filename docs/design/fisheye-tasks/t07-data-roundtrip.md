# T07 项目 JSON、轨迹 IDC 与 Viewer 往返

状态：已完成。

对应架构：[fisheye.md](../fisheye.md) 第 5 节清单 13。

## 目标

模型与 `k4` 在项目、任务快照、`images_all.json`、轨迹 IDC 和 Viewer 之间往返一致。

## 前置

T01 完成后更容易从驱动器验收。数据层本身可先核对。Viewer 二进制验收依赖 T06 写出正确 `cameras.bin`。

## 不做

- 不改重建算法
- 不在本任务做 GUI 全流程

## 复现缺口

已经具备：

- 项目 JSON 和 `isat_project set-camera` 能保存 `opencv_fisheye` / `k4`
- 轨迹 IDC 已有可选 `intrinsics_k4`、`camera_model`，取值 `0/1/2`
- [`docs/design/data.md`](../data.md) 已写入这两项说明
- Viewer 文本路径能识别 `OPENCV_FISHEYE`
- Viewer 按官方模型 ID 读取二进制，含 `EQUIRECTANGULAR=17`

## 要改的文件

- `src/cli/project_loader.h`
- `src/database/test_project_serialization.cpp`
- `src/algorithm/io/track_store_idc.cpp` / `.h`
- `src/algorithm/io/track_store_idc_test.cpp`
- `sfm-viewer/src/lib/colmap_loader.js`
- `sfm-viewer/src/lib/colmap_text_cache.js`

## 步骤

1. 核对 `images_all.json` 读写是否丢掉 `camera_model` 或 `k4`。T01 新增的视场/成像圆字段一并往返。
2. 轨迹 IDC 往返：Brown / 鱼眼 / 全景三种 `camera_model` 和 `k4`。
3. 旧轨迹文件缺少可选 blob 时，按 Brown 且 `k4=0` 读取。
4. Viewer 加载鱼眼文本和二进制 COLMAP，相机模型和观测不错位。
5. 给 Viewer 补 `EQUIRECTANGULAR` 的模型名、参数个数和 ID `17`。本任务只做读取，不改渲染策略。
6. `colmap_text_cache.js` 与二进制加载使用同一套官方模型 ID。

## 测试

```bash
cmake --build build -j$(nproc)
ctest --test-dir build -R 'ProjectSerializationTests|TrackStoreIdcTests|SerializationTests' --output-on-failure
npm --prefix sfm-viewer run check
```

至少覆盖：

- 三种模型从项目写到清单再读回，参数不丢
- 旧 IDC 仍可读
- Viewer 把鱼眼相机读成 `OPENCV_FISHEYE`，把全景读成 `EQUIRECTANGULAR`

## 验收

- 三种模型往返参数不丢
- 旧 IDC 仍可读
- Viewer 不再把鱼眼或全景相机读成错误模型

## 完成后回写

- `docs/design/data.md`
- `docs/design/fisheye.md` 第 5 节清单 13 与第 12 节
- `docs/design/fisheye-tasks/README.md` 中 T07 状态
