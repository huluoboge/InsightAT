# 2026-12-24 超广角与鱼眼的切针孔下游出口

## 目标

完成 T12：给 MVS / 3DGS 提供默认下游格式。把超广角或鱼眼原图切成重叠透视虚拟相机。每张虚拟图是 `PINHOLE`，相对旋转已知，观测映射到切片像素。原生稀疏模型仍保留 `OPENCV_FISHEYE`。不把切针孔当作 SfM 内部表示，不替代原图 BA，不把整幅鱼眼默认拉成一张针孔。

## 当时的问题

`isat_undistort` 对鱼眼调用 `cv::fisheye::initUndistortRectifyMap`，输出同尺寸 `PINHOLE`。大视场外围会发散。`isat_sfm --undistort` 对鱼眼也走这条整图路径，还会覆盖原生稀疏目录。

## 决定

1. 新增 `pinhole_tiles`：虚拟针孔与物理相机共享投影中心，`R_physical_to_virtual` 已知。默认视场 90°、重叠 0.2，切片边长默认取原图短边。
2. 新增 `isat_export_pinhole_tiles`。鱼眼图重采样到切片，圆外或域外像素标无效；观测映射到切片像素，落在切片外的观测不写入该虚拟图。
3. 混合导出时，鱼眼走切片，Brown 仍整图去畸变成一张 `PINHOLE`。下游 COLMAP 只含针孔相机。
4. `isat_undistort` 遇到鱼眼默认失败，保留 `--full-frame-pinhole` 作为显式兼容选项。
5. `isat_sfm --undistort` 在项目含鱼眼时改调切针孔工具，输出到 `incremental_sfm/pinhole_tiles/`，不覆盖原生 `OPENCV_FISHEYE` 稀疏模型。Brown-only 仍走 `isat_undistort`。
6. Viewer 预览切片不在本任务范围。切针孔结果本身可由标准 COLMAP `PINHOLE` 读取路径打开。

## 验证

- `cmake --build build --target isat_export_pinhole_tiles isat_undistort -j$(nproc)` 成功。
- `PinholeTileTests`：5 项通过。合成鱼眼切片像素与原图像素可通过已知相对旋转互逆；非中心切片同样可逆；切片观测重投影留在像素域；圆外像素不进入切片。
- 完整 `ctest --test-dir build --output-on-failure`：27 通过，0 失败。
- 鱼眼小项目默认 `isat_undistort` 失败。`isat_export_pinhole_tiles --tile-fov-deg 90 --overlap 0.2` 写出 72 张 `PINHOLE` 图和 1555 个点。Viewer `loadColmapDirectory` 能读文本和二进制切片模型。切片观测相对虚拟针孔的重投影中位数 1.13 px，最大 8.18 px。
- 原生 `incremental_sfm/colmap/sparse/0/cameras.bin` 在切针孔之后仍是模型 ID 5。
- Brown 小项目 `isat_undistort` 与默认 `isat_sfm --steps undistort` 仍写出 8 张 `PINHOLE` 图。
- 鱼眼 `isat_sfm --existing-task --steps undistort` 写到 `incremental_sfm/pinhole_tiles/`，没有改写原生稀疏模型。

## 留下的限制

- Viewer 预览切片另开，不在本任务。
- 自标定后移到 T08。
- CUDA 鱼眼 geo / CUDA 鱼眼 BA 不在本轮。
- T13 再做本轮端到端验收。
- 全景仍不去畸变，也不切针孔。
