# T12 超广角与鱼眼的切针孔下游出口

状态：已完成。

对应架构：[fisheye.md](../fisheye.md) 决策 6.2、决策 3.3。

## 目标

给 MVS / 3DGS 提供默认下游格式：把超广角或鱼眼原图切成重叠透视虚拟相机。每张虚拟图是 `PINHOLE`，相对旋转已知，观测重投影到切片像素。原生稀疏模型仍保留 `OPENCV_FISHEYE`。

## 前置

T06。建议 T05 完成后，切片使用的位姿和深度规则才与超半球一致。

## 不做

- 不把切针孔当作 SfM 内部表示
- 不替代原图 BA
- 不把整幅鱼眼强行拉成一张针孔作为默认出口
- 不改写物理相机模型来迁就下游

## 复现缺口

[`src/cli/isat_undistort.cpp`](../../../src/cli/isat_undistort.cpp) 对鱼眼调用 `cv::fisheye::initUndistortRectifyMap`，输出同尺寸 `PINHOLE`。大视场外围会发散。

## 要改的文件

- 新建 `src/cli/isat_export_pinhole_tiles.cpp`
- `src/cli/isat_undistort.cpp`：鱼眼默认不再走整图针孔；可保留 `--full-frame-pinhole` 一类显式兼容选项
- `src/cli/CMakeLists.txt`
- `src/algorithm/modules/camera/`：虚拟针孔切片的投影与像素映射
- `src/cli/isat_sfm.cpp`：可选 `--undistort` 对鱼眼改调切针孔工具
- Viewer 若要预览切片，另开，不阻塞本任务

## 步骤

1. 为每张已注册鱼眼/超广角图生成一组重叠虚拟针孔相机。给出默认视场、重叠率和朝向集合，并允许 CLI 覆盖。
2. 虚拟相机与原相机共享投影中心，相对旋转已知。
3. 把原图重采样到各切片，圆外或域外像素标无效。
4. 把三维点和观测投到切片像素；落在切片外的观测不写入该虚拟图。
5. 写出 COLMAP `PINHOLE` 稀疏模型和切片图像。物理相机仍保留在原生导出中。
6. Brown 中等视场可以继续走现有 `isat_undistort`。鱼眼默认改走切针孔。
7. 若下游工具链不能读 `OPENCV_FISHEYE`，以切针孔 COLMAP 为交付，而不是改物理模型。

建议命令：

```bash
./build/isat_export_pinhole_tiles \
  -p images_all.json -j poses.json -t tracks/tracks.isat_tracks \
  -o tiles/ --tile-fov-deg 90 --overlap 0.2
```

## 测试

```bash
cmake --build build --target isat_export_pinhole_tiles isat_undistort -j$(nproc)
```

至少覆盖：

- 合成鱼眼：切片像素与原图像素通过已知相对旋转可逆对应
- 导出的每台虚拟相机都是 `PINHOLE`
- 切片观测重投影误差在像素域可核对
- 原生 `OPENCV_FISHEYE` 导出仍可用
- Brown undistort 回归

## 验收

- 鱼眼给 3DGS/MVS 的默认出口不再是整图单针孔
- 切针孔结果能被标准 COLMAP 针孔读取路径打开
- 文档区分“原生稀疏模型”和“下游切片模型”

## 完成后回写

- `docs/design/pipeline.md` undistort 小节
- `docs/design/fisheye.md` 第 12 节
- `docs/design/fisheye-tasks/README.md` 中 T12 状态
