# T10 默认管线重接全鱼眼项目

状态：已完成。

对应架构：[fisheye.md](../fisheye.md) 阶段 D、第 5 节清单 3 和 11、第 6 节。

## 目标

默认 `isat_sfm` 对“全部是单中心鱼眼、且每组都有用户初值”的项目，按“检查初值 → 匹配 → 用户初值几何 → tracks → SfM”运行。BA 按用户选择固定或细化初值。Brown-only 项目保持原默认路径。

## 前置

T04、T05、T09。T06、T07 最好已完成，否则导出仍会写错模型。T01 必须已经能写入用户初值。T08 后移，不作为前置。

## 不做

- 不实现、不接入自标定
- 不打开 Brown+鱼眼混合，那是 T11
- 不把全景和鱼眼混进同一默认工程
- 不让鱼眼项目走 `isat_geo_cuda`
- 不用 `focal_from_geo` 给鱼眼写回焦距
- 检测到混合项目时明确失败，留给 T11

## 复现缺口

[`isat_sfm.cpp`](../../../src/cli/isat_sfm.cpp) 只在 `equirectangular` 时放弃 CUDA geo。鱼眼项目默认仍跑针孔 CUDA F。`isat_focal_from_geo` 仍读普通 F。增量 SfM 在缺初值时仍可能调用 bootstrap。

## 要改的文件

- `src/cli/isat_sfm.cpp`
- `src/cli/isat_focal_from_geo.cpp`
- `src/cli/isat_incremental_sfm.cpp`
- `src/algorithm/modules/sfm/incremental_sfm_pipeline.cpp`：鱼眼缺初值时失败，不再 bootstrap
- `docs/design/pipeline.md`

## 步骤

1. create 之后检查每个鱼眼相机组是否有通过单调性和反投影检查的用户初值。缺失或非法则失败。
2. 发现鱼眼相机时，禁用 `isat_geo_cuda`，改走 T09 的 CPU 模型几何。只对全景放弃 CUDA 的判断扩成“全景或鱼眼”。
3. 鱼眼项目跳过 `focal_from_geo` 的普通 F 焦距回写。
4. 增量 SfM 使用用户初值和模型几何 tracks。缺初值时失败，不再调用 `bootstrap_fisheye_intrinsics_graph`。
5. BA 走 Ceres。`--fix-intrinsics` 或未允许细化时固定初值；允许细化时从初值出发优化。
6. Brown-only 项目的阶段顺序、CUDA geo、`focal_from_geo` 全部保持不变。
7. 项目里只要出现 Brown 与鱼眼混用，本任务直接失败并提示等待 T11。

验收命令：

```bash
./build/isat_sfm -i <brown-images> -w /tmp/isat-t10-brown
./build/isat_sfm -i <fisheye-images> -w /tmp/isat-t10-fe --camera-model opencv_fisheye --from-k K.json
./build/isat_sfm -i <fisheye-images> -w /tmp/isat-t10-fe-fix --camera-model opencv_fisheye \
  --from-k K.json --fix-intrinsics
./build/isat_sfm -i <fisheye-images> -w /tmp/isat-t10-missing --camera-model opencv_fisheye
# 最后一条必须失败
# 日志中鱼眼运行不得出现 isat_geo_cuda
```

## 测试

```bash
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```

至少覆盖：

- Brown-only 默认流水线回归
- 全鱼眼、带用户初值的小项目能跑通
- 全鱼眼、允许细化时 BA 可以改内参
- `--fix-intrinsics` 时内参保持用户初值
- 缺初值的鱼眼项目失败，不写出正式模型
- 鱼眼运行日志里没有 `isat_geo_cuda`
- 混合项目在 T11 前明确失败

## 验收

- 默认驱动器能处理带用户初值的全鱼眼项目，且不再静默走针孔 CUDA geo
- 缺初值失败
- Brown 默认路径不变
- 文档可以把“带用户初值的全鱼眼默认可跑”标成现行能力，但仍不能写混合或自标定已支持

## 完成后回写

- `docs/design/pipeline.md`
- `docs/design/sfm.md`
- `docs/design/fisheye.md` 第 12 节
- `docs/design/fisheye-tasks/README.md` 中 T10 状态
