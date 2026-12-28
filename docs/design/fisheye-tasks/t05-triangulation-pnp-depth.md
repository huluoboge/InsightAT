# T05 三角化、PnP 与外点剔除的超半球深度

状态：已完成。

对应架构：[fisheye.md](../fisheye.md) 第 5 节清单 8–10。

## 目标

`θ > 90°` 时，三角化、初始对、PnP 和外点剔除不再把全体 `z > 0` 当作唯一深度检查，改为沿射线的正深度 / 夹角检查。残差仍在原图像素域。

## 前置

T02。

## 不做

- 不改默认 geo 分流，那是 T09/T10
- 不启用 GPU PnP 跑鱼眼
- 不把虚拟针孔残差当作验收
- Brown 与全景保持各自原规则

## 复现缺口

[`src/algorithm/modules/sfm/incremental_triangulation.cpp`](../../../src/algorithm/modules/sfm/incremental_triangulation.cpp) 的 `check_all_depths_positive` 仍要求各视 `Xc(2) > 0`。超半球观测即使投影成功，也会因为 `z < 0` 被丢掉。

鱼眼 CPU 三角化和 PnP 已用原图像素残差。GPU PnP 仍是针孔，必须继续对鱼眼禁用。

## 要改的文件

- `src/algorithm/modules/sfm/incremental_triangulation.cpp` / `.h`
- `src/algorithm/modules/sfm/incremental_sfm_pipeline.cpp`
- `src/algorithm/modules/sfm/resection.cpp` / `.h`
- `src/algorithm/modules/sfm/sfm_cpu_postprocess.cpp` / `.h`
- `src/algorithm/modules/sfm/incremental_triangulation_fisheye_test.cpp`
- `src/algorithm/modules/sfm/resection_fisheye_test.cpp`

## 步骤

1. 为鱼眼定义“点在相机前方”：三维点相对相机中心的方向与该观测反投影射线一致，且沿该射线深度为正。`z` 可以为负。
2. 替换鱼眼路径上的 `check_all_depths_positive` 调用。Brown 继续用 `z > 0`。全景继续用各自球面规则。
3. 初始对的前向检查对鱼眼改用射线深度。
4. PnP 继续走原图像素 PoseLib。确认鱼眼不会掉进 GPU 针孔 PnP。
5. 外点剔除使用同一深度定义和原图像素重投影。
6. 现有前半球鱼眼三角化测试保持通过，再补超半球用例。

## 测试

```bash
cmake --build build --target test_incremental_triangulation_fisheye test_resection_fisheye test_incremental_triangulation -j$(nproc)
ctest --test-dir build -R 'FisheyeIncrementalTriangulationTests|FisheyeResectionTests|IncrementalTriangulationTests' --output-on-failure
```

至少覆盖：

- 前半球鱼眼回归
- 超半球观测能三角化，不会仅因 `z < 0` 被误杀
- 射线后方点仍被拒绝
- Brown 深度检查不变
- 鱼眼 PnP 仍走 CPU PoseLib

## 验收

- 超半球鱼眼点不会仅因 `z <= 0` 被删
- 像素重投影阈值语义不变
- GPU 针孔 PnP 仍不用于鱼眼

## 完成后回写

- `docs/design/sfm.md`
- `docs/design/fisheye.md` 第 12 节
- `docs/design/fisheye-tasks/README.md` 中 T05 状态
