# T11 Brown 与鱼眼混合重建

状态：已完成。

对应架构：[fisheye.md](../fisheye.md) 决策 6.1。

## 目标

同一项目里同时有 Brown 和单中心鱼眼时，按边分流。未完成本任务前，默认管线应拒绝这种混合。

## 前置

T09、T10。

## 不做

- 不做全景与中心相机混合
- 不做原始双鱼眼
- 不把整个项目因为出现一台鱼眼就改成 radial-F
- 不改 Brown/Brown 的 F/H 行为

## 复现缺口

项目 JSON 已能混用模型，但 CPU `isat_geo` 发现 Brown 与鱼眼混用时直接失败。bootstrap 拒绝混合对。默认驱动器没有按边分流。T10 会明确拒绝混合，本任务再打开。

## 要改的文件

- `src/cli/isat_geo.cpp`
- `src/cli/isat_sfm.cpp`
- `src/cli/isat_tracks.cpp`
- `src/algorithm/modules/sfm/view_graph.cpp`

## 步骤

1. 按边分类：Brown/Brown、鱼眼/鱼眼、Brown/鱼眼。
2. Brown/Brown 继续 F/H，不等待鱼眼标定，不要求 E 成功。
3. 鱼眼/鱼眼走 T09。
4. Brown/鱼眼：两端各自 `pixel_to_bearing`。Brown 端内参来自现有焦距估计或用户标定；鱼眼端必须有通过检查的用户初值。
5. 混合边残差回到各自原图像素。
6. 鱼眼端缺用户初值时，混合边不得进入正式几何。
7. 去掉“项目里有鱼眼就把所有未标定对改成 radial-F”的全局开关。
8. 打开 T10 对混合项目的默认支持。全景与中心相机混用仍失败。

## 测试

```bash
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```

至少覆盖：

- 纯 Brown 项目回归
- 纯鱼眼项目回归
- 混合项目：Brown/Brown 边仍按 F 掩码进 tracks
- 混合边在两端内参可用时能进入视图图
- 鱼眼端缺用户初值时，混合边不进入正式 tracks
- 无畸变 Brown 对不会因为项目里有鱼眼而被改成 radial-F

## 验收

- 混合不再靠全局 camera-model 开关一刀切
- Brown/Brown 边行为与纯 Brown 项目一致
- 文档仅在本任务验收后才能写“支持 Brown+鱼眼混合”

## 完成后回写

- `docs/design/pipeline.md`
- `docs/design/fisheye.md` 第 12 节
- `docs/design/fisheye-tasks/README.md` 中 T11 状态
