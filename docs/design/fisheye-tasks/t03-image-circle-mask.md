# T03 成像圆与圆外特征屏蔽

状态：已完成。

对应架构：[fisheye.md](../fisheye.md) 第 5 节清单 2、决策 3.1。

## 目标

SIFT 仍在原图提取。圆形鱼眼的圆外黑边、裁切无效区和反投影失败像素不得进入特征和匹配。

## 前置

T02。需要稳定的 `pixel_to_bearing` 和 `θ_max`。T01 若已写入成像圆字段，本任务直接读取；否则先用“图像边界内且反投影成功”的保守 mask。

## 不做

- 不去畸变后再提特征
- 不改匹配算法本身
- 不在本任务做自标定
- Brown 图像不启用成像圆 mask

## 复现缺口

`isat_extract` / `isat_match` 不读相机模型。圆形鱼眼黑边仍可能出 SIFT 特征。

## 要改的文件

- `src/cli/isat_extract.cpp`
- `src/cli/isat_match.cpp`，匹配阶段需要二次过滤旧特征文件
- `src/algorithm/modules/extraction/` 中特征保留逻辑
- `src/cli/project_loader.h`：从 `images_all.json` 取模型、成像圆或由内参推导有效 mask
- `src/cli/isat_sfm.cpp`：extract 阶段把 `images_all.json` 传给提取器

## 步骤

1. 定义每张鱼眼图的有效像素 mask：成像圆内，且 `pixel_to_bearing` 成功。
2. 提取后丢弃 mask 外特征。坐标仍是原图像素。
3. 匹配阶段若仍可能读到旧特征文件，再过滤一次圆外点，并丢掉对应匹配。
4. 无成像圆输入时，可用图像边界内且反投影成功的像素作为保守有效域，并在日志里标明这是估计值。
5. `isat_extract` 增加 `--image-list`。独立运行且未提供清单时保持现状。
6. Brown 图像跳过该 mask。

## 测试

```bash
cmake --build build --target isat_extract isat_match -j$(nproc)
# 合成圆形鱼眼：圆外人工特征必须被去掉
# Brown 提取数量与位置回归
ctest --test-dir build --output-on-failure
```

至少覆盖：

- 圆形鱼眼：圆外点不进入 `.isat_feat`
- 全画幅鱼眼：四角若反投影失败则丢弃
- 旧特征文件进入 match 时，圆外匹配被去掉
- Brown 提取结果回归

## 验收

- 圆外点不进入 `.isat_feat` / `.isat_match`
- 提取仍在原图像素坐标
- Brown 路径无行为变化

## 完成后回写

- `docs/design/pipeline.md` extract 小节
- `docs/design/data.md` 特征文件说明，若 mask 写入了可选字段
- `docs/design/fisheye.md` 第 12 节
- `docs/design/fisheye-tasks/README.md` 中 T03 状态
