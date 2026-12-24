# 2026-12-24 鱼眼成像圆外特征屏蔽

## 目标

完成 T03：SIFT 仍在原图提取。圆形鱼眼的圆外黑边、裁切无效区和反投影失败像素不得进入特征和匹配。Brown 路径保持原行为。

## 当时的问题

`isat_extract` / `isat_match` 不读相机模型。圆形鱼眼黑边仍可能出 SIFT 特征。默认匹配实现是 cascade-gpu，只改 `isat_match` 挡不住默认流水线。

## 决定

1. 有效像素定义为：图像边界内，若给出成像圆则还要在圆内，并且 `pixel_to_bearing` 成功。
2. 无成像圆时用边界加反投影成功作为保守有效域，日志标明这是估计值。
3. `isat_extract` 增加 `--image-list`。给出清单后，在坐标还原到原图像素之后、NMS 之前丢掉 mask 外特征。独立运行且不给清单时保持原行为。
4. 匹配阶段读取旧 `.isat_feat` 时再过滤一次，匹配后再按原图像素丢掉圆外对应。压缩后的匹配下标还原为原始特征编号。
5. `isat_sfm` 的 extract / match / retrieval 都传入 `images_all.json`。默认 cascade-gpu 和 CPU cascade 同样接入。
6. Brown 与全景跳过 mask。不改默认几何、CUDA geo、两视图或三角化。

## 验证

- `cmake --build build --target isat_extract isat_match isat_cpu_cascade_hashing_match isat_gpu_cascade_hashing_match -j$(nproc)` 成功。
- `FisheyeFeatureMaskTests` 6/6 通过。
- 合成圆形鱼眼：带 `--image-list` 的提取后圆外特征为 0；不带清单时圆外特征仍在。旧特征进入 `isat_match` 和 cascade-gpu 后，匹配端点都在圆内，且 `indices` 仍指向原始特征。
- 全画幅、无成像圆、小焦距：四角反投影失败点被丢掉，日志标明估计有效域。
- Brown 提取带与不带 `--image-list` 的特征数量相同，排序后坐标完全一致。提取顺序本身对 GPU SIFT 并不稳定。
- 完整 CTest 25/25 通过。

## 留下的限制

- 独立运行提取或匹配时，不给 `--image-list` 仍不会启用 mask。
- cascade 的全局均值描述子仍可能读到未过滤的旧特征文件；匹配本身会再过滤。
- 默认几何仍不是鱼眼模型几何。T09/T10 再切。
