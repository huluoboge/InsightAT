# 全景静图公开实验记录

2026-12-31。本文只整理公开集上已经做过的等距柱状全景实验，不改默认 SIFT，不改门槛 100/30。

完整表格和姿态结论见 [全景静图公开实验](../report/panorama-public-experiments/README.md)。

## 做了什么

在 `feature/panorama` 尖端 `5677d165` 上，默认路径保持 SIFT。仓库外依次核对了方案 B、EDM、SCCM、SIFT+LightGlue 和 PanoVGGT。公开数据只用 TartanAir V2 和 Bath Matterport3D 360 RGBD。

## 结果

默认 SIFT：TartanAir easy 和 winter 都是 50/50，姿态可用；Bath 注册 12/33，已注册子集可用。

回退里，方案 B 把 Bath 做到 30/33，但影像 11 和 29 约偏 85°–88°。SIFT+LightGlue 在 TartanAir 上可用，Bath 注册 25/33，且没有注册 11 和 29。SCCM 没有注册完全部 TartanAir，Bath 姿态错误。EDM 只做到对级，Bath 对级没有通过。PanoVGGT 在 TartanAir 上可用，Bath 相对旋转中位数 12.35°；再用 3° 筛 SIFT 后只注册 3 张。

## 限制

注册数升高不等于姿态可用。Bath 发布位姿是天空盒对齐结果。这些回退现在不能用。默认 SIFT 和门槛 100/30 保持不变。
