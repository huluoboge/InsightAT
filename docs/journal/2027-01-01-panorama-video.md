# 全景视频第一切片

2027-01-01。本文记录有序等距柱状帧接入原生 `--video` 之后的公开集结果。完整表格见 [全景视频第一切片公开实验](../report/panorama-video/README.md)。

静图全景算法继续暂停。默认 SIFT 和门槛 100/30 保持不变。

## 做了什么

从 `origin/main` 拉出 `feature/panorama-video`。`--video` 接受一台 2:1 等距柱状相机后，即使带 `--camera` 也保持默认球面策略，后处理保持关闭。针孔和鱼眼视频路径不变。

随后在 TartanAir `OldTownSummer-easy-P000` 的扁平 `images/` 上跑 `--video`，再跑 PanoCity 前 48 帧。比较前分别做了 TartanAir 的 NED / −90° 转换，以及 PanoCity 的 OpenCV camera-to-world 转换。

## 结果

TartanAir 注册 50/50，转换后旋转中位数 0.244°，ATE 中位数 2.18 mm。视频入口没有把这条短基线轨迹做坏。

PanoCity 注册 48/48，但姿态不可用：旋转中位数 152.7°，ATE 中位数 47.6 m。几何只保留了 13 对。最终 BA 数值失败，相机中心发散。相邻基线约 5.11 m。

## 限制

第一切片只验证入口、时序 SIFT 和默认球面 SfM。PanoCity 的失败说明约 5 m 基线的真实街景还不能靠当时的关键帧路径交出可用位姿。后续保存相对位姿生长见 [全景视频保存相对位姿生长](2027-01-01-panorama-video-relative-pose.md)。球面跟踪和逐帧定位仍未做。
