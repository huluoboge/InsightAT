# 第三批双机 SfM 评测与诊断

日期：2026-12-29（Asia/Shanghai）

## 目标与边界

在 PR #37 合并后的 `feature/pinhole` SHA
`89fb31ef03fc309cff9bab7780ae42b0fcde09d8` 上完成第三批扩展评测。recon 负责 ETH3D/WAI
本地剩余场景，5090 负责 HEIG-VD 航拍、DTU 与低成本 stereo vault。只整理评测和文档，
未修改产品源码、默认值或合并 `main`。

完整逐场景矩阵、误差诊断、失败解释、限制和计算细节见
[第三批双机 SfM 评测报告](../report/third-batch-evaluation-2026-12-29/README.md)；
原始轻量材料见报告中的 `evidence/recon/`、`evidence/5090/`。

## 结果摘要

- recon 完成 17 次当前批运行，11 次完整注册。11 个此前未测 ETH3D 场景各运行一次，
  `electro` 与 `kicker` 各重复两次，`delivery_area` 在已有成功基线外追加两次。
- `electro` 三次为 42/45，漏 `DSC_9290.png`、`DSC_9291.png`、`DSC_9298.png`；
  `kicker` 三次为 30/31，漏 `DSC_6487.png`。日志能确认最终去畸变输出张数和匹配统计，
  但没有逐影像拒绝原因；不可把相关匹配对失败直接归因给漏图。
- 将第二批 `delivery_area`、`terrains` 基线并入后，ETH3D 13 场参考位姿误差范围为
  位置 RMSE 0.004570–0.460238 m、旋转 RMSE 0.109583–2.646957°。这些是对外部 SfM
  位姿的 Sim(3) 对齐误差，不是独立测量相机 GT；基线源 SHA 与当前 SHA 间只有文档变化。
- HEIG-VD Yverdon 32/32 注册，12 个独立 CP 的平面/垂直/3D RMSE 为
  0.0780/0.6737/0.6782 m。早前 `drone_heig_2019` 的 22 CP 事后分析出现中心偏负、
  外围偏正的碗状高程趋势；全固定内参诊断显著降低垂直 RMSE 和径向项，但不是正式
  标定对照，也不能隔离单个内参参数。
- DTU scan1/scan6 默认与 fixed rectified intrinsics 对照均 49/49；固定内参使 41 个
  hold-out 的位置 RMSE 从 1.135/0.978 mm 降至 0.745/0.693 mm，平均旋转误差从
  0.634/0.613° 降至 0.092/0.078°。
- Stereo vault 没有初始化。低估焦距被 focal-from-geo 钳在 856.8 px 下限，使 61 个
  跨相机候选的中位三角化角小于最低 10°门限；同相机候选则因有效轨迹不足被筛掉。
- 航拍 Sim(3) 评估的行/列向量旋转方向已修正；这是评估脚本错误，不是产品问题。
  DTU 首次评估另由影像扩展名正则导致假性缺失，也在原模型上离线修正。

## 保留的限制

ETH3D `scene_meta.json` 外部 SfM 位姿不是独立测量 GT；HEIG-VD 图像没有正式内参/畸变
标定；Metashape 调整值也不等同实验室标定。第三批不包括 MH_05 主成绩，且仍未完成
ISPRS Dortmund 多相机/UAV+地面整块航摄、带独立真值的静态鱼眼、ETH3D 原始畸变图的
默认/已知内参同景对照、Yverdon 重复和高程空间模型诊断。Stereo vault 的受控 pair
实验只到双视图初始化，不构成全场重建结果。2026-10 的 ETH3D 13/13 使用非目标代码，
不计入当前结果。

## 归档与索引

两台机器的一手证据归档在报告 `evidence/` 下，包含运行命令、逐图清单及哈希、配置、
构建信息、日志、阶段时序、RSS/GPU 采样和评估 JSON/CSV；不含原图或特征缓存。合并
`SHA256SUMS` 覆盖两份归档中的 713 个文件且校验通过。评测范围未覆盖之处继续列在
[`docs/todo/2026-12-29-pinhole-evaluation.md`](../todo/2026-12-29-pinhole-evaluation.md)，
不能以本批结果代表完整验证矩阵。
