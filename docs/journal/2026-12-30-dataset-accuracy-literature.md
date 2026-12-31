# 公开数据集精度文献记录

日期：2026-12-30。

为后续精度对照，检索了 TUM RGB-D `fr1_xyz`、`fr1_desk`、`fr1_room`，TUM-VI `room1`、`room2`、`room4`、`room6`，EuRoC 和 ETH3D 上已发表方法的精度数字。每条数字都保留论文标题、年份、表号或页码和链接。找不到原文表格的写“未找到”，没有补数字。

完整记录见 [`docs/report/dataset-accuracy-literature.md`](../report/dataset-accuracy-literature.md)。

口径没有合并。TUM RGB-D 官方 ATE 是刚体对齐后的平移 RMSE；单目论文常用 Sim(3)。TUM-VI 的 ATE 是 SE(3)。ORB-SLAM3 纯单目用 Sim(3)，其余用 SE(3)。ETH3D high-res 官方榜是点云 accuracy，不是位姿 RMSE。

对照只引用当前 `main` 文档里已有的项目数字。VINS-Mono TRO 2018 原表单元格未能读出，DSO 和 LDSO 的 EuRoC 原文只有图。
