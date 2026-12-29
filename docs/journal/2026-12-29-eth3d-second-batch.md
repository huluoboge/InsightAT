# ETH3D 第二批场景当前 SHA 回归与证据归档

日期：2026-12-29（Asia/Shanghai）

按用户更正，以 `feature/pinhole` 提交 `c7bca9551874232a951e2cb53ea6622351e4e3fe` 回归 `delivery_area` 与 `terrains`。只使用 recon 主 checkout，复用既有 ETH3D/WAI 数据，未合并 `main`、未改源码或默认参数。详细配置、清单、命令、原始日志、完整时序/RSS 轨迹及逐图评估见[第二批评测报告](../report/eth3d-second-batch-2026-12-29/README.md)。

旧的 2026-10 ETH3D `13/13` 结果来自非目标代码，不计入本轮。当前 SHA 上 `delivery_area` 成功注册 44/44，完整运行 357.5 秒、峰值进程树 RSS 1.76 GiB；`terrains` 三次均为 42/42，运行约 320.3–320.8 秒，峰值 RSS 1.76–2.09 GiB。精度数字与测量真值不可混淆：WAI `scene_meta.json` 是外部 SfM 转换结果而不是独立测量相机位姿 GT，故评估只报告相对该外部参考的 Sim(3) 对齐误差。

第一次 `delivery_area` 尝试因仅构建主 SfM 可执行文件、残留旧版特征提取 CLI 不识别 `--image-list`，在 extract 阶段失败；之后在同一提交完整增量构建并成功重跑。失败与修复证据均保留在报告目录。

航拍输入在当日早先预检中因 ISPRS 分享站严格 TLS 校验失败、EuroSDR Zenodo API 返回 403 而未取得。之后用户提供了固定 revision 的 HEIG-VD Geomatics 航拍数据集；已按默认 TLS 校验下载并完成逐图 SHA/尺寸及 GCP/hold-out 观测覆盖核验，32 张原图的四个传输分片也已完成上传至 5090 的 `/tmp/insightat-second-batch/aerial-pilot/input/`。5090 worker 报告其目标机本地检查确认 46 个文件齐全且 SHA-256 通过、32 张图像尺寸和字节数正确、8/22 点位拆分哈希一致。recon 后续通过同一用户指定端口 2224 回连时在 SSH 密钥交换前被关闭，未能取回 worker 校验日志；该 recon 侧诊断失败不推翻目标机本地校验通过。航拍数据尚未运行 SfM，不属于 ETH3D 成绩；pilot 完成后再补入最终评测设置、hold-out 误差和所有一手清单/日志引用。航拍口径明确排除 Metashape 的 `opk.txt` 位姿，8 个 GCP 仅用于最终 similarity 对齐，22 个 hold-out CP 只用于独立检查；因无正式内参/畸变标定，未来须标记为自标定/近似初值测试。
