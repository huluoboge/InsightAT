# ETH3D 第二批场景：`feature/pinhole` 当前 SHA 回归记录

日期：2026-12-29（Asia/Shanghai）
目标分支：`feature/pinhole`
目标提交：`c7bca9551874232a951e2cb53ea6622351e4e3fe`（[PR #36](https://github.com/huluoboge/InsightAT/pull/36) 合并后的 `feature/pinhole`）

## 范围与口径

本次按当前 `feature/pinhole` 提交重新评测此前未覆盖的 ETH3D/WAI `delivery_area` 与 `terrains`。评测复用 recon 上已有数据，未重复下载；所有成功运行的二进制均在目标提交上构建。2026-10 的 ETH3D `13/13` 来自非目标代码，明确不计入本轮成绩。

输入位姿来自 WAI 转换所得 `scene_meta.json` 中的 `camera_to_world`，SfM 命令未将其作为输入。它是外部 SfM 参考位姿，不是独立测量的相机 GT；下文精度一律称“对外部参考位姿的 Sim(3) 对齐误差”，不得解释为独立 survey GT 精度。

本轮未将 MH_05 纳入主成绩，也没有开展航拍评测。此前航拍候选未能通过严格 TLS/服务访问取得：ISPRS 官方分享源 TLS 证书链验证失败，EuroSDR Zenodo API 返回 403；没有绕过证书、下载或传输未经验证的数据。因此本报告只覆盖两组地面近景数据，不支持航拍泛化结论。

## 数据与构建

数据源为 `/home/recon/vrdata2/000_open_datasets/ETH3D/wai_eth3d/{delivery_area,terrains}`。完整逐图路径、SHA-256、尺寸、格式、字节数、相机内参、影像有序列表哈希及场景元数据哈希见 [输入清单](evidence/input-manifest.json)。清单 SHA-256 为 `2fbc155affd1a5a05c6525af4eccc88b24e512bb626cbed4b91cde777d90c213`。

| 场景 | 图像数 | 图像总字节数 | 有序影像列表 SHA-256 | `scene_meta.json` SHA-256 |
|---|---:|---:|---|---|
| `delivery_area` | 44 | 529,550,276 | `c65ca59d1295e9bbd788aa3b3c3468d53b5d3050f0e1d28d99d4d7f584f33a18` | `b4208b0de21b4ee97ef078efe3d016d4898fd1cf276907ba06821bbb8ec004c4` |
| `terrains` | 42 | 467,387,571 | `ebf4d22dfb785193da68fe374e1fba34b5848fe2d694f08ca79a3e3a8004af1f` | `665251afaedf5038beb59119e3259beac7e34b34fe773391108f84474f3ff2fc` |

两场景均为 PINHOLE、metric 标注，且相机参考位姿条目分别与 44、42 张输入图像完整对应。`delivery_area` 含大量重复金属门板；`terrains` 包含地形浮雕及走廊等变化结构。

目标代码在 recon Linux 上以 Release 配置构建，GCC `/usr/bin/c++`、CUDA Toolkit 12.8；启用 `INSIGHTAT_ENABLE_SIFTGPU=ON`、`SIFTGPU_ENABLE_CUDA=ON`，CUDA architectures 为 `60-virtual;61-virtual;70-virtual;75-virtual;80-virtual;86-virtual;89-virtual;90-virtual;120-virtual`，`WITH_BENCHMARK=OFF`。先执行 `cmake --build build --target isat_sfm -j4`，随后执行完整增量构建 `cmake --build build -j4`，因为辅助 CLI 必须与主程序版本一致。逐行构建输出见 [build.log](evidence/build.log) 与 [build-all.log](evidence/build-all.log)。

目标二进制 SHA-256：`isat_sfm` `3cf3c5e9abd726ea5e1ae04c4caeadd44f7ce67b2c9accedd0a0025d35ddd911`；`isat_extract` `d5d623ef27a0559ecf1c5bdba72574386d14a67cf57252f30e1fe06fe85a113d`；`isat_match` `15feb4f541602ff7d6089dd758bc39df38843b56ee8eb771cd4451bae6df6ad8`；`isat_tracks` `1741e94a13542b1f66fbc114875d587f39d6e25faa839cb2c349e229105c9393`。

## 执行命令与过程

资源保护启动器的源码快照及四次成功 run 的精确命令、环境变量、输入根路径、独立输出路径、完整评估命令和 runner 实际 argv 原样保存在 [原始执行记录](evidence/source-README.md) 与 [启动器](evidence/run_with_resource_guard.py)。保护线为进程树 RSS 10 GiB、`MemAvailable` 12 GiB、`/home` 可用空间 20 GiB、`/tmp` 可用空间 5 GiB；运行中未触发保护停止。每个 run 的详细 RSS/内存/磁盘采样位于对应的 `evidence/runs/<scene>-<run>/resource-usage-*.csv`，摘要 JSON 记录启动结束时刻、退出状态和各项最低余量。各阶段未四舍五入的计时见同目录 `artifacts/sfm_timing.json`。

首次 `delivery_area-r1` 在 extract 阶段约 3.1 秒后失败：当时只单独重建了 `isat_sfm`，工作树中的旧 `isat_extract` 不支持该版本传入的 `--image-list` 参数，退出码为 1。失败不是场景 SfM 结果，不计注册率。完整失败输出保存在 [runner 日志](evidence/runs/delivery_area-r1/runner-delivery_area.log) 与 [SfM 日志](evidence/runs/delivery_area-r1/artifacts/isat_sfm.log)。随后全量增量构建，重跑 `delivery_area` 成功。此次修复是构建产物版本不一致的处理，并非源码变更。

## 回归结果

成功运行的完整墙钟时间来自资源保护器；RSS 为进程树观测峰值。位置及旋转指标均为对上述外部参考位姿进行 Sim(3) 对齐后的 RMSE。

| 场景 / run | 本地时间（+08:00） | 墙钟 | 注册率 | 外部参考位置 RMSE | 外部参考旋转 RMSE | 峰值 RSS | 退出 |
|---|---|---:|---:|---:|---:|---:|---:|
| `delivery_area-r2` | 20:40:27–20:46:25 | 357.5 s | 44/44（100%） | 0.039712 m | 0.136961° | 1.76 GiB | 0 |
| `terrains-r1` | 20:47:18–20:52:41 | 320.8 s | 42/42（100%） | 0.005612 m | 0.218309° | 1.80 GiB | 0 |
| `terrains-r2` | 20:52:48–20:58:09 | 320.5 s | 42/42（100%） | 0.005731 m | 0.217910° | 1.76 GiB | 0 |
| `terrains-r3` | 20:59:07–21:04:28 | 320.3 s | 42/42（100%） | 0.005675 m | 0.217114° | 2.09 GiB | 0 |

`terrains` 三次运行均为 42/42 注册；位置 RMSE 中位数 / 范围为 0.005675 m / 0.005612–0.005731 m，旋转 RMSE 中位数 / 范围为 0.217910° / 0.217114–0.218309°。完整 JSON 和逐图估计、参考、对比 CSV 均按 run 保存于 `evidence/<scene>-<run>/evaluation/`；上述数值不应脱离其外部 SfM 参考口径引用。

阶段计时分别逐次保存在每场每次 run 的 `artifacts/sfm_timing.json`。例如 `delivery_area-r2` 的 seed-eval 为 248.907 s、incremental SfM 为 90.957 s；`terrains-r1` 对应为 221.862 s、84.786 s。计时文件里存在两个独立的 `extract` 项，归档保留其原始条目，没有合并或改名。其余运行阶段、精确时间和完整采样序列应以归档文件为准。

## 证据目录

- [逐图输入 manifest 与哈希](evidence/input-manifest.json)
- [原始评测说明、精确命令和输出路径索引](evidence/source-README.md)
- [资源保护启动器快照](evidence/run_with_resource_guard.py)
- [首次单目标构建日志](evidence/build.log)；[全量增量构建日志](evidence/build-all.log)
- 首次失败：`evidence/runs/delivery_area-r1/`
- 成功运行：`evidence/runs/delivery_area-r2/`、`evidence/runs/terrains-r1/`、`evidence/runs/terrains-r2/`、`evidence/runs/terrains-r3/`
- 每个成功 run 的 `runner-*.log`、RSS 轨迹 CSV、资源摘要 JSON，以及 `artifacts/` 内的 SfM 日志、分阶段计时、运行 JSON、位姿和图像索引。
- 评估结果：`evidence/delivery_area-r2/evaluation/`、`evidence/terrains-r1/evaluation/`、`evidence/terrains-r2/evaluation/`、`evidence/terrains-r3/evaluation/`。
- [归档文件 SHA-256 校验列表](evidence/SHA256SUMS)；不含自身，便于检查归档未被静默改写。
- 原始完整重建工程输出（包含 work 数据）仍位于 `/home/recon/data/eth3d-prj/feature-pinhole-c7bca955-second-batch/`，体积较大，未复制到仓库。

## 同日航拍样本获取后续（不计入 ETH3D 成绩）

ETH3D 运行结束后，另行取得 HEIG-VD Geomatics 的 [SCOP 数据集](https://huggingface.co/datasets/heig-vd-geo/scop-datasets)，固定 revision 为 `5f7d2055e75981d829a7bfa5b11b5399d1bbf521`，子目录 `datasets/drone_heig_2019`。下载通过 Python 默认 TLS CA/主机名校验完成；此输入不属于上文任何 ETH3D run，也没有运行 SfM 或产生航拍精度成绩。完整本机来源、逐文件 SHA-256、下载元数据、观测拆分和传输清单保存在 `/tmp/insightat-second-batch/aerial-pilot/`；5090 输入包的 manifest 位于 `/tmp/insightat-second-batch/aerial-pilot/input/MANIFEST.json`。

样本包含 32 张 5472×3648 原图，合计 280,235,884 bytes；逐图 SHA-256 与固定 revision 的 LFS SHA-256 一致。根据实际的 206 条像素观测，拟定控制点 `{101, 200, 201, 303, 305, 400, 402, 405}` 的 8 个 ID 与 hold-out CP `{102, 103, 104, 105, 106, 107, 108, 203, 204, 205, 206, 207, 208, 209, 210, 300, 301, 302, 304, 401, 403, 404}` 的 22 个 ID 不相交，且每个点均有 3–9 条图像观测。坐标文件中的点 100 无像素观测且与点 206 重复，排除。观测覆盖 31/32 张影像，`EB-02-00761_0101_0075.JPG` 没有检查点观测。

航拍试验口径与 ETH3D 不同：SfM 输入不含地面点坐标；仅 8 个控制点坐标可用于最终 similarity 对齐，22 个 hold-out 坐标不参加重建、对齐或参数调优，只用于独立检查误差。`opk.txt` 是以地面点为控制进行的 Metashape 调整产物，保留作来源材料但完全排除为独立位姿真值。该数据没有正式内参/畸变标定，未来运行须标记为自标定/近似初值测试，而非已知内参评测。全部 32 个原图分片已上传至 `jones-5090:/tmp/insightat-second-batch/aerial-pilot/input/`。5090 worker 报告其目标机本地完整性校验通过：46 个文件齐全且 SHA-256 通过，32 张图像尺寸与字节数正确，8/22 点位拆分哈希一致。输入包 `MANIFEST.json` 的 SHA-256 为 `c5acf968ee2905208ccafc378a896e096982f2a41c394c59d6ccd3611578a654`，`POINT_SPLIT.json` 为 `107f9dc920d3b26e579ed08a109114b64b9d06435423508ac654cabf6c65fc9f`；本机文件清单为 `input/TRANSFER-SHA256SUMS`。recon 后续通过相同 2224 端口回连时在 SSH 密钥交换前被断开，未能取回 worker 的校验日志；这是 recon 侧诊断限制，不代表目标端校验失败。数据尚未运行 SfM；pilot 结束后再补入最终评测设置、hold-out 误差和一手清单/日志引用。当前仍不得将该数据列入 ETH3D 成绩。获取、下载和传输一手记录见本机 `/tmp/insightat-second-batch/aerial-pilot/README.md`、`SOURCE-SHA256SUMS`、`transfer.log`、`transfer-parallel.log` 与 `transfer-image-shard-*.log`；pilot 产物和评测日志待 worker 完成后补档。
