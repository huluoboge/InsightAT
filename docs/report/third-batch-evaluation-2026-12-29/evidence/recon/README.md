# ETH3D 第三批本地场景评测

- 执行日期：2026-12-29（Asia/Shanghai）
- 代码：`feature/pinhole`，`89fb31ef03fc309cff9bab7780ae42b0fcde09d8`
- 场景数：本机 13 个 WAI 场景；本批新测 11 个场景，另给 `delivery_area` 增加两次重复。
- 本批运行：17 次；完整且有效：11 次。
- 输入：454 张图；逐图路径、SHA-256、尺寸、字节与场景 GT 数见 `input-manifest.json`。
- 不含：原始影像和特征缓存；归档的是命令、日志、位姿/图像索引、阶段时间、评估与资源采样。

## 结果

| 场景/run | 注册 | 墙钟 s | 流水线 s | 峰值 RSS GiB | 位置 RMSE m* | 旋转 RMSE °* | 判定 / 重试原因 |
|---|---:|---:|---:|---:|---:|---:|---|
| `delivery_area-r2` | 44/44 | 357.500 | 357.383 | 1.755 | 0.039712 | 0.136961 | 第二批基线（SHA `c7bca9551874232a951e2cb53ea6622351e4e3fe`）；原始证据随本目录归档，未重跑 |
| `courtyard-r1` | 38/38 | 244.989 | 244.661 | 2.039 | 0.071560 | 0.310504 | 完整 |
| `electro-r1` | 42/45 | 315.580 | 315.419 | 1.918 | 0.395194 | 2.646957 | undistorted image count=42; registered/common poses=42/45；未注册: DSC_9290.png, DSC_9291.png, DSC_9298.png |
| `electro-r2` | 42/45 | 307.253 | 307.133 | 2.021 | 0.395206 | 2.646944 | undistorted image count=42; registered/common poses=42/45；未注册: DSC_9290.png, DSC_9291.png, DSC_9298.png |
| `electro-r3` | 42/45 | 316.251 | 315.945 | 2.089 | 0.395193 | 2.646953 | undistorted image count=42; registered/common poses=42/45；未注册: DSC_9290.png, DSC_9291.png, DSC_9298.png |
| `facade-r1` | 76/76 | 190.994 | 190.825 | 1.880 | 0.460238 | 0.970944 | 完整 |
| `kicker-r1` | 30/31 | 120.316 | 119.127 | 1.524 | 0.018533 | 0.339246 | undistorted image count=30; registered/common poses=30/31；未注册: DSC_6487.png |
| `kicker-r2` | 30/31 | 105.734 | 105.600 | 1.715 | 0.018533 | 0.339246 | undistorted image count=30; registered/common poses=30/31；未注册: DSC_6487.png |
| `kicker-r3` | 30/31 | 104.990 | 104.871 | 1.975 | 0.018533 | 0.339246 | undistorted image count=30; registered/common poses=30/31；未注册: DSC_6487.png |
| `meadow-r1` | 15/15 | 35.761 | 35.615 | 1.385 | 0.131337 | 2.243166 | 完整 |
| `office-r1` | 26/26 | 73.633 | 73.515 | 1.747 | 0.009742 | 0.340710 | 完整 |
| `pipes-r1` | 14/14 | 18.137 | 17.975 | 1.288 | 0.004975 | 0.273399 | 完整 |
| `playground-r1` | 38/38 | 170.326 | 170.178 | 2.237 | 0.004570 | 0.109583 | 完整 |
| `relief-r1` | 31/31 | 166.372 | 166.225 | 1.190 | 0.009439 | 0.308024 | 完整 |
| `relief_2-r1` | 31/31 | 202.806 | 202.684 | 1.411 | 0.007543 | 0.294378 | 完整 |
| `terrace-r1` | 23/23 | 90.624 | 90.480 | 2.063 | 0.019420 | 0.325173 | 完整 |
| `delivery_area-r3` | 44/44 | 352.932 | 352.808 | 1.633 | 0.039508 | 0.138630 | 完整 |
| `delivery_area-r4` | 44/44 | 368.446 | 368.334 | 1.843 | 0.039657 | 0.137793 | 完整 |

\* 以上精度为与 WAI 外部 SfM 参考位姿的 Sim(3) 对齐误差，不是独立测量相机位姿 GT 误差。

## 口径与方法

- 所有当前结果均基于 `feature/pinhole` 目标 SHA；2026-10 的 13/13 旧跑使用非目标代码，不计本批。
- `delivery_area-r2` 是先前 `c7bca9551874232a951e2cb53ea6622351e4e3fe` 上的成功基线；当前 HEAD `89fb31ef03fc309cff9bab7780ae42b0fcde09d8` 与该基线之间仅有文档路径变化，产品源码与四个已核对 CLI 二进制哈希相同。该历史运行被复用作比较，不算成本批新运行。
- 评测配置沿用上一轮：独立输出目录，`isat_sfm -i <scene>/images -w <scene>/work --undistort --binary`，默认策略/默认内参细化行为，不传外部位姿或 GT。
- 场景初次不完整、退出非零、稀疏模型/去畸变输出不完整、位姿注册不足、外部参考评估无效，或位置 RMSE >1 m / 旋转 RMSE >10° 时，按计划追加两次重跑。阈值只用作明显异常的触发条件，不代表精度接受标准。
- `delivery_area-r3` 和 `delivery_area-r4` 是在第二批成功的 `delivery_area-r2` 之外追加的两次重复；只有追加运行异常时再做额外恢复重跑。
- RSS、`MemAvailable`、`/home` 和 `/tmp` 每秒采样；达到 10 GiB 进程树 RSS，或可用内存/磁盘空间低于 12 GiB / 20 GiB / 5 GiB 时，守护器终止当前进程组。
- 17 次当前批次运行的实测极值：峰值进程树 RSS 2.24 GiB （playground-r1）；最低 MemAvailable 25.51 GiB （kicker-r2）；最低 `/home` 可用 69.17 GiB （delivery_area-r4）；最低 `/tmp` 可用 6.76 GiB （facade-r1）。 没有触发资源保护停止。
- `scene_meta.json` 中的 WAI pose 是另一个 SfM 的输出，并非独立测量 GT；误差列不得称为独立精度。

## 构建和原始影像对照

- 环境与二进制哈希见 `build-and-host-info.txt`；目标 SHA 相对第二批 SHA `c7bca9551874232a951e2cb53ea6622351e4e3fe` 的 `src/` 无差异，增量构建退出码 0。
- `distortion-input-audit.md` 记录了有限范围的数据检查：没有找到本地原始畸变图与匹配标定，因此未做 default/known-intrinsics 畸变对照；WAI PINHOLE 图未冒充原始畸变图。

## 一手证据目录

- `build-check.log`、`build-and-host-info.txt`、`revision-context.txt`：当前代码、构建环境、版本差异和工作区状态。
- `input-manifest.json`：13 个本地场景全部逐图输入哈希及 GT/元数据清单。
- `run-plan.json`、`orchestrator.log`、`run-status.json`：运行顺序、完整命令、状态和重试决策。
- `runs/<scene>-<run>/`：完整命令、SfM 日志、阶段 timing、位姿/图像索引、外部参考评估、RSS/内存/磁盘轨迹和资源摘要。
- 主 SfM 输出只保留在 `/home/recon/data/eth3d-prj/feature-pinhole-89fb31ef-third-batch/`，不会复制原图或特征缓存。

以上完整汇总结构化副本为 `summary.json`；本目录 `SHA256SUMS` 覆盖归档文件（不含其自身）。
