# ETH3D 原始畸变影像检查

检查时间：2026-12-29（Asia/Shanghai）

## 检查范围与证据

只检查本机已归档的 ETH3D 根目录和本项目既有组织目录，没有全盘递归扫描，也没有发起下载：

- `/home/recon/vrdata2/000_open_datasets/ETH3D/`
- `/home/recon/vrdata2/000_open_datasets/ETH3D/wai_eth3d/`
- `/home/recon/data/00scene/sfm/eth3d/raw/`

针对上述数据根查找 `dslr_calibration_jpg/`、`dslr_calibration*/`、`distorted/`、`calibration*/cameras.*`，以及合理归档路径中的 `.7z` / `.zip` 原始包，均未找到原始 DSLR/畸变影像与匹配标定。`wai_eth3d` 下的 13 个 `scene_meta.json` 是当前本机可用场景来源；逐帧位姿与内参标记为 WAI 导出的 `PINHOLE`，没有畸变系数字段。对应图像路径、图像字节/格式/尺寸和 SHA-256 见本目录 `input-manifest.json`。

本机可用的 ETH3D 脚本支持 `isat_sfm --strategy calibrated --camera ...`，但没有与任何原始畸变影像匹配的官方标定相机文件，因此不能构成有效对照。也没有把 WAI PINHOLE 图像错误当作原始畸变数据。按任务条件，本次不下载额外数据；默认流程与已知内参的原始畸变图对照未执行。
