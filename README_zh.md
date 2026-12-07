# InsightAT

[![DOI](https://zenodo.org/badge/1169840859.svg)](https://doi.org/10.5281/zenodo.20042104)

InsightAT 是开源、全自动、易用的 SfM 稀疏重建工具——把影像文件夹交给它，就能完成重建，少调参、易上手。空中三角测量是它的一个应用场景。

**项目主页：** [huluoboge.top/InsightAT](https://huluoboge.top/InsightAT/) · **[English](README.md) | 简体中文**

支持平台：**Ubuntu 22.04 / 24.04** 与 **Windows**，**CUDA 12.8**。默认构建为纯 CLI（`isat_*`）。

Release 下载文件名规则见 [packaging/RELEASE_ASSETS.md](packaging/RELEASE_ASSETS.md)（`cli` / `sfm-gui`）。Viewer 已包含在 GUI 包中。

## 技术现状

- [English](docs/TECHNICAL_STATUS_EN.md)
- [简体中文](docs/TECHNICAL_STATUS.md)

## 快速开始

### 本地编译（Linux）

```bash
git clone --recurse-submodules https://github.com/huluoboge/InsightAT.git
cd InsightAT
./packaging/linux/build.sh
# 产物：./build/isat_*
```

完整打包说明（AppImage、deb、Docker、Windows zip）见 [packaging/README.md](packaging/README.md)。

### 发布镜像（Docker）

Ubuntu 22.04 + CUDA 12.8，含 GPU BA（cuda-ba；Ceres + cuDSS 回退）：

```bash
./packaging/docker-build.sh run
# → ./build-appimage/*.AppImage
# → ./build-deb/*.deb
```

CUDA 12.4 及以上版本可用时，增量 BA 优先使用内置 `cuda-ba` backend
（FP32 + CUDA Graph）；GPU backend 无法运行时回退到 Ceres。克隆时请初始化
submodule；不满足 CUDA 条件的构建仍使用 Ceres。

### 使用说明

重建主程序为 `isat_sfm`：

- `-i` 图片目录（支持子目录；不同相机建议分目录）
- `-w` 工作目录

成果在 `working_dir/incremental_sfm`。

```bash
isat_sfm -i /data/images -w /data/work
```

### Release 安装包

```bash
# 桌面包：GUI + Viewer + CLI 运行时
./InsightAT-*-linux-x86_64-ubuntu22.04.AppImage
```

[下载说明](packaging/RELEASE_ASSETS.md)列出了 Ubuntu 22.04 和 24.04 各自的 deb 和 AppImage，以及 Windows ZIP。每个包都包含 GUI、Viewer 和 CLI。

## 开源协议

MIT 许可证

版权所有 (c) 2026 胡洋

## 引用

```bibtex
@software{hu2026insightat,
  author = {Hu, Yang},
  title = {InsightAT: Simple Automated SfM},
  year = {2026},
  doi = {10.5281/zenodo.20042104},
  url = {https://github.com/huluoboge/InsightAT}
}
```
