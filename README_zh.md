# InsightAT

[![DOI](https://zenodo.org/badge/1169840859.svg)](https://doi.org/10.5281/zenodo.20042104)

InsightAT 是开源、全自动、易用的 SfM 稀疏重建工具——把影像文件夹交给它，就能完成重建，少调参、易上手。空中三角测量是它的一个应用场景。

**项目主页：** [huluoboge.top/InsightAT](https://huluoboge.top/InsightAT/) · **[English](README.md) | 简体中文**

支持平台：**Ubuntu 22.04 / 24.04** 与 **Windows**，**CUDA 12.8**。默认构建为纯 CLI（`isat_*`）。

Linux 发布一个集成桌面 AppImage；Windows 发布一个集成桌面 zip。两者都包含 GUI、Viewer 和 CLI。见 [packaging/RELEASE_ASSETS.md](packaging/RELEASE_ASSETS.md)。

## 文档

- [现行设计](docs/design/README.md)
- [技术报告](docs/report/report.md) / [Technical report](docs/report/report-en.md)
- [技术现状](docs/TECHNICAL_STATUS.md) / [Technical status](docs/TECHNICAL_STATUS_EN.md)
- [开发日记](docs/journal/README.md)

## 快速开始

```bash
git clone --recurse-submodules https://github.com/huluoboge/InsightAT.git
cd InsightAT
```

### 本地构建（Linux）

```bash
./build.sh
# 编译 C++ CLI，产物：./build/isat_*
```

桌面 GUI 和 Viewer 也可以用一个命令构建（首次会自动安装所需依赖）：

```bash
./build.sh gui
# 生成可直接运行的入口：
./build/isat_sfm_gui
./build/isat_sfm_viewer
```

如果希望从构建命令启动 GUI，也可以运行 `./build.sh run-gui`。

生成单个 Linux AppImage（GUI 内嵌 Viewer，并捆绑刚编译的 CLI）：

```bash
./build.sh package
# → ./build/sfm-gui/*.AppImage
```

完整打包说明见 [packaging/README.md](packaging/README.md)。

### 本地构建（Windows）

需要 Visual Studio 2022、CMake 和 vcpkg（`VCPKG_ROOT` 或 `C:\vcpkg`）。本机有 CUDA 12.8 时会启用 CUDA。Windows 发布包会带上 CUDA 运行库 DLL。

```powershell
.\build.ps1
# 编译 C++ CLI，产物：.\build\Release\isat_*.exe

.\build.ps1 gui
# 生成可直接运行的入口：
.\build\isat_sfm_gui.cmd
.\build\isat_sfm_viewer.cmd

.\build.ps1 package
# → .\build\packages\windows\InsightAT-desktop-*-windows-x64.zip
```

`.\build.ps1 release` 产出同一个 Windows zip。Windows 发布走本机工具链，不使用 Linux 的 Docker 发布镜像。

### 发布镜像（Docker）

Ubuntu 22.04 + CUDA 12.8，含 GPU BA（cuda-ba；Ceres + cuDSS 回退）：

```bash
./build.sh release
# → ./build/packages/desktop/*.AppImage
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

### Linux AppImage

```bash
chmod +x InsightAT-desktop-*-linux-x86_64.AppImage
./InsightAT-desktop-*-linux-x86_64.AppImage
./InsightAT-desktop-*-linux-x86_64.AppImage -h
./InsightAT-desktop-*-linux-x86_64.AppImage ls
./InsightAT-desktop-*-linux-x86_64.AppImage isat_sfm_viewer
./InsightAT-desktop-*-linux-x86_64.AppImage isat_sfm -i /data/images -w /data/work
```

无参数启动 GUI。`-h` 打印这个 AppImage 的用法。`ls` 列出 GUI、Viewer 和 CLI。第一个参数为 `isat_*` 时直接运行对应命令。启动 GUI 和 Viewer 时会自动加上 `--no-sandbox`。详见 [packaging/RELEASE_ASSETS.md](packaging/RELEASE_ASSETS.md)。

### Windows zip

解压 `InsightAT-desktop-*-cuda12.8-windows-x64.zip` 后运行 `isat_sfm_gui.exe`。如果 Release 提供的是 `.zip.001` 分卷，先用 `copy /b` 拼回完整 zip。命令行工具在 `bin\`，CUDA 运行库已放在同一目录。CUDA 计算需要 NVIDIA 驱动和 GPU。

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
