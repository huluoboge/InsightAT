# InsightAT

[![DOI](https://zenodo.org/badge/1169840859.svg)](https://doi.org/10.5281/zenodo.20042104)

**InsightAT: Simple Automated SfM**

InsightAT is an open-source, fully automated SfM toolkit for sparse reconstruction. Point it at an image folder and get a reconstruction with minimal knobs. Aerial triangulation is one of its applications.

**Project page:** [huluoboge.top/InsightAT](https://huluoboge.top/InsightAT/) · **English | [简体中文](README_zh.md)**

Supported platforms: **Ubuntu 22.04 / 24.04** and **Windows**, **CUDA 12.8**. Default build is **CLI-only** (`isat_*`).

Linux releases provide one integrated desktop AppImage; Windows releases provide one integrated desktop zip. Both contain the GUI, Viewer, and CLI. See [packaging/RELEASE_ASSETS.md](packaging/RELEASE_ASSETS.md).

## Documentation

- [Living design](docs/design/README.md)
- [Technical report](docs/report/report-en.md) / [技术报告](docs/report/report.md)
- [Technical status](docs/TECHNICAL_STATUS_EN.md) / [技术现状](docs/TECHNICAL_STATUS.md)
- [Development journal](docs/journal/README.md)

## Quick Start

```bash
git clone --recurse-submodules https://github.com/huluoboge/InsightAT.git
cd InsightAT
```

### Local build (Linux)

```bash
./build.sh
# Build the C++ CLIs → ./build/isat_*
```

Build the desktop GUI and viewer with one command (dependencies are installed automatically on first use):

```bash
./build.sh gui
# Direct launchers:
./build/isat_sfm_gui
./build/isat_sfm_viewer
```

You can also launch the GUI with `./build.sh run-gui`.

Build one Linux AppImage (GUI with the viewer embedded and the freshly built CLI bundled):

```bash
./build.sh package
# → ./build/sfm-gui/*.AppImage
```

Full packaging details: see [packaging/README.md](packaging/README.md).

### Local build (Windows)

Requires Visual Studio 2022, CMake, and vcpkg (`VCPKG_ROOT` or `C:\vcpkg`). CUDA 12.8 is used when present. The Windows release zip bundles the CUDA runtime DLLs.

```powershell
.\build.ps1
# Build the C++ CLIs → .\build\Release\isat_*.exe

.\build.ps1 gui
# Direct launchers:
.\build\isat_sfm_gui.cmd
.\build\isat_sfm_viewer.cmd

.\build.ps1 package
# → .\build\packages\windows\InsightAT-desktop-*-windows-x64.zip
```

`.\build.ps1 release` produces the same native Windows zip. Windows does not use the Linux Docker release image.

### Release image (Docker)

Ubuntu 22.04 + CUDA 12.8, with GPU BA (cuda-ba; Ceres + cuDSS fallback):

```bash
./build.sh release
# → ./build/packages/desktop/*.AppImage
```

When CUDA 12.4+ is available, incremental BA prefers the bundled `cuda-ba`
backend (FP32 with CUDA Graph) and falls back to Ceres when the GPU backend
cannot run. Initialize submodules when cloning; builds without the required
CUDA runtime continue to use Ceres.

### Basic usage

Core tool: `isat_sfm`.

- `-i`: image folder (subdirectories OK; different cameras better in separate subfolders)
- `-w`: working directory for reconstruction outputs

Results land in `working_dir/incremental_sfm`.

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

No arguments launch the GUI. `-h` prints AppImage usage. `ls` lists the GUI, Viewer, and CLI tools. A first argument of `isat_*` runs that command. The AppImage starts the GUI and Viewer with `--no-sandbox`. See [packaging/RELEASE_ASSETS.md](packaging/RELEASE_ASSETS.md).

### Windows zip

Extract `InsightAT-desktop-*-cuda12.8-windows-x64.zip`, then launch `isat_sfm_gui.exe`. If the release published numbered `.zip.001` parts, reassemble them with `copy /b` first. Command-line tools are in `bin\`, with the CUDA runtime DLLs beside them. CUDA execution still needs an NVIDIA driver and GPU.

## License

MIT License

Copyright (c) 2026 Yang Hu

## Citation

```bibtex
@software{hu2026insightat,
  author = {Hu, Yang},
  title = {InsightAT: Simple Automated SfM},
  year = {2026},
  doi = {10.5281/zenodo.20042104},
  url = {https://github.com/huluoboge/InsightAT}
}
```
