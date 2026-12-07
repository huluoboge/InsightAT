# InsightAT

[![DOI](https://zenodo.org/badge/1169840859.svg)](https://doi.org/10.5281/zenodo.20042104)

**InsightAT: Simple Automated SfM**

InsightAT is an open-source, fully automated SfM toolkit for sparse reconstruction. Point it at an image folder and get a reconstruction with minimal knobs. Aerial triangulation is one of its applications.

**Project page:** [huluoboge.top/InsightAT](https://huluoboge.top/InsightAT/) · **English | [简体中文](README_zh.md)**

Supported platforms: **Ubuntu 22.04 / 24.04** and **Windows**, **CUDA 12.8**. Default build is **CLI-only** (`isat_*`).

Release downloads use a fixed name scheme — see [packaging/RELEASE_ASSETS.md](packaging/RELEASE_ASSETS.md) (`cli` / `sfm-gui`). The Viewer is bundled with the GUI.

## Technical Status

- [English](docs/TECHNICAL_STATUS_EN.md)
- [Simplified Chinese](docs/TECHNICAL_STATUS.md)

## Quick Start

### Local build (Linux)

```bash
git clone --recurse-submodules https://github.com/huluoboge/InsightAT.git
cd InsightAT
./packaging/linux/build.sh
# binaries: ./build/isat_*
```

Full packaging (AppImage, deb, Docker, Windows zip): see [packaging/README.md](packaging/README.md).

### Release image (Docker)

Ubuntu 22.04 + CUDA 12.8, with GPU BA (cuda-ba; Ceres + cuDSS fallback):

```bash
./packaging/docker-build.sh run
# → ./build-appimage/*.AppImage
# → ./build-deb/*.deb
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

### Release packages

```bash
# Desktop package: GUI + Viewer + CLI runtime
./InsightAT-*-linux-x86_64-ubuntu22.04.AppImage
```

See [Release packages](packaging/RELEASE_ASSETS.md) for the matching deb and AppImage for Ubuntu 22.04 or 24.04, and the Windows ZIP. All packages include the GUI, Viewer, and CLI.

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
