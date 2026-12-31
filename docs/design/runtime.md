# 运行时、构建与界面

## 源码与依赖

当前 `src/` 只有 `algorithm/`、`cli/`、`database/` 和 `util/`。求解模块不依赖项目数据库；项目工具把快照导出成 JSON 和最小内参结构后再交给求解器。布局和命名约定见 [conventions.md](conventions.md)。

## 计算后端

| 阶段 | 默认路径 | 回退 |
|------|----------|------|
| 特征提取 | CUDA 下 PopSift；可改 SiftGPU | 无 CUDA 时走 GLSL / SiftGPU |
| 匹配 | `cascade-gpu` | CPU `cascade` 或其他显式后端 |
| 几何验证 | `isat_geo_cuda` | EGL / OpenGL，再退 PoseLib |
| 增量主循环 | CPU | — |
| Global BA | `cuda-ba` FP32 + CUDA Graph | Ceres |

有 CUDA toolkit 时，`isat_sfm` 默认 `extract=cuda / match=cuda / geo=cuda`。没有 toolkit 时回退到 GLSL / CPU / GL 路径。一次流水线使用本机一个 GPU。EGL / GL 几何路径持有全局上下文，不是线程安全的。

SiftGPU 的 CUDA 路径使用 texture object API，支持 CUDA 12.x。

## 构建入口

| 平台 | 命令 | 结果 |
|------|------|------|
| Linux | `./build.sh` | `build/isat_*` |
| Linux | `./build.sh gui` | GUI / Viewer 启动器 |
| Linux | `./build.sh package` | 本地集成 AppImage |
| Linux | `./build.sh release` | Ubuntu 22.04 Docker 发布 AppImage |
| Windows | `.\build.ps1` | `build\Release\isat_*.exe` |
| Windows | `.\build.ps1 gui` | GUI / Viewer 启动器 |
| Windows | `.\build.ps1 package` / `release` | 集成 zip（GUI + Viewer + CLI） |

Linux 发布基线是 Ubuntu 22.04 Docker 镜像。Windows 发布使用 `windows-2022`、Visual Studio 2022、vcpkg 和 CUDA 12.8。CI 只负责准备环境并调用上述入口脚本。

本地 Linux 构建优先使用 `~/.local/ceres-cuda128`，否则回退 apt Ceres。Docker 发布镜像在容器内自建 Ceres 与 cuDSS。

## 打包

- Linux：一个 AppImage，内含 GUI、Viewer、CLI 和运行库。
- Windows：一个 zip，内含 GUI、Viewer、CLI、vcpkg 运行库和 CUDA 12 再发行 DLL。解压后即可启动；CUDA 计算仍需要 NVIDIA 驱动和 GPU。
- 产物目录：`build/packages/desktop/` 与 `build/packages/windows/`。

产品版本只写在仓库根 `VERSION`。CMake 用它设置 CLI 工程版本；打包前把 GUI / Viewer 的 `package.json` 同步到同一版本。发布步骤见 [`release.md`](release.md)、[`packaging/README.md`](../../packaging/README.md) 和 [`packaging/RELEASE_ASSETS.md`](../../packaging/RELEASE_ASSETS.md)。

## 界面

`sfm-gui/` 通过子进程调用 CLI，读取 `ISAT_EVENT` 进度。工作流是：建项目、加图像组、估内参、创建任务快照、导出输入、`isat_sfm --existing-task`。

`sfm-viewer/` 读取 COLMAP 稀疏目录，显示点云、相机视锥、轨迹和控制点。主窗口负责查看、拾取和显示筛选；控制点导入与编辑在独立窗口中进行，并与主视图联动，交互接近 track gallery。三维控制点用固定屏幕大小的小三角加中心点表示，检查点为倒置三角。Viewer 工程写在 `*.iat_view.json`，不改源稀疏目录；旧版 `*.isat_edit.json` 仍可打开。编辑窗口自动调用深度估计、候选影像、单点三角化和单点 BA；主窗口的折叠 Project 区负责全局 Sim3 对齐和全局 BA。Viewer 解析 `isat_edit` 的 `ISAT_EVENT` 后回读结果。启动协议为 `isat_sfm_viewer [--images DIR] [--project FILE] [--cli-dir DIR] [--work DIR] <sparse-or-project>`，`--session` 仍可作为 `--project` 的别名。`isat_sfm_viewer --help` 打印给人看的用法。用户说明随 Viewer 打包，英文见 [`../help/viewer.html`](../help/viewer.html)，中文见 [`../help/viewer.zh.html`](../help/viewer.zh.html)。Agent 用 `isat inspect-result` 读取注册率和模型路径，用 `isat inspect-edit` 读取 Viewer 工程，并通过 `isat_edit` 提交影像坐标 `(image_id, u, v)`；不打开 Viewer，也不读取屏幕像素。

## 测试与 CI

C++ 测试与模块放在一起，由 CTest 注册。Linux CI 调用 `./build.sh release`，Windows CI 调用 `.\build.ps1 package`。性能改动要用 ETH3D 基准回归。
