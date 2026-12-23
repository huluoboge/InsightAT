# 2026-12-22 构建入口与发布路径收敛

## 目标

把已经发散的 Linux / Windows 构建和打包收成对称入口，并让 CI 与本地走同一条路径。

## 约束

- Linux 发布基线是 Ubuntu 22.04 Docker 镜像。
- Windows 发布基线是 `windows-2022` + Visual Studio 2022 + vcpkg，不用 Docker。
- Linux 只发布一个集成 AppImage，不再打 deb。
- 产品界面是 Electron；Qt GUI 已删除。

## 决定

1. Linux 本地入口是 `./build.sh`，命令面为 `cli|gui|run-gui|package|release`。
2. Windows 本地入口是 `.\build.ps1`，命令面与 Linux 对齐。Windows 的 `release` 等同于本地 zip 打包。
3. Linux CI 准备 runner 后调用 `./build.sh release`。
4. Docker 镜像在编译依赖后调用 `./build.sh package`。
5. Windows CI 准备 Visual Studio、vcpkg 和 Node.js 后调用 `.\build.ps1 package`。
6. 可执行文件统一使用 `isat_*` 前缀。

## 验证

- Linux 侧重编了 CLI，并检查了脚本语法和 workflow YAML。
- 这台开发机是 Linux，没有在真实 Windows 上执行 `build.ps1`，也没有完整跑通 Docker 发布镜像。

## 结果与限制

- 现行构建说明写在 [`docs/design/runtime.md`](../design/runtime.md) 和 [`packaging/README.md`](../../packaging/README.md)。
- GitHub Windows runner 通常没有 CUDA，Windows CLI zip 名会带 `nocuda`。
