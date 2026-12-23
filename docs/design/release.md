# 发布流程

本文件给维护者和 agent 使用。按顺序执行，并用仓库当前状态核对每一步。

## 版本来源

产品版本只写在仓库根目录 `VERSION`，格式为 `MAJOR.MINOR.PATCH`，例如 `0.3.2`。

下列位置必须与 `VERSION` 一致：

| 位置 | 作用 |
|------|------|
| `VERSION` | 唯一版本源 |
| `CMakeLists.txt` | CLI 工程版本，读取 `VERSION` |
| `sfm-gui/package.json` 与 `package-lock.json` | GUI |
| `sfm-viewer/package.json` 与 `package-lock.json` | Viewer |
| `CHANGELOG.md` 最新正式或预发布标题 | 用户可见版本 |
| `docs/TECHNICAL_STATUS.md` / `docs/TECHNICAL_STATUS_EN.md` | 现状看板版本 |
| `packaging/Dockerfile` 的 `INSIGHTAT_VERSION` 默认值 | Linux 发布镜像默认版本，形如 `0.3.2-cuda12.8` |

打包脚本会运行 `packaging/electron/sync_electron_version.js`。提交前仍要把 GUI / Viewer 版本写进仓库，并运行：

```bash
python3 scripts/check_release_versions.py
```

Git 标签必须是 `v` 加上 `VERSION`，例如 `v0.3.2`。

## 发布前检查

1. 目标改动已经合并到 `main`。
2. `git status` 干净，当前分支基于最新 `origin/main`。
3. `CHANGELOG.md` 写好本版本中英文要点，并标明是否为 Pre-release。
4. 用户下载说明与编译说明已更新：`packaging/RELEASE_ASSETS.md`、`packaging/README.md`、`README.md`、`README_zh.md`。
5. `python3 scripts/check_release_versions.py` 通过。
6. 用 `gh` 查看将要发布的提交：

```bash
gh pr list --state open
gh run list --limit 10
gh release list --limit 10
```

面向 `main` 的 Linux / Windows 构建必须成功。失败时先看日志，修复后再继续。

## 预发布步骤

1. 从 `main` 拉出 `release/<VERSION>`，完成版本、changelog 和说明文档。
2. 推送分支并创建 PR。等待 Linux 与 Windows CI 成功后合并。
3. 回到最新 `main`，确认 `VERSION` 仍是目标版本。
4. 创建并推送附注标签：

```bash
git checkout main
git pull --ff-only origin main
git tag -a "v$(tr -d '[:space:]' < VERSION)" -m "InsightAT $(tr -d '[:space:]' < VERSION)"
git push origin "v$(tr -d '[:space:]' < VERSION)"
```

5. 发布 GitHub pre-release。正文使用本版本 `CHANGELOG.md` 的中英文要点。不要建成 draft。

```bash
gh release create "v$(tr -d '[:space:]' < VERSION)" \
  --prerelease \
  --title "v$(tr -d '[:space:]' < VERSION)" \
  --notes-file /tmp/insightat-release-notes.md
```

6. 发布会触发 `linux-build-ubuntu22.yml` 和 `windows-build.yml`。用 `gh` 等到两个 workflow 成功，并确认 Release 上有：

- `InsightAT-desktop-<VERSION>-cuda12.8-linux-x86_64.AppImage`
- `InsightAT-desktop-<VERSION>-cuda12.8-linux-x86_64.AppImage.sha256`
- `InsightAT-desktop-<VERSION>-cuda12.8-windows-x64.zip` 与对应 `.sha256`；若 zip 达到或超过 2 GiB，则改为 `.zip.001` 分卷及其校验文件

```bash
gh release view "v$(tr -d '[:space:]' < VERSION)"
gh run list --limit 10
```

7. 若上传失败，先修 CI，再对已有标签手动调度：

```bash
gh workflow run linux-build-ubuntu22.yml -f tag="v$(tr -d '[:space:]' < VERSION)"
gh workflow run windows-build.yml -f tag="v$(tr -d '[:space:]' < VERSION)"
```

8. 预发布完成的标准：标签存在、Release 标记为 pre-release、Linux AppImage 及其校验文件都在，Windows 侧有完整 zip 或 `.zip.001` 分卷及其校验文件，对应 workflow 成功。

## 编译说明

本地和 CI 使用同一入口：

| 平台 | 命令 | 结果 |
|------|------|------|
| Linux | `./build.sh` | `build/isat_*` |
| Linux | `./build.sh gui` | GUI / Viewer 启动器 |
| Linux | `./build.sh package` | 本地集成 AppImage |
| Linux | `./build.sh release` | Ubuntu 22.04 Docker 发布 AppImage |
| Windows | `.\build.ps1` | `build\Release\isat_*.exe` |
| Windows | `.\build.ps1 gui` | GUI / Viewer 启动器 |
| Windows | `.\build.ps1 package` / `release` | 集成 zip |

Linux 发布基线是 Ubuntu 22.04 + CUDA 12.8。Windows 发布使用 `windows-2022`、Visual Studio 2022、vcpkg 和 CUDA 12.8。细节见 [`../../packaging/README.md`](../../packaging/README.md)。

## Agent 约束

- 先读本文件、`AGENTS.md`、`CHANGELOG.md` 和 `packaging/RELEASE_ASSETS.md`，再改版本或发 Release。
- 用当前工作区和 `gh` 返回的状态做判断。
- 提交时保持仓库已有的人类作者信息。禁止把 Cursor、cursoragent 或其他 agent 写成作者、committer 或 `Co-authored-by` / `Made-with`。推送前用 `git log -1 --format=%B` 确认提交说明里没有 agent 署名。
- 未看到 Release 产物和成功的 workflow 之前，不要宣布预发布完成。
