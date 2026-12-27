# Build and packaging

Use the repository-root `build.sh` on Linux and `build.ps1` on Windows for
normal local work. The scripts under `packaging/` subdirectories contain
platform builders and their helper scripts; you usually should not need to
invoke them directly.

| Linux | Windows | Result |
|---|---|---|
| `./build.sh` | `.\build.ps1` | Build native CLI tools |
| `./build.sh gui` | `.\build.ps1 gui` | Build GUI and Viewer launchers under `build/` |
| `./build.sh run-gui` | `.\build.ps1 run-gui` | Launch the already-built GUI |
| `./build.sh package` | `.\build.ps1 package` | Build one desktop package with GUI, Viewer, and CLI |
| `./build.sh release` | `.\build.ps1 release` | Linux: Ubuntu 22.04 Docker AppImage. Windows: native desktop zip |

Linux CLI binaries land in `build/isat_*`. Windows CLI binaries land in
`build/Release/isat_*.exe`. Linux packages are one AppImage; Windows packages
are one zip containing GUI, Viewer, and CLI under `build/packages/windows/`.

Linux releases use one integrated AppImage built on an Ubuntu 22.04 baseline
and smoke-tested on Ubuntu 22.04 and 24.04. Windows releases are built on the
`windows-2022` GitHub runner with Visual Studio 2022, vcpkg, and CUDA 12.8.
The Linux Docker image is the reproducible Linux baseline; Windows has no
equivalent Dockerfile because the Windows toolchain, vcpkg, and CUDA are native.

See [RELEASE_ASSETS.md](RELEASE_ASSETS.md) for published downloads.

## Version naming

The repository-root `VERSION` file is the single source of the product
version. CMake reads it for the CLI project version. Packaging runs
`packaging/electron/sync_electron_version.js` so `sfm-gui` and `sfm-viewer`
`package.json` / lockfile versions match `VERSION`.

Use `MAJOR.MINOR.PATCH` in `VERSION`, for example `0.3.3`. Prefix the Git
tag with `v`, for example `v0.3.3`. Before tagging, run:

```bash
python3 scripts/check_release_versions.py
```

The check fails if `VERSION`, GUI, Viewer, CLI CMake input, changelog
heading, or technical-status version disagree.

The AppImage builder ships CUDA 12 runtime libraries and a CUDA-12-matched
`libcudss` via
`packaging/common/cuda_bundle.sh`. This avoids host `update-alternatives`
pointing `libcudss.so.0` at a CUDA 13 tree that needs `libcublas.so.13`.
Set `CUDA_LIBS_DIR` / `CUDSS_LIB_DIR` (or `CUDSS_ROOT`) when packaging
outside Docker. Packaging fails if linkage still needs `libcublas.so.13`.

## Developer (local)

If `~/.local/ceres-cuda128` exists, use it; otherwise apt `libceres-dev`.

**cuDSS:** CMake (and the build script) pick `libcudss/<CUDA_major>/` from the
detected toolkit (CUDA 12 → cuDSS 12). Do not rely on the unversioned
`.../cmake/cudss` package — it often points at the newest tree (e.g. 13).

```bash
./packaging/linux/build.sh
# binaries: ./build/isat_*

INSIGHTAT_USE_SYSTEM_CERES=1 ./packaging/linux/build.sh   # force apt Ceres
```

CI/Docker release images still build their own Ceres + cuDSS for BA fallback.
When cloning manually, use `git clone --recurse-submodules` to include `cuda-ba`.

Windows local builds use `.\build.ps1`. They need Visual Studio 2022, CMake,
and vcpkg (`VCPKG_ROOT` or `C:\vcpkg`) with the root `vcpkg.json` manifest.
CUDA 12.8 is used when `nvcc.exe` is present.

## Release packages (CI / Docker)

Linux CI prepares the GitHub runner, then calls `./build.sh release`. That
builds the Ubuntu 22.04 Docker image, which itself calls `./build.sh package`
after compiling the CLI. Windows CI installs CUDA 12.8, prepares Visual
Studio, vcpkg, and Node.js, then calls `.\build.ps1 package`. The Windows zip
includes the CLI runtime DLLs, including CUDA redistributables, so the
extracted package runs without a separate CUDA Toolkit install. An NVIDIA
driver and GPU are still required for CUDA execution.

GitHub Actions:

| Workflow | Entry point | Release upload |
|---|---|---|
| `linux-build-ubuntu22.yml` | `./build.sh release` | on `release: published` or dispatch with `tag` |
| `windows-build.yml` | `.\build.ps1 package` | same |

CI runs the packaging steps for validation only and does not store AppImage or zip binaries as Actions artifacts. Release and pre-release assets are uploaded to the GitHub Release instead.

**Draft releases do not trigger workflows.** Publish the release (the pre-release checkbox is valid), or run each workflow with `workflow_dispatch` and set `tag` (for example `v0.3.3`) to attach assets to an existing release.

Release compile steps:

1. Merge the release commit to `main`.
2. Confirm `VERSION` is the intended product version and `python3 scripts/check_release_versions.py` passes.
3. Create and push tag `v<VERSION>`.
4. Publish a GitHub Release or pre-release for that tag. Do not leave it as a draft.
5. Wait until `linux-build-ubuntu22.yml` and `windows-build.yml` upload:
   - `InsightAT-desktop-<VERSION>-cuda12.8-linux-x86_64.AppImage`
   - `InsightAT-desktop-<VERSION>-cuda12.8-windows-x64.zip`, or numbered `.zip.001` parts if the zip exceeds GitHub Releases' 2 GiB asset limit
   - matching `.sha256` files
6. If a workflow fails, fix it on `main`, then dispatch both workflows with the existing tag.

## Layout

| Path | Role |
|------|------|
| `../build.sh` | Linux local CLI / GUI / AppImage entry point |
| `../build.ps1` | Windows local CLI / GUI / desktop zip entry point |
| `linux/build.sh` | Local Linux cmake build |
| `Dockerfile` | Ubuntu 22.04 Linux release image |
| `docker-build.sh` | Build/extract helper for the Ubuntu 22.04 image |
| `common/cuda_bundle.sh` | Shared CUDA 12 + cuDSS bundling / linkage checks |
| `RELEASE_ASSETS.md` | GitHub Release filename scheme + download guide |
| `appimage/build.sh` | CLI AppDir used to assemble the integrated desktop AppImage |
| `appimage/inject_desktop_apprun.sh` | Make the desktop AppImage accept `-h`, `ls`, GUI, Viewer, and `isat_*` |
| `appimage/smoke_test_desktop_appimage.sh` | Verify desktop entry, Electron runtime, and AppImage command entry |
| `electron/` | Electron GUI/Viewer builders and shared npm/version helpers |
| `windows/package.ps1` | Windows desktop zip staging |
| `windows/prepare_release_assets.sh` | Hash the Windows zip and split it when it exceeds 2 GiB |
| `windows/install_cuda.ps1` | Silent CUDA 12.8 toolkit install for Windows CI |
| `windows/runtime_bundle.ps1` | Walk CLI PE imports and copy only required vcpkg/CUDA/project DLLs |
| `windows/verify_runtime.ps1` | Check packaged CLI DLL dependencies |
