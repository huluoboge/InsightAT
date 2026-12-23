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

**Draft releases do not trigger workflows.** Publish the release (pre-release checkbox is fine), or run each workflow with `workflow_dispatch` and set `tag` (e.g. `v0.2.5`) to attach assets to an existing draft/pre-release.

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
| `appimage/smoke_test_desktop_appimage.sh` | Verify desktop entry, Electron runtime, and bundled CLI |
| `electron/` | Electron GUI/Viewer builders and shared npm/version helpers |
| `windows/package.ps1` | Windows desktop zip staging |
| `windows/install_cuda.ps1` | Silent CUDA 12.8 toolkit install for Windows CI |
| `windows/runtime_bundle.ps1` | Copy vcpkg/CUDA/project runtime DLLs next to the CLI |
| `windows/verify_runtime.ps1` | Check packaged CLI DLL dependencies |
