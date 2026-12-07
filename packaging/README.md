# Packaging (Ubuntu 22.04 / 24.04 + CUDA 12.8)

Supported platforms: **Ubuntu 22.04**, **Ubuntu 24.04**, and **Windows** with **CUDA 12.8**.
Releases provide one deb and one AppImage per Ubuntu version (22.04 and
24.04), plus one Windows ZIP. Each includes the desktop GUI, Viewer, and
CLI runtime.

See [Release packages](RELEASE_ASSETS.md) for asset names and usage.

**`.deb` / AppImage CUDA/cuDSS bundling (22.04 & 24.04):** both
`packaging/deb/package.sh` and `packaging/appimage/build.sh` ship CUDA 12
runtime libs plus a CUDA-12-matched `libcudss` via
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

Windows: open the repo with vcpkg toolchain + `vcpkg.json` (ordinary `ceres`), configure with `-DINSIGHTAT_BUILD_QT_UI=OFF`.

## Release packages (CI / Docker)

GitHub Release downloads come from `electron-gui.yml` (Linux) and
`windows-build.yml` (Windows). Publish a release or pre-release to trigger
uploads, or dispatch both workflows with the existing release tag to upload
to a draft. The Linux workflow builds each package pair using its matching Ubuntu
runner and Docker image.

The Ubuntu-specific Docker workflows separately validate developer CLI
packages. To build those locally:

```bash
./packaging/docker-build.sh run
UBUNTU_VERSION=24.04 ./packaging/docker-build.sh run
```

## Layout

| Path | Role |
|------|------|
| `linux/build.sh` | Local cmake build |
| `Dockerfile` | Ubuntu 22.04 release image |
| `Dockerfile.ubuntu24.04` | Ubuntu 24.04 release image |
| `docker-build.sh` | Build/extract helper (`UBUNTU_VERSION=22.04\|24.04`) |
| `common/cuda_bundle.sh` | Shared CUDA 12 + cuDSS bundling / linkage checks |
| `RELEASE_ASSETS.md` | GitHub Release filename scheme + download guide |
| `appimage/build.sh` | AppImage |
| `deb/package.sh` | Debian package (CLI) |
| `deb/package-all.sh` | Optional meta-package `insightat-all` (Depends: CLI + full GUI) |
| `windows/package.ps1` | Windows zip staging |
| `legacy/qt-gui.sh` | Optional Qt GUI |
