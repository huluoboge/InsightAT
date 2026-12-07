# Release packages

Each release provides five x86-64 downloads. All include the desktop GUI,
reconstruction Viewer, and CLI runtime.

- Ubuntu 22.04 deb: `InsightAT-<version>-linux-amd64-ubuntu22.04.deb`
- Ubuntu 22.04 AppImage: `InsightAT-<version>-linux-x86_64-ubuntu22.04.AppImage`
- Ubuntu 24.04 deb: `InsightAT-<version>-linux-amd64-ubuntu24.04.deb`
- Ubuntu 24.04 AppImage: `InsightAT-<version>-linux-x86_64-ubuntu24.04.AppImage`
- Windows ZIP: `InsightAT-<version>-windows-x64.zip`

Choose the deb or AppImage that matches your Ubuntu version. On Windows,
extract the ZIP and launch the GUI executable. CLI executables are in
`resources/bin`.

## Version naming

Use `MAJOR.MINOR.PATCH` in `VERSION`, for example `0.3.0`. Prefix the
Git tag with `v`, for example `v0.3.0`. For a release candidate, use
`0.3.0-rc.1` in `VERSION` and `v0.3.0-rc.1` as the tag.
Download filenames use the exact version from `VERSION`, followed by
platform, architecture, and the Ubuntu version for Linux packages.
Both release workflows require the tag and `VERSION` to match.

Checksums accompany the downloads. CUDA workloads require a compatible
NVIDIA driver.
