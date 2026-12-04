# Release packages

The supported release provides two product packages:

1. **CLI** — headless tools for scripts, servers, and terminal workflows.
2. **GUI** — desktop interface, reconstruction Viewer, and CLI runtime in one package.

The Viewer is bundled into the GUI and is not published separately. The full
GUI AppImage is the single AppImage asset intended for the AppImage Catalog.

## Which file do I want?

| Goal | Package |
|------|---------|
| Desktop SfM workflow, including reconstruction and viewing | `InsightAT-sfm-gui-…` |
| Headless CLI on Ubuntu 22.04 | `InsightAT-cli-…-linux-amd64-ubuntu22.04.deb` |
| Headless CLI on Ubuntu 24.04 | `InsightAT-cli-…-linux-amd64-ubuntu24.04.deb` |
| Headless CLI on Windows | `InsightAT-cli-…-windows-x64.zip` |

## Asset names

```text
InsightAT-sfm-gui-<version>-linux-x86_64.AppImage
InsightAT-sfm-gui-<version>-linux-amd64.deb
InsightAT-sfm-gui-<version>-windows-x64.zip
InsightAT-cli-<version>-cuda12.8-linux-amd64-ubuntu22.04.deb
InsightAT-cli-<version>-cuda12.8-linux-amd64-ubuntu24.04.deb
InsightAT-cli-<version>-cuda12.8-windows-x64.zip
```

Checksums are provided beside release assets. Package versions omit the
leading `v` used by Git tags.

## Notes

- GUI packages include the CLI programs, runtime libraries and data, plus the
  separate Viewer executable. No other CLI or Viewer package is needed for the
  desktop workflow.
- Standalone CLI `.deb` files are distro-specific and require an NVIDIA driver
  compatible with CUDA 12.8.
- The Windows CLI zip is headless. The Windows GUI zip includes the CLI runtime
  and Viewer.
- Do not mix Ubuntu 22.04 and Ubuntu 24.04 CLI `.deb` files.
- Earlier Releases remain unchanged and may contain the former separate
  Viewer and CLI AppImage assets.
