# Release assets

Linux publishes one integrated AppImage containing the Electron GUI, Viewer,
CLI tools, and required runtime libraries. It is built on Ubuntu 22.04 and
smoke-tested on Ubuntu 22.04 and 24.04.

Windows publishes one integrated zip containing the GUI, Viewer, CLI tools,
and required runtime libraries.

| Platform | Release files |
|---|---|
| Linux | `InsightAT-desktop-<version>-linux-x86_64.AppImage` and `.sha256` |
| Windows | `InsightAT-desktop-<version>-cuda12.8-windows-x64.zip` or `InsightAT-desktop-<version>-nocuda-windows-x64.zip`, plus `.sha256` |

The Linux AppImage is the recommended download for Linux desktop users. Make
it executable, then launch it:

```bash
chmod +x InsightAT-desktop-*-linux-x86_64.AppImage
./InsightAT-desktop-*-linux-x86_64.AppImage
```

Extract the Windows zip, then launch `isat_sfm_gui.exe`. Command-line tools
are in `bin\`.

Release workflows upload assets when a release is published (including
pre-releases), or when manually dispatched with an existing release tag.
