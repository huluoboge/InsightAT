# Release assets

Linux publishes one integrated AppImage containing the Electron GUI, Viewer,
CLI tools, and required runtime libraries. It is built on Ubuntu 22.04 and
smoke-tested on Ubuntu 22.04 and 24.04.

Windows publishes one integrated zip containing the GUI, Viewer, CLI tools,
and required runtime libraries, including CUDA 12 redistributable DLLs.
GitHub Releases reject a single file of 2 GiB or larger. If the Windows zip
exceeds that limit, the release publishes numbered parts instead:
`InsightAT-desktop-<version>-cuda12.8-windows-x64.zip.001`, `.002`, and so on.

| Platform | Release files |
|---|---|
| Linux | `InsightAT-desktop-<version>-cuda12.8-linux-x86_64.AppImage` and `.sha256` |
| Windows | `InsightAT-desktop-<version>-cuda12.8-windows-x64.zip` and `.sha256`, or the numbered `.zip.001` parts when the zip is split |

`<version>` is the exact string in the repository-root `VERSION` file, for
example `0.3.3`. The Git tag is `v` plus that string, for example `v0.3.3`.
Release workflows refuse to upload when the tag and `VERSION` disagree.

The Linux AppImage is the recommended download for Linux desktop users. Make
it executable, then launch it:

```bash
chmod +x InsightAT-desktop-*-linux-x86_64.AppImage
./InsightAT-desktop-*-linux-x86_64.AppImage
./InsightAT-desktop-*-linux-x86_64.AppImage -h
./InsightAT-desktop-*-linux-x86_64.AppImage ls
./InsightAT-desktop-*-linux-x86_64.AppImage isat_sfm_viewer
./InsightAT-desktop-*-linux-x86_64.AppImage isat_sfm -i /data/images -w /data/work
```

No arguments launch the GUI. `-h` prints AppImage usage. `ls` lists the GUI,
Viewer, and CLI tools. A first argument of `isat_*` runs that command with the
packaged runtime libraries. The AppImage starts the GUI and Viewer with
`--no-sandbox`.

If the Windows download is a single zip, extract it, then launch
`isat_sfm_gui.exe`. If the download is split, reassemble the zip first:

```bat
copy /b InsightAT-desktop-*-windows-x64.zip.001+InsightAT-desktop-*-windows-x64.zip.002 InsightAT-desktop-windows-x64.zip
```

Then extract the reassembled zip and launch `isat_sfm_gui.exe`. Command-line
tools are in `bin\`. CUDA runtime DLLs are bundled next to the CLI; CUDA
execution still needs an NVIDIA driver and GPU.

Release workflows upload assets when a release is published (including
pre-releases), or when manually dispatched with an existing release tag.
Draft releases do not start those uploads.
