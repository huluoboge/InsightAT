# Internal Linux AppImage builder and shared assets.

This script stages the CLI AppDir used by the integrated desktop AppImage.
For normal builds, use `./build.sh package`; for the release baseline, use
`./build.sh release`. See [../README.md](../README.md).

The desktop AppImage starts the GUI when launched with no arguments.
`-h` prints usage, `ls` lists the GUI, Viewer, and CLI commands, and a first
argument of `isat_*` runs that tool:

```bash
./InsightAT-desktop-*-linux-x86_64.AppImage -h
./InsightAT-desktop-*-linux-x86_64.AppImage ls
./InsightAT-desktop-*-linux-x86_64.AppImage isat_sfm_viewer
./InsightAT-desktop-*-linux-x86_64.AppImage isat_sfm -i /data/images -w /data/work
```
