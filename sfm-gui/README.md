# InsightAT SfM GUI

Electron shell for the InsightAT CLI pipeline, plus a WebGL reconstruction viewer.

## Workflow

1. Create or open a work directory.
2. Add one or more image folders.
3. Run SfM reconstruction.
4. **View Reconstruction** opens `sfm-viewer` for COLMAP results.

**Bundled components**

- Linux and Windows GUI packages bundle the CLI runtime and a separate
  `insightat-sfm-viewer` executable. The Viewer runs in its own window.
- The Viewer is not released as a standalone package. Headless users can use
  the standalone CLI `.deb` or Windows zip.

CLI tools are **auto-detected** (no path to type):

1. Packaged CLI runtime (`resources/bin/usr/bin` on Linux;
   `resources/bin` on Windows)
2. System install: `/usr/lib/insightat/bin`, `/usr/bin` (InsightAT `.deb`)
3. Repo `build/` / `build-release/` / …
4. Optional override: `ISAT_BIN_DIR`

Left sidebar shows the InsightAT logo, resolved **CLI tools** and **SfM Viewer** paths, compute backend, and recent projects.
Use **Settings** to override tool paths. Use **Set camera** on a group for pixel Brown intrinsics (width/height read-only from images).

## Develop

```bash
# from repo root — compile CLI first so build/isat_* exists
cmake --build build   # or your usual build

cd sfm-gui
npm install
npm start
```

Logo / icons (camera + mountain) are under `assets/`. Regenerate from the design source:

```bash
python3 sfm-gui/scripts/generate-icons.py
```

## Package

```bash
./scripts/package/build_sfm_gui.sh linux-all
# → dist/sfm-gui/*.AppImage, *.deb, linux-unpacked/
./scripts/package/build_sfm_gui.sh win
```

Linux packaging sets `ISAT_CLI_APPDIR` to a staged CUDA CLI AppDir. Windows
packaging sets `ISAT_BIN_DIR` to the staged CLI files. Both GUI packages
include the Viewer and CLI runtime.
