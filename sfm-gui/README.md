# InsightAT SfM GUI

Electron shell for the InsightAT CLI pipeline, plus a WebGL reconstruction viewer.

## Workflow

1. Create or open a work directory.
2. Add one or more image folders.
3. Run SfM reconstruction.
4. **View Reconstruction** opens the `isat_sfm_viewer` executable for COLMAP results.

**Executables and resources**

- Executable commands use the `isat_*` prefix: `isat_sfm_gui` and `isat_sfm_viewer`.
- **View Reconstruction** launches the bundled `isat_sfm_viewer`.
- Linux and Windows releases each ship one integrated package containing GUI, Viewer, CLI tools, and required runtime libraries.

CLI tools are **auto-detected** (no path to type):

1. Packaged `resources/bin`, or `bin\` next to the Windows GUI
2. System install: `/usr/bin` or `/usr/local/bin`
3. Repo `build/` / `build-release/` / …
4. Optional override: `ISAT_BIN_DIR`

Left sidebar shows the InsightAT logo, resolved **CLI tools** and **SfM Viewer** paths, compute backend, and recent projects.
Use **Settings** to override tool paths. Use **Set camera** on a group for pixel Brown intrinsics (width/height read-only from images).

## Build and launch

From the repository root, build the CLI, GUI, and viewer without typing Node.js commands:

```bash
./build.sh gui
# creates launchers under build/
./build/isat_sfm_gui
./build/isat_sfm_viewer
```

The first run installs the GUI dependencies automatically. Build outputs are under
`build/`. The launchers keep Electron's runtime files beside the packaged apps.

For source-level Electron development, the equivalent manual steps are:

```bash
cmake --build build
cd sfm-gui && npm install && npm start
```

Logo / icons (camera + mountain) are under `assets/`. Regenerate from the design source:

```bash
python3 sfm-gui/scripts/generate-icons.py
```

## Desktop packages

```bash
./build.sh package
# → one AppImage: build/sfm-gui/*.AppImage
```

```powershell
.\build.ps1 package
# → one zip: build\packages\windows\InsightAT-desktop-*-windows-x64.zip
```

Both packages bundle the GUI, Viewer, and locally built `isat_*` CLI tools.
The Linux AppImage prints usage with `-h`, lists those commands with `ls`, and
runs them directly, for example `./InsightAT-desktop-*.AppImage isat_sfm -i images -w work`
or `./InsightAT-desktop-*.AppImage isat_sfm_viewer`.
Windows local builds use `.\build.ps1 gui` / `.\build.ps1 package`.
Windows CI prepares the runner, then calls the same `.\build.ps1 package` entry.

CI: `.github/workflows/linux-build-ubuntu22.yml` (Linux AppImage) and
`.github/workflows/windows-build.yml` (Windows desktop zip).
