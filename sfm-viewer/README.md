# sfm-viewer

Independent Electron + Three.js viewer and measurement editor for COLMAP sparse reconstructions (`cameras/images/points3D` `.txt` or `.bin`).

User guide: [`help/viewer.html`](help/viewer.html) (English) and [`help/viewer.zh.html`](help/viewer.zh.html) (中文). The same documents are published at [`../docs/help/viewer.html`](../docs/help/viewer.html) and [`../docs/help/viewer.zh.html`](../docs/help/viewer.zh.html).

## Features

- Colored track point cloud + camera frustums
- Min-observation filter, point/frustum size controls
- Pick a track → observation list → image with crosshair
- Show control points with tracks in the 3D view; markers are a small triangle with a center point at a fixed screen size
- Linked control-point editor window for import, create, measure, and single-point updates
- Editor measurements automatically run depth assist, candidate projection, triangulation, and single-point BA
- Main window keeps viewing controls; project save, image path, global RANSAC align, and bundle adjustment stay in a collapsed Project panel
- Save / save-as readable `*.iat_view.json` Viewer projects; older `*.isat_edit.json` files still open
- Local Help in the Viewer (`F1` or **Help**)
- Launched from SfM GUI **View Reconstruction**

## Develop

```bash
cd sfm-viewer
npm install
npm start -- /path/to/sparse/0
npm start -- --images /path/to/images --cli-dir ../../build /path/to/sparse/0
npm start -- --help
```

`--help` prints usage and exits. Agents should call `isat inspect-edit` and `isat_edit` with image coordinates instead of opening this window.

## Package

```bash
./build.sh gui          # Linux unpacked GUI + Viewer
.\build.ps1 gui         # Windows unpacked GUI + Viewer
.\build.ps1 package     # Windows desktop zip (GUI + Viewer + CLI)
```

CI workflow: `.github/workflows/windows-build.yml` calls `.\build.ps1 package`.
