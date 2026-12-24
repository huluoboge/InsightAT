# sfm-viewer

Independent Electron + Three.js viewer and measurement editor for COLMAP sparse reconstructions (`cameras/images/points3D` `.txt` or `.bin`).

## Features

- Colored track point cloud + camera frustums
- Min-observation filter, point/frustum size controls
- Pick a track → observation list → image with crosshair
- Show control points with tracks in the 3D view; pick to inspect a short selection summary
- Linked control-point editor window for import, create, measure, and single-point updates
- Editor measurements automatically run depth assist, candidate projection, triangulation, and single-point BA
- Main window keeps viewing controls; session save, image path, global RANSAC align, and bundle adjustment stay in a collapsed Session panel
- Save / save-as `*.isat_edit.json` sessions
- Launched from SfM GUI **View Reconstruction**

## Develop

```bash
cd sfm-viewer
npm install
npm start -- /path/to/sparse/0
npm start -- --images /path/to/images --cli-dir ../../build /path/to/sparse/0
```

## Package

```bash
./build.sh gui          # Linux unpacked GUI + Viewer
.\build.ps1 gui         # Windows unpacked GUI + Viewer
.\build.ps1 package     # Windows desktop zip (GUI + Viewer + CLI)
```

CI workflow: `.github/workflows/windows-build.yml` calls `.\build.ps1 package`.
