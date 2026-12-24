# sfm-viewer

Independent Electron + Three.js viewer for COLMAP sparse reconstructions (`cameras/images/points3D` `.txt` or `.bin`).

## Features

- Colored track point cloud + camera frustums
- Min-observation filter, point/frustum size controls
- Pick a track → observation list → image with crosshair
- Launched from SfM GUI **View Reconstruction**

## Develop

```bash
cd sfm-viewer
npm install
npm start -- /path/to/sparse/0
npm start -- --help
```

`--help` prints usage and exits. Agents should call `isat inspect-result` instead of opening this window.

## Package

```bash
./build.sh gui          # Linux unpacked GUI + Viewer
.\build.ps1 gui         # Windows unpacked GUI + Viewer
.\build.ps1 package     # Windows desktop zip (GUI + Viewer + CLI)
```

CI workflow: `.github/workflows/windows-build.yml` calls `.\build.ps1 package`.
