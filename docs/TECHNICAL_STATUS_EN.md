# InsightAT Technical Status

**InsightAT: Simple Automated SfM**

[Simplified Chinese](TECHNICAL_STATUS.md) | **English**

| Item | Value |
|------|-------|
| Software | InsightAT |
| Version | `0.3.3` (`VERSION`) |
| Document date | 2026-12-24 |
| License | MIT License, Copyright (c) 2026 Yang Hu |
| Citation | DOI [10.5281/zenodo.20042104](https://doi.org/10.5281/zenodo.20042104) |

This page is a status board: what the current build can do, the default path, benchmark figures, and explicit boundaries. Design details live in [`design/`](design/README.md). The long-form technical narrative lives in [`report/report-en.md`](report/report-en.md).

## Current capabilities

- CLI-first single-machine sparse reconstruction: `isat_sfm -i <images> -w <work>`
- Frozen task input: `create-at-task` → `extract -t` → `isat_sfm --existing-task`
- Electron GUI and COLMAP sparse viewer
- CUDA path for PopSift, cascade-hash matching, and geometry; global BA prefers `cuda-ba` and falls back to Ceres
- One Linux AppImage; one Windows zip with GUI, Viewer, and CLI

## Default pipeline

```text
create → extract → match → tracks → seed_eval → incremental_sfm
```

`undistort` is optional. Results land in `<work>/incremental_sfm/`.

![Pipeline](assets/pipeline/isat_sfm_pipeline.svg)

## Key defaults

| Item | Default |
|------|---------|
| Backends | With CUDA: `extract/match/geo = cuda`, matcher `cascade-gpu` |
| BA | Prefer `cuda-ba` when CUDA is available, otherwise Ceres |
| `--image-max-dim` | `isat_sfm` passes 3200 |
| `--auto-exhaustive-max-images` | 60 |
| `--focal-from-geo` | `auto` |
| `--geo-min-inliers` / `--geo-thresh-f` | 10 / 16 px |

Stage and CLI details are in [`design/pipeline.md`](design/pipeline.md).

## Benchmarks

Historical ETH3D training-subset comparison on 13 scenes, GTX 1060 6GB:

| System | End-to-end total |
|--------|-----------------:|
| COLMAP | 1264.7 s |
| InsightAT v0.1 | 761.3 s |
| InsightAT v0.2 | 523.1 s |

These figures depend on hardware and timing scope; treat them as order-of-magnitude references. CUDA-BA progress for 0.3.0 is in [`CHANGELOG.md`](../CHANGELOG.md). Scripts live in [`benchmarks/README.md`](../benchmarks/README.md); figures live in [`assets/benchmarks/`](assets/benchmarks/).

## Not implemented

- Clustering, Sim3 merging, pose-graph optimization, multi-node scheduling
- Parent-task pose bootstrapping
- CRS / GNSS / IMU / GCP in the default solve
- Fully CUDA incremental SfM

See [`design/roadmap.md`](design/roadmap.md).

## Documentation map

| Content | Location |
|---------|----------|
| Project homepage | [`index.html`](index.html) |
| Living design | [`design/`](design/README.md) |
| Technical report | [`report/report-en.md`](report/report-en.md) |
| Development journal | [`journal/`](journal/README.md) |
