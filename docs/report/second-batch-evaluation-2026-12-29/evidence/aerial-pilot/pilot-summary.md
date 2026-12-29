# HEIG-VD drone_heig_2019 — full 32-image pilot

## Run identity and input

- Host: jones-5090, Ubuntu; run window 2026-12-29 21:49:22–21:49:55 Asia/Shanghai.
- Branch / source: `feature/pinhole`, clean checkout, HEAD
  `c7bca9551874232a951e2cb53ea6622351e4e3fe`.
- CLI: `isat` 0.3.3, built from that HEAD; build exit status 0.
- Dataset: `heig-vd-geo/scop-datasets`, revision
  `5f7d2055e75981d829a7bfa5b11b5399d1bbf521`, dataset path
  `datasets/drone_heig_2019`.
- Transfer audit: 46 files present; 45/45 SHA-256 entries pass. All 32 images
  are 5472×3648 JPG; total image bytes 280,235,884.
- Source files: `input/MANIFEST.json`, `input/TRANSFER-SHA256SUMS`,
  `input/POINT_SPLIT.json`; observation audit: `input-audit.txt`.
- Manifest hashes: `MANIFEST.json`
  `c5acf968ee2905208ccafc378a896e096982f2a41c394c59d6ccd3611578a654`;
  transfer sums `ce6bc6c6c1e69da9746f85037bacb25ff50c8f7dc2f04282b185145a97dce649`.
- Fixed pipeline image-list hashes: `images_sha256`
  `c7860623c45af14a4a48c968bb3b1cbc6a27b3396e97b5c03f21556af34a91fd`;
  `absolute_images_sha256`
  `f61502b6b402869e749388a1aadc3644e6c9e938c958bc93cce48e5a4abd7fac`.

## Reconstruction

Command:

```text
/tmp/insightat-second-batch/aerial-pilot/build-c7bca9/isat_sfm -i /tmp/insightat-second-batch/aerial-pilot/input/images -w /tmp/insightat-second-batch/aerial-pilot/work-default-refine-on --refine on --random-seed 42
```

Only the image directory entered SfM. No GCP/CP coordinates or `opk.txt`
poses were passed to reconstruction. No formal calibration was provided:
EXIF supplied the initial Brown model, `fx=fy=4256.0005 px`,
`cx=2736`, `cy=1824`; final refinement produced `fx=fy=4394.5223 px`,
`k1=-0.01680994`, `k2=0.01583923`, `p1=p2=0`. This is a self-calibration /
approximate-initial-value result, not a known-calibration result.

- Outcome: completed, 32/32 registered (100%), one connected component,
  55,710 sparse points, 172,969 final observations.
- Final reprojection median / RMSE: 0.7769 / 1.1815 px.
- All three high-precision rounds were accepted; final reregistration
  accepted, with zero flagged or failed images.
- Stage elapsed times from pipeline events: create 0.170 s; extract 3.030 s;
  match 1.021 s; tracks 0.116 s; seed evaluation 20.794 s;
  incremental SfM 7.354 s; total 32.486 s.
- `/usr/bin/time -v`: elapsed 32.57 s; peak RSS 2,001,528 kB
  (about 1.91 GiB); exit status 0.
- GPU: RTX 5090 D v2, 24,455 MiB total. One-second `nvidia-smi` sampling
  peaked at 989 MiB used and 93% utilization; this is sampled, not an
  instantaneous hardware maximum.
- Matching: 484/496 image pairs met the 16-match output threshold; 12 did
  not. Those pairs are listed in `failed-pairs.txt`. No image failed
  registration and the run emitted no pipeline warnings.

## Independent checkpoint evaluation

The fixed, disjoint split is 8 GCPs
`101,200,201,303,305,400,402,405` and 22 hold-out CPs
`102,103,104,105,106,107,108,203,204,205,206,207,208,209,210,300,301,302,304,401,403,404`.
All 206 image observations were mapped to the 32-image manifest. Each point
was triangulated from its 2D observations and final SfM cameras. A 7-DoF
similarity was fitted only from the eight GCP coordinates; the 22 hold-out
coordinates were compared only after that transform was fixed. No OPK pose
was used.

- Hold-out CPs evaluated: 22/22.
- 3D error: RMSE 0.4489 m; mean 0.4106 m; median 0.4200 m; maximum
  0.9392 m (CP 209).
- Per-CP 3D Euclidean errors (metres):

| CP | Error | CP | Error |
|---:|---:|---:|---:|
| 102 | 0.3938 | 103 | 0.3827 |
| 104 | 0.4748 | 105 | 0.5142 |
| 106 | 0.4885 | 107 | 0.5746 |
| 108 | 0.5437 | 203 | 0.3696 |
| 204 | 0.5246 | 205 | 0.4706 |
| 206 | 0.5108 | 207 | 0.0710 |
| 208 | 0.3333 | 209 | 0.9392 |
| 210 | 0.1054 | 300 | 0.3919 |
| 301 | 0.3770 | 302 | 0.2471 |
| 304 | 0.1843 | 401 | 0.1941 |
| 403 | 0.4964 | 404 | 0.4461 |

`checkpoint-evaluation.json` contains each CP's XYZ error vector, observation
count, reprojection residual, the control residuals, fitted Sim(3), and hashes
of the input/model files. A row/column rotation-convention error in the first
evaluation was corrected; the pre-fix calculation is preserved separately in
`checkpoint-evaluation-pre-fix.json`. Control residuals are fit diagnostics,
not independent accuracy estimates.

## Evidence files

- Run events: `events.ndjson`; stderr/tool output: `stderr.log`.
- Resource logs: `time-v.txt`, `gpu-samples.csv`.
- Configuration / output: `work-default-refine-on/pipeline_config.json`,
  `work-default-refine-on/result.json`,
  `work-default-refine-on/sfm_timing.json`,
  `work-default-refine-on/incremental_sfm/final_refinement/report.json`,
  `work-default-refine-on/incremental_sfm/colmap/sparse/0/`.
- Command and exit codes: `run-command.txt`, `run.exit`, `build.exit`.
- Checkpoint evaluation implementation / output:
  `evaluate_checkpoints.py`, `checkpoint-evaluation.json`,
  `checkpoint-evaluation-pre-fix.json`, `checkpoint-evaluation.log`,
  `checkpoint-evaluation.exit`, `reproduce_prefx_evaluation.py`.
- No product source, default, documentation, or checkout files were changed.
