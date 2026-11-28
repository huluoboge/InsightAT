# BA Snapshot Contract

`isat_ba_problem` is a solver-independent on-disk description of one BA
problem. The incremental SfM pipeline can capture it at a Ceres call boundary,
and Ceres can replay the same description. A future solver can consume the
same problem without changing the format. It is a
differential-regression format, not a solver configuration format.

## Layout and versioning

Each case is a directory containing one project-native IDC file:

```text
problem.isat_ba
```

`problem.isat_ba` uses the project's IDC (Insight Data Container) format:
the standard `ISAT` header, version, JSON descriptor, 8-byte-aligned binary
payload, and named typed blobs. Its descriptor has
`format = "isat_ba_problem"` and `schema_version = 1`; the descriptor replaces
a BA-specific manifest.

The problem container contains only the BA problem:

- cameras, poses, points, observations, observation IDs and pixel sigmas;
- image-to-camera mapping and pose/point/intrinsic fixed masks;
- camera distance priors, focal and Tikhonov settings;
- Huber settings and the explicit intrinsic release threshold.

When capture/replay completes successfully, the same container optionally
contains `reference/*` blobs and reference RMSE/residual metrics in the
descriptor. Failed calls keep the problem blobs without a reference. The
reference solver name belongs in descriptor metadata (`reference_is_ceres` or
tags), never in problem blobs.

## Numerical semantics

An observation with pixel standard deviation `sigma` contributes

```text
r = (projection - observation) / sigma
```

before the robust loss. `sigma <= 0` means `sigma = 1`. The Huber threshold is
in these whitened residual units; the current pipeline uses `4 px` and
therefore treats sigma as the pixel-domain noise scale.

The focal prior is dimensionless:

```text
r_f = sqrt(weight) * (fx - fx_initial) / fx_initial
```

The camera-distance prior is also dimensionless:

```text
r_d = sqrt(weight) * (||C_a - C_b|| - distance) / distance
```

`fx_initial` and the current pose/camera values are the values in the
snapshot input. A prior is omitted when its weight is non-positive or its
scale is invalid.

`tikhonov_lambda` is an explicit quadratic prior around the snapshot input
state for every active parameter block. It is not equivalent to merely
choosing a larger LM damping value: damping changes the linear step, whereas
Tikhonov contributes to the objective and remains present in every
linearization. The problem format records the prior; the solver chooses its
internal parameterization.

## Progressive intrinsics schedule

The pipeline owns the schedule and records its effective masks in
`fix_intrinsics_flags`. The format records the resulting problem; it does not
recompute the schedule:

- early cameras: focal/aspect and distortion remain fixed;
- after enough observations: focal is released first;
- later phases release the remaining intrinsic terms subject to bounds;
- compact BA may still fix intrinsics when shared-camera tracks are omitted.

The replay solver must consume these masks exactly. It must not infer a
different schedule from the number of observations in the compact problem.

## Gauge and fixed blocks

Fixed poses, points, and individual intrinsic fields are constants, not
zero-weight variables. If the caller wants a gauge constraint, it must provide
the corresponding fixed block in the problem. If the caller wants a metric
distance prior, it must provide that prior explicitly. The I/O layer does not
anchor a pose, add a distance prior, infer a gauge, or rescale a solved result.
Solver-specific gauge diagnostics may be stored in a reference result or tags,
but they do not alter the problem blobs.

## Replay

`isat_ba_replay --snapshot <case>` loads exactly one problem with Ceres, checks
that fixed blocks are unchanged, and prints metrics next to the captured
reference. Batch replay and project-level registration checks must compare
both BA metrics and downstream registration, not RMSE alone. Solver iteration
limits, tolerances, and thread counts are supplied by the replay runner and
are intentionally absent from the problem format.

## Pipeline capture

Capture is disabled by default. Enable it with
`isat_sfm --ba-snapshot`; each pipeline invocation creates a unique run
directory:

```text
<work-dir>/ba_snapshot/run_YYYYMMDD_HHMMSS_pid/ba_NNNNNN/problem.isat_ba
```

An explicit `--ba-snapshot-dir` can be used instead. The case counter is
monotonic across the whole pipeline run, including initial two-view BA,
global BA (including outlier-rejection rounds), local BA, and fixed-pose
point-only BA. The `problem_kind` and `pipeline_stage` metadata identify the
kind of solve. The optional reference is the Ceres result for that call. A
successful run stores both problem and reference; a failed run stores the
problem when `--ba-snapshot-capture-failures 1` is enabled. A new run never
reuses an existing run directory.
