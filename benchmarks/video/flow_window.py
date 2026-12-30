"""Compare selection-only flow, local flow pose, and sliding-window BA.

Ground truth is used only after poses are written. Cache inputs are read-only.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from trajectory import reference, relative_error, score
from video_flow import Camera, compact, select, timeline
from video_flow_window import run_frontend
from video_sfm import save


def load_json(path):
    return json.loads(Path(path).read_text())


def solved_poses(rows):
    return {i: dict(R=row["R"], C=row["C"]) for i, row in enumerate(rows)
            if row.get("status") == "solved" and "R" in row and "C" in row}


def window_local_rmse(ref, poses, length):
    """Sim(3)-align each contiguous window independently. Reports local shape error."""
    rmses, counts = [], []
    ids = sorted(set(ref) & set(poses))
    if not ids:
        return dict(windows=0)
    start, stop = ids[0], ids[-1]
    for origin in range(start, stop - length + 2, length):
        window_ids = [i for i in ids if origin <= i < origin + length]
        if len(window_ids) < 6:
            continue
        local_ref = {i: ref[i] for i in window_ids}
        local_poses = {i: poses[i] for i in window_ids}
        try:
            metrics = score(local_ref, local_poses)
        except ValueError:
            continue
        if metrics.get("count", 0) >= 6:
            rmses.append(metrics["rmse_mm"])
            counts.append(metrics["count"])
    if not rmses:
        return dict(windows=0)
    values = np.asarray(rmses, float)
    return dict(windows=len(values), length=length, median_rmse_mm=float(np.median(values)),
                mean_rmse_mm=float(values.mean()), p95_rmse_mm=float(np.percentile(values, 95)),
                max_rmse_mm=float(values.max()), median_count=float(np.median(counts)))


def segment_drift(ref, poses, length, prefix):
    """Align the first `prefix` frames of each segment, then measure the rest."""
    drifts, skipped = [], []
    ids = sorted(set(ref) & set(poses))
    if not ids:
        return dict(segments=0)
    start, stop = ids[0], ids[-1]
    for origin in range(start, stop - length + 2, length):
        window_ids = [i for i in ids if origin <= i < origin + length]
        head = [i for i in window_ids if i < origin + prefix]
        tail = [i for i in window_ids if i >= origin + prefix]
        if len(head) < 3 or len(tail) < 3:
            continue
        local_ref = {i: ref[i] for i in window_ids}
        local_poses = {i: poses[i] for i in window_ids}
        details = {}
        try:
            score(local_ref, local_poses, details, fit_ids=set(head))
        except ValueError:
            continue
        tail_err = [details[i][0] for i in tail if i in details]
        if not tail_err:
            continue
        rmse = float(np.sqrt(np.mean(np.square(tail_err))))
        # A near-stationary prefix can make Sim(3) scale explode. Keep those
        # segments out of the drift aggregate and count them separately.
        head_c = np.array([poses[i]["C"] for i in head])
        spread = float(np.linalg.norm(head_c.max(0) - head_c.min(0)))
        if not np.isfinite(rmse) or rmse > 1e4 or spread <= 1e-9:
            skipped.append(origin)
            continue
        drifts.append(rmse)
    if not drifts:
        return dict(segments=0, skipped_degenerate=len(skipped))
    values = np.asarray(drifts, float)
    return dict(segments=len(values), skipped_degenerate=len(skipped), length=length,
                prefix=prefix, median_rmse_mm=float(np.median(values)),
                mean_rmse_mm=float(values.mean()), p95_rmse_mm=float(np.percentile(values, 95)),
                max_rmse_mm=float(values.max()))


def score_rows(scene, frames, rows):
    ref = reference(scene, frames)
    poses = solved_poses(rows)
    timestamps = [frame.get("timestamp") for frame in frames]
    details = {}
    overall = score(ref, poses, details, timestamps=timestamps)
    local = dict(window_30=window_local_rmse(ref, poses, 30),
                 window_90=window_local_rmse(ref, poses, 90),
                 drift_90=segment_drift(ref, poses, 90, 30),
                 drift_150=segment_drift(ref, poses, 150, 30))
    if overall.get("count", 0) >= 3 and all(t is not None for t in timestamps):
        ids = sorted(ref.keys() & poses.keys())
        x = np.array([poses[k]["C"] for k in ids])
        y = np.array([ref[k][0] for k in ids])
        x, y = x - x.mean(0), y - y.mean(0)
        u, singular, vt = np.linalg.svd(x.T @ y)
        rotation = u @ np.diag([1., 1., np.linalg.det(u @ vt)]) @ vt
        scale = (x @ rotation * y).sum() / max((x ** 2).sum(), 1e-12)
        overall["relative"] = {f"{dt}s": relative_error(ref, poses, timestamps, scale, dt)
                               for dt in (1, 5)}
        degs = np.array([details[i][1] for i in sorted(details)])
        overall["median_deg"] = float(np.median(degs))
        overall["p95_deg"] = float(np.percentile(degs, 95))
    return dict(solved=len(poses), gt=len(ref), global_sim3=overall, local=local)


def rerun_selection(directory, camera, threshold, budget, time_unit):
    frames = timeline(directory, time_unit)
    started = time.perf_counter()
    select(directory, frames, camera, threshold)
    compact(frames, budget)
    elapsed = time.perf_counter() - started
    return frames, dict(elapsed_s=elapsed, keyframes=sum(f["keyframe"] for f in frames),
                        frames=len(frames), threshold_deg=threshold, budget=budget)


def cached_pipeline_rows(cache):
    poses = load_json(cache / "video/poses.json")["frames"]
    frames = load_json(cache / "video/frames.json")["frames"]
    return frames, poses


def write_poses(path, rows):
    save(path, dict(schema_version=1, frames=rows))


def run(args):
    out = args.output
    out.mkdir(parents=True, exist_ok=False)
    camera = Camera(args.camera)
    directory = args.frames
    frames = timeline(directory, args.time_unit)
    report = dict(schema_version=1, scene=str(args.scene), frames_dir=str(directory),
                  camera=str(args.camera), cache=str(args.cache), ba=str(args.binary),
                  time_unit=args.time_unit, limit=args.limit, arms={})

    selection_frames, selection = rerun_selection(directory, camera, args.parallax,
                                                  args.budget, args.time_unit)
    cached_sel = args.cache / "video/selection.json"
    if cached_sel.exists():
        cached_flags = [bool(f["keyframe"]) for f in load_json(cached_sel)["frames"]]
        now_flags = [bool(f["keyframe"]) for f in selection_frames]
        selection["matches_cached_keyframes"] = cached_flags == now_flags
        selection["cached_keyframes"] = sum(cached_flags)
    report["arms"]["selection_only"] = dict(timing=selection, produces_pose=False)

    cache_frames, cache_poses = cached_pipeline_rows(args.cache)
    if args.limit:
        cache_frames, cache_poses = cache_frames[:args.limit], cache_poses[:args.limit]
    write_poses(out / "cached_pipeline_poses.json", cache_poses)
    report["arms"]["selection_only"]["cached_pipeline"] = dict(
        note="Existing room-flow poses: flow selected keyframes, then SfM and PnP.",
        cached_summary=load_json(args.cache / "video/summary.json")
        if (args.cache / "video/summary.json").exists() else None,
        score=score_rows(args.scene, cache_frames, cache_poses))

    vo_dir = out / "vo"
    vo_dir.mkdir()
    vo_rows, vo_summary = run_frontend(directory, frames, camera, mode="vo", limit=args.limit)
    write_poses(vo_dir / "poses.json", vo_rows)
    report["arms"]["flow_vo"] = dict(timing=vo_summary,
                                     score=score_rows(args.scene, frames[:len(vo_rows)], vo_rows))

    ba_dir = out / "window_ba"
    ba_dir.mkdir()
    ba_rows, ba_summary = run_frontend(directory, frames, camera, mode="window_ba",
                                       binary=args.binary, window=args.window,
                                       stride=args.stride, limit=args.limit)
    write_poses(ba_dir / "poses.json", ba_rows)
    report["arms"]["window_ba"] = dict(timing=ba_summary,
                                       score=score_rows(args.scene, frames[:len(ba_rows)], ba_rows))

    save(out / "report.json", report)
    print(json.dumps(report, indent=2))
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frames", type=Path, required=True)
    parser.add_argument("--scene", type=Path, required=True)
    parser.add_argument("--camera", type=Path, required=True)
    parser.add_argument("--cache", type=Path, required=True)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--time-unit", default="s", choices=("s", "ns", "manifest"))
    parser.add_argument("--parallax", type=float, default=1.25)
    parser.add_argument("--budget", type=int, default=200)
    parser.add_argument("--window", type=int, default=12)
    parser.add_argument("--stride", type=int, default=3)
    parser.add_argument("--limit", type=int, default=0)
    args = parser.parse_args()
    if args.limit <= 0:
        args.limit = None
    run(args)
