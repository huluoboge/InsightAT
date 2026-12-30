"""Score solved video poses against TUM RGB-D or TUM-VI, using repository conventions."""
import argparse
import csv
import gzip
import json
from pathlib import Path

import cv2
import numpy as np


def rotation(row):
    q = row / np.linalg.norm(row)
    return cv2.Rodrigues(q[:3] * (2*np.arctan2(np.linalg.norm(q[:3]), q[3]) /
                                 max(np.linalg.norm(q[:3]), 1e-15)))[0]


def reference(scene, frames):
    if (scene / "groundtruth.txt").exists():
        gt = np.loadtxt(scene / "groundtruth.txt")
        candidates = []
        for i, frame in enumerate(frames):
            delta = abs(gt[:, 0]-frame["timestamp"])
            candidates.extend((delta[j], i, j) for j in np.flatnonzero(delta < .020))
        taken, matches = set(), {}
        for _, i, j in sorted(candidates):
            if i not in matches and j not in taken:
                matches[i] = gt[j, 1:4], rotation(gt[j, 4:])
                taken.add(j)
        return matches
    import yaml
    chain = yaml.safe_load((scene / "dso/camchain.yaml").read_text())
    extrinsic = np.linalg.inv(np.array(chain["cam0"]["T_cam_imu"]))
    rows = [line.split(",") for line in (scene / "mav0/mocap0/data.csv").read_text().splitlines()
            if line and not line.startswith("#")]
    ts = np.array([int(row[0]) for row in rows])
    gt = np.array([row[1:] for row in rows], float)
    matches = {}
    for i, frame in enumerate(frames):
        t = int(Path(frame["path"]).stem)
        j = np.searchsorted(ts, t)
        if j == len(ts) or t < ts[0]:
            continue
        if t == ts[j]:
            pos, rot = gt[j, :3], rotation(gt[j, [4, 5, 6, 3]])
        else:
            gap = ts[j]-ts[j-1]
            if gap > 20000000:
                continue
            w = (t-ts[j-1])/gap
            pos = (1-w)*gt[j-1, :3] + w*gt[j, :3]
            a, b = (rotation(gt[k, [4, 5, 6, 3]]) for k in (j-1, j))
            rot = a @ cv2.Rodrigues(w * cv2.Rodrigues(a.T @ b)[0])[0]
        matches[i] = pos + rot @ extrinsic[:3, 3], rot @ extrinsic[:3, :3]
    return matches


def score(ref, poses, details=None, fit_ids=None, timestamps=None, *, metric=False):
    ids = sorted(ref.keys() & poses.keys())
    if len(ids) < 3:
        return {"count": len(ids)}
    x = np.array([poses[k]["C"] for k in ids])
    y = np.array([ref[k][0] for k in ids])
    fit = np.array([fit_ids is None or i in fit_ids for i in ids])
    if fit.sum() < 3:
        raise ValueError("Not enough reference samples for alignment")
    x, y = x-x[fit].mean(0), y-y[fit].mean(0)
    u, singular, vt = np.linalg.svd(x[fit].T @ y[fit])
    if singular[1] <= 1e-10 * singular[0]:
        raise ValueError("Degenerate trajectory for alignment")
    a = u @ np.diag([1., 1., np.linalg.det(u @ vt)]) @ vt
    scale = (x[fit] @ a * y[fit]).sum() / (x[fit]**2).sum()
    fitted_scale = scale
    if metric:
        scale = 1.0
    aligned = x @ a * scale
    errors = np.linalg.norm(aligned-y, axis=1)*1000
    rel = [ref[k][1].T @ a.T @ np.array(poses[k]["R"]).reshape(3, 3).T for k in ids]
    degrees = np.degrees(np.arccos(np.clip((np.trace(rel, axis1=1, axis2=2)-1)/2, -1, 1)))
    if details is not None:
        details.update({i: (round(mm, 5), round(deg, 6))
                        for i, mm, deg in zip(ids, errors, degrees)})
    result = summary(errors, degrees)
    if metric:
        result.update(alignment="SE(3)", fitted_scale=fitted_scale,
                      scale_error_pct=100 * abs(1 / fitted_scale - 1) if fitted_scale > 0 else None)
    if timestamps is not None:
        result["relative"] = {f"{dt}s": relative_error(ref, poses, timestamps, scale, dt)
                              for dt in (1, 5)}
    return result


def relative_error(ref, poses, timestamps, scale, dt):
    """RPE in the first camera frame. Reuse the single global scale for all pairs."""
    t = np.asarray(timestamps, dtype=float)
    if not np.isfinite(t).all() or np.any(np.diff(t) <= 0):
        raise ValueError("RPE requires increasing timestamps in seconds")
    errors, angles = [], []
    available = 0
    for i, j in enumerate(np.searchsorted(t, t+dt)):
        k = min(len(t)-1, j)
        if k and abs(t[k-1]-t[i]-dt) < abs(t[k]-t[i]-dt):
            k -= 1
        if abs(t[k]-t[i]-dt) > .03 or i not in ref or k not in ref:
            continue
        available += 1
        if i not in poses or k not in poses:
            continue
        p, q = poses[i], poses[k]
        rp, rq = (np.reshape(z["R"], (3, 3)) for z in (p, q))
        (a, u), (b, v) = ref[i], ref[k]
        delta = scale*(rp @ np.subtract(q["C"], p["C"])) - u.T @ (b-a)
        rotation_error = (rp @ rq.T).T @ (u.T @ v)
        errors.append(np.linalg.norm(delta)*1000)
        angles.append(np.degrees(np.arccos(np.clip((np.trace(rotation_error)-1)/2, -1, 1))))
    metrics = summary(np.asarray(errors), np.asarray(angles))
    if angles:
        metrics["p95_deg"] = float(np.percentile(angles, 95))
    return dict(available=available, **metrics)


def summary(errors, degrees):
    if not len(errors):
        return {"count": 0}
    return dict(count=len(errors), p95_mm=float(np.percentile(errors, 95)),
                over_50_mm=int((errors > 50).sum()), rmse_mm=float(np.mean(errors**2)**.5),
                median_mm=float(np.median(errors)), max_mm=float(errors.max()),
                rmse_deg=float(np.mean(degrees**2)**.5))


def endpoints(ref, solved):
    # Split at the long unobserved traversal, never interpolate across the gap.
    valid = sorted(ref)
    if len(valid) < 6:
        raise ValueError("Need reference data at both ends")
    cut = int(np.argmax(np.diff(valid))) + 1
    if valid[cut]-valid[cut-1] <= 1:
        raise ValueError("No gap in reference coverage")
    start, end = valid[:cut], valid[cut:]
    if len(end) < 3 or len(start) < 3:
        raise ValueError("Insufficient endpoint coverage")
    errors = {}
    if len(set(start) & solved.keys()) < 3:
        raise ValueError("Insufficient solved start poses")
    score(ref, solved, errors, set(start))

    def section(ids):
        samples = [errors[i] for i in ids if i in errors]
        metrics = summary(*np.asarray(samples).reshape(-1, 2).T)
        return dict(first=ids[0], last=ids[-1], available=len(ids), **metrics)

    return dict(start=section(start), end=section(end),
                unobserved_frames=end[0]-start[-1]-1,
                unobserved_solved=sum(i in solved for i in range(start[-1]+1, end[0])))


def evaluate_submaps(scene, work, output=None, endpoint_only=False):
    quality = work / "video/quality.json"
    state = json.loads(quality.read_text())["status"] if quality.exists() else "unknown"
    if state not in ("unknown", "supported", "warning", "low_confidence"):
        raise ValueError("Latest merge did not produce a global trajectory")
    frames = json.loads((work / "video/poses.json").read_text())["frames"]
    ref = reference(scene, frames)
    solved = {i: p for i, p in enumerate(frames) if p["status"] == "solved"}
    details = {}
    overall = score(ref, solved, details, timestamps=[p["timestamp"] for p in frames])
    report = dict(frames=len(frames), solved=len(solved), geometry_status=state,
                  longest_gap=int(max(np.diff([-1, *solved, len(frames)]))-1))
    # Partition the already aligned errors, retaining one scale and transform.
    if any(p.get("source") == "sfm" for p in solved.values()):
        report["by_source"] = {}
        for source in ("sfm", "pnp"):
            samples = [value for i, value in details.items() if solved[i]["source"] == source]
            mm, degrees = np.asarray(samples).reshape(-1, 2).T
            report["by_source"][source] = summary(mm, degrees)
    if endpoint_only:
        report["covered_only"] = overall
        report["aligned_on_start"] = endpoints(ref, solved)
    else:
        report["all"] = overall
    if output:
        with gzip.open(output, "wt", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["frame", "path", "timestamp_s", "maps", "status",
                             "position_mm", "rotation_deg", "source"])
            for i, p in enumerate(frames):
                writer.writerow([p["frame"], p["path"], p["timestamp"],
                                 " ".join(map(str, p.get("maps", []))), p["status"],
                                 *details.get(i, ("", "")), p.get("source", "")])
    return report


def evaluate(scene, work, output=None, endpoint_only=False):
    frames = json.loads((work / "video/poses.json").read_text())["frames"]
    ref = reference(scene, frames)
    solved = {i: f for i, f in enumerate(frames) if f["status"] == "solved"}
    kf = {i: f for i, f in solved.items() if f["source"] == "sfm"}
    manifest = json.loads((work / "video/frames.json").read_text())["frames"]
    checkpoint = work / "incremental_sfm/final_refinement/checkpoint/checkpoint.json"
    initial = json.loads(checkpoint.read_text())["poses"]
    before = {i: initial[f["image_index"]] for i, f in enumerate(manifest)
              if f["keyframe"] and initial[f["image_index"]]["registered"] and i in kf}
    longest = max(np.diff([-1, *solved, len(frames)]))-1
    details = {}
    overall = score(ref, solved, details)
    if output:
        with gzip.open(output, "wt", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["frame", "path", "timestamp_s", "keyframe", "source", "status",
                             "inliers", "rmse_px", "init", "retry", "position_mm", "rotation_deg"])
            for i, p in enumerate(frames):
                writer.writerow([p["frame"], p["path"], p["timestamp"], manifest[i]["keyframe"],
                                 p["source"], p["status"], p.get("inliers"), p.get("rmse_px"),
                                 p.get("init"), p.get("retry", False), *details.get(i, ("", ""))])
    report = dict(frames=len(frames), solved=len(solved), longest_gap=int(longest),
                selected=len(initial), registered=len(kf), before=score(ref, before),
                after=score(ref, {i: kf[i] for i in before}), all=overall,
                nonkey=score(ref, {i: p for i, p in solved.items() if i not in kf}))
    if endpoint_only:
        report["covered_only"] = report.pop("all")
        report["aligned_on_start"] = endpoints(ref, solved)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("work", type=Path)
    parser.add_argument("--per-frame", type=Path, help="Optional .csv.gz diagnostics")
    parser.add_argument("--endpoints", action="store_true",
                        help="Evaluate discontinuous GT and measure end drift after start alignment")
    parser.add_argument("--submaps", action="store_true", help="Score merged or globally adjusted video poses")
    args = parser.parse_args()
    if args.submaps:
        evaluate = evaluate_submaps
    print(json.dumps(evaluate(args.scene, args.work, args.per_frame, args.endpoints), indent=2))
