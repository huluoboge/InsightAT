"""Recover metric body poses from independent synchronized slot SfM trajectories."""
import argparse
import csv
import json
import tempfile
from collections import defaultdict
from pathlib import Path

import numpy as np

from rig_import import calibration, digest


def mount(slot):
    x, y, z, _ = q = slot["q_body_to_sensor_xyzw"]
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + 2*(q[3]*skew + skew @ skew), np.array(slot["center_in_body_m"])


def nearest_rotation(matrix):
    u, _, vt = np.linalg.svd(matrix)
    return u @ np.diag([1., 1., np.linalg.det(u @ vt)]) @ vt


def fit(a, b, motion):
    # Eliminate the constant map translation before solving for both positive scales.
    design = np.stack([a, -b], axis=2)
    weights = np.ones(len(a))
    for _ in range(6):
        x = design - np.average(design, axis=0, weights=weights)
        y = motion - np.average(motion, axis=0, weights=weights)
        w = np.sqrt(weights)[:, None]
        scale, _, rank, singular = np.linalg.lstsq(
            (x*w[:, :, None]).reshape(-1, 2), (y*w).ravel(), rcond=1e-7)
        if rank < 2 or min(scale) <= 0:
            return None
        residual = np.linalg.norm(x @ scale-y, axis=1)
        weights = np.minimum(1., max(np.median(residual)*2, 1e-8)/np.maximum(residual, 1e-10))
    return scale, np.median(design @ scale-motion, axis=0), singular[-1]


def align(first, second, slots):
    """Express both maps in the first map's orientation and metric units."""
    common = sorted(first.keys() & second.keys())
    if len(common) < 12:
        return dict(scale_status="scale_unknown", reason="insufficient_common_groups")
    (ra, ca), (rb, cb) = map(mount, slots)
    baseline = np.linalg.norm(ca-cb)
    if baseline < 1e-6:
        return dict(scale_status="scale_unknown", reason="coincident_centers")
    body_a = np.array([ra.T @ first[k][0] for k in common])
    body_b = np.array([rb.T @ second[k][0] for k in common])
    rotations = body_a.transpose(0, 2, 1) @ body_b
    train = np.arange(len(common)) % 5 != 0
    q = nearest_rotation(np.median(rotations[train], axis=0))
    good = np.linalg.norm(rotations-q, axis=(1, 2)) < .035
    if (good & train).sum() < .75*train.sum() or (good & ~train).sum() < 2:
        return dict(scale_status="scale_unknown", reason="inconsistent_rotations")
    q = nearest_rotation(rotations[good & train].mean(0))
    a = np.array([first[k][1] for k in common])
    b = np.array([second[k][1] for k in common]) @ q.T
    motion = body_a.transpose(0, 2, 1) @ (ca-cb)
    use = train & good
    excitation = np.linalg.norm(np.std(motion[use], axis=0))
    if excitation < .08*baseline:
        return dict(scale_status="scale_unknown", reason="weak_rotation")
    solution = fit(a[use], b[use], motion[use])
    if solution is None:
        return dict(scale_status="scale_unknown", reason="rank_or_scale")
    scales, translation, sigma = solution
    errors = np.linalg.norm(scales[0]*a-scales[1]*b-motion-translation, axis=1)
    holdout = np.median(errors[~train & good])
    if holdout > .15*excitation or np.median(errors[use]) > .15*excitation:
        return dict(scale_status="scale_unknown", reason="excess_trajectory_error")
    for window in np.array_split(np.flatnonzero(use), 2):
        part = fit(a[window], b[window], motion[window])
        if part is None or np.max(abs(part[0]/scales-1)) > .05:
            return dict(scale_status="scale_unknown", reason="unstable_scale")
    transforms = [(scales[0], np.eye(3), np.zeros(3)), (scales[1], q, translation)]
    body = defaultdict(list)
    for track, slot, (scale, rot, shift) in zip((first, second), slots, transforms):
        sensor, center = mount(slot)
        for key, (r, c) in track.items():
            orientation = sensor.T @ r @ rot.T
            body[key].append((orientation, scale*rot @ c + shift - orientation.T @ center))
    reject = {k for k, ok, e in zip(common, good, errors) if not ok or e > .5*excitation}
    poses = []
    for key, estimates in sorted(body.items()):
        if key in reject:
            continue
        matrices, centers = zip(*estimates)
        poses.append(dict(group_id=key, R=nearest_rotation(np.mean(matrices, axis=0)).ravel().tolist(),
                          C=np.mean(centers, axis=0).tolist(), support=len(estimates)))
    return dict(scale_status="metric", poses=poses, common=len(common), rejected=len(reject),
                holdout_m=float(holdout), excitation_m=float(excitation), min_singular=float(sigma),
                transforms=[dict(scale=float(s), rotation=r.ravel().tolist(), translation=t.tolist())
                            for s, r, t in transforms])


def stitch(parts):
    """Merge overlapping same-slot local maps using a held-out set of shared exposures."""
    parts = sorted(parts, key=len, reverse=True)
    joined = dict(parts.pop(0))
    while parts:
        index = max(range(len(parts)), key=lambda i: len(joined.keys() & parts[i].keys()))
        local = parts.pop(index)
        shared = sorted(joined.keys() & local.keys())
        if len(shared) < 8:
            raise ValueError("disconnected segments: need at least eight shared poses")
        rotations = np.array([joined[k][0].T @ local[k][0] for k in shared])
        train = np.arange(len(shared)) % 4 != 0
        q = nearest_rotation(np.median(rotations[train], axis=0))
        a = np.array([joined[k][1] for k in shared])
        b = np.array([local[k][1] for k in shared]) @ q.T
        left = a[train] - a[train].mean(0)
        right = b[train] - b[train].mean(0)
        if np.linalg.norm(right) < 1e-8 or np.linalg.norm(left) < 1e-8:
            raise ValueError("stationary segment overlap")
        scale = np.sum(left*right)/np.sum(right**2)
        shift = np.median(a[train]-scale*b[train], axis=0)
        radius = np.sqrt(np.mean(np.sum(left**2, axis=1)))
        errors = np.linalg.norm(a-scale*b-shift, axis=1)
        if (scale <= 0 or np.max(errors[~train]) > .05*radius or
                np.median(errors) > .02*radius or np.max(np.linalg.norm(
                    rotations-q, axis=(1, 2))) > .05):
            raise ValueError("inconsistent segment overlap")
        for key, (r, c) in local.items():
            joined.setdefault(key, (r @ q.T, scale*q @ c+shift))
    return joined


def load_map(path, rows, slot):
    # A native SfM directory uses local image_index. Resolve its original paths first.
    remap = None
    if path.is_dir():
        by_path = {Path(row["path"]).resolve(): i for i, row in rows.items()
                   if row["slot_id"] == slot}
        project = json.loads((path / "images_all.json").read_text())
        remap = {image["image_index"]: by_path[Path(image["path"]).resolve()]
                 for image in project["images"]}
        path = path / "incremental_sfm/poses.json"
    track = {}
    for pose in json.loads(path.read_text())["poses"]:
        if pose.get("status", "solved") != "solved":
            continue
        index = pose["image_index"]
        record = rows[remap[index] if remap is not None else index]
        key = record["group_id"]
        r, c = np.array(pose["R"], float).reshape(3, 3), np.array(pose["C"], float)
        if (record["slot_id"] != slot or key in track or c.shape != (3,) or
                not np.isfinite(c).all() or not np.allclose(r.T @ r, np.eye(3), atol=1e-5)
                or np.linalg.det(r) < 0):
            raise ValueError("invalid slot, pose, or repeated capture")
        track[key] = r, c
    return track


def run(work, inputs):
    folder = work / "rig"
    checks = json.loads((work / "pipeline_config.json").read_text())["rig"]
    for path in (folder / "captures.csv", folder / "calibration.json", work / "images_all.json"):
        if checks[path.name] != digest(path):
            raise ValueError(f"project changed: {path}")
    config = json.loads((folder / "calibration.json").read_text())
    calibration(config)
    rig, = config["rigs"]
    slots = rig["slots"]
    if len(slots) != 2 or any(s.get(k, 0) for s in slots for k in ("offset_ms", "readout_ms")):
        raise ValueError("expected two synchronized global shutter slots")
    names = [s["id"] for s in slots]
    rows = {}
    times = {}
    with (folder / "captures.csv").open() as stream:
        for row in csv.DictReader(stream):
            if row["status"] != "imported":
                continue
            group = row["group_id"]
            if times.setdefault(group, row["timestamp_ns"]) != row["timestamp_ns"]:
                raise ValueError("asynchronous captures")
            rows[int(row["image_index"])] = row
    session, = {row["session_id"] for row in rows.values()}
    tracks = [stitch([load_map(path, rows, name) for path in paths])
              for name, paths in zip(names, inputs)]
    result = align(*tracks, slots)
    result["slots"] = names
    result["maps"] = [[str(path.resolve()) for path in parts] for parts in inputs]
    for pose in result.get("poses", []):
        pose.update(session_id=session, rig_id=rig["id"])
    with tempfile.NamedTemporaryFile(mode="w", dir=folder, delete=False) as output:
        json.dump(result, output, allow_nan=False)
    Path(output.name).replace(folder / "alignment.json")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("work", type=Path)
    parser.add_argument("--first", nargs="+", required=True, type=Path)
    parser.add_argument("--second", nargs="+", required=True, type=Path)
    args = parser.parse_args()
    print(run(args.work, [args.first, args.second])["scale_status"])
