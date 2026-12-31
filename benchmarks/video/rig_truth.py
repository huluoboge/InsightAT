"""Score a single synchronized Rig sequence using body-frame ground truth."""
import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np

from trajectory import relative_error, rotation, score


def evaluate(scene, work, map_id=None, reference=None):
    folder = work / "rig"
    if map_id is not None:
        folder = folder / "maps" / str(map_id)
    doc = json.loads((folder / "body_poses.json").read_text())
    poses = {int(p["group_id"]): p for p in doc["poses"]}
    if len(poses) != len(doc["poses"]):
        raise ValueError("scoring requires unique timestamp group IDs within a map")
    source, truth = body_reference(scene, poses, reference)
    metric = score(truth, poses, metric=True)
    # relative_error uses dense indices, while Rig keys are absolute nanoseconds.
    ordered = sorted(poses)
    gt = {i: truth[t] for i, t in enumerate(ordered) if t in truth}
    trajectory = {i: poses[t] for i, t in enumerate(ordered)}
    times = [(t-ordered[0])*1e-9 for t in ordered]
    metric["relative"] = {f"{dt}s": relative_error(gt, trajectory, times, 1., dt)
                          for dt in (1, 5, 10)}
    return dict(**doc["summary"], reference_csv=str(source), metric=metric,
                sim3=score(truth, poses))


def body_reference(scene, poses, reference=None):
    root = scene / "mav0"
    source = root / "mocap0/data.csv"
    if not source.exists():
        source = root / "state_groundtruth_estimate0/data.csv"
    if reference is not None:
        source = reference
    with source.open() as stream:
        data = [line[:8] for line in csv.reader(stream) if line and not line[0].startswith("#")]
    ts = np.array([int(row[0]) for row in data])
    if not len(ts) or np.any(np.diff(ts) <= 0):
        raise ValueError("reference timestamps must be strictly increasing")
    values = np.array([row[1:] for row in data], float)
    truth = {}
    for t in poses:
        i = ts.searchsorted(t)
        # Epoch times rounded through double can differ by one ULP (256 ns).
        nearest = min((j for j in (i-1, i) if 0 <= j < len(ts)), key=lambda j: abs(ts[j]-t))
        if abs(ts[nearest]-t) <= 256:
            i = nearest
        elif i == len(ts) or t < ts[0]:
            continue
        if abs(t-ts[i]) <= 256:
            pos, rot = values[i, :3], rotation(values[i, [4, 5, 6, 3]])
        else:
            dt = ts[i]-ts[i-1]
            if dt > 20000000:
                continue
            w = (t-ts[i-1])/dt
            pos = (1-w)*values[i-1, :3]+w*values[i, :3]
            a, b = (rotation(values[j, [4, 5, 6, 3]]) for j in (i-1, i))
            rot = a @ cv2.Rodrigues(w*cv2.Rodrigues(a.T @ b)[0])[0]
        truth[t] = pos, rot
    return source, truth


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("work", type=Path)
    parser.add_argument("--map", type=int)
    parser.add_argument("--reference", type=Path, help="alternate ns,x,y,z,qw,qx,qy,qz CSV")
    args = parser.parse_args()
    print(json.dumps(evaluate(args.scene, args.work, args.map, args.reference)))
