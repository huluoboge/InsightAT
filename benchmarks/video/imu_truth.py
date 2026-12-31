"""Compare visual and inertial trajectories on identical TUM-VI or EuRoC timestamps."""
import argparse
import json
from pathlib import Path

import numpy as np

from rig_truth import body_reference
from trajectory import score


def evaluate(scene, work, tight=False, reference=None):
    doc = json.loads((work / ("imu/joint.json" if tight else "imu/poses.json")).read_text())
    mono = doc["frame"] == "camera"
    if mono:
        frames = json.loads((work / "video/poses.json").read_text())["frames"]
        visual = {p["frame"]: p for p in frames if p["status"] == "solved"}
    else:
        body = json.loads((work / "rig/body_poses.json").read_text())
        visual = {p["group_id"]: p for p in body["poses"]}
    shift = doc["summary"]["offset_ns"] - doc["summary"].get("clock_correction_ns", 0)
    fused = {p["timestamp_ns"]-shift: p for p in doc["poses"]}
    baseline = {t: visual[p["frame" if mono else "group_id"]] for t, p in fused.items()}
    if len(fused) != len(visual) or len(fused) != len(doc["poses"]):
        raise ValueError("inconsistent trajectory coverage")
    _, truth = body_reference(scene, fused, reference)
    body_truth, body_poses = truth, fused
    if mono:
        import yaml
        chain = scene / "dso/camchain.yaml"
        if chain.exists():
            extrinsic = np.linalg.inv(np.array(yaml.safe_load(chain.read_text())["cam0"]["T_cam_imu"]))
        else:
            sensor = yaml.safe_load((scene / "mav0/cam0/sensor.yaml").read_text())
            extrinsic = np.array(sensor["T_BS"]["data"]).reshape(4, 4)
        body_poses = {}
        for t, pose in fused.items():
            r = extrinsic[:3, :3] @ np.reshape(pose["R"], (3, 3))
            body_poses[t] = dict(R=r.ravel(), C=pose["C"]-r.T @ extrinsic[:3, 3])
        truth = {t: (p+r @ extrinsic[:3, 3], r @ extrinsic[:3, :3])
                 for t, (p, r) in truth.items()}
    times = sorted(fused)
    seconds = [(t-times[0])*1e-9 for t in times]

    def metric(poses, ref=truth):
        gt = {i: ref[t] for i, t in enumerate(times) if t in ref}
        return score(gt, {i: poses[t] for i, t in enumerate(times)}, metric=True, timestamps=seconds)

    return dict(summary=doc["summary"], visual_sim3=score(truth, baseline),
                visual_metric=None if mono else metric(baseline),
                fused_body_metric=metric(body_poses, body_truth),
                fused_sim3=score(truth, fused), fused_metric=metric(fused))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("work", type=Path)
    parser.add_argument("--tight", action="store_true")
    parser.add_argument("--reference", type=Path)
    args = parser.parse_args()
    print(json.dumps(evaluate(**vars(args)), indent=2, allow_nan=False))
