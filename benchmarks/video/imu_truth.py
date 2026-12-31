"""Compare visual and inertial trajectories on identical TUM-VI timestamps."""
import argparse
import json
from pathlib import Path

import numpy as np

from rig_truth import body_reference
from trajectory import score


def evaluate(scene, work):
    doc = json.loads((work / "imu/poses.json").read_text())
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
    _, truth = body_reference(scene, fused)
    if mono:
        import yaml
        chain = yaml.safe_load((scene / "dso/camchain.yaml").read_text())
        extrinsic = np.linalg.inv(np.array(chain["cam0"]["T_cam_imu"]))
        truth = {t: (p+r @ extrinsic[:3, 3], r @ extrinsic[:3, :3])
                 for t, (p, r) in truth.items()}
    return dict(summary=doc["summary"], visual_sim3=score(truth, baseline),
                visual_metric=None if mono else score(truth, baseline, metric=True),
                fused_sim3=score(truth, fused), fused_metric=score(truth, fused, metric=True))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("work", type=Path)
    args = parser.parse_args()
    print(json.dumps(evaluate(args.scene, args.work), indent=2, allow_nan=False))
