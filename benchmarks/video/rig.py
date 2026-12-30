"""Rig pose regression utilities. Positions are in metres, rotations map world to body."""
import argparse
import json
from pathlib import Path

import numpy as np

from trajectory import rotation, score


def sensor_pose(slot, R, C):
    return (rotation(np.array(slot["q_body_to_sensor_xyzw"])) @ R,
            C + R.T @ np.array(slot["center_in_body_m"]))


def evaluate(reference, estimate):
    def poses(doc):
        out = {}
        for p in doc["poses"]:
            key = p["session_id"], p["rig_id"], p["group_id"]
            if key in out:
                raise ValueError(f"duplicate group {key}")
            out[key] = p
        return out

    truth, solved = poses(reference), poses(estimate)
    if solved.keys() - truth.keys():
        raise ValueError("unexpected group in reconstruction")
    ref = {k: (np.array(p["C"]), np.array(p["R"]).reshape(3, 3).T) for k, p in truth.items()}
    usable = {k: p for k, p in solved.items() if p.get("status", "solved") == "solved"}
    if len(usable) < 3:
        raise ValueError("need at least three solved groups")
    result = dict(groups=len(ref), coverage=len(usable)/len(ref), sim3=score(ref, usable))
    if estimate["scale_status"] == "metric":
        result["se3"] = score(ref, usable, metric=True)
    elif estimate["scale_status"] != "scale_unknown":
        raise ValueError("expected metric or scale_unknown")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("estimate", type=Path)
    args = parser.parse_args()
    print(json.dumps(evaluate(json.loads(args.reference.read_text()),
                              json.loads(args.estimate.read_text())), indent=2, allow_nan=False))
