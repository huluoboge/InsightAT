"""Fit relative exposure and signed row times on a provisional stereo map."""
import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np

from rig_import import calibration, digest
from video_flow import Camera
from video_readout import Readout


def project(camera, local):
    return camera.project_local(np.ascontiguousarray(local, dtype=float))[0]


def measurements(work, *, injection=None, correct=None):
    root = work / "rig"
    doc = json.loads((root / "calibration.json").read_text())
    config = json.loads((work / "pipeline_config.json").read_text())["rig"]
    for path in (root / "captures.csv", root / "calibration.json", work / "images_all.json"):
        if digest(path) != config[path.name]:
            raise ValueError("Rig mapping changed")
    table = calibration(doc)
    rig, = doc["rigs"]
    slots = sorted(rig["slots"], key=lambda s: s["id"] != rig["reference_slot"])
    if len(slots) != 2:
        raise ValueError("expected a two-slot model")
    model = np.load(root / "model.npz", allow_pickle=False)
    poses = json.loads((root / "body_poses.json").read_text())
    if poses["scale_status"] != "metric":
        raise ValueError("timing requires metric geometry")
    keys = model["keys"].tolist()
    if keys != [p["group_id"] for p in poses["poses"]]:
        raise ValueError("pose and landmark group IDs differ")
    times = {}
    with (root / "captures.csv").open() as f:
        for row in csv.DictReader(f):
            if row["status"] == "imported":
                times[row["group_id"], row["slot_id"]] = int(row["timestamp_ns"])
    ref = [times[k, slots[0]["id"]] for k in keys]
    seconds = np.array([t-ref[0] for t in ref])*1e-9
    if len(keys) < 12 or np.any(np.diff(seconds) <= 0):
        raise ValueError("need at least twelve ordered poses")
    frame_ms = np.median(np.diff(seconds))*1000
    points = model["xyz"]
    observations = model["observations"]
    poses = poses["poses"]
    body = np.array([p["R"] for p in poses]).reshape(-1, 3, 3)
    centers = np.array([p["C"] for p in poses])
    rows = []
    corrected = observations.copy() if correct is not None else None
    for i, slot in enumerate(slots):
        cam = Camera({"cameras": [table[rig["id"], slot["id"]]]})
        x, y, z, w = slot["q_body_to_sensor_xyzw"]
        skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
        r = (np.eye(3)+2*(w*skew+skew@skew)) @ body
        c = centers + body.transpose(0, 2, 1) @ slot["center_in_body_m"]
        motion = Readout(cam, 0., seconds, np.arange(len(keys)), r, c)
        # Bound memory when evaluating full-sequence maps.
        indices = np.flatnonzero(observations[:, 1] == i)
        if corrected is None:
            indices = indices[::max(1, int(np.ceil(len(indices)/120000)))]
        subset = observations[indices]
        frames, _, ids = subset[:, :3].astype(int).T
        offset = np.array([(times.get((k, slot["id"]), t)-t)*1e-6 for k, t in zip(keys, ref)])
        valid = (frames > 0) & (frames < len(keys)-1)
        valid &= seconds[np.minimum(frames+1, len(keys)-1)] - seconds[np.maximum(frames-1, 0)] < .003*frame_ms
        frames = frames[valid]
        local = np.einsum("nij,nj->ni", r[frames], points[ids[valid]]-c[frames])
        speed = (np.cross(motion.omega[frames], local)-motion.velocity[frames])*.001
        uv = subset[valid, 3:]
        if not len(uv):
            continue
        predicted = project(cam, local)
        velocity = (project(cam, local+speed*.05)-project(cam, local-speed*.05))*10
        if injection is not None:
            # Reproject with finite rotation at the rolling row's exposure time.
            raw = uv.copy()
            for _ in range(3):
                dt = (i*injection[0]+(uv[:, 1]/cam.size[0]-.5)*injection[1+i])*.001
                omega = motion.omega[frames]
                norm = np.linalg.norm(omega, axis=1)
                axis = omega / np.maximum(norm[:, None], 1e-12)
                angle = (dt*norm)[:, None]
                moved = local - dt[:, None]*motion.velocity[frames]
                shifted = (moved*np.cos(angle) + np.cross(axis, moved)*np.sin(angle)
                           + axis*np.sum(axis*moved, axis=1)[:, None]*(1-np.cos(angle)))
                uv = raw + project(cam, shifted)-predicted
        if corrected is not None:
            dt = (offset[frames] + i*correct[0] + (uv[:, 1]/cam.size[0]-.5)*correct[1+i])
            corrected[indices[valid], 3:] -= velocity*dt[:, None]
            continue
        residual = uv-predicted-velocity*offset[frames, None]
        row = uv[:, 1]/cam.size[0]-.5
        design = np.zeros((len(uv), 2, 3))
        design[:, :, 0] = i*velocity
        design[:, :, 1+i] = row[:, None]*velocity
        rows.append((frames, design, residual))
    if corrected is not None:
        return corrected
    if not rows:
        raise ValueError("empty timing observations")
    return slots, frame_ms, [np.concatenate(a) for a in zip(*rows)]


def estimate(frames, design, residual, frame_ms, prior):
    free = [i for i, value in enumerate(prior) if value == "auto"]
    fixed = np.array([0. if v == "auto" else float(v) for v in prior])
    result = dict(parameters_ms=fixed.tolist(), status="fixed" if not free else "unobservable")
    if not free or len(np.unique(frames)) < 12:
        return result
    x = design[:, :, free]
    y = residual - design @ fixed
    train = frames % 5 != 0
    if not train.any() or (~train).sum() < 20:
        return result
    fit = np.zeros(len(free))
    for _ in range(6):
        weights = train / np.maximum(1., np.linalg.norm(y-x @ fit, axis=1))
        normal = x.reshape(-1, len(free)).T @ (weights[:, None, None]*x).reshape(-1, len(free))
        if not np.isfinite(normal).all() or np.linalg.cond(normal) > 1e5:
            return result
        fit = np.linalg.solve(normal, np.einsum("nij,ni,n->j", x, y, weights))
    if not np.isfinite(fit).all():
        return result
    errors = y-x @ fit
    scores = np.einsum("nij,ni,n->nj", x, errors, weights)
    clustered = np.array([np.bincount(frames, weights=s) for s in scores.T])
    inverse = np.linalg.inv(normal)
    sigma = np.sqrt(np.diag(inverse + inverse @ clustered @ clustered.T @ inverse))
    result.update(candidate_ms=fit.tolist(), uncertainty_ms=sigma.tolist(), free=free)
    bounds = np.array([frame_ms*.5, frame_ms, frame_ms])[free]
    if np.any(np.abs(fit) > bounds):
        return dict(result, status="outside_frame")
    fit[np.abs(fit) <= 3*sigma] = 0.
    if not np.any(fit):
        return dict(result, status="zero_compatible")
    def loss(errors):
        return float(np.mean(np.minimum(np.sum(errors[~train]**2, axis=1), 9.)))
    before, after = loss(y), loss(y-x @ fit)
    result.update(validation_before=before, validation_after=after)
    if after >= .99*before:
        return dict(result, status="weak_update")
    fixed[free] = fit
    return dict(result, status="accepted", parameters_ms=fixed.tolist())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("work", type=Path)
    parser.add_argument("--estimate-all", action="store_true",
                        help="Explicitly fit both readouts and secondary offset on a fixed map")
    parser.add_argument("--correct", action="store_true", help="Export mid-row observations")
    args = parser.parse_args()
    slots, period, arrays = measurements(args.work)
    prior = [slots[1].get("offset_ms", 0)] + [s.get("readout_ms", 0) for s in slots]
    report = estimate(*arrays, period, ["auto"]*3 if args.estimate_all else prior)
    report.update(slots=[s["id"] for s in slots],
                  order=["secondary_offset", "reference_readout", "secondary_readout"])
    if args.correct:
        observations = measurements(args.work, correct=report["parameters_ms"])
        np.save(args.work / "rig/observations_mid.npy", observations)
    (args.work / "rig/timing.json").write_text(json.dumps(report, indent=2, allow_nan=False))
    print(json.dumps(report))
