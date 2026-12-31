"""Offline synchronized stereo SfM with fixed mounts and one pose per capture."""
import argparse
import csv
import io
import json
import tempfile
import subprocess
import time
from pathlib import Path

import cv2
import numpy as np

from rig_import import calibration, digest
from video_flow import Camera


def rotation(q):
    x, y, z, w = q
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + 2 * (w * cross + cross @ cross)


def flow(a, b, points, seed=None, window=19):
    opts = dict(winSize=(window, window), maxLevel=3)
    if seed is not None:
        opts.update(flags=cv2.OPTFLOW_USE_INITIAL_FLOW, maxLevel=2)
    dest, status, _ = cv2.calcOpticalFlowPyrLK(a, b, points, seed, **opts)
    back, reverse, _ = cv2.calcOpticalFlowPyrLK(b, a, dest, points.copy(), **opts)
    return dest, (status.ravel() & reverse.ravel()).astype(bool) & (
        np.linalg.norm(back-points, axis=1) < .65)


def stereo(cameras, images, points, r, t):
    # A smaller patch reduces disparity mixing near depth edges. Wide-angle
    # imagery needs more context to track across the two distorted views.
    window = 19 if any(camera.fish for camera in cameras) else 11
    right, good = flow(*images, points, window=window)
    good &= cameras[1].valid(right)
    a, b = [c.rays(p) for c, p in zip(cameras, (points, right))]
    b = b @ r
    cross = np.cross(a, b)
    sine = np.linalg.norm(cross, axis=1)
    depth = np.sum(np.cross(-r.T @ t, b)*cross, axis=1) / np.maximum(sine**2, 1e-12)
    xyz = a * depth[:, None]
    other = xyz @ r.T + t
    good &= (sine > .006) & (a[:, 2] > .18) & (other[:, 2] > .05) & (depth > .1)
    good &= np.linalg.norm(cameras[1].project_local(other)[0]-right, axis=1) < 1.2
    return xyz, right, good


def build(groups, cameras, r, t, enhance=False):
    contrast = cv2.createCLAHE(3., (8, 8)) if enhance else None
    poses, points, observations, registered = [], [], [], []
    previous = None
    for group, paths in groups.items():
        if 0 not in paths:
            continue
        left = cameras[0].image(paths[0][0])
        if contrast:
            left = contrast.apply(left)
        if previous is None:
            if 1 not in paths:
                continue
            ids = np.empty(0, int)
            uv = np.empty((0, 2), np.float32)
            pose = np.zeros(6)
        else:
            seed = None
            if len(poses) >= 2:
                delta = matrix @ cv2.Rodrigues(poses[-2][:3])[0].T
                step = pose[3:] - delta @ poses[-2][3:]
                rays = cameras[0].rays(uv)
                xyz = np.array([points[i] for i in ids]) @ matrix.T + pose[3:]
                predicted = rays * np.linalg.norm(xyz, axis=1)[:, None] @ delta.T + step
                seed = cameras[0].project_local(predicted)[0].astype(np.float32)
                invalid = ~cameras[0].valid(seed)
                seed[invalid] = uv[invalid]
            tracked, good = flow(previous, left, uv, seed)
            if good.sum() < 40:
                alt, valid = flow(previous, left, uv)
                if valid.sum() > good.sum():
                    tracked, good = alt, valid
            rays = cameras[0].rays(tracked)
            candidates = np.flatnonzero(good & cameras[0].valid(tracked) & (rays[:, 2] > .18))
            if len(candidates) < 10:
                continue
            obj = np.array([points[i] for i in ids[candidates]])
            xy = rays[candidates, :2] / rays[candidates, 2:]
            ok, angle, trans, inliers = cv2.solvePnPRansac(
                obj, xy, np.eye(3), None, iterationsCount=150,
                reprojectionError=5/cameras[0].k[0, 0], flags=cv2.SOLVEPNP_EPNP)
            if not ok or len(inliers) < max(10, .15*len(obj)):
                continue
            chosen = inliers.ravel()
            angle, trans = cv2.solvePnPRefineLM(obj[chosen], xy[chosen], np.eye(3), None,
                                                 angle, trans)
            pose = np.r_[angle.ravel(), trans.ravel()]
            uv, ids = tracked[candidates[chosen]], ids[candidates[chosen]]
        index = len(poses)
        matrix = cv2.Rodrigues(pose[:3])[0]
        if 1 in paths:
            mask = cameras[0].mask.copy()
            for p in uv:
                cv2.circle(mask, tuple(np.rint(p).astype(int)), 10, 0, -1)
            fresh = cv2.goodFeaturesToTrack(left, max(1, 360-len(uv)), .004, 9, mask=mask)
            fresh = np.empty((0, 2), np.float32) if fresh is None else fresh[:, 0]
            all_uv = np.vstack((uv, fresh))
            if not len(all_uv):
                continue
            right = cameras[1].image(paths[1][0])
            if contrast:
                right = contrast.apply(right)
            xyz, match, good = stereo(cameras, (left, right), all_uv, r, t)
            if not index and good.sum() < 30:
                continue
            new = np.flatnonzero(good[len(uv):]) + len(uv)
            keep = np.r_[np.arange(len(uv)), new]
            ids = np.r_[ids, np.arange(len(points), len(points)+len(new))]
            points.extend((xyz[new]-pose[3:]) @ matrix)
            uv = all_uv[keep]
            for j in np.flatnonzero(good[keep]):
                observations.append((index, 1, ids[j], *match[keep[j]]))
        observations.extend((index, 0, i, *p) for i, p in zip(ids, uv))
        poses.append(pose)
        registered.append(group)
        previous = left
    if len(poses) < 3:
        raise ValueError("insufficient stereo and temporal support")
    return registered, np.array(poses), np.array(points), np.array(observations)


def refine(binary, cameras, mounts, poses, points, obs, *, multiview=False):
    # Discard stereo landmarks lacking temporal support.
    slots, ids = obs[:, 1:3].astype(int).T
    if multiview:
        pairs = np.unique(obs[:, [0, 2]].astype(int), axis=0)
        counts = np.bincount(pairs[:, 1], minlength=len(points))
    else:
        counts = np.bincount(ids[slots == 0], minlength=len(points))
    used = counts >= 2
    obs = obs[used[ids]].copy()
    obs[:, 2] = np.cumsum(used)[obs[:, 2].astype(int)]-1
    points = points[used]
    if len(np.unique(obs[:, 0])) != len(poses):
        raise ValueError("unsupported frame in stereo BA")
    data = io.StringIO()
    print(len(poses), len(points), len(obs), *([len(cameras)] if multiview else []), file=data)
    for c, (r, t) in zip(cameras, mounts):
        print(int(c.fish), *c.k.diagonal()[:2], *c.k[:2, 2], *np.pad(c.d, (0, 5-len(c.d))),
              *r.ravel(), *t, file=data)
    np.savetxt(data, poses)
    np.savetxt(data, points)
    np.savetxt(data, obs, fmt="%d %d %d %.8f %.8f")
    result = subprocess.check_output([binary], input=data.getvalue().encode())
    values = np.fromstring(result.decode(), sep=" ")
    if len(values) != poses.size + points.size or not np.isfinite(values).all():
        raise ValueError("invalid rig BA output")
    return values[:poses.size].reshape(poses.shape), values[poses.size:].reshape(points.shape), obs


def revisit(groups, keys, cameras, poses, points, obs):
    """Reobserve landmarks in non-adjacent views with mutual patch tracking and PnP."""
    cam = cameras[0]
    rotations = np.array([cv2.Rodrigues(p[:3])[0] for p in poses])
    centers = -np.einsum("nji,nj->ni", rotations, poses[:, 3:])
    indices = np.arange(0, len(keys), 4)
    left = obs[obs[:, 1] == 0]
    bounds = np.searchsorted(left[:, 0], np.arange(len(keys)+1))
    images = {i: cam.image(groups[keys[i]][0][0]) for i in indices}
    extra = []
    for i in indices:
        rows = left[bounds[i]:bounds[i+1]]
        ids = rows[:, 2].astype(int)
        source = rows[:, 3:].astype(np.float32)
        dist = np.linalg.norm(centers[indices]-centers[i], axis=1)
        angle = np.linalg.norm(rotations[indices]-rotations[i], axis=(1, 2))
        rank = np.argsort(dist + .65*angle)
        selected = [i]
        for j in indices[rank]:
            if len(selected) >= 10:
                break
            if min(abs(j-k) for k in selected) < 36:
                continue
            if np.linalg.norm(rotations[j]-rotations[i]) > 1.0:
                continue
            selected.append(j)
            present = left[bounds[j]:bounds[j+1], 2].astype(int)
            xyz = (points[ids]-centers[j]) @ rotations[j].T
            xyz[xyz[:, 2] < .1] = [0, 0, -1]
            seed = cam.project_local(xyz)[0].astype(np.float32)
            keep = np.flatnonzero((xyz[:, 2] > .1) & cam.valid(seed) & ~np.isin(ids, present))
            if len(keep) < 20:
                continue
            target, good = flow(images[i], images[j], source[keep], seed[keep])
            valid = np.flatnonzero(good & cam.valid(target))
            if len(valid) < 14:
                continue
            rays = cam.rays(target[valid])
            ok, _, _, inliers = cv2.solvePnPRansac(
                points[ids[keep[valid]]], rays[:, :2]/rays[:, 2:], np.eye(3), None,
                iterationsCount=100, reprojectionError=3/cam.k[0, 0], flags=cv2.SOLVEPNP_EPNP)
            if not ok or len(inliers) < max(12, .55*len(valid)):
                continue
            for k in valid[inliers.ravel()]:
                extra.append((j, 0, ids[keep[k]], *target[k]))
    if not extra:
        return obs
    extra = np.array(extra)
    _, unique = np.unique(extra[:, [0, 2]], axis=0, return_index=True)
    return np.vstack((obs, extra[unique]))


def solve(work, binary):
    start = time.monotonic()
    cv2.setNumThreads(6)
    folder = work / "rig"
    config = json.loads((work / "pipeline_config.json").read_text())["rig"]
    for path in (folder / "captures.csv", folder / "calibration.json", work / "images_all.json"):
        if digest(path) != config[path.name]:
            raise ValueError("Rig inputs changed")
    doc = json.loads((folder / "calibration.json").read_text())
    table = calibration(doc)
    with (folder / "captures.csv").open(encoding="utf-8") as stream:
        records = list(csv.DictReader(stream))
    if (len(doc["rigs"]) != 1 or len(doc["rigs"][0]["slots"]) != 2 or
            len({row["session_id"] for row in records}) > 1 or
            any(not row["timestamp_ns"] for row in records)):
        from rig_multimap import reconstruct
        return reconstruct(work, binary, doc, table, records)
    rig, = doc["rigs"]
    slots = sorted(rig["slots"], key=lambda s: s["id"] != rig["reference_slot"])
    if len(slots) != 2 or any(s.get(k, 0) for s in slots for k in ("offset_ms", "readout_ms")):
        raise ValueError("P1 requires two synchronous global shutter cameras")
    names = [s["id"] for s in slots]
    cameras = [Camera(dict(cameras=[table[rig["id"], name]])) for name in names]
    a, b = [rotation(s["q_body_to_sensor_xyzw"]) for s in slots]
    c, d = [np.array(s["center_in_body_m"]) for s in slots]
    r, t = b @ a.T, b @ (c-d)
    groups = {}
    sessions = set()
    with (folder / "captures.csv").open() as f:
        for row in csv.DictReader(f):
            sessions.add(row["session_id"])
            group = groups.setdefault(row["group_id"], {})
            if row["status"] == "imported":
                group[names.index(row["slot_id"])] = (row["path"], int(row["timestamp_ns"]))
    session, = sessions
    if np.linalg.norm(t) < 1e-6:
        raise ValueError("metric stereo requires a nonzero baseline")
    if any(len({v[1] for v in g.values()}) > 1 for g in groups.values()):
        raise ValueError("stereo timestamps must coincide")
    groups = dict(sorted(groups.items(), key=lambda item: min((p[1] for p in item[1].values()), default=0)))
    keys, poses, points, obs = build(groups, cameras, r, t)
    if len(keys) < .995 * sum(0 in g for g in groups.values()):
        candidate = build(groups, cameras, r, t, enhance=True)
        if len(candidate[0]) > len(keys):
            keys, poses, points, obs = candidate
    front = time.monotonic()
    mounts = [(np.eye(3), np.zeros(3)), (r, t)]
    poses, points, obs = refine(binary, cameras, mounts, poses, points, obs)
    extended = revisit(groups, keys, cameras, poses, points, obs)
    links = len(extended) - len(obs)
    if links:
        poses, points, obs = refine(binary, cameras, mounts, poses, points, extended)
    output = []
    for key, pose in zip(keys, poses):
        left = cv2.Rodrigues(pose[:3])[0]
        body = a.T @ left
        center = -left.T @ pose[3:] - body.T @ c
        output.append(dict(group_id=key, rig_id=rig["id"], session_id=session,
                           R=body.ravel().tolist(), C=center.tolist()))
    bodies = {row["group_id"]: row for row in output}
    images = []
    with (folder / "captures.csv").open() as stream:
        for row in csv.DictReader(stream):
            if row["status"] != "imported" or row["group_id"] not in bodies:
                continue
            body = bodies[row["group_id"]]
            matrix = np.array(body["R"]).reshape(3, 3)
            slot = slots[names.index(row["slot_id"])]
            images.append(dict(image_index=int(row["image_index"]),
                               R=(rotation(slot["q_body_to_sensor_xyzw"]) @ matrix).ravel().tolist(),
                               C=(body["C"] + matrix.T @ slot["center_in_body_m"]).tolist()))
    images.sort(key=lambda p: p["image_index"])
    report = dict(links=links, groups=len(groups), solved=len(keys), points=len(points), observations=len(obs),
                  frontend_s=front-start, total_s=time.monotonic()-start)
    result = json.loads((work / "result.json").read_text())
    result["artifacts"].update(rig_body_poses="rig/body_poses.json", rig_model="rig/model.npz",
                               rig_camera_poses="rig/camera_poses.json")
    result["rig"] = report
    with tempfile.TemporaryDirectory(dir=folder) as tmp:
        stage = Path(tmp)
        np.savez(stage / "model.npz", xyz=points, observations=obs, keys=keys)
        for name, data in (("body_poses.json", dict(scale_status="metric", poses=output,
                                                   summary=report)),
                           ("camera_poses.json", dict(poses=images)), ("result.json", result)):
            (stage / name).write_text(json.dumps(data, allow_nan=False))
        for name in ("model.npz", "camera_poses.json", "body_poses.json"):
            (stage / name).replace(folder / name)
        (stage / "result.json").replace(work / "result.json")
    print("ISAT_EVENT " + json.dumps(dict(type="rig.sfm", ok=True, data=report)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("work", type=Path)
    parser.add_argument("--binary", type=Path, default=Path(__file__).resolve().parents[1]/"build/isat_rig_ba")
    args = parser.parse_args()
    solve(args.work, args.binary)
