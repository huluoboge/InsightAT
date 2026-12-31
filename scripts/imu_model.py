"""Join fixed camera mounts and raw pixel observations to solved IMU states."""
import json
from pathlib import Path

import numpy as np

from rig_import import calibration
from rig_stereo import rotation
from video_flow import Camera
from video_poses import observations


def mounts(work, video_calibration, slot_id):
    path = video_calibration or work / "rig/calibration.json"
    doc = json.loads(path.read_text())
    table = calibration(doc)
    rig, = doc["rigs"]
    if "imus" in rig:
        imu, = rig["imus"]
        r = rotation(imu["q_body_to_sensor_xyzw"])
        origin = np.array(imu["center_in_body_m"])
    else:
        r, origin = np.eye(3), np.zeros(3)
    slots = sorted(rig["slots"], key=lambda s: s["id"] != rig["reference_slot"])
    if video_calibration:
        slots = [s for s in slots if s["id"] == (slot_id or rig["reference_slot"])]
    elif len(slots) != 2:
        raise ValueError("joint rig requires synchronized stereo")
    if any(s.get("readout_ms", 0) != 0 or s.get("offset_ms", 0) != 0 for s in slots):
        raise ValueError("joint BA requires synchronous, global shutter cameras")
    cameras = []
    for s in slots:
        cam = Camera(dict(cameras=[table[rig["id"], s["id"]]]))
        k = [cam.k[0, 0], cam.k[1, 1], cam.k[0, 2], cam.k[1, 2], *cam.d]
        cameras.append(dict(fish=cam.fish, k=k+[0.]*(9-len(k)),
                            rotation=(rotation(s["q_body_to_sensor_xyzw"]) @ r.T).tolist(),
                            center=(r @ (s["center_in_body_m"]-origin)).tolist()))
    return cameras, cam, slots[0]["center_in_body_m"]


def colmap(work, rows, cam):
    by_name, points = observations(work / "incremental_sfm/colmap/sparse/0", cam)
    ids = np.array(list(points))
    index = {key: i for i, key in enumerate(ids)}
    pixels = []
    for i, (_, p) in enumerate(rows):
        if p["source"] != "sfm":
            continue
        tracks, uv = by_name[Path(p["path"]).name]
        pixels.extend((i, 0, index[k], x, y) for k, (x, y) in zip(tracks, uv))
    return np.array(list(points.values())), ids, np.array(pixels)


def model_data(work, rows, video_calibration, slot_id, origin, max_stereo_range_m=None):
    cameras, cam, reference_center = mounts(work, video_calibration, slot_id)
    mono = video_calibration is not None
    path = work / ("model.npz" if mono else "rig/model.npz")
    summary = work / "video/summary.json"
    if mono and summary.exists() and json.loads(summary.read_text()).get("readout_ms", 0) != 0:
        raise ValueError("rolling shutter model cannot be used in global shutter joint BA")
    if mono and not path.exists():
        xyz, ids, obs = colmap(work, rows, cam)
    else:
        with np.load(path) as model:
            xyz = model["xyz"]
            ids = np.arange(len(xyz))
            field = "frame" if mono else "group_id"
            indices = {str(p[field]): i for i, (_, p) in enumerate(rows)}
            if len(indices) != len(rows):
                raise ValueError("duplicate visual frame identifier")
            frames = np.array([indices[str(k)] for k in model["keys"]], dtype=int)
            if len(np.unique(frames)) != len(frames):
                raise ValueError("duplicate model frame identifier")
            if mono:
                image = model["image"]
                if "C" in model and not np.allclose(model["C"], [rows[i][1]["C"] for i in frames]):
                    raise ValueError("video model and poses disagree")
                obs = np.column_stack((image, np.zeros(len(image)), model["point"], model["uv"]))
            else:
                obs = model["observations"].astype(float)
            if (obs.ndim != 2 or obs.shape[1] != 5 or not np.isfinite(obs).all()
                    or np.any(obs[:, 0] < 0) or
                    np.any(obs[:, 0] >= len(frames)) or np.any(obs[:, 0] % 1)):
                raise ValueError("bad model image index")
            obs[:, 0] = frames[obs[:, 0].astype(int)]
    if (xyz.ndim != 2 or xyz.shape[1] != 3 or obs.ndim != 2 or obs.shape[1] != 5
            or not np.isfinite(xyz).all() or not np.isfinite(obs).all()
            or np.any(obs[:, :3] % 1) or np.any(obs[:, :3] < 0)
            or np.any(obs[:, :3] >= [len(rows), len(cameras), len(xyz)])):
        raise ValueError("invalid sparse model")
    rejected = 0
    if max_stereo_range_m is not None:
        # Long-range LK disparities can be of the order of the patch bias.
        # Keep temporal tracks in the reference camera at every range.
        r = np.array([p["R"] for _, p in rows]).reshape(-1, 3, 3)
        c = np.array([p["C"] for _, p in rows])+r.transpose(0, 2, 1) @ reference_center
        secondary = np.flatnonzero(obs[:, 1] == 1)
        i, p = obs[secondary, :3:2].astype(int).T
        near = np.linalg.norm(xyz[p]-c[i], axis=1) <= max_stereo_range_m
        if len(np.unique(i[near])) < 3:
            raise ValueError("insufficient secondary camera support within stereo range")
        rejected = int((~near).sum())
        obs = np.delete(obs, secondary[~near], axis=0)
    # Filtering the COLMAP observations can leave singletons. Keep original point IDs.
    p = obs[:, 2].astype(int)
    keep = np.bincount(p, minlength=len(xyz)) >= 2
    obs[:, 2] = (keep.cumsum()-1)[p]
    obs = obs[keep[p]]
    if keep.sum() < 6 or len(np.unique(obs[:, 0])) < 3:
        raise ValueError("insufficient multi-view tracks")
    header = dict(cameras=cameras, points=int(keep.sum()), observations=len(obs))
    payload = (xyz[keep]-origin).astype(np.float64).tobytes() + obs.astype(np.float64).tobytes()
    return header, payload, ids[keep], rejected
