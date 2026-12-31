"""Read one synchronized InsightAT trajectory and one calibrated IMU."""
import csv
import json

import numpy as np

from rig_import import calibration, digest
from rig_stereo import rotation


def load_samples(path, offset_ns):
    stamps, samples = [], []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.reader(stream):
            if not row or row[0].startswith("#"):
                continue
            if len(row) != 7:
                raise ValueError("expected timestamp_ns,wx,wy,wz,ax,ay,az")
            stamps.append(int(row[0]) + offset_ns)
            samples.append(list(map(float, row[1:])))
    ts, data = np.array(stamps, np.int64), np.array(samples)
    if len(ts) < 2 or np.any(ts[1:] <= ts[:-1]) or not np.isfinite(data).all():
        raise ValueError("IMU requires finite samples in strictly increasing time order")
    return ts, data


def read_samples(path, times, offset_ns):
    return intervals_for(*load_samples(path, offset_ns), times)


def intervals_for(ts, data, times):
    if ts[0] > times[0] or ts[-1] < times[-1]:
        raise ValueError("IMU does not cover visual trajectory")
    nominal = np.median(np.diff(ts))
    begin = ts.searchsorted(times[0], side="right") - 1
    end = ts.searchsorted(times[-1]) + 1
    ts, data = ts[begin:end], data[begin:end]
    delta = np.diff(ts)
    if delta.max() > min(50000000, 3 * nominal):
        raise ValueError("IMU sample gap")
    # Insert interpolated endpoints before converting relative times to seconds.
    knots = np.union1d(times, ts[1:-1])
    seconds = (ts - times[0]) * 1e-9
    query = (knots - times[0]) * 1e-9
    values = np.stack([np.interp(query, seconds, col) for col in data.T], axis=1)
    mid = np.column_stack((np.diff(knots)*1e-9, .5*(values[:-1]+values[1:])))
    return np.split(mid, knots.searchsorted(times[1:-1]))


def rig_rows(work):
    config = work / "pipeline_config.json"
    if config.exists():
        hashes = json.loads(config.read_text())["rig"]
        for name in ("captures.csv", "calibration.json"):
            if hashes[name] != digest(work / "rig" / name):
                raise ValueError("Rig inputs changed")
    doc = json.loads((work / "rig/body_poses.json").read_text())
    if doc["scale_status"] != "metric":
        raise ValueError("rig requires a single metric map")
    clocks = {}
    with (work / "rig/captures.csv").open(newline="") as stream:
        for row in csv.DictReader(stream):
            if row["status"] != "imported":
                continue
            key = row["session_id"], row["rig_id"], row["group_id"]
            stamp = int(row["timestamp_ns"])
            if clocks.setdefault(key, stamp) != stamp:
                raise ValueError("asynchronous rig")
    poses = doc["poses"]
    if len({(p["session_id"], p["rig_id"]) for p in poses}) != 1:
        raise ValueError("expected one rig and session")
    return sorted(((clocks[p["session_id"], p["rig_id"], p["group_id"]], p)
                   for p in poses), key=lambda pair: pair[0])


def trajectory(work, video_calibration=None, slot_id=None):
    mono = video_calibration is not None
    path = video_calibration if mono else work / "rig/calibration.json"
    doc = json.loads(path.read_text())
    calibration(doc)
    rig, = doc["rigs"]
    if "imus" in rig:
        imu, = rig["imus"]
    elif rig["body_frame"] == "imu0":
        imu = dict(q_body_to_sensor_xyzw=[0, 0, 0, 1], center_in_body_m=[0, 0, 0])
    else:
        raise ValueError("missing IMU mount")
    # Q maps IMU to world. IMU center = scale * visual center + Q @ lever.
    mount = rotation(imu["q_body_to_sensor_xyzw"])
    lever = np.array(imu["center_in_body_m"], float)
    sensor = np.eye(3)
    if mono:
        slot, = [s for s in rig["slots"] if s["id"] == (slot_id or rig["reference_slot"])]
        sensor = rotation(slot["q_body_to_sensor_xyzw"])
        lever -= slot["center_in_body_m"]
        frames = json.loads((work / "video/poses.json").read_text())["frames"]
        rows = [(round(p["timestamp"] * 1e9), p) for p in frames if p["status"] == "solved"]
    else:
        rows = rig_rows(work)
        if rows[0][1]["rig_id"] != rig["id"]:
            raise ValueError("rig calibration mismatch")
    times = np.array([t for t, _ in rows], np.int64)
    if len(times) < 10 or np.diff(times).min() <= 0 or np.diff(times).max() > 500000000:
        raise ValueError("expected at least ten ordered solved poses with gaps <= 0.5 s")
    centers = np.array([p["C"] for _, p in rows], float)
    rotations = np.array([p["R"] for _, p in rows], float).reshape(-1, 3, 3)
    if (centers.shape != (len(rows), 3) or not np.isfinite(centers).all() or
            not np.allclose(rotations @ rotations.transpose(0, 2, 1), np.eye(3), atol=1e-5)
            or not np.allclose(np.linalg.det(rotations), 1)):
        raise ValueError("invalid visual pose")
    transform = sensor @ mount.T
    return rows, times, centers, rotations.transpose(0, 2, 1) @ transform, transform, mount @ lever
