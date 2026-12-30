"""Optical-flow local pose and sliding-window BA. Does not run global SfM.

Tracks calibrated LK points, estimates consecutive relative pose, carries
monocular scale with a constant-velocity step, and optionally refines a short
camera window with the existing native BA worker. Ground truth is never read.
"""
import io
import subprocess
import time
from pathlib import Path

import cv2
import numpy as np

from video_flow import Camera, corners, flow


def chain_pose(prev_r, prev_c, rel_r, rel_t, scale):
    """Compose recoverPose (x2 = R x1 + t) into world-to-camera R and center C."""
    rel_r = np.asarray(rel_r, float).reshape(3, 3)
    rel_t = np.asarray(rel_t, float).reshape(3) * float(scale)
    rotation = rel_r @ prev_r
    center = prev_c - rotation.T @ rel_t
    return rotation, center


def triangulate(cam, r0, c0, r1, c1, uv0, uv1):
    ray0, ray1 = cam.rays(uv0), cam.rays(uv1)
    p0 = np.hstack((r0, (-r0 @ c0).reshape(3, 1)))
    p1 = np.hstack((r1, (-r1 @ c1).reshape(3, 1)))
    homog = cv2.triangulatePoints(p0, p1, (ray0[:, :2] / ray0[:, 2:]).T,
                                  (ray1[:, :2] / ray1[:, 2:]).T)
    weight = homog[3]
    safe = np.where(np.abs(weight) > 1e-12, weight, np.nan)
    xyz = (homog[:3] / safe).T
    depth0 = (xyz - c0) @ r0[2]
    depth1 = (xyz - c1) @ r1[2]
    return xyz, (depth0 > 1e-4) & (depth1 > 1e-4) & np.isfinite(xyz).all(1)


def project(cam, rotation, center, xyz):
    rvec = cv2.Rodrigues(rotation)[0]
    tvec = (-rotation @ np.asarray(center, float)).reshape(3, 1)
    if cam.fish:
        uv, _ = cv2.fisheye.projectPoints(xyz[:, None], rvec, tvec, cam.k, cam.d)
    else:
        uv, _ = cv2.projectPoints(xyz, rvec, tvec, cam.k, cam.d)
    return uv.reshape(-1, 2)


def essential_candidates(essential):
    if essential is None:
        return []
    essential = np.asarray(essential, float)
    if essential.shape == (3, 3):
        return [essential]
    if essential.ndim == 2 and essential.shape[1] == 3 and essential.shape[0] % 3 == 0:
        return [essential[i:i + 3] for i in range(0, essential.shape[0], 3)]
    return []


def choose_pose(essential, xy0, xy1, keep):
    """Pick the essential-matrix pose with the most positive-depth triangulations.

    OpenCV recoverPose is strict on this short-baseline indoor sequence. The four
    decomposed hypotheses are scored by cheirality on the RANSAC inliers.
    """
    xy0 = np.asarray(xy0, float)
    xy1 = np.asarray(xy1, float)
    sample = np.flatnonzero(keep) if keep is not None else np.arange(len(xy0))
    if len(sample) < 8:
        sample = np.arange(len(xy0))
    best = None
    origin = np.hstack((np.eye(3), np.zeros((3, 1))))
    for candidate in essential_candidates(essential):
        rotation_a, rotation_b, translation = cv2.decomposeEssentialMat(candidate)
        translation = translation.ravel()
        for rotation in (rotation_a, rotation_b):
            for signed in (translation, -translation):
                proj = np.hstack((rotation, signed.reshape(3, 1)))
                homog = cv2.triangulatePoints(origin, proj, xy0[sample].T, xy1[sample].T)
                weight = homog[3]
                safe = np.where(np.abs(weight) > 1e-12, weight, np.nan)
                xyz = (homog[:3] / safe).T
                depth0 = xyz[:, 2]
                depth1 = ((rotation @ xyz.T).T + signed)[:, 2]
                good = (depth0 > 1e-4) & (depth1 > 1e-4) & np.isfinite(xyz).all(1)
                count = int(good.sum())
                if best is None or count > best[0]:
                    mask = np.zeros(len(xy0), bool)
                    mask[sample[good]] = True
                    best = (count, rotation, signed, mask)
    return best


def relative_pose(cam, uv0, uv1, thresh_px=1.5, min_inliers=20):
    if len(uv0) < min_inliers:
        return None
    ray0, ray1 = cam.rays(uv0), cam.rays(uv1)
    xy0 = np.ascontiguousarray(ray0[:, :2] / ray0[:, 2:])
    xy1 = np.ascontiguousarray(ray1[:, :2] / ray1[:, 2:])
    essential, mask = cv2.findEssentialMat(xy0, xy1, np.eye(3), method=cv2.RANSAC,
                                           prob=.999, threshold=thresh_px / cam.k[0, 0])
    if essential is None:
        return None
    keep = np.ones(len(xy0), bool) if mask is None else mask.ravel() > 0
    chosen = choose_pose(essential, xy0, xy1, keep)
    if chosen is None or chosen[0] < min_inliers:
        return None
    inliers, rotation, translation, pose_mask = chosen
    return dict(R=rotation, t=translation, inliers=int(inliers),
                keep=pose_mask, uv0=np.asarray(uv0)[pose_mask], uv1=np.asarray(uv1)[pose_mask])


def ba_window(binary, cam, rotations, centers, xyz, image, point, uv, delta):
    if len(rotations) < 2 or len(xyz) < 8 or len(image) < 16:
        raise ValueError("Window too small for BA")
    support = np.bincount(image, minlength=len(rotations))
    if support.min() < 6:
        raise ValueError("Insufficient window support")
    base = int(np.argmax(np.linalg.norm(centers - centers[0], axis=1)))
    if base == 0 or not np.linalg.norm(centers[base] - centers[0]) > 0:
        raise ValueError("Degenerate window baseline")
    data = io.StringIO()
    print(len(rotations), len(xyz), len(image), base, delta, file=data)
    print(cam.k[0, 0], cam.k[1, 1], cam.k[0, 2], cam.k[1, 2], *cam.d,
          *cam.size[::-1], file=data)
    np.savetxt(data, np.c_[np.asarray(rotations).reshape(-1, 9), centers], fmt="%.15g")
    np.savetxt(data, xyz, fmt="%.15g")
    np.savetxt(data, np.c_[image, point, uv], fmt="%d %d %.10g %.10g")
    raw = subprocess.check_output([str(binary)], input=data.getvalue().encode(),
                                  stderr=subprocess.PIPE)
    out = np.fromstring(raw.decode(), sep=" ")
    if not np.isfinite(out).all() or len(out) != 12 * len(rotations) + 3 * len(xyz):
        raise ValueError("Invalid BA result")
    poses = out[:12 * len(rotations)].reshape(-1, 12)
    return poses[:, :9].reshape(-1, 3, 3), poses[:, 9:], out[12 * len(rotations):].reshape(-1, 3)


class FlowBank:
    """Persistent LK tracks with integer IDs. Replenishes a 5x4 grid like video_flow."""

    def __init__(self, cam):
        self.cam = cam
        self.prev = None
        self.points = np.empty((0, 2), np.float32)
        self.ids = np.empty(0, np.int32)
        self.next_id = 0
        self.obs = {}

    def step(self, gray, index):
        if self.prev is None:
            self.points = corners(self.cam, gray, np.empty((0, 2), np.float32))
            self.ids = np.arange(len(self.points), dtype=np.int32)
            self.next_id = len(self.points)
        else:
            dest, keep = flow(self.cam, self.prev, gray, self.points)
            self.points, self.ids = dest[keep], self.ids[keep]
            before = len(self.points)
            self.points = corners(self.cam, gray, self.points)
            added = len(self.points) - before
            if added:
                extra = np.arange(self.next_id, self.next_id + added, dtype=np.int32)
                self.ids = np.concatenate([self.ids, extra])
                self.next_id += added
        self.obs[index] = {int(i): p.astype(float) for i, p in zip(self.ids, self.points)}
        self.prev = gray
        return self.obs[index]


def common_tracks(left, right):
    ids = sorted(set(left) & set(right))
    if not ids:
        return np.empty(0, np.int32), np.empty((0, 2)), np.empty((0, 2))
    uv0 = np.array([left[i] for i in ids], float)
    uv1 = np.array([right[i] for i in ids], float)
    return np.asarray(ids, np.int32), uv0, uv1


def window_problem(cam, frames, poses, observations, min_views=2):
    index = {frame: i for i, frame in enumerate(frames)}
    tracks = {}
    for frame in frames:
        for track, uv in observations[frame].items():
            tracks.setdefault(track, []).append((index[frame], uv))
    xyz, image, point, uv = [], [], [], []
    rotations = np.stack([poses[f]["R"] for f in frames])
    centers = np.stack([poses[f]["C"] for f in frames])
    for views in tracks.values():
        if len(views) < min_views:
            continue
        (i0, p0), (i1, p1) = views[0], views[-1]
        cloud, ok = triangulate(cam, rotations[i0], centers[i0], rotations[i1], centers[i1],
                                np.asarray([p0]), np.asarray([p1]))
        if not bool(ok[0]):
            continue
        point_id = len(xyz)
        xyz.append(cloud[0])
        for image_id, pixel in views:
            image.append(image_id)
            point.append(point_id)
            uv.append(pixel)
    if not xyz:
        return None
    return (rotations, centers, np.asarray(xyz, float), np.asarray(image, np.int32),
            np.asarray(point, np.int32), np.asarray(uv, float))


def refine_window(binary, cam, frames, poses, observations, delta=4.0):
    problem = window_problem(cam, frames, poses, observations)
    if problem is None:
        raise ValueError("No triangulated window tracks")
    rotations, centers, xyz, image, point, uv = problem
    err = []
    for i, p, pixel in zip(image, point, uv):
        pred = project(cam, rotations[i], centers[i], xyz[p:p + 1])[0]
        err.append(np.linalg.norm(pred - pixel))
    keep = np.asarray(err) < 25
    if keep.sum() < 16:
        raise ValueError("Window residuals too large")
    image, point, uv = image[keep], point[keep], uv[keep]
    live, remap = np.unique(point, return_inverse=True)
    xyz, point = xyz[live], remap
    rotations, centers, xyz = ba_window(binary, cam, rotations, centers, xyz,
                                        image, point, uv, delta)
    return {frame: dict(R=rotations[i], C=centers[i]) for i, frame in enumerate(frames)}


def empty_pose_row(frame):
    return dict(frame=frame["frame"], timestamp=frame.get("timestamp"), path=frame["path"],
                status="none", source="none")


def write_pose(row, pose, source, **extra):
    row.update(status="solved", source=source, R=np.asarray(pose["R"]).ravel().tolist(),
               C=np.asarray(pose["C"]).ravel().tolist(), **extra)


def run_frontend(directory, frames, cam, mode="vo", binary=None, window=12, stride=3,
                 limit=None):
    """Estimate local poses. mode is vo or window_ba. Selection is not applied."""
    if mode not in ("vo", "window_ba"):
        raise ValueError("mode must be vo or window_ba")
    if mode == "window_ba" and (binary is None or not Path(binary).is_file()):
        raise FileNotFoundError(f"Missing BA binary: {binary}")
    cv2.setRNGSeed(0)
    started = time.perf_counter()
    bank = FlowBank(cam)
    n = len(frames) if limit is None else min(limit, len(frames))
    poses = {}
    rows = [empty_pose_row(frame) for frame in frames[:n]]
    tracked, inliers = [], []
    stats = dict(pairs=0, solved_pairs=0, static_pairs=0, failed_pairs=0, ba_ok=0, ba_fail=0)
    step = 1.0
    for i in range(n):
        gray = cam.image(Path(directory) / frames[i]["path"])
        bank.step(gray, i)
        tracked.append(len(bank.obs[i]))
        if i == 0:
            poses[0] = dict(R=np.eye(3), C=np.zeros(3))
            write_pose(rows[0], poses[0], mode)
            continue
        stats["pairs"] += 1
        ids, uv0, uv1 = common_tracks(bank.obs[i - 1], bank.obs[i])
        motion = float(np.median(np.linalg.norm(uv1 - uv0, axis=1))) if len(ids) else 0.
        prev = poses[i - 1]
        if len(ids) >= 20 and motion < 1.0:
            poses[i] = dict(R=prev["R"].copy(), C=prev["C"].copy())
            write_pose(rows[i], poses[i], mode, static=True)
            stats["static_pairs"] += 1
            continue
        rel = relative_pose(cam, uv0, uv1) if len(ids) >= 20 else None
        if rel is None:
            poses[i] = dict(R=prev["R"].copy(), C=prev["C"].copy())
            write_pose(rows[i], poses[i], mode, held=True)
            stats["failed_pairs"] += 1
            continue
        rotation, center = chain_pose(prev["R"], prev["C"], rel["R"], rel["t"], step)
        poses[i] = dict(R=rotation, C=center)
        write_pose(rows[i], poses[i], mode, inliers=rel["inliers"], step=step)
        stats["solved_pairs"] += 1
        inliers.append(rel["inliers"])
        step = float(np.linalg.norm(center - prev["C"])) or step
    pose_s = time.perf_counter() - started

    if mode == "window_ba":
        ends = list(range(window - 1, n, stride))
        if ends[-1] != n - 1:
            ends.append(n - 1)
        for end in ends:
            window_ids = [k for k in range(end + 1 - window, end + 1) if k in poses]
            if len(window_ids) != window:
                stats["ba_fail"] += 1
                continue
            try:
                refined = refine_window(binary, cam, window_ids, poses, bank.obs)
                for k, pose in refined.items():
                    poses[k] = pose
                    extra = {key: rows[k][key] for key in ("inliers", "static", "held", "step")
                             if key in rows[k]}
                    write_pose(rows[k], pose, "window_ba", **extra)
                stats["ba_ok"] += 1
            except (ValueError, subprocess.CalledProcessError, OSError):
                stats["ba_fail"] += 1

    elapsed = time.perf_counter() - started
    summary = dict(mode=mode, method="flow_relative_constant_velocity", frames=n,
                   solved=sum(r["status"] == "solved" for r in rows),
                   elapsed_s=elapsed, frontend_s=pose_s,
                   window=window if mode == "window_ba" else None,
                   stride=stride if mode == "window_ba" else None,
                   pairs=stats["pairs"], solved_pairs=stats["solved_pairs"],
                   static_pairs=stats["static_pairs"], failed_pairs=stats["failed_pairs"],
                   ba_ok=stats["ba_ok"], ba_fail=stats["ba_fail"],
                   median_tracked=float(np.median(tracked)) if tracked else 0,
                   median_inliers=float(np.median(inliers)) if inliers else 0)
    return rows, summary
