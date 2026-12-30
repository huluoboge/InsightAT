"""Streaming keyframe selection using forward/backward tracks and calibrated rays."""
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np


class Camera:
    def __init__(self, path):
        doc = path if isinstance(path, dict) else json.loads(Path(path).read_text())
        c, = doc["cameras"]
        if c.get("intrinsics_mode", "fixed") != "fixed":
            raise ValueError("Video localization requires fixed intrinsics")
        self.size = c["height"], c["width"]
        self.k = np.array([[c["fx"], 0, c["cx"]], [0, c["fy"], c["cy"]], [0, 0, 1.]], float)
        if c["camera_model"] not in ("brown", "opencv_fisheye"):
            raise ValueError("Expected one brown or opencv_fisheye camera")
        self.fish = c["camera_model"] == "opencv_fisheye"
        keys = ("k1", "k2", "k3", "k4") if self.fish else ("k1", "k2", "p1", "p2", "k3")
        self.d = np.array([c.get("distortion", {}).get(k, 0.) for k in keys], float)
        self.mask = np.full(self.size, 255, np.uint8)
        if self.fish:
            # Track on the forward hemisphere. SfM still uses the original full image.
            t = min(1.45, c.get("theta_max") or math.radians(c.get("fov_deg") or 180)/2)
            r = t * (1 + self.d @ (t ** np.arange(2, 10, 2)))
            y, x = np.indices(self.size)
            self.mask[np.hypot((x-c["cx"])/c["fx"], (y-c["cy"])/c["fy"]) > r] = 0
            if "image_circle" in c:
                circle = c["image_circle"]
                self.mask[np.hypot(x-circle["cx"], y-circle["cy"]) > circle["radius"]] = 0

    def image(self, path):
        gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE | cv2.IMREAD_IGNORE_ORIENTATION)
        if gray is None or gray.shape != self.size:
            raise ValueError(f"Unreadable image or calibration size mismatch: {path}")
        return gray

    def valid(self, pts):
        x, y = np.rint(pts).astype(int).T
        h, w = self.size
        return ((x >= 4) & (x < w-4) & (y >= 4) & (y < h-4) &
                (self.mask[y.clip(0, h-1), x.clip(0, w-1)] != 0))

    def project_local(self, local):
        """Project camera-frame points and return rotation/translation Jacobians."""
        if self.fish:
            xy, jac = cv2.fisheye.projectPoints(
                np.ascontiguousarray(local, dtype=float).reshape(-1, 1, 3),
                np.zeros(3), np.zeros(3), self.k, self.d)
            return xy[:, 0], jac[:, 8:14]
        xy, jac = cv2.projectPoints(local, np.zeros(3), np.zeros(3), self.k, self.d)
        return xy[:, 0], jac[:, :6]

    def rays(self, pts):
        undistort = cv2.fisheye.undistortPoints if self.fish else cv2.undistortPoints
        xy = undistort(np.ascontiguousarray(pts, float).reshape(-1, 1, 2), self.k, self.d).reshape(-1, 2)
        xyz = np.column_stack((xy, np.ones(len(xy))))
        return xyz / np.linalg.norm(xyz, axis=1)[:, None]


def timeline(directory, time_unit):
    manifest = directory / "frames.json"
    if manifest.exists():
        frames = json.loads(manifest.read_text())["frames"]
    else:
        frames = [dict(path=p.name) for p in sorted(directory.iterdir())
                  if p.suffix.lower() in (".jpg", ".png", ".tif")]
    if len({f["path"] for f in frames}) != len(frames):
        raise ValueError("Frame filenames must be unique")
    if len(frames) < 2:
        raise ValueError("Need at least two frames")
    if time_unit == "manifest" and not manifest.exists():
        print("No timeline. Using lexicographic order without velocity prediction.",
              file=sys.stderr)
    previous = -math.inf
    for i, row in enumerate(frames):
        name = Path(row["path"])
        if name.name != row["path"] or row.get("segment", 0) != 0:
            raise ValueError("Expected a flat single video sequence")
        if time_unit == "ns":
            row["timestamp"] = int(name.stem) / 1e9
        elif time_unit == "s":
            row["timestamp"] = float(name.stem)
        row.setdefault("frame", i)
        t = row.get("timestamp")
        if t is not None:
            if not math.isfinite(t) or t <= previous:
                raise ValueError("Non-increasing timestamps")
            previous = t
    return frames


def flow(cam, prev, cur, points):
    if not len(points):
        return points, np.zeros(0, bool)
    opts = dict(winSize=(21, 21), maxLevel=3,
                criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 20, .02))
    dst, ok, _ = cv2.calcOpticalFlowPyrLK(prev, cur, points, None, **opts)
    back, rev, _ = cv2.calcOpticalFlowPyrLK(cur, prev, dst, None, **opts)
    keep = (ok.ravel() & rev.ravel()).astype(bool) & cam.valid(dst)
    return dst, keep & (np.linalg.norm(points-back, axis=1) < 1.0)


def motion(a, b):
    """Robust rotation-only fit. Residual measures non-rotational motion, not depth."""
    use = np.ones(len(a), bool)
    for _ in range(3):
        u, _, vt = np.linalg.svd(a[use].T @ b[use])
        rot = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
        delta = np.linalg.norm(a @ rot - b, axis=1)
        use = delta <= max(.003, 2.5*np.median(delta))
    parallax = 2 * np.arcsin(np.clip(np.median(delta)/2, 0, 1))
    turn = np.arccos(np.clip((rot.trace()-1)/2, -1, 1))
    return np.degrees([parallax, turn])


def corners(cam, gray, old):
    mask = cam.mask.copy()
    for x, y in np.rint(old).astype(int):
        cv2.circle(mask, (x, y), 11, 0, -1)
    extra = []
    for ys in np.array_split(np.arange(gray.shape[0]), 4):
        for xs in np.array_split(np.arange(gray.shape[1]), 5):
            x, y = xs[0], ys[0]
            cell = np.s_[y:ys[-1]+1, x:xs[-1]+1]
            n = 16 - np.count_nonzero((old[:, 0] >= x) & (old[:, 0] <= xs[-1]) &
                                      (old[:, 1] >= y) & (old[:, 1] <= ys[-1]))
            if n <= 0:
                continue
            pts = cv2.goodFeaturesToTrack(gray[cell], n, .015, 11, mask=mask[cell])
            if pts is not None:
                extra.extend(pts.reshape(-1, 2) + [x, y])
    return np.vstack([old, np.asarray(extra, np.float32).reshape(-1, 2)])


def select(directory, frames, cam, threshold):
    prev = None
    points = np.empty((0, 2), np.float32)
    last = None
    for i, row in enumerate(frames):
        gray = cam.image(directory / row["path"])
        score = cv2.meanStdDev(cv2.Laplacian(gray, cv2.CV_32F), mask=cam.mask)[1].item()
        row.update(sharpness=round(score, 3), dark=cv2.mean(gray, mask=cam.mask)[0] < 35,
                   keyframe=False)
        reason = "first"
        if prev is not None:
            dst, ok = flow(cam, prev, gray, points)
            points, anchor = dst[ok], anchor[ok]
            n = len(points)
            p, turn = motion(cam.rays(anchor), cam.rays(points)) if n >= 20 else (0., 0.)
            diff = cv2.mean(cv2.absdiff(gray, reference), mask=cam.mask)[0]
            static = diff < 2 or (n >= 20 and np.median(np.linalg.norm(points-anchor, axis=1)) < 1.)
            row.update(tracked=n, residual_deg=round(float(p), 4), turn_deg=round(float(turn), 4))
            if static:
                reason = "static"
            elif n < max(20, .38 * initial):
                reason = "tracking_loss" if n < 20 else "attrition"
            elif p >= threshold:
                reason = "parallax"
            elif turn >= 10:
                reason = "rotation"
            else:
                reason = "tracked"
            if reason in ("static", "tracked"):
                row["reason"] = reason
                prev = gray
                continue
            # Prefer a sharp predecessor on a sudden blur or loss. Keep tracking from it.
            if i-last > 1 and (score < .8*frames[i-1]["sharpness"] or reason == "tracking_loss"):
                last = i-1
                frames[last].update(keyframe=True, reason="bridge")
                reference = prev
                anchor = corners(cam, prev, np.empty((0, 2), np.float32))
                initial = len(anchor)
                dst, ok = flow(cam, prev, gray, anchor)
                points, anchor = dst[ok], anchor[ok]
                if len(points) >= 20:
                    row["reason"] = "tracked"
                    prev = gray
                    continue
        row.update(keyframe=True, reason=reason)
        last = i
        reference = prev = gray
        points = corners(cam, gray, points)
        anchor = points.copy()
        initial = len(points)
    if sum(r["keyframe"] for r in frames) < 2:
        raise ValueError("No usable motion for reconstruction")


def compact(frames, budget):
    """Separate tracking resets from mapping anchors on fast, dense sequences."""
    candidates = [i for i, row in enumerate(frames) if row["keyframe"]]
    if len(candidates) <= budget:
        return
    # Integrate angular travel between resets, including pure rotation. A tracking
    # break always starts a new interval and can exceed the soft budget.
    def travel(i):
        row = frames[i]
        return max(row["residual_deg"], row["turn_deg"] / 5)

    limit = min(12., sum(map(travel, candidates[1:])) / (budget-1))
    accumulated = 0.
    for i in candidates[1:]:
        row = frames[i]
        accumulated += travel(i)
        keep = (accumulated >= limit or row["reason"] in ("tracking_loss", "bridge")
                or i == candidates[-1])
        row["keyframe"] = keep
        row["angular_travel_deg"] = round(accumulated, 5)
        if keep:
            accumulated = 0.
