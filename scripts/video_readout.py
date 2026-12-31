"""First-order rolling shutter compensation for fixed Brown and OpenCV fisheye cameras."""
import cv2
import numpy as np


class Readout:
    @staticmethod
    def validate(cam, seconds, times):
        times = np.asarray(times, float)
        if not np.isfinite(seconds):
            raise ValueError("Readout compensation requires a finite duration")
        if not np.isfinite(times).all() or np.any(np.diff(times) <= 0):
            raise ValueError("Readout compensation requires increasing timestamps in seconds")
        return times

    def __init__(self, cam, seconds, times, keys, rotations, centers):
        self.cam = cam
        self.seconds = seconds
        self.times = self.validate(cam, seconds, times)
        self.t = self.times[keys]
        self.centers = centers
        i = np.arange(len(keys))
        lo, hi = np.maximum(i-1, 0), np.minimum(i+1, len(keys)-1)
        dt = (self.t[hi]-self.t[lo])[:, None]
        self.omega = np.array([cv2.Rodrigues(a @ b.T)[0].ravel()
                               for a, b in zip(rotations[hi], rotations[lo])])/dt
        self.velocity = np.einsum("nij,nj->ni", rotations, (centers[hi]-centers[lo])/dt)

    @classmethod
    def from_localized(cls, cam, seconds, times, poses, keys, image):
        solved = np.array([i for i, p in enumerate(poses) if p["status"] == "solved"], int)
        indices = np.searchsorted(solved, keys)
        if np.any(indices >= len(solved)) or not np.array_equal(solved[indices], keys):
            raise ValueError("Missing keyframe in provisional localization")
        rotations = np.array([poses[i]["R"] for i in solved]).reshape(-1, 3, 3)
        centers = np.array([poses[i]["C"] for i in solved])
        return cls(cam, seconds, times, solved, rotations, centers), indices[image]

    def correct(self, uv, distance, omega, velocity):
        # R maps world to camera. Subtract row motion to recover the mid-row ray.
        if not self.seconds or not len(uv):
            return np.asarray(uv, float).copy()
        rays = self.cam.rays(uv)
        dt = (uv[:, 1]/self.cam.size[0]-.5)*self.seconds
        motion = np.cross(omega, rays) - velocity/distance[:, None]
        mid = rays - motion*dt[:, None]
        corrected, _ = self.cam.project_local(mid)
        if self.cam.fish:
            # OpenCV can clamp or return a sentinel outside the inverse domain.
            # Never let a back-facing direction fold onto the other image side.
            original, _ = self.cam.project_local(rays)
            invalid = ((mid[:, 2] <= 0) | (np.linalg.norm(original-uv, axis=1) > 1e-3))
            # BA unprojects corrected pixels again. Check that inverse too,
            # including rays very close to the edge of the forward hemisphere.
            unit = mid/np.maximum(np.linalg.norm(mid, axis=1, keepdims=True), 1e-12)
            inverse_error = np.linalg.norm(self.cam.rays(corrected)-unit, axis=1)
            corrected[invalid | ~np.isfinite(inverse_error) | (inverse_error > 1e-5)] = np.nan
        return corrected

    def landmarks(self, uv, xyz, image, point):
        distance = np.linalg.norm(xyz[point]-self.centers[image], axis=1)
        # Bound translation corrections for near-degenerate initial depths.
        floor = .1*np.median(distance)
        if not floor > 0:
            raise ValueError("Degenerate readout depth")
        return self.correct(uv, np.maximum(distance, floor), self.omega[image], self.velocity[image])

    def frame(self, k, xyz, uv):
        if not len(uv):
            return uv
        t = self.times[k]
        j = np.clip(np.searchsorted(self.t, t), 1, len(self.t)-1)
        alpha = np.clip((t-self.t[j-1])/(self.t[j]-self.t[j-1]), 0., 1.)

        def blend(values):
            return (1-alpha)*values[j-1]+alpha*values[j]

        distance = np.linalg.norm(xyz-blend(self.centers), axis=1)
        return self.correct(np.asarray(uv), np.maximum(distance, np.finfo(float).eps),
                            blend(self.omega), blend(self.velocity))


def _projector(jacobian, ids, weight):
    """Remove a least-squares increment per camera or per landmark."""
    order = np.argsort(ids, kind="stable")
    starts = np.r_[0, np.flatnonzero(np.diff(ids[order]))+1]
    groups = ids[order[starts]]
    index = np.searchsorted(groups, ids)
    a = jacobian*weight[:, None, None]
    at = a.transpose(0, 2, 1)
    normal = np.add.reduceat((at @ a)[order], starts, axis=0)
    inverse = np.linalg.pinv(normal, rcond=1e-9)

    def remove(columns):
        rhs = np.add.reduceat((at @ columns)[order], starts, axis=0)
        return columns - a @ (inverse @ rhs)[index]

    return remove


def estimate_readout(motion, views, r, c, xyz, image, point, raw):
    """Fit a shared readout from image evidence, keeping the supplied sign."""
    cam = motion.cam
    local = np.einsum("nij,nj->ni", r[image], xyz[point]-c[image])
    projected, jac = cam.project_local(local)
    # Approximate the derivative w.r.t. a multiplier on the initial readout.
    shift = motion.landmarks(raw, xyz, views, point)-raw
    valid = np.isfinite(shift).all(axis=1)
    if not valid.any():
        return motion.seconds, dict(seed_ms=motion.seconds*1000, status="unobservable")
    residual = (projected-raw-shift)[valid]
    image, point, shift = image[valid], point[valid], shift[valid]
    # Fisheye inputs here are already gated by BA. Weighting by the seed
    # residual would suppress high-motion rows when the time seed is wrong.
    weight = (np.ones(len(residual)) if cam.fish else
              np.maximum(1., np.linalg.norm(residual, axis=1))**-.5)
    columns = np.stack((residual, shift), axis=-1)*weight[:, None, None]
    jac = jac.reshape(-1, 2, 6)[valid]
    camera = _projector(jac, image, weight)
    landmark = _projector(jac[:, :, 3:] @ r[image], point, weight)
    # Alternating projections approximate elimination of both nuisance blocks
    # without a dense matrix spanning the whole reconstruction.
    for _ in range(16):
        columns = landmark(camera(columns))
    error, direction = columns.transpose(2, 0, 1)
    energy = float(np.sum(direction**2))
    info = dict(seed_ms=motion.seconds*1000)
    if not np.isfinite(energy) or energy <= 1e-12:
        return motion.seconds, dict(info, status="unobservable")
    info["signal_px"] = float(np.sqrt(energy/len(shift)))
    change = float(np.sum(error*direction)/energy)
    seconds = motion.seconds*(1+change)
    if not np.isfinite(seconds) or abs(seconds) > np.median(np.diff(motion.times)):
        return motion.seconds, dict(info, status="outside_frame")
    # Cluster residual scores by view. Retain a one-pixel noise floor so
    # near-static noiseless samples cannot imply arbitrarily high precision.
    scores = np.sum((error-change*direction)*direction, axis=1)
    uncertainty = max(float(np.linalg.norm(np.bincount(image, weights=scores))/energy),
                      float(1/np.sqrt(energy)))
    info.update(candidate_ms=seconds*1000, uncertainty_ms=abs(motion.seconds)*uncertainty*1000)
    if cam.fish and abs(change) > 3*uncertainty and abs(1+change) <= 3*uncertainty:
        return 0., dict(info, status="zero_compatible")
    if seconds*motion.seconds <= 0:
        return motion.seconds, dict(info, status="outside_frame")
    if abs(change) <= 3*uncertainty:
        return motion.seconds, dict(info, status="weak_update")
    return seconds, dict(info, status="accepted")
