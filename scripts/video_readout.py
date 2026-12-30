"""First-order rolling shutter compensation for fixed Brown video cameras."""
import cv2
import numpy as np


class Readout:
    @staticmethod
    def validate(cam, seconds, times):
        times = np.asarray(times, float)
        if cam.fish or not np.isfinite(seconds):
            raise ValueError("Readout compensation requires a Brown camera and finite duration")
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
        rays = self.cam.rays(uv)
        dt = (uv[:, 1]/self.cam.size[0]-.5)*self.seconds
        motion = np.cross(omega, rays) - velocity/distance[:, None]
        mid = rays - motion*dt[:, None]
        return cv2.projectPoints(mid, np.zeros(3), np.zeros(3), self.cam.k, self.cam.d)[0][:, 0]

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
