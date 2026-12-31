"""Disjoint fields of view, independent monocular scales and partial observations."""
import unittest
import sys
try:
    import numpy as np
    import cv2
except ImportError:
    sys.exit(77)

from rig_align import align, mount, stitch


def scene(baseline, rotate=True, noise=0.):
    rng = np.random.default_rng(42)
    slots = [dict(q_body_to_sensor_xyzw=[0, 0, 0, 1], center_in_body_m=[0, 0, 0]),
             dict(q_body_to_sensor_xyzw=[0, 1, 0, 0], center_in_body_m=[0, 0, baseline])]
    tracks = [{}, {}]
    truth = {}
    for k in range(180):
        t = k / 24.
        center = np.array([np.cos(t), np.sin(t), .1*t])
        r = cv2.Rodrigues(np.array([.2*np.sin(t), .4*t, .1*t]) * int(rotate))[0]
        truth[k] = center
        for i, slot in enumerate(slots):
            if (i == 1 and k % 3 == 0) or (i == 0 and k % 7 == 1):
                continue
            a, c = mount(slot)
            q = cv2.Rodrigues(np.array([.7, -.1, .3])*i)[0]
            world = center+r.T @ c + rng.normal(0., noise, 3)
            tracks[i][k] = a @ r @ q, q.T @ (world-i) / (1.5+2*i)
    return tracks, slots, truth


class Alignment(unittest.TestCase):
    def test_metric(self):
        for baseline in (.01, .03, .12, .5):
            tracks, slots, truth = scene(baseline)
            result = align(*tracks, slots)
            self.assertEqual(result["scale_status"], "metric")
            self.assertEqual(len(result["poses"]), len(tracks[0].keys() | tracks[1].keys()))
            for pose in result["poses"]:
                np.testing.assert_allclose(pose["C"], truth[pose["group_id"]], atol=1e-10)

    def test_short_lever_with_bad_positions(self):
        tracks, slots, truth = scene(.03, noise=.00005)
        shared = sorted(tracks[0].keys() & tracks[1].keys())
        corrupt = shared[::7]
        for key in corrupt:
            r, c = tracks[1][key]
            tracks[1][key] = r, c + np.array([.3, -.1, .2])
        result = align(*tracks, slots)
        self.assertEqual(result["scale_status"], "metric")
        self.assertEqual(result["rejected"], len(corrupt))
        for pose in result["poses"]:
            self.assertNotIn(pose["group_id"], corrupt)
            np.testing.assert_allclose(pose["C"], truth[pose["group_id"]], atol=.005)

    def test_random_position_outliers(self):
        for baseline in (.01, .03, .12):
            for fraction in (.15, .35):
                for seed in range(10):
                    tracks, slots, truth = scene(baseline, noise=.00005)
                    common = sorted(tracks[0].keys() & tracks[1].keys())
                    rng = np.random.default_rng(seed)
                    corrupt = rng.choice(common, int(len(common)*fraction), replace=False)
                    for key in corrupt:
                        r, c = tracks[1][key]
                        tracks[1][key] = r, c + rng.normal(size=3)*.3
                    result = align(*tracks, slots)
                    self.assertEqual(result["scale_status"], "metric")
                    self.assertEqual(result["rejected"], len(corrupt))
                    for transform, expected in zip(result["transforms"], (1.5, 3.5)):
                        self.assertLess(abs(transform["scale"]/expected-1), .005)
                    delta = [p["C"]-truth[p["group_id"]] for p in result["poses"]]
                    self.assertLess(np.sqrt(np.mean(np.sum(np.square(delta), axis=1))), .005)

    def test_segment_recovery(self):
        tracks, slots, truth = scene(.03)
        first = {k: value for k, value in tracks[0].items() if k < 120}
        q = cv2.Rodrigues(np.array([.3, -.4, .5]))[0]
        second = {k: (r @ q, q.T @ (c-2)/3) for k, (r, c) in tracks[0].items() if k >= 80}
        for k in sorted(first.keys() & second.keys())[1::8]:
            r, center = second[k]
            second[k] = r, center + 12.
        result = align(stitch([first, second]), tracks[1], slots)
        for pose in result["poses"]:
            np.testing.assert_allclose(pose["C"], truth[pose["group_id"]], atol=1e-10)
        with self.assertRaises(ValueError):
            stitch([first, {k: v for k, v in second.items() if k >= 125}])

    def test_bad_holdout_rejected(self):
        tracks, slots, _ = scene(.03)
        shared = sorted(tracks[0].keys() & tracks[1].keys())
        for k in shared[::5]:
            r, c = tracks[1][k]
            tracks[1][k] = r, c + .1
        result = align(*tracks, slots)
        self.assertEqual(result["scale_status"], "scale_unknown")
        self.assertEqual(result["reason"], "excess_trajectory_error")

    def test_degenerate(self):
        for baseline, rotate, noise in [(0., True, 0.), (.03, False, 0.), (.01, True, .005)]:
            tracks, slots, _ = scene(baseline, rotate, noise)
            result = align(*tracks, slots)
            self.assertEqual(result["scale_status"], "scale_unknown")
            self.assertNotIn("poses", result)


if __name__ == "__main__":
    unittest.main()
