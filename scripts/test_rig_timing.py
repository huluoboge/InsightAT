"""Timing observable, mixed fixed/auto, outlier and null cases."""
import sys
import unittest
try:
    import numpy as np
    from rig_timing import estimate
except ImportError:
    sys.exit(77)


class Timing(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(101)
        self.frames = np.repeat(np.arange(120), 100)
        self.x = rng.normal(0, .3, (len(self.frames), 2, 3))
        self.x[::2, :, (0, 2)] = 0
        self.x[1::2, :, 1] = 0
        self.noise = rng.normal(0, .05, self.x.shape[:2])

    def test_estimate(self):
        y = self.x @ [2., 10., -15.] + self.noise
        y[::30] += 25
        for prior in (["auto"]*3, ["auto", 10., "auto"]):
            report = estimate(self.frames, self.x, y, 50., prior)
            self.assertEqual(report["status"], "accepted")
            np.testing.assert_allclose(report["parameters_ms"], [2., 10., -15.], atol=.1)

    def test_reject(self):
        for design, expected in ((self.x, "zero_compatible"), (self.x*0, "unobservable")):
            report = estimate(self.frames, design, self.noise, 50., ["auto"]*3)
            self.assertEqual(report["status"], expected)
            self.assertEqual(report["parameters_ms"], [0., 0., 0.])
        report = estimate(self.frames, self.x, self.x @ [26, 0, 0], 50., ["auto"]*3)
        self.assertEqual(report["status"], "outside_frame")


if __name__ == "__main__":
    unittest.main()
