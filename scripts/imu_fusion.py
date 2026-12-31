"""Offline visual-inertial trajectory refinement for InsightAT video and synchronized rig."""
import argparse
import json
import subprocess
import time
from pathlib import Path

import cv2
import numpy as np

from imu_clock import clock_terms, estimate_offset
from imu_input import intervals_for, load_samples, trajectory


def log(r):
    return cv2.Rodrigues(r)[0].ravel()


def integrate(samples, bias, jacobians=False):
    """Midpoint increments in the first IMU frame, including accelerometer bias derivatives."""
    r, v, p = np.eye(3), np.zeros(3), np.zeros(3)
    jv, jp = np.zeros((3, 3)), np.zeros((3, 3))
    gv, gp = np.zeros((3, 3)), np.zeros((3, 3))
    for row in samples:
        dt = row[0]
        half = cv2.Rodrigues((row[1:4]-bias)*(.5*dt))[0]
        mid = r @ half
        dv = mid @ row[4:] * dt
        if jacobians:
            # Left perturbation of the partial rotation due to gyro bias is
            # -integral(R) db. Propagate it through the specific force.
            x, y, z = dv
            quarter = r @ cv2.Rodrigues((row[1:4]-bias)*(.25*dt))[0]
            dg = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]]) @ (jv+.5*quarter*dt)
            gp += (gv+.5*dg)*dt
            gv += dg
        p += (v + .5*dv)*dt
        jp += (jv + .5*mid*dt)*dt
        v += dv
        jv += mid*dt
        r = mid @ half
    return (r, v, p, jv, jp, gv, gp) if jacobians else (r, v, p, jv, jp)


def initialize(q, centers, lever, intervals, mono, tight=False):
    dt = np.array([s[:, 0].sum() for s in intervals])
    error = np.array([log(q[i+1].T @ q[i] @ integrate(s, np.zeros(3))[0])
                      for i, s in enumerate(intervals)])
    bias = np.median(error/dt[:, None], axis=0)
    if np.linalg.norm(bias) > .3 or np.median(np.linalg.norm(error-dt[:, None]*bias, axis=1)) > .02:
        raise ValueError("gyro inconsistent with visual rotations, check clock and mount")
    edges = [integrate(s, bias, tight) for s in intervals]
    # Integrate specific force in world coordinates. Differencing secant velocities
    # over ~0.3 s windows removes initial velocity and reduces pixel noise.
    dv = np.array([a @ e[1] for a, e in zip(q, edges)])
    dp = np.array([a @ e[2] for a, e in zip(q, edges)])
    v = np.vstack((np.zeros(3), dv.cumsum(axis=0)))
    p = np.vstack((np.zeros(3), (dp+v[:-1]*dt[:, None]).cumsum(axis=0)))
    t = np.r_[0., dt.cumsum()]
    ids = [0]
    for i in range(1, len(t)):
        if t[i]-t[ids[-1]] >= .25:
            ids.append(i)
    if len(ids) < 6:
        raise ValueError("trajectory too short for gravity initialization")
    h = np.diff(t[ids])[:, None]

    def acceleration(x):
        return 2*np.diff(np.diff(x[ids], axis=0)/h, axis=0)/(h[1:]+h[:-1])

    x, y = acceleration(centers), acceleration(p-q @ lever)
    scale = 1.
    weights = np.ones(len(x))
    for _ in range(6):
        xc, yc = (a-np.average(a, axis=0, weights=weights) for a in (x, y))
        if mono:
            energy = weights @ (xc*xc).sum(axis=1)
            scale = (weights @ (xc*yc).sum(axis=1))/max(energy, 1e-15)
            if scale <= 0 or scale*np.sqrt(energy/weights.sum()) < .2:
                raise ValueError("unobservable or inconsistent monocular scale")
        gravity = np.average(scale*x-y, axis=0, weights=weights)
        residual = np.linalg.norm(scale*x-y-gravity, axis=1)
        weights = .3/np.maximum(.3, residual)
    if abs(np.linalg.norm(gravity)-9.81) > 1 or np.median(residual) > .8:
        raise ValueError("inconsistent accelerometer, timing or visual trajectory")
    return scale, gravity, bias, edges


def solve(work, imu, binary, video_calibration=None, slot=None, offset_ns=0,
          estimate_offset_ns=False, tight=False, noise=None, refine_stereo=False,
          max_stereo_range_m=None, joint_clock=False, adaptive_stereo=False,
          estimate_accel_gain=False):
    started = time.monotonic()
    rows, times, c, q, transform, lever = trajectory(work, video_calibration, slot)
    ts, samples = load_samples(imu, offset_ns)
    correction = 0
    if joint_clock and not tight:
        raise ValueError("--joint-clock requires --tight")
    if estimate_offset_ns or joint_clock:
        correction = estimate_offset(times, q, ts, samples)
        if joint_clock:
            # No extrapolation at sequences starting exactly on an IMU sample.
            lower, upper = int(times[-1]-ts[-1]), int(times[0]-ts[0])
            if lower > upper or not lower-2000000 <= correction <= upper+2000000:
                raise ValueError("insufficient IMU support for joint clock")
            correction = min(upper, max(lower, correction))
        ts = ts + correction
        offset_ns += correction
    intervals = intervals_for(ts, samples, times)
    mono = video_calibration is not None
    scale, gravity, bias, edges = initialize(q, c, lever, intervals, mono, tight)
    # Center before scaling to avoid a large translation/scale correlation.
    request = dict(mono=mono, scale=scale, gravity=gravity.tolist(), lever=lever.tolist(),
                   centers=(c-c[0]).tolist(), rotations=q.tolist(),
                   edges=[[float(s[:, 0].sum()), *[a.tolist() for a in edge]]
                          for s, edge in zip(intervals, edges)])
    if joint_clock:
        radius = min(2000000, int(np.median(np.diff(ts))*.5))
        bounds = [max(lower-correction, -radius), min(upper-correction, radius)]
        if bounds[1]-bounds[0] < 100000:
            raise ValueError("insufficient clock refinement interval")
        request["clock"] = dict(edges=clock_terms(times, ts, samples, bias, edges),
                                bounds=np.array(bounds).astype(float).tolist())
    if adaptive_stereo and (mono or not tight or max_stereo_range_m is not None):
        raise ValueError("--adaptive-stereo requires tight stereo without a range cutoff")
    if estimate_accel_gain:
        if not tight:
            raise ValueError("--estimate-accel-gain requires --tight")
        # Near-constant body gravity makes gain and accelerometer bias ambiguous.
        directions = q.transpose(0, 2, 1) @ (gravity/np.linalg.norm(gravity))
        excitation = float(np.linalg.norm(directions.std(axis=0)))
        request["estimate_accel_gain"] = excitation > .1
    payload = b""
    if max_stereo_range_m is not None and (mono or not tight or not np.isfinite(max_stereo_range_m)
                                           or max_stereo_range_m <= 0):
        raise ValueError("--max-stereo-range-m requires tight stereo and a positive range")
    if refine_stereo and (mono or not tight):
        raise ValueError("--refine-stereo requires a tight stereo reconstruction")
    request["refine_stereo"] = refine_stereo
    if noise and not tight:
        raise ValueError("--noise requires --tight")
    if tight:
        request["noise"] = [.001, .015, .00004, .002]
        if noise:
            try:
                import yaml
            except ImportError as exc:
                raise ValueError("--noise requires PyYAML") from exc
            try:
                values = yaml.safe_load(noise.read_text())
            except yaml.YAMLError as exc:
                raise ValueError("invalid IMU noise YAML") from exc
            names = ("gyroscope_noise_density", "accelerometer_noise_density",
                     "gyroscope_random_walk", "accelerometer_random_walk")
            request["noise"] = [float(values[k]) for k in names]
            if not all(np.isfinite(x) and x > 0 for x in request["noise"]):
                raise ValueError("noise densities and random walks must be positive")
        from imu_model import model_data
        request["model"], payload, point_ids, rejected = model_data(
            work, rows, video_calibration, slot, c[0], max_stereo_range_m, adaptive_stereo)
    data = json.dumps(request, allow_nan=False).encode() + b"\n" + payload
    proc = subprocess.run([binary], input=data, stdout=subprocess.PIPE, check=True)
    result = json.loads(proc.stdout)
    if joint_clock:
        delta = result["adjustment"]["ba_clock_ns"]
        offset_ns += delta
        correction += delta
    bg = bias + np.array(result["gyro_delta"])
    if np.linalg.norm(bg) > .3 or np.linalg.norm(result["accel_bias"]) > 1.:
        raise ValueError("implausible IMU bias")
    if tight:
        biases = np.array(result["biases"])
        biases[:, :3] += bias
        if (np.linalg.norm(biases[:, :3], axis=1).max() > .3 or
                np.linalg.norm(biases[:, 3:], axis=1).max() > 1.):
            raise ValueError("implausible time-varying bias")
        bg = biases[:, :3].mean(axis=0)
        result["accel_bias"] = biases[:, 3:].mean(axis=0).tolist()
    poses = []
    if len(result["states"]) != len(rows):
        raise ValueError("incomplete trajectory")
    for (t, original), state in zip(rows, result["states"]):
        a = np.asarray(state)
        i = len(poses)
        rot = q[i] @ cv2.Rodrigues(a[:3])[0]
        center = a[3:6] - rot @ lever + result["scale"]*c[0]
        poses.append(dict(original, timestamp_ns=int(t), R=(transform @ rot.T).ravel().tolist(),
                          C=center.tolist(), imu_velocity_m_s=a[6:].tolist()))
        if tight:
            poses[-1].update(gyro_bias_rad_s=biases[i, :3].tolist(),
                             accel_bias_m_s2=biases[i, 3:].tolist())
    summary = dict(solved=len(poses), scale=result["scale"], initial_scale=scale,
                   gravity_m_s2=result["gravity"], gyro_bias_rad_s=bg.tolist(),
                   accel_bias_m_s2=result["accel_bias"], offset_ns=offset_ns,
                   clock_correction_ns=correction, total_s=time.monotonic()-started)
    doc = dict(schema_version=1, scale_status="metric", frame="camera" if mono else "body",
               poses=poses, summary=summary)
    if tight:
        xyz = np.array(result["xyz"])+result["scale"]*c[0]
        doc.update(xyz=xyz.tolist(), point_ids=point_ids.tolist())
        summary.update(result["adjustment"], noise=request["noise"])
        if estimate_accel_gain:
            summary.update(tilt_excitation=excitation, gain_enabled=request["estimate_accel_gain"])
        if adaptive_stereo:
            summary["stereo"] = request["model"]["stereo"]
        if max_stereo_range_m is not None:
            summary.update(max_stereo_range_m=max_stereo_range_m, rejected_secondary=rejected)
        # Joint BA estimates metric geometry directly. Report the RMS radius
        # ratio instead of the loose initialization scale.
        centers = np.array([p["C"] for p in poses])
        summary["seed_scale"] = result["scale"]
        radius = np.linalg.norm(c-c.mean(0))
        if radius < 1e-8 or not np.isfinite(xyz).all():
            raise ValueError("degenerate visual-inertial geometry")
        summary["scale"] = np.linalg.norm(centers-centers.mean(0))/radius
        if not .7 < summary["scale"]/result["scale"] < 1.3:
            raise ValueError("unstable scale after visual-inertial adjustment")
    return doc


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("-w", "--work", type=Path, required=True)
    parser.add_argument("--imu", type=Path, required=True)
    parser.add_argument("--video-calibration", type=Path, help="Rig JSON for monocular video")
    parser.add_argument("--slot", help="video slot, defaults to reference")
    parser.add_argument("--offset-ns", type=int, default=0, help="added to IMU timestamps")
    parser.add_argument("--estimate-offset", dest="estimate_offset_ns", action="store_true",
                        help="estimate a correction within 20 ms of --offset-ns")
    parser.add_argument("--estimate-accel-gain", action="store_true",
                        help="fit a shared specific force gain with sufficient tilt excitation")
    parser.add_argument("--adaptive-stereo", action="store_true",
                        help="weight secondary measurements by parallax and epipolar consistency")
    parser.add_argument("--joint-clock", action="store_true",
                        help="coarse alignment followed by joint clock refinement in tight BA")
    parser.add_argument("--max-stereo-range-m", type=float,
                        help="limit secondary observations by initial range from reference camera")
    parser.add_argument("--refine-stereo", action="store_true",
                        help="estimate a small secondary camera rotation with fixed baseline")
    parser.add_argument("--noise", type=Path, help="IMU noise YAML (Kalibr or EuRoC)")
    parser.add_argument("--tight", action="store_true", help="joint pixel and IMU bundle adjustment")
    parser.add_argument("--binary", type=Path, default=Path(__file__).resolve().parents[1]/"build/isat_imu")
    args = parser.parse_args()
    if args.slot and not args.video_calibration:
        parser.error("--slot requires --video-calibration")
    try:
        doc = solve(**vars(args))
        target = args.work / "imu"
        target.mkdir(exist_ok=True)
        output = target / ("joint.json" if args.tight else "poses.json")
        temp = output.with_suffix(".json.tmp")
        temp.write_text(json.dumps(doc, allow_nan=False))
        temp.replace(output)
        print(json.dumps(doc["summary"]))
    except (ValueError, KeyError, TypeError, OSError, OverflowError, subprocess.CalledProcessError) as e:
        parser.error(str(e))
