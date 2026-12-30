"""Reconstruct one fixed-calibration scene from cached video tracks."""
import argparse
import io
import json
import math
from pathlib import Path
import struct
import subprocess
import time

import cv2
import numpy as np

from video_flow import Camera
from video_readout import Readout, estimate_readout
from video_sfm import save
from video_track_graph import bridge_candidates, connected_track_pairs, shared_window_pairs
from video_poses import localize_frames
from video_submaps import load


def arrays(path):
    with path.open("rb") as stream:
        magic, version, size = struct.unpack("<4sIQ", stream.read(16))
        if magic != b"ISAT" or version != 1:
            raise ValueError(f"Unsupported ISAT file: {path}")
        if size > path.stat().st_size - 16:
            raise ValueError(f"Truncated ISAT header: {path}")
        header = json.loads(stream.read(size))
        stream.seek(-stream.tell() % 8, 1)
        data = stream.read()
    types = dict(float32="<f4", uint32="<u4", uint16="<u2", uint8="u1")
    return {s["name"]: np.frombuffer(data, types[s["dtype"]],
                                      count=math.prod(s["shape"]), offset=s["offset"])
            .reshape(s["shape"]) for s in header["blobs"]}


def bridge_matches(keys, features, connected_pairs, shared_pairs, cam, neighbors):
    # Cross-window tracks join only on identical pixels, so those pairs are rematched.
    # Same-window pairs are rematched only when no verified track already connects them.
    def correct(xy):
        pts = np.asarray(xy, float).reshape(-1, 1, 2)
        if cam.fish:
            return cv2.fisheye.undistortPoints(pts, cam.k, cam.d, P=cam.k).reshape(-1, 2)
        return cv2.undistortPoints(pts, cam.k, cam.d, P=cam.k).reshape(-1, 2)

    matcher = cv2.BFMatcher()
    for a, b in bridge_candidates(keys, connected_pairs, neighbors, shared_pairs):
        x, u = features[a]
        y, v = features[b]
        if min(len(u), len(v)) < 2:
            continue
        pairs = [(m.queryIdx, m.trainIdx) for m, n in matcher.knnMatch(u, v, k=2)
                 if m.distance < .78*n.distance]
        if len(pairs) < 15:
            continue
        first, second = np.array(pairs).T
        rev = matcher.match(v[second], u)
        mutual = first == [m.trainIdx for m in rev]
        if mutual.sum() < 15:
            continue
        left, right = x[first[mutual]], y[second[mutual]]
        _, mask = cv2.findFundamentalMat(correct(left), correct(right), cv2.USAC_MAGSAC,
                                         1.5, .999, 1000)
        if mask is None or mask.sum() < 15:
            continue
        for l, r in zip(left[mask.ravel()>0], right[mask.ravel()>0]):
            yield (a, *l.tolist()), (b, *r.tolist())


def collect(parent, work, frames, summary, cam, neighbors):
    features = {}
    by_name = {p["path"]: i for i, p in enumerate(frames)}
    owner, tracks, groups = {}, {}, []
    conflicts = 0

    def join(obs):
        nonlocal conflicts
        hits = {owner[o] for o in obs if o in owner}
        merged = set(obs)
        if len(merged) < 2:
            return False
        for h in hits:
            merged.update(tracks[h])
        if len({o[0] for o in merged}) != len(merged):
            conflicts += 1
            return False
        for h in hits:
            del tracks[h]
        idx = len(owner) if not hits else min(hits)
        tracks[idx] = merged
        for o in merged:
            owner[o] = idx
        return True

    if len(by_name) != len(frames):
        raise ValueError("Duplicate frame names")
    calibration = load(work/"camera.json")
    for start, end, w in [(a, b, work/f"{a}-{b}") for a, b in summary["ranges"]] + [
            (0, len(frames), parent)]:
        if load(w/"pipeline_config.json")["effective_camera_document"] != calibration:
            raise ValueError(f"Calibration mismatch: {w}")
        rows = load(w/"video/frames.json")["frames"]
        if [f["path"] for f in rows] != [f["path"] for f in frames[start:end]]:
            raise ValueError(f"Frame mismatch: {w}")
        selected = [f for f in rows if f["keyframe"]]
        keys = [by_name[f["path"]] for f in selected]
        groups.append(set(keys))
        d = arrays(w/"tracks/tracks.isat_tracks")
        for j, (k, row) in enumerate(zip(keys, selected)):
            data = arrays(w/f"feat/{j}.isat_feat")
            xy = data["keypoints"][:, :2]
            mask = d["obs_image_index"] == j
            measured = np.column_stack((d["obs_u"][mask], d["obs_v"][mask]))
            if row["image_index"] != j or not np.array_equal(
                    xy[d["obs_feature_id"][mask]], measured):
                raise ValueError(f"Inconsistent feature indices: {w}, image {j}")
            if k not in features and neighbors:
                features[k] = (xy.copy(), data["descriptors"].astype("f"))
        # Native SIFT indices are per extraction. Only identical measured
        # coordinates on the same source frame can join two local tracks.
        observations = list(zip(np.asarray(keys)[d["obs_image_index"]].tolist(),
                                d["obs_u"].tolist(), d["obs_v"].tolist()))
        offsets = d["track_obs_offset"].tolist()
        if not offsets or offsets[0] or offsets[-1] != len(observations) or any(
                a > b for a, b in zip(offsets, offsets[1:])):
            raise ValueError(f"Invalid track offsets: {w}")
        for first, last in zip(offsets, offsets[1:]):
            obs = observations[first:last]
            if len(obs) < 2:
                continue
            join(obs)
    ids = sorted(set.union(*groups))
    verified = accepted = 0
    connected = connected_track_pairs(ids, tracks, neighbors)
    shared = shared_window_pairs(ids, groups, neighbors)
    for pair in bridge_matches(ids, features, connected, shared, cam, neighbors):
        verified += 1
        accepted += join(pair)
    if not tracks:
        raise ValueError("No multi-view tracks")
    return ids, list(tracks.values()), dict(verified_pairs=verified, compatible_pairs=accepted,
                                          conflicts=conflicts, tracks=len(tracks))


def triangulate(cam, r, c, image, point, uv):
    ray = np.einsum('nji,nj->ni', r[image], cam.rays(uv))
    # Minimize squared distance to the observation rays.
    mat = np.eye(3)-ray[:, :, None]*ray[:, None, :]
    starts = np.r_[0, np.flatnonzero(np.diff(point))+1]
    lhs = np.add.reduceat(mat, starts, axis=0)
    rhs = np.add.reduceat(np.einsum('nij,nj->ni', mat, c[image]), starts, axis=0)
    xyz = np.linalg.solve(lhs+np.eye(3)*1.e-10, rhs[..., None])[..., 0]
    return xyz, np.linalg.eigvalsh(lhs)[:, 0]


def residual(cam, r, c, xyz, image, point, uv):
    local = np.einsum('nij,nj->ni', r[image], xyz[point]-c[image])
    pixels, _ = cam.project_local(local)
    return np.where(local[:, 2] > 0, np.linalg.norm(pixels-uv, axis=1), np.inf)


def compact(mask, image, point, uv, xyz):
    valid = mask & (np.bincount(point[mask], minlength=len(xyz))[point] >= 2)
    ids, new = np.unique(point[valid], return_inverse=True)
    return image[valid], new, uv[valid], xyz[ids]


def validate_support(count, image, point):
    support = np.bincount(image, minlength=count)
    if count < 2 or support.min() < 6:
        raise ValueError(f"Insufficient support at cameras {np.flatnonzero(support < 6)}")
    # Each track is sorted by camera. Its consecutive edges span that track.
    edges = np.diff(point) == 0
    left, right = image[:-1][edges], image[1:][edges]
    if (left >= right).any():
        raise ValueError("Repeated or unordered camera in track")
    parent = list(range(count))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    pairs, votes = np.unique(left*count + right, return_counts=True)
    # A single shared landmark must not connect otherwise independent maps.
    for pair in pairs[votes >= 6]:
        i, j = divmod(int(pair), count)
        parent[root(i)] = root(j)
    if len({root(i) for i in range(count)}) != 1:
        raise ValueError("Disconnected observation graph")
    adjacent = np.bincount(left[right == left+1], minlength=count-1)
    return dict(min_support=int(support.min()), min_adjacent=int(adjacent.min()),
                median_adjacent=float(np.median(adjacent)))


def similarity_align(src, dst):
    if len(src) < 3:
        raise ValueError("Not enough cameras for similarity alignment")
    x, y = src-src.mean(0), dst-dst.mean(0)
    u, singular, vt = np.linalg.svd(x.T @ y)
    if singular[1] <= 1e-10 * singular[0]:
        raise ValueError("Degenerate window for similarity alignment")
    rotation = u @ np.diag([1., 1., np.linalg.det(u @ vt)]) @ vt
    scale = float((x @ rotation * y).sum() / (x * x).sum())
    if not scale > 0:
        raise ValueError("Invalid window scale")
    aligned = x @ rotation * scale + dst.mean(0)
    error = float(np.sqrt(np.mean(np.sum((aligned-dst)**2, axis=1))))
    diameter = float(np.linalg.norm(dst.max(0)-dst.min(0)))
    translation = dst.mean(0) - scale * (src.mean(0) @ rotation)
    return rotation, scale, translation, error / max(diameter, 1e-9)


def orthonormal(rotation):
    u, _, vt = np.linalg.svd(rotation)
    rotation = u @ vt
    if np.linalg.det(rotation) < 0:
        u = u.copy()
        u[:, -1] *= -1
        rotation = u @ vt
    return rotation


def window_residual(cam, keys, image, point, uv, r, c, start, end):
    inside = np.array([start <= key < end for key in keys])
    starts = np.r_[0, np.flatnonzero(np.diff(point))+1, len(point)]
    keep = np.zeros(len(point), dtype=bool)
    for first, last in zip(starts[:-1], starts[1:]):
        keep[first:last] = inside[image[first:last]].all()
    if keep.sum() < 2:
        return np.inf
    local_image, local_point, local_uv = image[keep], point[keep], uv[keep]
    _, mapped = np.unique(local_point, return_inverse=True)
    xyz, _ = triangulate(cam, r, c, local_image, mapped, local_uv)
    error = residual(cam, r, c, xyz, local_image, mapped, local_uv)
    usable = np.isfinite(error) & (error < 25)
    return float(np.median(error[usable])) if usable.any() else np.inf


def restore_stable_windows(work, summary, keys, cam, image, point, uv, r0, c0, r, c):
    # A fully registered window can already fit its own observations. If global BA
    # changes that window's shape without improving the same fit, put the initial
    # window poses back before the map is optimized again.
    restored = []
    for start, end in summary["ranges"]:
        path = work/f"{start}-{end}/video/summary.json"
        if not path.exists():
            continue
        window = load(path)
        if window.get("status") != "complete" or window.get("registered") != window.get("keyframes"):
            continue
        ids = [i for i, key in enumerate(keys) if start <= key < end]
        if len(ids) < 3:
            continue
        try:
            rotation, scale, translation, shape = similarity_align(c0[ids], c[ids])
        except ValueError:
            continue
        before = window_residual(cam, keys, image, point, uv, r0, c0, start, end)
        after = window_residual(cam, keys, image, point, uv, r, c, start, end)
        gain = (before-after)/before if np.isfinite(before) and before > 0 else 0.
        if shape <= .03 or gain >= .05:
            continue
        for i in ids:
            c[i] = scale * (c0[i] @ rotation) + translation
            r[i] = orthonormal(r0[i] @ rotation)
        restored.append([start, end, shape, gain])
    return restored


def prune_collapsed(c, image, point, uv, xyz):
    """Discard landmarks that collapsed onto a camera during optimization."""
    distance = np.linalg.norm(xyz[point]-c[image], axis=1)
    return compact(distance > .05*np.median(distance), image, point, uv, xyz)


def refine(binary, cam, r, c, image, point, uv, serial=False, calibrated=False):
    if cam.fish and uv.shape[1] == 4:
        valid = np.isfinite(uv[:, :2]).all(axis=1)
        if not valid.all():
            image, point, uv, _ = compact(valid, image, point, uv, np.arange(point[-1]+1))
            validate_support(len(c), image, point)
    xyz, strength = triangulate(cam, r, c, image, point, uv[:, :2])
    err = residual(cam, r, c, xyz, image, point, uv[:, :2])
    image, point, uv, xyz = compact((err < 25) & (strength[point] > .00012),
                                    image, point, uv, xyz)
    rounds = []
    # After motion calibration we already have aligned cameras. Limit
    # outlier leverage and remove collapsed landmarks between iterations.
    schedule = [(1.5, 6), (1., 3), (.5, 3)] if calibrated else [(4, 6), (1.5, 3), (1., 3)]
    for delta, threshold in schedule:
        if calibrated and rounds:
            image, point, uv, xyz = prune_collapsed(c, image, point, uv, xyz)
        r, c, xyz = ba(binary, cam, r, c, xyz, image, point, uv[:, :2], delta, serial)
        err = residual(cam, r, c, xyz, image, point, uv[:, :2])
        rounds.append(dict(huber_px=delta, cutoff_px=threshold, points=len(xyz),
                           observations=len(image), median_px=float(np.median(err))))
        kept = compact(err < threshold, image, point, uv, xyz)
        try:
            validate_support(len(c), kept[0], kept[1])
        except ValueError as error:
            if "Disconnected" not in str(error):
                raise
            # The BA points can leave a thin bridge below the existing cut.
            # Rebuild points from the same cameras and apply the same gates.
            rebuilt, strength = triangulate(cam, r, c, image, point, uv[:, :2])
            err = residual(cam, r, c, rebuilt, image, point, uv[:, :2])
            kept = compact((err < threshold) & (strength[point] > .00012),
                           image, point, uv, rebuilt)
            validate_support(len(c), kept[0], kept[1])
        image, point, uv, xyz = kept
    image, point, uv, xyz = prune_collapsed(c, image, point, uv, xyz)
    validate_support(len(c), image, point)
    return r, c, xyz, image, point, uv, rounds


def ba(binary, cam, r, c, xyz, image, point, uv, delta, serial=False):
    validate_support(len(c), image, point)
    base = int(np.argmax(np.linalg.norm(c-c[0], axis=1)))
    data = io.StringIO()
    print(len(c), len(xyz), len(image), base, delta, int(cam.fish), file=data)
    print(cam.k[0, 0], cam.k[1, 1], cam.k[0, 2], cam.k[1, 2], *cam.d,
          *cam.size[::-1], file=data)
    np.savetxt(data, np.c_[r.reshape(-1, 9), c], fmt="%.15g")
    np.savetxt(data, xyz, fmt="%.15g")
    np.savetxt(data, np.c_[image, point, uv], fmt="%d %d %.10g %.10g")
    command = [binary, "--serial"] if serial else [binary]
    raw = subprocess.check_output(command, input=data.getvalue().encode())
    out = np.fromstring(raw.decode(), sep=" ")
    if not np.isfinite(out).all() or len(out) != 12*len(c)+3*len(xyz):
        raise ValueError("Invalid BA result")
    poses = out[:12*len(c)].reshape(-1, 12)
    return poses[:, :9].reshape(-1, 3, 3), poses[:, 9:], out[12*len(c):].reshape(-1, 3)


def localize_scene(parent, work, model, readout=None):
    frames = load(parent/"video/frames.json")["frames"]
    cam = Camera(work/"camera.json")
    source = Path(load(parent/"pipeline_config.json")["input"])
    keys = model["keys"]
    image, point, uv = model["image"], model["point"], model.get("raw_uv", model["uv"])
    anchors, obs = {}, {}
    for i, (k, r, c) in enumerate(zip(keys, model["R"], model["C"])):
        anchors[k] = dict(image_index=i, R=r.ravel().tolist(), C=c.tolist())
        idx = np.flatnonzero(image == i)
        obs[frames[k]["path"]] = point[idx], uv[idx].astype("f")
    return localize_frames(source, frames, cam, obs, model["xyz"], anchors, readout)


def run(args):
    cv2.setNumThreads(6)
    start = time.perf_counter()
    cam = Camera(args.work/"camera.json")
    frames = load(args.work/"video/poses.json")["frames"]
    summary = load(args.work/"video/summary.json")
    quality = args.work/"video/quality.json"
    if quality.exists() and load(quality)["status"] not in ("supported", "warning", "low_confidence"):
        raise ValueError("Initialization did not produce a global trajectory")
    if args.neighbors < 0 or summary["status"] != "complete" or summary.get("forward"):
        raise ValueError("Expected complete, unsplit maps and a nonnegative neighbor count")
    if args.estimate_readout and not args.dense_readout:
        raise ValueError("--estimate-readout requires --dense-readout")
    if args.dense_readout and not args.readout_ms:
        raise ValueError("--dense-readout requires a nonzero --readout-ms")
    if args.readout_ms:
        times = Readout.validate(cam, args.readout_ms/1000, [f.get("timestamp") for f in frames])
    args.output.mkdir(parents=True, exist_ok=False)
    keys, tracks, stats = collect(args.parent, args.work, frames, summary, cam, args.neighbors)
    if any(frames[k]["status"] != "solved" for k in keys):
        raise ValueError("Missing initial keyframe poses")
    r = np.array([frames[k]["R"] for k in keys]).reshape(-1, 3, 3)
    c = np.array([frames[k]["C"] for k in keys])
    flat = np.array([o for t in tracks for o in sorted(t)])
    if not all(np.isfinite(x).all() for x in (r, c, flat)):
        raise ValueError("Invalid initial geometry")
    image = np.searchsorted(keys, flat[:, 0])
    point = np.repeat(np.arange(len(tracks)), [len(t) for t in tracks])
    uv = flat[:, 1:].copy()
    matched = time.perf_counter()
    initial_r, initial_c = r.copy(), c.copy()
    r, c, xyz, image_ba, point_ba, uv_ba, rounds = refine(
        args.binary, cam, r, c, image, point, uv, args.serial_ba)
    restored = restore_stable_windows(args.work, summary, keys, cam, image, point, uv,
                                      initial_r, initial_c, r, c)
    # Points were triangulated from the window initialization. After the cameras
    # move, rebuild them and repeat the same gated BA rounds.
    r, c, xyz, image_ba, point_ba, uv_ba, refined = refine(
        args.binary, cam, r, c, image, point, uv, args.serial_ba)
    rounds.extend(refined)
    readout = None
    estimates = []
    if args.readout_ms:
        motion = Readout(cam, args.readout_ms/1000, times, keys, r, c)
        views = image
        updates = max(int(args.dense_readout), args.estimate_readout)
        for iteration in range(1+updates):
            calibrated = False
            if iteration:
                # Provisional poses only inform the motion model.
                # Reapply the correction to the original pixels, never twice.
                provisional = dict(keys=keys, R=r, C=c, xyz=xyz, image=image_ba,
                                   point=point_ba, uv=uv_ba[:, 2:])
                localized = localize_scene(args.parent, args.work, provisional, readout)
                motion, views = Readout.from_localized(cam, readout.seconds, times,
                                                       localized, keys, image)
                if args.estimate_readout:
                    ba_views = np.searchsorted(motion.t, times[keys])[image_ba]
                    motion.seconds, calibration = estimate_readout(
                        motion, ba_views, r, c, xyz, image_ba, point_ba, uv_ba[:, 2:])
                    estimates.append(calibration)
                    calibrated = calibration["status"] == "accepted"
                    if iteration > 1 and calibration["status"] not in ("accepted", "zero_compatible"):
                        break
            seed, _ = triangulate(cam, r, c, image, point, uv)
            corrected = motion.landmarks(uv, seed, views, point)
            # Carry raw measurements through the same masks for LK and SIFT.
            r, c, xyz, image_ba, point_ba, uv_ba, adjusted = refine(
                args.binary, cam, r, c, image, point, np.column_stack((corrected, uv)),
                args.serial_ba, calibrated=calibrated)
            rounds.extend(adjusted)
            readout = Readout(cam, motion.seconds, times, keys, r, c)
            if estimates and not calibrated:
                break
    image, point, uv = image_ba, point_ba, uv_ba[:, :2]
    support = validate_support(len(keys), image, point)
    err = residual(cam, r, c, xyz, image, point, uv)
    model = dict(keys=keys, R=r, C=c, xyz=xyz, image=image, point=point, uv=uv)
    if readout is not None:
        model.update(raw_uv=uv_ba[:, 2:], readout_ms=readout.seconds*1000)
    np.savez(args.output/"model.npz", **model)
    save(args.output/"camera.json", load(args.work/"camera.json"))
    with (args.output/"sparse.ply").open("wb") as stream:
        stream.write(("ply\nformat binary_little_endian 1.0\n"
                      f"element vertex {len(xyz)}\nproperty float x\nproperty float y\n"
                      "property float z\nend_header\n").encode())
        xyz.astype("<f4").tofile(stream)
    mapped = time.perf_counter()
    poses = localize_scene(args.parent, args.work, model, readout)
    (args.output/"video").mkdir(exist_ok=True)
    save(args.output/"video/poses.json", dict(schema_version=1, frames=poses))
    report = dict(schema_version=1, method="global_sfm", readout_ms=model.get("readout_ms", 0.),
                  readout_estimates=estimates,
                  neighbors=args.neighbors, serial_ba=args.serial_ba, dense_readout=args.dense_readout,
                  frames=len(frames), solved=sum(p["status"] == "solved" for p in poses),
                  keyframes=len(keys), matching=stats, rounds=rounds, restored=restored,
                  points=len(xyz), observations=len(image), support=support,
                  rmse_px=float(np.mean(err**2)**.5),
                  matching_s=matched-start, mapping_s=mapped-matched,
                  elapsed_s=time.perf_counter()-start)
    save(args.output/"video/summary.json", report)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("parent", type=Path)
    parser.add_argument("work", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--neighbors", type=int, default=4,
                        help="Temporal keyframe matching radius (0 uses existing tracks only)")
    parser.add_argument("--estimate-readout", type=int, choices=(1, 2), default=0,
                        help="Number of readout updates from localized motion (requires --dense-readout)")
    parser.add_argument("--dense-readout", action="store_true",
                        help="Re-estimate row motion from localized frames before final BA")
    parser.add_argument("--serial-ba", action="store_true",
                        help="Use one Ceres thread for repeatable numerical comparisons")
    parser.add_argument("--readout-ms", type=float, default=0.,
                        help="Full-frame readout in ms for Brown or fisheye. "
                             "Stored rows define direction (+ down, - up). "
                             "Display rotation does not change the sign.")
    parser.add_argument("--binary", type=Path, default=Path(__file__).resolve().parents[1]/"build/isat_video_ba")
    run(parser.parse_args())
