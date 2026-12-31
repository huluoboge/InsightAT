"""Localize intermediate frames against fixed, final SfM landmarks."""
import json
import struct

import cv2
import numpy as np

from video_flow import flow


def observations(model, cam):
    """Read only registered image observations and triangulated points from COLMAP."""
    points = {}
    with (model / "points3D.bin").open("rb") as f:
        for _ in range(int.from_bytes(f.read(8), "little")):
            idx, x, y, z, count = struct.unpack("<Q3d11xQ", f.read(51))
            points[idx] = x, y, z
            f.seek(count * 8, 1)
    images = {}
    with (model / "images.bin").open("rb") as f:
        for _ in range(int.from_bytes(f.read(8), "little")):
            f.seek(64, 1)
            name = bytearray()
            while True:
                c = f.read(1)
                if not c:
                    raise ValueError("Truncated images.bin")
                if c == b"\x00":
                    break
                name += c
            n = int.from_bytes(f.read(8), "little")
            obs = np.fromfile(f, dtype=[("xy", "<f8", 2), ("id", "<i8")], count=n)
            ok = (obs["id"] >= 0) & cam.valid(obs["xy"])
            ids = np.flatnonzero(ok)
            if len(ids) > 700:
                ids = np.random.default_rng(42).choice(ids, 700, replace=False)
            images[name.decode().split("/")[-1]] = obs["id"][ids], obs["xy"][ids].astype("f")
    return images, points


def interpolate(left, right, fraction):
    a, b = (np.array(p["R"]).reshape(3, 3) for p in (left, right))
    step = cv2.Rodrigues(b @ a.T)[0]
    rot = cv2.Rodrigues(fraction * step)[0] @ a
    center = (1-fraction)*np.array(left["C"]) + fraction*np.array(right["C"])
    return cv2.Rodrigues(rot)[0], (-rot @ center).reshape(3, 1)


def solve(cam, xyz, pixels, prior, min_inliers=30):
    if len(xyz) < min_inliers:
        return dict(status="too_few_tracks", tracks=len(xyz))
    xyz = np.asarray(xyz, float)
    pixels = np.asarray(pixels, float)
    valid = np.isfinite(pixels).all(axis=1)
    if not valid.all():
        xyz, pixels = xyz[valid], pixels[valid]
        if len(xyz) < min_inliers:
            return dict(status="too_few_tracks", tracks=len(xyz))
    rays = cam.rays(pixels)
    uv = np.ascontiguousarray(rays[:, :2] / rays[:, 2:])
    candidates = []
    if prior is not None:
        candidates.append(("velocity", *prior))
    ok, r, t, _ = cv2.solvePnPRansac(xyz, uv, np.eye(3), None, iterationsCount=100,
                                     reprojectionError=4/cam.k[0, 0], confidence=.999,
                                     flags=cv2.SOLVEPNP_EPNP)
    if ok:
        candidates.append(("ransac", r, t))
    if prior is not None and not ok:
        # Very wide rays can be poor normalized-coordinate RANSAC samples.
        # Use a broader central seed and score it back in original pixels.
        central = rays[:, 2] > .55
        if central.sum() >= 30:
            ok, r, t, _ = cv2.solvePnPRansac(
                xyz[central], uv[central], np.eye(3), None, iterationsCount=150,
                reprojectionError=7/cam.k[0, 0], flags=cv2.SOLVEPNP_EPNP)
            if ok:
                candidates.append(("central", r, t))

    def residual(r, t, radius=4.):
        if cam.fish:
            proj, jac = cv2.fisheye.projectPoints(xyz[:, None], r, t, cam.k, cam.d)
            jac = jac[:, 8:14]
        else:
            proj, jac = cv2.projectPoints(xyz, r, t, cam.k, cam.d)
            jac = jac[:, :6]
        err = (proj.reshape(-1, 2)-pixels)
        depth = xyz @ cv2.Rodrigues(r)[0][2] + t[2, 0]
        error = np.linalg.norm(err, axis=1)
        mask = (depth > 0) & (error < radius)
        return mask, error, err, jac

    best = None
    for label, r, t in candidates:
        if not np.isfinite(r).all() or not np.isfinite(t).all():
            continue
        for radius in (8., 6., 4., 4., 4., 4.):
            mask, error, err, jac = residual(r, t, radius)
            if mask.sum() < min_inliers:
                break
            weights = np.minimum(1., 1.5 / np.maximum(error[mask], 1e-6))**.5
            j = jac[mask.repeat(2)] * weights.repeat(2)[:, None]
            delta = np.linalg.lstsq(j, -(err[mask]*weights[:, None]).ravel(), rcond=None)[0]
            r = r + delta[:3, None]
            t = t + delta[3:, None]
            if np.linalg.norm(delta) < 1e-7:
                break
        mask, error, _, _ = residual(r, t)
        count = int(mask.sum())
        if count < min_inliers:
            continue
        rmse = float(np.sqrt(np.mean(error[mask]**2)))
        if best is None or (count, -rmse) > (best["inliers"], -best["rmse_px"]):
            rot = cv2.Rodrigues(r)[0]
            best = dict(status="solved", source="pnp", init=label, tracks=len(xyz),
                        inliers=count, rmse_px=rmse, R=rot.ravel().tolist(),
                        C=(-rot.T @ t).ravel().tolist())
    return best or dict(status="pnp_rejected", tracks=len(xyz))


def merge(first, second):
    # A landmark observed from both anchors counts once. Disagreement rejects both.
    ids, xy = first
    other, uv = second
    common, a, b = np.intersect1d(ids, other, return_indices=True)
    ok = np.linalg.norm(xy[a]-uv[b], axis=1) < 2
    l, r = ~np.isin(ids, common), ~np.isin(other, common)
    return (np.concatenate([ids[l], other[r], common[ok]]),
            np.vstack([xy[l], uv[r], (xy[a[ok]]+uv[b[ok]])*.5]))


def sift_rescue(cam, image, neighbors, points, readout=None, frame=None):
    """Match fresh SIFT only after LK/PnP failure. Preserve the map's landmark IDs."""
    if not hasattr(cv2, "SIFT_create"):
        return None
    sift = cv2.SIFT_create(nfeatures=5000, contrastThreshold=.015)
    keypoints, descriptors = sift.detectAndCompute(image, cam.mask)
    if len(keypoints) < 30:
        return None
    matcher = cv2.BFMatcher()
    matches = []
    for gray, (ids, xy) in neighbors:
        if len(ids) < 30:
            continue
        features, desc = sift.detectAndCompute(gray, cam.mask)
        if len(features) < 30:
            continue
        # SIFT is redetected on the registered image, so only accept keypoints
        # coincident with the original map observations.
        coords = np.asarray([p.pt for p in features], np.float32)
        near = matcher.match(coords, np.ascontiguousarray(xy, np.float32))
        usable = [m for m in near if m.distance < 1.5]
        if len(usable) < 30:
            continue
        query = desc[[m.queryIdx for m in usable]]
        for best, second in matcher.knnMatch(query, descriptors, k=2):
            if best.distance < .75 * second.distance:
                point = ids[usable[best.queryIdx].trainIdx]
                matches.append((best.distance, best.trainIdx, point))
    used, unique = set(), {}
    for _, target, point in sorted(matches):
        if target not in used and point not in unique:
            unique[point] = keypoints[target].pt
            used.add(target)
    if len(unique) < 30:
        return None
    xyz, xy = [points[i] for i in unique], list(unique.values())
    if readout is not None:
        xy = readout.frame(frame, xyz, xy)
    result = solve(cam, xyz, xy, None)
    if result["status"] == "solved":
        result["tracking"] = "sift"
        return result
    return None


def validate_map(poses):
    """Reject a collapsed trajectory before propagating bad anchors into video poses."""
    if len(poses) < 2:
        raise ValueError("Need at least two registered anchors")
    ordered = sorted(poses, key=lambda p: p["image_index"])
    centers = np.asarray([p["C"] for p in ordered], float)
    distances = np.linalg.norm(np.diff(centers, axis=0), axis=1)
    typical = np.median(distances)
    if not np.isfinite(distances).all() or typical <= 0:
        raise ValueError("Degenerate camera centers")
    # A stationary pan or a single gap alone is insufficient evidence. Look for
    # a sustained scale change next to a discontinuity in registration order.
    tiny = distances < .01 * typical
    for j in np.flatnonzero(distances > 10 * typical):
        for run in (tiny[max(0, j-10):j], tiny[j+1:j+11]):
            if run.sum() >= 6:
                left, right = [p["image_index"] for p in ordered[j:j+2]]
                raise ValueError(f"Possible scale collapse near keyframes {left} and {right} "
                                 f"(jump {distances[j]/typical:.1f}x median). "
                                 "Inspect the map or reconstruct shorter segments.")


def suggested_ranges(work, frames, poses, cam):
    """Suggest independent clips at abrupt changes of local landmark depth."""
    obs, points = observations(work / "incremental_sfm/colmap/sparse/0", cam)
    indices = {f["image_index"]: i for i, f in enumerate(frames) if f["keyframe"]}
    cuts = [0]
    keyframes = sorted(indices.values())
    prev = None
    for pose in sorted(poses, key=lambda p: p["image_index"]):
        i = indices[pose["image_index"]]
        ids, _ = obs[frames[i]["path"]]
        if len(ids) < 10:
            continue
        xyz = np.asarray([points[j] for j in ids])
        radius = np.median(np.linalg.norm(xyz - pose["C"], axis=1))
        if prev is not None:
            j, last = prev
            if max(last, radius) > np.sqrt(10) * min(last, radius):
                # Split before any unregistered keyframes in the gap.
                next_frame = keyframes[np.searchsorted(keyframes, j, side="right")]
                cut = (next_frame+j)//2 + 1
                if cut-cuts[-1] >= 2 and len(frames)-cut >= 2:
                    cuts.append(cut)
        prev = i, radius
    return list(zip(cuts, cuts[1:] + [len(frames)])) if len(cuts) > 1 else []


def anchor_intervals(frames, anchors):
    """Limit one-sided tracking to two missed map frames on each side of a gap."""
    keys = [-1, *sorted(anchors), len(frames)]
    for lo, hi in zip(keys, keys[1:]):
        missing = [i for i in range(lo+1, hi) if frames[i]["keyframe"]]
        if len(missing) <= 2:
            yield lo, hi
            continue
        if lo in anchors:
            yield lo, missing[2]
        if hi in anchors:
            # Never process overlapping intervals twice.
            boundary = missing[-3]
            if lo in anchors:
                boundary = max(boundary, missing[2]-1)
            yield boundary, hi


def localize(directory, work, frames, cam, model=None):
    sfm = model or work / "incremental_sfm"
    observations_by_name, points = observations(sfm / "colmap/sparse/0", cam)
    project = json.loads((work / "images_all.json").read_text())["images"]
    poses = json.loads((sfm / "poses.json").read_text())["poses"]
    indices = {f["path"]: i for i, f in enumerate(frames)}
    anchors = {}
    for pose in poses:
        name = project[pose["image_index"]]["path"].replace("\\", "/").split("/")[-1]
        anchors[indices[name]] = pose
    return localize_frames(directory, frames, cam, observations_by_name, points, anchors)


def localize_frames(directory, frames, cam, observations_by_name, points, anchors, readout=None):
    results = [dict(frame=f["frame"], timestamp=f.get("timestamp"), path=f["path"],
                    status="no_anchor", source="none") for f in frames]
    for i, p in anchors.items():
        results[i].update(status="solved", source="sfm", R=p["R"], C=p["C"],
                          image_index=p["image_index"])

    def propagate(start, stop, step):
        ids, xy = observations_by_name[frames[start]["path"]]
        prev = cam.image(directory / frames[start]["path"])
        for k in range(start+step, stop, step):
            cur = cam.image(directory / frames[k]["path"])
            dst, keep = flow(cam, prev, cur, xy)
            xy, ids = dst[keep], ids[keep]
            yield k, (ids, xy)
            prev = cur

    intervals = list(anchor_intervals(frames, anchors))
    weak = {}
    for lo, hi in intervals:
        if hi <= lo+1:
            continue
        both = lo in anchors and hi in anchors
        reverse = dict(propagate(hi, lo, -1)) if both else {}
        tracks = propagate(lo, hi, 1) if lo in anchors else propagate(hi, lo, -1)
        for k, tracked in tracks:
            prior = None
            if both:
                tracked = merge(tracked, reverse.pop(k))
                times = [frames[j].get("timestamp") for j in (lo, k, hi)]
                if None not in times:
                    prior = interpolate(anchors[lo], anchors[hi],
                                        (times[1]-times[0])/(times[2]-times[0]))
            ids, xy = tracked
            xyz = [points[i] for i in ids]
            if readout is not None:
                xy = readout.frame(k, xyz, xy)
            result = solve(cam, xyz, xy, prior)
            results[k].update(result)
            if len(ids) >= 30 and result.get("inliers", 0) < .75*len(ids):
                weak[k] = xyz, xy
    # For isolated failures or low consensus, retry with the shorter time baseline.
    # No interpolated pose is ever emitted directly.
    for k, (xyz, xy) in weak.items():
        if k == 0 or k+1 == len(frames):
            continue
        a, b = results[k-1], results[k+1]
        ts = [frames[j].get("timestamp") for j in (k-1, k, k+1)]
        if None in ts or "R" not in a or "R" not in b:
            continue
        guess = interpolate(a, b, (ts[1]-ts[0])/(ts[2]-ts[0]))
        retry = solve(cam, xyz, xy, guess)
        if retry.get("inliers", 0) > results[k].get("inliers", 0):
            results[k].update(retry, retry=True)
    for lo, hi in intervals:
        for k in range(lo+1, hi):
            if results[k]["status"] == "solved":
                continue
            neighbors = ((cam.image(directory / frames[i]["path"]),
                          observations_by_name[frames[i]["path"]])
                         for i in (lo, hi) if i in anchors)
            rescue = sift_rescue(cam, cam.image(directory / frames[k]["path"]), neighbors, points,
                                 readout, k)
            if rescue:
                results[k].update(rescue)
    return results
