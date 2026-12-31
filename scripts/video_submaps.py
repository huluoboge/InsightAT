"""Build overlapping local maps and align them using shared calibrated video poses."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from functools import lru_cache
import json
import math
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import time

import cv2
import numpy as np

from video_flow import Camera, flow, timeline
from video_poses import localize, observations, solve, suggested_ranges, validate_map
from video_sfm import save
from video_quality import audit_loop, components, diagnostics
from video_sim3 import Sim3, fit, optimize, rotation_mean


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def windows(size, length, overlap):
    if not 12 <= overlap < length or size < 12:
        raise ValueError("Need at least 12 shared frames and a larger window")
    start = 0
    while True:
        stop = min(size, start+length)
        yield start, stop
        if stop == size:
            break
        start = stop-overlap


def gaps(frames, tracks):
    covered = set().union(*tracks)
    missing = [i for i, f in enumerate(frames) if f["frame"] not in covered]
    if not missing:
        return []
    groups = np.split(missing, np.flatnonzero(np.diff(missing) > 1)+1)
    return [(int(g[0]), int(g[-1])+1) for g in groups]


def jump(frames, track):
    """Return the first frame after an extreme jump between consecutive measurements."""
    steps = []
    for i, (a, b) in enumerate(zip(frames, frames[1:]), 1):
        left, right = track.get(a["frame"]), track.get(b["frame"])
        if left and right:
            dt = 1 if a["timestamp"] is None else b["timestamp"]-a["timestamp"]
            speed = np.linalg.norm(np.subtract(left["C"], right["C"]))/dt
            steps.append((speed, i))
    if len(steps) < 12:
        return None
    peak, index = max(steps)
    if peak > 15*np.median([v for v, _ in steps]):
        return index
    return None


def repair_regions(missing, overlap):
    regions = []
    for a, b in missing:
        if regions and a-regions[-1][1] < overlap:
            regions[-1] = (regions[-1][0], b)
        else:
            regions.append((a, b))
    return regions


def read_track(folder, frames):
    bundle = load(folder / "video/poses.json")
    result = load(folder / "result.json")
    if result["status"] != "completed" or bundle["run_id"] != result["run_id"]:
        raise ValueError(f"Stale localization in {folder}")
    if len(frames) != len(bundle["frames"]):
        raise ValueError(f"Wrong segment size in {folder}")
    track = {}
    for expected, pose in zip(frames, bundle["frames"]):
        if any(expected[k] != pose[k] for k in ("frame", "path", "timestamp")):
            raise ValueError(f"Timeline mismatch in {folder}")
        if pose["status"] == "solved":
            track[pose["frame"]] = pose
    return track


def endpoint_track(parent, frames, camera):
    # Only use terminal sections. A collapsed parent may have keyframes but
    # no video poses, since localization is deliberately blocked in that case.
    poses = load(parent / "incremental_sfm/poses.json")["poses"]
    cuts = suggested_ranges(parent, frames, poses, Camera(camera))
    if (parent / "video/poses.json").exists():
        track = read_track(parent, frames)
    else:
        numbers = {p["image_index"]: p["frame"] for p in frames if p["keyframe"]}
        track = {numbers[p["image_index"]]: p for p in poses}
    if cuts:
        if len(cuts) < 3:
            raise ValueError("Parent depth break prevents reliable loop closure")
        first, last = frames[cuts[0][1]-1]["frame"], frames[cuts[-1][0]]["frame"]
        track = {k: v for k, v in track.items() if k <= first or k >= last}
    return track


class DisconnectedGraph(ValueError):
    def __init__(self, groups, edges):
        super().__init__(f"Disconnected submaps: {groups}")
        self.groups = groups
        self.edges = edges


def graph(tracks, loop, quality=None):
    if quality is None:
        quality = {}
    quality.setdefault("loop", dict(decision="disabled"))
    quality["rejected_pairs"] = []
    edges = []
    for j, right in enumerate(tracks):
        for i in range(j):
            alignment = fit(tracks[i], right)
            if alignment:
                edges.append((i, j, *alignment))
            elif len(tracks[i].keys() & right.keys()) >= 12:
                quality["rejected_pairs"].append([i, j])
    # A previous map may connect the endpoints even when it lost the middle.
    # Use it only to close the graph, never to fill missing frames.
    count = len(tracks)
    if loop and count == 1:
        quality["loop"] = dict(decision="disabled", reason="single_map")
    if loop and count > 1:
        links = [fit(loop, track) for track in tracks]
        quality["loop"] = audit_loop(tracks, edges, links)
        if quality["loop"]["decision"] != "rollback":
            edges.extend((count, i, *link) for i, link in enumerate(links) if link)
            count += 1
    groups = components(count, edges)
    if len(groups) != 1:
        raise DisconnectedGraph(groups, edges)
    seams = []
    for j, right in enumerate(tracks):
        for i, left in enumerate(tracks[:j]):
            common = sorted(left.keys() & right.keys())
            if not 0 < len(common) < 12:
                continue
            x, y = [np.array([t[k]["C"] for k in common]) for t in (left, right)]
            step = np.median(np.linalg.norm(np.diff([p["C"] for p in left.values()],
                                                    axis=0), axis=1))
            if step <= 0:
                continue
            rot = rotation_mean([np.reshape(left[k]["R"], (3, 3)).T @
                                 np.reshape(right[k]["R"], (3, 3)) for k in common])
            t = Sim3(1., rot, x.mean(0)-rot @ y.mean(0))
            seams.append((i, j, t, y.mean(0), 3*step, len(common), .05))
    if quality["loop"]["decision"] == "unverified":
        temporal = [e for e in edges if e[0] != len(tracks)]
        if len(components(len(tracks), temporal+seams)) > 1:
            quality["loop"].update(decision="rollback", reason="no_temporal_contact")
            raise DisconnectedGraph(components(len(tracks), temporal), temporal)
    maps = optimize(count, edges, seams)
    for n, m in maps.items():
        if not (np.isfinite(m.scale) and m.scale > 0 and np.isfinite(m.shift).all()
                and np.isfinite(m.rotation).all()):
            raise ValueError(f"Invalid similarity transform for submap {n}")
    nodes = [*tracks, loop] if count > len(tracks) else tracks
    rows = diagnostics(nodes, maps, edges, seams)
    if len(maps) > len(tracks) and any(
            row["rotation_deg"] > 25 or row["relative_position"] > 1 or
            abs(row["log_scale"] or 0) > math.log(2) for row in rows):
        quality["loop"].update(decision="rollback", reason="post_fit_conflict")
        quality["discarded_constraints"] = rows
        return graph(tracks, None, quality)
    quality["constraints"] = rows
    flags = {flag for row in rows for flag in row["flags"]}
    if quality["loop"]["decision"] in ("rollback", "unverified"):
        flags.add("loop_"+quality["loop"]["decision"])
    if quality["rejected_pairs"]:
        flags.add("rejected_overlap")
    quality["nodes"] = []
    for i, track in enumerate(tracks):
        related = [r for r in rows if i in (r["left"], r["right"])]
        issues = sorted({flag for row in related for flag in row["flags"]})
        quality["nodes"].append(dict(node=i, solved=len(track), flags=issues,
                                     constraints=len(related)))
    quality.update(status="warning" if flags else "supported", flags=sorted(flags))
    return maps, edges, seams


def fuse(frames, tracks, maps):
    candidates = {}
    for n, track in enumerate(tracks):
        transform = maps[n]
        first, last = min(track), max(track)
        for k, p in track.items():
            center = transform.apply(np.asarray(p["C"]))
            rotation = np.reshape(p["R"], (3, 3)) @ transform.rotation.T
            weight = min(1+k-first, 1+last-k, 100)
            candidates.setdefault(k, []).append((weight, n, center, rotation))
    result = []
    for f in frames:
        row = {key: f[key] for key in ("frame", "path", "timestamp")}
        parts = candidates.get(f["frame"], [])
        if not parts:
            row.update(status="no_anchor", source="none")
        else:
            weights, ids, centers, rotations = zip(*parts)
            rot = rotation_mean(np.asarray(rotations)*np.asarray(weights)[:, None, None])
            center = np.average(centers, axis=0, weights=weights)
            row.update(status="solved", source="submap", maps=ids,
                       C=center.tolist(), R=rot.ravel().tolist())
        result.append(row)
    return result


def image_ids(model, names):
    # COLMAP image ids are export-local, not original image indices.
    keep = set()
    with (model / "images.bin").open("rb") as stream:
        count, = struct.unpack("<Q", stream.read(8))
        for _ in range(count):
            image_id, = struct.unpack("<I60x", stream.read(64))
            name = bytearray()
            while True:
                byte = stream.read(1)
                if not byte:
                    raise ValueError("Truncated COLMAP image name")
                if byte == b"\0":
                    break
                name += byte
            if Path(name.decode()).name in names:
                keep.add(image_id)
            size, = struct.unpack("<Q", stream.read(8))
            stream.seek(24*size, 1)
    return keep


def cloud(folder, transform, names=None):
    # COLMAP points3D.bin: id, xyz, rgb, reprojection error, track length, track.
    record = struct.Struct("<Q3d3BdQ")
    model = folder / "incremental_sfm/colmap/sparse/0"
    images = image_ids(model, names) if names is not None else None
    with (model / "points3D.bin").open("rb") as stream:
        count, = struct.unpack("<Q", stream.read(8))
        points = np.empty((count, 3))
        rgb = np.empty((count, 3), np.uint8)
        keep = np.ones(count, bool)
        for i in range(count):
            fields = record.unpack(stream.read(record.size))
            points[i], rgb[i] = fields[1:4], fields[4:7]
            if images is None:
                stream.seek(8*fields[-1], 1)
            else:
                links = struct.iter_unpack("<II", stream.read(8*fields[-1]))
                keep[i] = all(image in images for image, _ in links)
    return transform.apply(points[keep]), rgb[keep]


def export_cloud(work, folders, maps, tracks):
    dtype = np.dtype([("xyz", "<f4", 3), ("rgb", "u1", 3), ("submap", "<u4")])
    blocks = []
    for i, folder in enumerate(folders):
        names = None
        if folders.count(folder) > 1:
            names = {p["path"] for p in tracks[i].values() if p["source"] == "sfm"}
        points, colors = cloud(folder, maps[i], names)
        block = np.empty(len(points), dtype)
        block["xyz"], block["rgb"], block["submap"] = points, colors, i
        blocks.append(block)
    count = sum(map(len, blocks))
    temp = work / "sparse.ply.tmp"
    with temp.open("wb") as stream:
        stream.write(("ply\nformat binary_little_endian 1.0\n"
                      f"element vertex {count}\nproperty float x\nproperty float y\n"
                      "property float z\nproperty uchar red\nproperty uchar green\n"
                      "property uchar blue\nproperty uint submap\nend_header\n").encode())
        for block in blocks:
            block.tofile(stream)
    temp.replace(work / "sparse.ply")
    return count


def needs_retry(result, summary):
    return (result.get("failed_step") == "incremental_sfm" or
            (result["status"] == "completed" and summary.get("status") == "rejected" and
             summary.get("run_id") == result["run_id"]))


def retry_forward(folder, source, frames, camera, merge_only):
    """Retry only the failed incremental stage using precomputed calibrated tracks."""
    root = folder / "forward"
    model = root / "incremental_sfm"
    result = load(folder / "result.json")
    summary = folder / "video/summary.json"
    if not needs_retry(result, load(summary) if summary.exists() else {}):
        raise ValueError(f"Cannot reuse failed preprocessing in {folder}")
    if (model / "poses.json").exists() and not (root / "localized.json").exists():
        if (model / "poses.json").stat().st_mtime_ns < (folder / "result.json").stat().st_mtime_ns:
            raise ValueError(f"Stale forward initialization in {folder}")
    if not (model / "poses.json").exists():
        if merge_only:
            raise ValueError(f"No forward map in {folder}")
        binary = Path(__file__).resolve().parents[1] / "build/isat_incremental_sfm"
        cmd = [binary, "-t", folder / "tracks/tracks.isat_tracks", "-p", folder / "images_all.json",
               "-m", folder / "geo/pairs.json", "-g", folder / "geo", "-o", model,
               "-f", folder / "feat", "--init-min-inliers", "40", "--init-max-forward-motion", "1.0",
               "--init-min-angle-deg", "1.0", "--init-min-median-angle-deg", "4.0",
               "--resection-min-inliers", "15", "--fix-intrinsics", "--calibrated-tracks",
               "--logical-tracks", "--final-reregistration", "on", "--high-precision-refinement", "on"]
        with (folder / "forward.log").open("w") as log:
            subprocess.run(cmd, stdout=log, stderr=log, check=True)
    bundle = load(model / "poses.json")["poses"]
    validate_map(bundle)
    if len(bundle) < .5 * sum(p["keyframe"] for p in frames):
        raise ValueError(f"Insufficient coverage after initialization retry in {folder}")
    path = root / "localized.json"
    if not path.exists():
        if merge_only:
            raise ValueError(f"Missing localized forward map in {folder}")
        start = time.perf_counter()
        poses = localize(source, folder, frames, Camera(camera), model=model)
        save(path, dict(run_id=result["run_id"], frames=poses, elapsed_s=time.perf_counter()-start))
    cached = load(path)
    if cached["run_id"] != result["run_id"] or len(cached["frames"]) != len(frames):
        raise ValueError(f"Stale forward map in {folder}")
    return root, {p["frame"]: p for p in cached["frames"] if p["status"] == "solved"}


def fill_exposure_gaps(source, frames, track, folder, camera, missing):
    """Collect independent landmark ids from nearby anchors after exposure normalization."""
    anchors = [i for i, f in enumerate(frames)
               if track.get(f["frame"], {}).get("source") == "sfm"]
    targets = {i: {} for i, f in enumerate(frames) if f["frame"] in missing
               and any(abs(i-a) <= 25 for a in anchors)}
    if not targets:
        return {}
    cam = Camera(camera)
    obs, xyz = observations(folder / "incremental_sfm/colmap/sparse/0", cam)

    @lru_cache(maxsize=50)
    def normalized(i):
        gray = cam.image(source / frames[i]["path"])
        return cv2.convertScaleAbs(gray, alpha=85/max(1, np.median(gray[::8, ::8])))

    for a in anchors:
        for step in (1, -1):
            end = max(((k-a)*step for k in targets if 0 < (k-a)*step <= 25), default=0)
            if not end:
                continue
            ids, xy = obs[frames[a]["path"]]
            for distance in range(1, end+1):
                k = a+distance*step
                dst, keep = flow(cam, normalized(k-step), normalized(k), xy)
                xy, ids = dst[keep], ids[keep]
                if k in targets:
                    for point, pixel in zip(ids, xy):
                        if point not in targets[k] or distance < targets[k][point][0]:
                            targets[k][point] = distance, pixel
    proposals = {}
    for i, points in targets.items():
        result = solve(cam, [xyz[k] for k in points], [v[1] for v in points.values()],
                       None, min_inliers=20)
        if result["status"] == "solved":
            proposals[i] = result
    accepted = {}
    for i, pose in proposals.items():
        if pose["inliers"] < 30:
            # Reduced-support fixes require temporal consistency on both sides.
            prev = next((k for k in reversed(range(max(0, i-4), i))
                         if proposals.get(k, {}).get("inliers", 0) >= 30), None)
            after = next((k for k in range(i+1, min(len(frames), i+5))
                          if proposals.get(k, {}).get("inliers", 0) >= 30), None)
            if prev is None or after is None:
                continue
            a, b = [np.asarray(proposals[k]["C"]) for k in (prev, after)]
            if (np.linalg.norm(pose["C"]-a)+np.linalg.norm(pose["C"]-b) >
                    1.5*np.linalg.norm(a-b)):
                continue
        key = frames[i]["frame"]
        pose["timestamp"] = frames[i]["timestamp"]
        track[key] = pose
        accepted[key] = dict(inliers=pose["inliers"], rmse_px=pose["rmse_px"])
    return accepted


def window_record(folder):
    root = folder.parent if folder.name == "forward" else folder
    result = load(root / "result.json")
    timing = root / "sfm_timing.json"
    steps = load(timing)["steps"] if timing.exists() else []
    return dict(window=root.name, run_id=result["run_id"],
                initialization="forward_retry" if folder.name == "forward" else "standard",
                seed_eval_s=next((x["elapsed_s"] for x in steps if x["step"] == "seed-eval"), None))


def checked_merge(video, frames, tracks, loop, quality):
    graph_start = time.perf_counter()
    while True:
        try:
            maps, edges, seams = graph(tracks, loop, quality)
        except DisconnectedGraph as error:
            quality.pop("constraints", None)
            groups = []
            for group in error.groups:
                ids = [i for i in group if i < len(tracks)]
                if not ids:
                    continue
                local_edges = [(group.index(i), group.index(j), *rest)
                               for i, j, *rest in error.edges if i in group and j in group]
                local = optimize(len(group), local_edges)
                subset = [tracks[i] for i in ids]
                local_frames = [f for f in frames if any(f["frame"] in t for t in subset)]
                groups.append(dict(nodes=ids, gauge=ids[0],
                                   frames=fuse(local_frames, subset, local)))
            save(video / "components.json", dict(schema_version=1, components=groups))
            quality.update(status="disconnected", components=[g["nodes"] for g in groups])
            save(video / "quality.json", quality)
            raise
        poses = fuse(frames, tracks, maps)
        discontinuity = jump(frames, {p["frame"]: p for p in poses if "C" in p})
        if discontinuity is None:
            break
        if loop and len(maps) > len(tracks):
            quality["loop"] = dict(decision="rollback", reason="post_merge_jump",
                                   frame=discontinuity)
            loop = None
            continue
        quality.update(status="rejected", discontinuity=discontinuity)
        save(video / "quality.json", quality)
        raise ValueError(f"Unresolved global discontinuity at {discontinuity}")
    quality["graph_s"] = time.perf_counter()-graph_start
    return maps, edges, seams, poses


def preserve_previous(work, quality, previous_quality):
    """Keep the last published solution when replacing it with an open-chain fallback."""
    if quality["loop"]["decision"] != "rollback":
        return
    quality["status"] = "low_confidence"
    video = work / "video"
    if not (video / "poses.json").exists() or not (video / "summary.json").exists():
        return
    backup = work / "previous" / str(time.time_ns())
    backup.mkdir(parents=True)
    for path in (video / "poses.json", video / "summary.json", work / "sparse.ply"):
        if path.exists():
            shutil.copy2(path, backup / path.name)
    if previous_quality:
        save(backup / "quality.json", previous_quality)
    quality["previous"] = str(backup.relative_to(work))


def run(args):
    start = time.perf_counter()
    cv2.setRNGSeed(42)
    cv2.setNumThreads(4)
    parent, work = args.parent.resolve(), args.work.resolve()
    config = load(parent / "pipeline_config.json")
    frames = load(parent / "video/frames.json")["frames"]
    source = Path(config["input"])
    expected = timeline(source, args.time_unit)
    if len(expected) != len(frames) or any(
            e["path"] != f["path"] or e["frame"] != f["frame"] or
            e.get("timestamp") != f["timestamp"] for e, f in zip(expected, frames)):
        raise ValueError("Parent must cover the same full input timeline")
    if (work == parent or work == source or source in work.parents or
            (work / "pipeline_config.json").exists()):
        raise ValueError("Use a separate work directory outside the input")
    work.mkdir(parents=True, exist_ok=True)
    camera = work / "camera.json"
    if camera.exists() and load(camera) != config["camera_document"]:
        raise ValueError("Work directory already contains a different calibration")
    if not camera.exists():
        save(camera, config["camera_document"])
    ranges = list(windows(len(frames), args.length, args.overlap))
    video = work / "video"
    video.mkdir(exist_ok=True)
    prior = video / "quality.json"
    previous_quality = load(prior) if prior.exists() else None
    save(prior, dict(status="pending", ranges=ranges))

    def build(bounds, parallax=args.parallax):
        a, b = bounds
        folder = work / f"{a}-{b}"
        if not folder.exists() and not args.merge_only:
            cmd = [sys.executable, str(Path(__file__).with_name("video_sfm.py")), str(source),
                   "--camera", str(camera), "--time-unit", args.time_unit,
                   "--geometry-backend", args.geometry_backend, "--pairing", "retrieval",
                   "--parallax", str(parallax), "--frame-range", str(a), str(b),
                   "-w", str(folder)]
            with folder.with_suffix(".log").open("w") as log:
                completed = subprocess.run(cmd, stdout=log, stderr=log)
                if completed.returncode and not (folder / "result.json").exists():
                    completed.check_returncode()
        settings = load(folder / "pipeline_config.json")
        selection = load(folder / "video/selection.json")
        if (settings["input"] != str(source) or
                settings["effective_camera_document"] != config["effective_camera_document"] or
                selection["threshold_deg"] != parallax or selection["offset"] != a):
            raise ValueError(f"Incompatible cached map {folder}")
        manifest = load(folder / "video/frames.json")["frames"]
        if len(manifest) != b-a or any(
                any(p[k] != f[k] for k in ("frame", "path", "timestamp"))
                for p, f in zip(manifest, frames[a:b])):
            raise ValueError(f"Cached segment timeline mismatch in {folder}")
        result = load(folder / "result.json")
        summary = folder / "video/summary.json"
        if needs_retry(result, load(summary) if summary.exists() else {}):
            if not args.repair:
                raise ValueError(f"Failed or rejected map in {folder}. Try --repair")
            folder, track = retry_forward(folder, source, manifest, camera, args.merge_only)
        else:
            track = read_track(folder, frames[a:b])
        if not track:
            raise ValueError(f"No registered poses in {folder}")
        if args.repair:
            cuts = suggested_ranges(folder, manifest,
                                    load(folder / "incremental_sfm/poses.json")["poses"],
                                    Camera(camera))
            if cuts:
                if parallax == args.parallax:
                    raise ValueError(f"Internal depth break in {folder}. Use shorter windows.")
                track = {}
        return folder, track

    with ThreadPoolExecutor(args.jobs) as pool:
        folders, tracks = zip(*pool.map(build, ranges))
    folders, tracks = list(folders), list(tracks)
    replacements = []
    for i, (a, b) in enumerate(list(ranges)):
        cut = jump(frames[a:b], tracks[i])
        if cut is None:
            continue
        if not args.repair:
            raise ValueError(f"Trajectory discontinuity at {a+cut}. Try --repair")
        split = a+cut
        key = frames[split]["frame"]
        left = {k: p for k, p in tracks[i].items() if k < key}
        right = {k: p for k, p in tracks[i].items() if k >= key}
        # Re-observe the other side independently from each half's landmarks.
        for part, interval in [(left, frames[split:min(b, split+20)]),
                               (right, frames[max(a, split-20):split])]:
            fill_exposure_gaps(source, frames[a:b], part, folders[i], camera,
                               {f["frame"] for f in interval})
        bridge = fit(left, right)
        if not bridge or jump(frames[a:b], left) or jump(frames[a:b], right):
            raise ValueError(f"Unresolved local discontinuity at {split}")
        replacements.append(dict(original=[a, b], cut=split, inliers=bridge[3]))
        ranges[i], tracks[i] = (a, split), left
        ranges.append((split, b))
        folders.append(folders[i])
        tracks.append(right)
    repairs, recovered = [], {}
    if args.repair:
        missing = {p["frame"] for p in frames} - set().union(*tracks)
        for folder, track, (a, b) in zip(folders, tracks, ranges):
            if not missing:
                break
            found = fill_exposure_gaps(source, frames[a:b], track, folder, camera, missing)
            recovered.update(found)
            missing.difference_update(found)
        for left, right in repair_regions(gaps(frames, tracks), args.overlap):
            # First try to span the gap. A break in matching can make this
            # window register on only one side, so also try the missing side.
            for bounds in [(max(0, left-args.overlap), min(len(frames), right+args.overlap)),
                           (max(0, left-1), min(len(frames), left-1+args.length)),
                           (max(0, right+1-args.length), min(len(frames), right+1))]:
                if bounds in ranges or bounds[1]-bounds[0] < 12:
                    continue
                before = set().union(*tracks)
                folder, track = build(bounds, args.parallax*.5)
                repairs.append(bounds)
                if track.keys()-before and any(fit(t, track) for t in tracks):
                    folders.append(folder)
                    tracks.append(track)
                    ranges.append(bounds)
                if not gaps(frames[left:right], tracks):
                    break
    ordered = sorted(zip(ranges, folders, tracks))
    ranges, folders, tracks = zip(*ordered)
    quality = dict(ranges=ranges, windows=[window_record(folder) for folder in folders],
                   source=dict(parent=parent.name, run_id=load(parent / "result.json")["run_id"],
                               parent_poses=(parent / "video/poses.json").exists(),
                               close_loop=args.close_loop))
    loop = None
    if args.close_loop:
        try:
            loop = endpoint_track(parent, frames, camera)
        except ValueError as error:
            quality["loop"] = dict(decision="rollback", reason=str(error))
        if not loop:
            quality.setdefault("loop", dict(decision="rollback", reason="empty_parent"))
    maps, edges, seams, poses = checked_merge(video, frames, tracks, loop, quality)
    if replacements or recovered or repairs or any(f.name == "forward" for f in folders):
        quality["status"] = "warning"
        quality["flags"].append("recovery_used")
    preserve_previous(work, quality, previous_quality)
    points = export_cloud(work, folders, maps, tracks)
    solved = sum(p["status"] == "solved" for p in poses)
    summary = dict(status="complete" if solved == len(frames) else "partial",
                   input_frames=len(frames), solved=solved, points=points,
                   ranges=ranges, repairs=repairs, gaps=gaps(frames, tracks),
                   parent_loop=len(maps) > len(tracks), geometry_status=quality["status"],
                   replacements=replacements, exposure_recovery=recovered,
                   forward=[i for i, f in enumerate(folders) if f.name == "forward"],
                   seams=[[i, j, n] for i, j, _, _, _, n, _ in seams],
                   transforms=[dict(scale=m.scale, rotation=m.rotation.tolist(),
                                    shift=m.shift.tolist()) for _, m in sorted(maps.items())],
                   edges=[dict(left=i, right=j, inliers=n, relative_rmse=err)
                          for i, j, _, _, _, n, err in edges],
                   elapsed_s=time.perf_counter()-start)
    save(video / "poses.json", dict(schema_version=1, frames=poses))
    save(video / "summary.json", summary)
    save(video / "quality.json", quality)
    print(json.dumps({k: v for k, v in summary.items() if k not in ("transforms", "edges")}))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("parent", type=Path)
    parser.add_argument("-w", "--work", type=Path, required=True)
    parser.add_argument("--length", type=int, default=480)
    parser.add_argument("--overlap", type=int, default=160)
    parser.add_argument("--parallax", type=float, default=1.25)
    parser.add_argument("--jobs", type=int, default=1)
    parser.add_argument("--time-unit", choices=["s", "ns", "manifest"], default="manifest")
    parser.add_argument("--geometry-backend", choices=["auto", "cpu", "bearing-cuda"], default="auto")
    parser.add_argument("--close-loop", action="store_true")
    parser.add_argument("--repair", action="store_true")
    parser.add_argument("--merge-only", action="store_true")
    try:
        run(parser.parse_args())
    except (KeyError, ValueError, OSError, subprocess.CalledProcessError, cv2.error) as error:
        parser.error(str(error))
