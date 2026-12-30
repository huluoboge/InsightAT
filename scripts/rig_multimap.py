"""Unordered metric capture graph for independently moving calibrated rigs."""
import heapq
import json
import tempfile
import time
from collections import defaultdict
from dataclasses import dataclass
from itertools import combinations, count
from pathlib import Path

import cv2
import numpy as np

from rig_stereo import refine, rotation
from video_flow import Camera


@dataclass
class View:
    group: int
    slot: int
    image: int
    camera: Camera
    mount: np.ndarray
    pixels: np.ndarray
    descriptors: np.ndarray
    rays: np.ndarray
    xyz: np.ndarray


def transform(r, t):
    matrix = np.eye(4)
    matrix[:3, :3], matrix[:3, 3] = r, t
    return matrix


def features(camera, path):
    image = camera.image(path)
    try:
        sift = cv2.SIFT_create(nfeatures=1000, contrastThreshold=.015, enable_precise_upscale=True)
    except (TypeError, cv2.error):
        sift = cv2.SIFT_create(nfeatures=1000, contrastThreshold=.015)
    keys, descriptors = sift.detectAndCompute(image, camera.mask)
    if not keys:
        return np.empty((0, 2)), np.empty((0, 128), np.float32), np.empty((0, 3))
    pixels = np.array([p.pt for p in keys])
    rays = camera.rays(pixels)
    keep = camera.valid(pixels) & (rays[:, 2] > .15)
    descriptors = np.sqrt(descriptors / np.maximum(descriptors.sum(1, keepdims=True), 1))
    return pixels[keep], descriptors[keep], rays[keep]


def match(a, b):
    if min(len(a.pixels), len(b.pixels)) < 2:
        return np.empty((0, 2), int)
    matcher = cv2.BFMatcher()
    reverse = matcher.match(b.descriptors, a.descriptors)
    pairs = [(m.queryIdx, m.trainIdx) for m, n in matcher.knnMatch(a.descriptors, b.descriptors, k=2)
             if m.distance < .78*n.distance and reverse[m.trainIdx].trainIdx == m.queryIdx]
    return np.asarray(pairs, int).reshape(-1, 2)


def triangulate(a, b):
    centers = [-v.mount[:3, :3].T @ v.mount[:3, 3] for v in (a, b)]
    if np.linalg.norm(centers[0]-centers[1]) < 1e-8:
        return np.empty((0, 2), int)
    pairs = match(a, b)
    if not len(pairs):
        return pairs
    rays = [v.rays[ids] for v, ids in zip((a, b), pairs.T)]
    xyz = cv2.triangulatePoints(a.mount[:3], b.mount[:3],
                                *((r[:, :2]/r[:, 2:]).T for r in rays))
    valid = np.abs(xyz[3]) > 1e-9
    points = (xyz[:3]/np.where(valid, xyz[3], 1)).T
    directions = [r @ view.mount[:3, :3] for r, view in zip(rays, (a, b))]
    valid &= np.linalg.norm(np.cross(*directions), axis=1) > .008
    for view, ids in zip((a, b), pairs.T):
        local = points @ view.mount[:3, :3].T + view.mount[:3, 3]
        projection = view.camera.project_local(local)[0]
        valid &= (local[:, 2] > .05) & (np.linalg.norm(projection-view.pixels[ids], axis=1) < 1.5)
    for view, ids in zip((a, b), pairs.T):
        view.xyz[ids[valid]] = points[valid]
    return pairs[valid]


def pnp(source, target, pairs):
    obj = source.xyz[pairs[:, 0]]
    usable = np.isfinite(obj).all(1)
    if usable.sum() < 12:
        return None
    rays = target.rays[pairs[usable, 1]]
    ok, angle, shift, inliers = cv2.solvePnPRansac(
        obj[usable], rays[:, :2]/rays[:, 2:], np.eye(3), None, iterationsCount=160,
        reprojectionError=3/target.camera.k[0, 0], flags=cv2.SOLVEPNP_EPNP)
    if not ok or len(inliers) < 10:
        return None
    matrix = transform(cv2.Rodrigues(angle)[0], shift.ravel())
    return np.linalg.inv(target.mount) @ matrix


def verified(a, b, pairs, relative):
    """Project source body points through the target mount."""
    xyz = a.xyz[pairs[:, 0]]
    matrix = b.mount @ relative
    local = xyz @ matrix[:3, :3].T + matrix[:3, 3]
    good = np.flatnonzero(local[:, 2] > .05)
    ok = np.zeros(len(pairs), bool)
    if len(good):
        error = b.camera.project_local(local[good])[0] - b.pixels[pairs[good, 1]]
        ok[good] = np.linalg.norm(error, axis=1) < 2.5
    return ok


def connect(a, b):
    pairs = match(a, b)
    if len(pairs) < 15:
        return None
    forward = pnp(a, b, pairs)
    backward = pnp(b, a, pairs[:, ::-1])
    if forward is None and backward is None:
        return None
    relative = forward if forward is not None else np.linalg.inv(backward)
    left = verified(a, b, pairs, relative)
    right = verified(b, a, pairs[:, ::-1], np.linalg.inv(relative))
    if forward is not None and backward is not None:
        if np.linalg.norm((forward @ backward)[:3, :3]-np.eye(3)) > .12:
            return None
        if min(left.sum(), right.sum()) < 10:
            return None
        both = np.isfinite(a.xyz[pairs[:, 0], 0]) & np.isfinite(b.xyz[pairs[:, 1], 0])
        if both.sum() >= 12 and (left & right).sum() < max(8, .4*both.sum()):
            return None
    keep = left | right
    if keep.sum() < 12:
        return None
    for view, ids in zip((a, b), pairs[keep].T):
        extent = np.ptp(view.pixels[ids], axis=0)
        if np.any(extent < .12*np.array(view.camera.size[::-1])):
            return None
    return relative, pairs[keep]


def vocabulary(views):
    # A small shared visual vocabulary bounds the number of descriptor comparisons.
    active = [i for i, v in enumerate(views) if len(v.pixels) >= 12]
    if len(active) < 2:
        return [], []
    sample = np.vstack([views[i].descriptors[:40] for i in active])
    cv2.setRNGSeed(42)
    _, _, centers = cv2.kmeans(sample[::max(1, len(sample)//12000)], min(96, len(sample)//2),
                                None, (cv2.TERM_CRITERIA_COUNT, 8, 0.), 1, cv2.KMEANS_PP_CENTERS)
    hist = []
    for i in active:
        words = cv2.BFMatcher().match(views[i].descriptors, centers)
        hist.append(np.bincount([m.trainIdx for m in words], minlength=len(centers)))
    hist = np.sqrt(hist)
    hist /= np.linalg.norm(hist, axis=1, keepdims=True)
    return active, hist


def candidates(views, keys, active, hist, labels=None):
    pairs = set()
    for i, scores in zip(active, hist):
        source = keys[views[i].group][:2]
        quotas = [6, 6] if labels is None else [4, 0]
        for k in np.argsort(-(hist @ scores)):
            j = active[k]
            if views[j].group == views[i].group:
                continue
            external = int(source != keys[views[j].group][:2])
            if labels is not None and labels[views[i].group] == labels[views[j].group]:
                continue
            if quotas[external]:
                pairs.add(tuple(sorted((i, j))))
                quotas[external] -= 1
            if not any(quotas):
                break
    return sorted(pairs)


class Tracks:
    def __init__(self):
        self.parent = {}
        self.members = {}

    def root(self, feature):
        if feature not in self.parent:
            self.parent[feature] = feature
            self.members[feature] = {feature[0]: feature[1]}
        while self.parent[feature] != feature:
            self.parent[feature] = self.parent[self.parent[feature]]
            feature = self.parent[feature]
        return feature

    def join(self, i, j, pairs):
        for u, v in pairs:
            a, b = self.root((i, u)), self.root((j, v))
            if a == b or self.members[a].keys() & self.members[b].keys():
                continue
            if len(self.members[a]) < len(self.members[b]):
                a, b = b, a
            self.parent[b] = a
            self.members[a].update(self.members.pop(b))


def components(views, edges):
    # Maximum support spanning forest. A transform maps body i to body j.
    graphs = defaultdict(list)
    for weight, i, j, relative, _ in edges:
        a, b = views[i].group, views[j].group
        graphs[a].append((weight, b, relative))
        graphs[b].append((weight, a, np.linalg.inv(relative)))
    remaining = set(graphs)
    while remaining:
        root = min(remaining)
        poses = {root: np.eye(4)}
        remaining.remove(root)
        pending = []
        serial = count()

        def expand(node):
            for weight, child, relative in graphs[node]:
                if child in remaining:
                    heapq.heappush(pending, (-weight, next(serial), child, relative @ poses[node]))

        expand(root)
        while pending:
            _, _, child, pose = heapq.heappop(pending)
            if child in remaining:
                poses[child] = pose
                remaining.remove(child)
                expand(child)
        yield poses


def validate_support(obs, mounts, size):
    """Outlier rejection must not disconnect the gauge or remove metric support."""
    graph = defaultdict(set)
    shared = defaultdict(int)
    anchor, cameras = {}, {}
    stereo = set()
    centers = [-r.T @ t for r, t in mounts]
    for frame, slot, point in obs[:, :3].astype(int):
        first = anchor.setdefault(point, frame)
        camera = cameras.setdefault((frame, point), slot)
        if camera != slot and np.linalg.norm(centers[camera]-centers[slot]) > 1e-8:
            stereo.add(point)
        if first != frame and camera == slot:
            # One vote per landmark and capture, irrespective of slot count.
            pair = (min(first, frame), max(first, frame))
            shared[pair] += 1
            if shared[pair] == 6:
                graph[first].add(frame)
                graph[frame].add(first)
    reached, pending = set(), [0]
    while pending:
        node = pending.pop()
        if node not in reached:
            reached.add(node)
            pending.extend(graph[node] - reached)
    if len(reached) != size or len(stereo) < 6:
        raise ValueError("lost metric or inter-group support after bundle adjustment")


def optimize(binary, views, poses, tracks, cameras, mounts):
    indices = {key: i for i, key in enumerate(poses)}
    points, observations = [], []
    for track in tracks.members.values():
        if len({views[i].group for i in track}) < 2:
            continue
        samples = []
        for i, feature in track.items():
            v = views[i]
            if v.group in poses and np.isfinite(v.xyz[feature]).all():
                pose = poses[v.group]
                samples.append(pose[:3, :3].T @ (v.xyz[feature]-pose[:3, 3]))
        if not samples:
            continue
        point = np.median(samples, axis=0)
        rows = []
        for i, feature in track.items():
            v = views[i]
            if v.group not in poses:
                continue
            matrix = v.mount @ poses[v.group]
            if matrix[2, :3] @ point + matrix[2, 3] > .01:
                rows.append((indices[v.group], v.slot, len(points), *v.pixels[feature]))
        if len({row[0] for row in rows}) >= 2:
            observations.extend(rows)
            points.append(point)
    initial = np.array([np.r_[cv2.Rodrigues(t[:3, :3])[0].ravel(), t[:3, 3]]
                        for t in poses.values()])
    if len(points) < 12:
        raise ValueError("insufficient shared landmarks")
    poses_ba, xyz, obs = refine(binary, cameras, mounts, initial, np.array(points),
                                np.array(observations), multiview=True)
    # A robust loss limits outlier leverage but leaves mismatches in the exported tracks.
    keep = np.zeros(len(obs), bool)
    for v in views:
        if v.group not in indices:
            continue
        frame = indices[v.group]
        rows = np.flatnonzero((obs[:, 0] == frame) & (obs[:, 1] == v.slot))
        if not len(rows):
            continue
        pose = poses_ba[frame]
        matrix = v.mount @ transform(cv2.Rodrigues(pose[:3])[0], pose[3:])
        local = xyz[obs[rows, 2].astype(int)] @ matrix[:3, :3].T + matrix[:3, 3]
        error = np.linalg.norm(v.camera.project_local(local)[0] - obs[rows, 3:], axis=1)
        keep[rows] = (local[:, 2] > .01) & (error < 2.5)
    if not keep.all():
        poses_ba, xyz, obs = refine(binary, cameras, mounts, poses_ba, xyz, obs[keep],
                                    multiview=True)
    validate_support(obs, mounts, len(poses))
    return poses_ba, xyz, obs


def identity(key):
    return dict(zip(("session_id", "rig_id", "group_id"), key))


def pose_record(matrix):
    r = matrix[:3, :3]
    return dict(R=r.ravel().tolist(), C=(-r.T @ matrix[:3, 3]).tolist())


def reconstruct(work, binary, doc, table, records):
    start = time.monotonic()
    cameras, mounts, names = [], [], []
    for rig in doc["rigs"]:
        for slot in rig["slots"]:
            name = (rig["id"], slot["id"])
            if any(slot.get(k, 0) for k in ("offset_ms", "readout_ms")):
                raise ValueError("unordered rig geometry requires synchronous global shutter slots")
            names.append(name)
            cameras.append(Camera(dict(cameras=[table[name]])))
            r = rotation(slot["q_body_to_sensor_xyzw"])
            mounts.append((r, -r @ slot["center_in_body_m"]))

    groups = defaultdict(list)
    for row in records:
        groups[row["session_id"], row["rig_id"], row["group_id"]].append(row)
    keys = sorted(groups)
    views, tracks = [], Tracks()
    for g, key in enumerate(keys):
        rows = [row for row in groups[key] if row["status"] == "imported"]
        if len({row["timestamp_ns"] for row in rows}) > 1:
            raise ValueError(f"asynchronous capture group {key}")
        first = len(views)
        for row in sorted(rows, key=lambda x: x["slot_id"]):
            slot = names.index((key[1], row["slot_id"]))
            pixels, descriptors, rays = features(cameras[slot], row["path"])
            views.append(View(g, slot, int(row["image_index"]), cameras[slot],
                              transform(*mounts[slot]), pixels, descriptors, rays,
                              np.full_like(rays, np.nan)))
        for i, j in combinations(range(first, len(views)), 2):
            tracks.join(i, j, triangulate(views[i], views[j]))

    edges = []
    tested = set()

    def search(pairs_to_test):
        for i, j in pairs_to_test:
            if (i, j) in tested:
                continue
            tested.add((i, j))
            link = connect(views[i], views[j])
            if link is None:
                continue
            relative, pairs = link
            if keys[views[i].group][:2] != keys[views[j].group][:2] and len(pairs) < 25:
                continue
            edges.append((len(pairs), i, j, relative, pairs))

    active, hist = vocabulary(views)
    search(candidates(views, keys, active, hist))
    # Local neighbors can exhaust the retrieval budget on each side of a gap.
    # Search across fragments within a session without relaxing PnP thresholds.
    labels = list(range(len(keys)))
    for poses in components(views, edges):
        root = min(poses)
        for group in poses:
            labels[group] = root
    sessions = defaultdict(set)
    for v in views:
        sessions[keys[v.group][:2]].add(labels[v.group])
    first_pass = len(edges)
    if any(len(parts) > 1 for parts in sessions.values()):
        search(candidates(views, keys, active, hist, labels))
    for _, i, j, _, pairs in sorted(edges, key=lambda e: -e[0]):
        tracks.join(i, j, pairs)

    folder = work / "rig"
    solved, maps, rejected = set(), [], []
    with tempfile.TemporaryDirectory(dir=folder) as tmp:
        stage = Path(tmp)
        for poses in components(views, edges):
            try:
                initial, points, obs = optimize(binary, views, poses, tracks, cameras, mounts)
            except ValueError as error:
                rejected.append(dict(groups=[identity(keys[g]) for g in poses], reason=str(error)))
                continue
            bodies, images = [], []
            for group, pose in zip(poses, initial):
                poses[group] = transform(cv2.Rodrigues(pose[:3])[0], pose[3:])
                bodies.append(dict(**identity(keys[group]), **pose_record(poses[group])))
            for v in views:
                if v.group in poses:
                    images.append(dict(image_index=v.image, **pose_record(v.mount @ poses[v.group])))
            summary = dict(scale_status="metric", groups=len(bodies), images=len(images),
                           points=len(points), observations=len(obs))
            path = stage / str(len(maps))
            path.mkdir()
            (path / "body_poses.json").write_text(json.dumps(dict(scale_status="metric", summary=summary, poses=bodies)))
            (path / "camera_poses.json").write_text(json.dumps(dict(poses=images)))
            np.savez(path / "model.npz", xyz=points, observations=obs,
                     keys=np.array([keys[g] for g in poses]), slots=np.array(names))
            solved.update(poses)
            maps.append(dict(path=f"rig/maps/{path.name}", **summary))
        if not maps:
            raise ValueError(f"no verified metric maps, rejected components {rejected}")
        report = dict(groups=len(keys), solved=len(solved), maps=maps, rejected=rejected,
                      recovery_edges=len(edges)-first_pass,
                      unresolved=[identity(k) for g, k in enumerate(keys) if g not in solved],
                      total_s=time.monotonic()-start)
        result = json.loads((work / "result.json").read_text())
        result["artifacts"]["rig_components"] = "rig/components.json"
        result["rig"] = report
        (stage / "components.json").write_text(json.dumps(report, indent=2))
        (stage / "result.json").write_text(json.dumps(result, indent=2))
        for item in maps:
            target = work / item["path"]
            target.mkdir(parents=True, exist_ok=True)
            for file in (stage / target.name).iterdir():
                file.replace(target / file.name)
        (stage / "components.json").replace(folder / "components.json")
        (stage / "result.json").replace(work / "result.json")
    print("ISAT_EVENT " + json.dumps(dict(type="rig.sfm", ok=True, data=report)))
