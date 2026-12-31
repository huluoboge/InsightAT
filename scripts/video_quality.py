"""Independent checks for video registration. No ground truth enters these decisions."""
from collections import deque
import math

import numpy as np

from video_sim3 import optimize


def components(count, edges):
    groups = [{i} for i in range(count)]
    for a, b, *_ in edges:
        if groups[a] is not groups[b]:
            merged = groups[a] | groups[b]
            for node in merged:
                groups[node] = merged
    return [sorted(group) for i, group in enumerate(groups) if i == min(group)]


def alternate_paths(count, edges, a, b):
    """Unit-capacity max flow excluding the tested edge, capped at two alternatives."""
    capacity = [{} for _ in range(count)]
    for i, j, *_ in edges:
        if {i, j} != {a, b}:
            capacity[i][j] = capacity[j][i] = 1
    for flow in range(2):
        parent = {a: None}
        queue = deque([a])
        while queue and b not in parent:
            i = queue.popleft()
            for j, remaining in capacity[i].items():
                if remaining and j not in parent:
                    queue.append(j)
                    parent[j] = i
        if b not in parent:
            return flow
        j = b
        while j != a:
            i = parent[j]
            capacity[i][j] -= 1
            capacity[j][i] += 1
            j = i
    return 2


def angle(a, b):
    return math.degrees(math.acos(np.clip((np.trace(a @ b.T)-1)/2, -1., 1.)))


def path_length(track):
    centers = np.array([track[k]["C"] for k in sorted(track)])
    return float(np.linalg.norm(np.diff(centers, axis=0), axis=1).sum())


def audit_loop(tracks, edges, links):
    """Predict the parent poses through temporal edges only, before optimization."""
    if not links[0] or not links[-1]:
        return dict(decision="rollback", reason="missing_endpoint")
    if len(components(len(tracks), edges)) > 1:
        return dict(decision="unverified", reason="no_independent_path")
    maps = optimize(len(tracks), edges)
    origin = maps[0].compose(links[0][0].inverse())
    checks = []
    # Normalize by traveled distance, so a small overlap on a long sequence
    # does not turn ordinary accumulated drift into a hard rejection.
    length = sum(maps[k].scale*path_length(t) for k, t in enumerate(tracks))
    for k, link in enumerate(links):
        if k == 0 or not link:
            continue
        t, center, *_ = link
        candidate = origin.compose(t)
        actual = maps[k]
        checks.append(dict(node=k, log_scale=math.log(candidate.scale/actual.scale),
                           angle_deg=angle(candidate.rotation, actual.rotation),
                           displacement_fraction=float(np.linalg.norm(
                               candidate.apply(center)-actual.apply(center))/max(length, 1.e-15))))
    bad = any(abs(c["log_scale"]) > math.log(2) or c["angle_deg"] > 25 or
              c["displacement_fraction"] > .2 for c in checks)
    return dict(decision="rollback" if bad else "accepted",
                reason="cycle_conflict" if bad else "cycle_consistent", checks=checks)


def side_speed(track, pivot, before):
    ids = sorted(track)
    ids = ([k for k in ids if k <= pivot][-6:] if before else
           [k for k in ids if k >= pivot][:6])
    speeds = []
    for i, j in zip(ids, ids[1:]):
        p, q = track[i], track[j]
        dt = (q["timestamp"]-p["timestamp"] if p.get("timestamp") is not None and
              q.get("timestamp") is not None else j-i)
        if dt > 0:
            speeds.append(np.linalg.norm(np.subtract(q["C"], p["C"]))/dt)
    return float(np.median(speeds)) if speeds else None


def overlap_drift(left, right, ids):
    """Change in relative scale over the overlap, independent of global alignment."""
    if len(ids) < 24:
        return None
    ratios = []
    for chunk in (ids[:len(ids)//2], ids[len(ids)//2:]):
        lengths = []
        for track in (left, right):
            x = np.array([track[k]["C"] for k in chunk])
            lengths.append(np.linalg.norm(np.ptp(x, axis=0)))
        if min(lengths) <= 0:
            return None
        ratios.append(math.log(lengths[0]/lengths[1]))
    return ratios[1]-ratios[0]


def diagnostics(tracks, maps, edges, seams):
    rows = []
    for k, (i, j, t, center, spread, support, rms) in enumerate(edges+seams):
        seam = k >= len(edges)
        a, b = tracks[i], tracks[j]
        shared = sorted(a.keys() & b.keys())
        pred = maps[i].compose(t)
        target = maps[j]
        pivot = shared[len(shared)//2]
        speeds = [side_speed(a, pivot, True), side_speed(b, pivot, False)]
        row = dict(left=i, right=j, kind="seam" if seam else "similarity",
                   shared=len(shared), frame_span=[shared[0], shared[-1]],
                   inliers=None if seam else support,
                   inlier_fraction=None if seam else support/len(shared),
                   alternate_paths=alternate_paths(len(maps), edges, i, j),
                   log_scale=None if seam else math.log(target.scale/pred.scale),
                   rotation_deg=angle(pred.rotation, target.rotation),
                   relative_position=float(np.linalg.norm(target.apply(center)-pred.apply(center))
                                           / (maps[i].scale*spread)),
                   relative_rmse=None if seam else rms,
                   overlap_log_drift=overlap_drift(a, b, shared),
                   side_speeds=[v*maps[node].scale if v is not None else None
                                for node, v in zip((i, j), speeds)])
        flags = []
        if not row["alternate_paths"]:
            flags.append("bridge")
        if not seam:
            if row["inlier_fraction"] < .6:
                flags.append("limited_overlap")
            if abs(row["overlap_log_drift"] or 0) > math.log(1.25):
                flags.append("overlap_drift")
            if abs(row["log_scale"]) > math.log(1.25):
                flags.append("scale_drift")
        if row["rotation_deg"] > 5 or row["relative_position"] > .2:
            flags.append("alignment_residual")
        row["flags"] = flags
        rows.append(row)
    return rows
