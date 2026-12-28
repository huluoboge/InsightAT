#!/usr/bin/env python3
"""Separate fisheye export errors by depth and image bounds."""
from collections import Counter
import numpy as np
from compare import *

def analyze(sparse):
    cams = read_colmap_cameras(sparse / "cameras.bin")
    ids, xyz, errors = evaluate.read_points(sparse / "points3D.bin")
    index = {int(i): j for j, i in enumerate(ids)}
    sums = np.zeros(len(ids)); counts = np.zeros(len(ids))
    stats = Counter()
    data = (sparse / "images.bin").read_bytes()
    n = struct.unpack_from("<Q", data, 0)[0]
    off = 8
    for _ in range(n):
        v = struct.unpack_from("<idddddddi", data, off); off += 64
        off = data.index(b"\0", off) + 1
        count = struct.unpack_from("<Q", data, off)[0]; off += 8
        w, x, y, z = v[1:5]
        R = np.array([
            [1-2*y*y-2*z*z, 2*x*y-2*z*w, 2*x*z+2*y*w],
            [2*x*y+2*z*w, 1-2*x*x-2*z*z, 2*y*z-2*x*w],
            [2*x*z-2*y*w, 2*y*z+2*x*w, 1-2*x*x-2*y*y]])
        t = np.array(v[5:8]); c = cams[v[8]]
        fx, fy, cx, cy = c["params"]
        for j in range(count):
            u, vv, pid = struct.unpack_from("<ddq", data, off); off += 24
            if pid < 0: continue
            k = index[pid]
            X = R @ xyz[k] + t
            stats["observations"] += 1
            if not np.isfinite([u, vv]).all():
                stats["nonfinite_coordinates"] += 1
            elif not (0 <= u < c["width"] and 0 <= vv < c["height"]):
                stats["outside_image"] += 1
            if X[2] <= 1e-12:
                stats["behind_or_on_camera_plane"] += 1
                continue
            e = np.hypot(u-(fx*X[0]/X[2]+cx), vv-(fy*X[1]/X[2]+cy))
            if np.isfinite(e):
                sums[k] += e; counts[k] += 1
    ok = counts > 0
    diff = np.abs(errors[ok] - sums[ok]/counts[ok])
    return dict(stats, max_difference_front_points_px=float(diff.max()) if len(diff) else None,
                points_over_10px=int(np.sum(errors > 10)))

def main():
    out = {"exports": {}, "view_graphs": {}}
    for ds in ["eth3d-office", "euroc-v1-01", "tumvi-room1"]:
        out["exports"][ds] = {}
        for v in ["main", "before", "fixed"]:
            p = F / "standalone" / f"export-{ds}" / v / "colmap/sparse/0"
            if p.exists():
                out["exports"][ds][v] = analyze(p)
    for case in sorted((F / "standalone").iterdir()):
        a = case / "main/tracks.isat_tracks"
        b = case / "fixed/tracks.isat_tracks"
        if a.exists() and b.exists():
            ma, _ = read_idc(a); mb, _ = read_idc(b)
            ga, gb = ma["view_graph_pairs"], mb["view_graph_pairs"]
            fields = Counter()
            extra = set()
            for x, y in zip(ga, gb):
                extra.update(set(y)-set(x))
                for k in x:
                    if x[k] != y.get(k):
                        fields[k] += 1
            out["view_graphs"][case.name] = dict(
                main_pairs=len(ga), fixed_pairs=len(gb),
                differing_shared_fields=dict(fields), additional_fields=sorted(extra))
    save(F / "export-detail.json", out)
    print(json.dumps(out, indent=2))

if __name__ == "__main__":
    import json
    main()
