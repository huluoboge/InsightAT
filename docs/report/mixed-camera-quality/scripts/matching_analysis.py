#!/usr/bin/env python3
"""Independent descriptor matching and field-of-view analysis."""
from collections import Counter, defaultdict
import cv2
import numpy as np
from analyze import *


def inverse_pinhole(uv, c):
    return ev.unproject(uv, c)[0]


def central(w, i, pin):
    uv = w.feature(i)['keypoints'][:, :2].astype(float)
    if w.kind[i] == 'P':
        return np.ones(len(uv), bool)
    b, valid = ev.unproject(uv, w.cams[i])
    valid &= b[:, 2] > 0
    p = project(b, pin)
    return valid & (p[:, 0] >= 0) & (p[:, 0] <= pin['width'] - 1) & \
        (p[:, 1] >= 0) & (p[:, 1] <= pin['height'] - 1)


def main():
    cv2.setNumThreads(4)
    cams = load(P / 'data/tumvi-mixed/cameras.json')['cameras']
    pin = internal(cams[1])
    gt = pose_arrays(GT)
    out = {}
    bf = cv2.BFMatcher(cv2.NORM_L2)
    for name in ['fisheye', 'pinhole', 'mixed', 'mixed-swapped']:
        w = Work(E / 'runs' / name / 'work')
        matches, geo = w.matches(), w.geometry()
        lookup = {}
        for (i, j), m in matches.items():
            lookup[tuple(sorted((i, j)))] = ((i, j), m)
        masks = {i: central(w, i, pin) for i in w.names}
        stats = defaultdict(Counter)
        rows = []
        for i in sorted(w.names):
            for j in sorted(w.names):
                if i >= j:
                    continue
                k = w.pair_kind(i, j)
                fi, fj = w.feature(i), w.feature(j)
                di = fi['descriptors'].astype(np.float32)
                dj = fj['descriptors'].astype(np.float32)
                knn = bf.knnMatch(di, dj, k=2)
                pairs = [(a.queryIdx, a.trainIdx) for a, b in knn if a.distance < .8 * b.distance]
                idx = np.asarray(pairs, int).reshape(-1, 2)
                Em = essential(gt[w.names[i]], gt[w.names[j]])
                def good(a, b, pairs):
                    if len(pairs) == 0:
                        return np.zeros(0, bool)
                    uv1 = w.feature(a)['keypoints'][pairs[:, 0], :2].astype(float)
                    uv2 = w.feature(b)['keypoints'][pairs[:, 1], :2].astype(float)
                    return sampson(Em if a == i else Em.T, uv1, uv2, w.cams[a], w.cams[b]) <= 4
                bg = good(i, j, idx)
                native = np.zeros((0, 2), int)
                native_in = np.zeros(0, bool)
                if (i, j) in lookup:
                    (a, b), m = lookup[(i, j)]
                    native = m['indices'].astype(int)
                    if a != i:
                        native = native[:, ::-1]
                    native_in = np.asarray(geo.get((a, b), {}).get('E_inliers',
                                           np.zeros(len(native))), bool)
                ng = good(i, j, native)
                s = stats[k]
                s['pairs'] += 1
                s['native_matches'] += len(native)
                s['native_inliers'] += int(native_in.sum())
                s['native_gt4'] += int(ng.sum())
                s['brute_matches'] += len(idx)
                s['brute_gt4'] += int(bg.sum())
                s['brute_pairs_ge16'] += int(len(idx) >= 16)
                s['brute_gt4_when_native_missing'] += int(bg.sum()) if (i, j) not in lookup else 0
                if name == 'fisheye':
                    cc = masks[i][native[:, 0]] & masks[j][native[:, 1]]
                    s['native_inliers_both_central'] += int(np.sum(native_in & cc))
                    s['native_inliers_one_or_more_peripheral'] += int(np.sum(native_in & ~cc))
                rows.append(dict(time_i=w.time[i], time_j=w.time[j], kind=k,
                                 native=len(native), native_inliers=int(native_in.sum()),
                                 brute=len(idx), brute_gt4=int(bg.sum())))
        features = []
        for i in sorted(w.names, key=lambda x: w.time[x]):
            kp = w.feature(i)['keypoints']
            b, valid = ev.unproject(kp[:, :2], w.cams[i])
            theta = np.degrees(np.arccos(np.clip(b[:, 2], -1, 1)))
            features.append(dict(time=w.time[i], kind=w.kind[i], features=len(kp),
                                 central=int(masks[i].sum()), invalid=int(np.sum(~valid)),
                                 over_90=int(np.sum(theta > 90)),
                                 median_scale=float(np.median(kp[:, 2]))))
        out[name] = dict(kinds={k: dict(v) for k, v in stats.items()}, features=features, pairs=rows)
        print(name, out[name]['kinds'], flush=True)

    # Field of view and solid angle of the two cameras.
    fish = internal(cams[0])
    fov = {}
    for label, c in [('fisheye', fish), ('pinhole', pin)]:
        yy, xx = np.mgrid[0:c['height']:4, 0:c['width']:4]
        uv = np.stack([xx.ravel(), yy.ravel()], 1).astype(float)
        b, valid = ev.unproject(uv, c)
        th = np.degrees(np.arccos(np.clip(b[:, 2], -1, 1)))
        edges = np.array([[0, c['cy']], [c['width'] - 1, c['cy']],
                          [c['cx'], 0], [c['cx'], c['height'] - 1],
                          [0, 0], [c['width'] - 1, c['height'] - 1]], float)
        eb, _ = ev.unproject(edges, c)
        et = np.degrees(np.arccos(np.clip(eb[:, 2], -1, 1)))
        fov[label] = dict(horizontal_deg=float(et[0] + et[1]), vertical_deg=float(et[2] + et[3]),
                          diagonal_deg=float(et[4] + et[5]),
                          sampled_pixels=len(uv), valid_pixels=int(valid.sum()))
        if label == 'fisheye':
            p = project(b, pin)
            inside = valid & (b[:, 2] > 0) & (p[:, 0] >= 0) & (p[:, 0] <= pin['width'] - 1) & \
                (p[:, 1] >= 0) & (p[:, 1] <= pin['height'] - 1)
            fov[label]['pixels_inside_pinhole_fraction'] = float(inside.sum() / valid.sum())
            # Approximate solid angle by local Jacobian.
            def solid(c, uv):
                h = 1.
                b0 = ev.unproject(uv, c)[0]
                bx = ev.unproject(uv + [h, 0], c)[0]
                by = ev.unproject(uv + [0, h], c)[0]
                return np.linalg.norm(np.cross(bx - b0, by - b0), axis=1)
            om = solid(c, uv)
            fov[label]['solid_angle_sr'] = float(om[valid].sum() * 16)
            fov[label]['solid_angle_inside_pinhole_sr'] = float(om[inside].sum() * 16)
        else:
            h = 1.
            b0 = ev.unproject(uv, c)[0]
            bx = ev.unproject(uv + [h, 0], c)[0]
            by = ev.unproject(uv + [0, h], c)[0]
            om = np.linalg.norm(np.cross(bx - b0, by - b0), axis=1)
            fov[label]['solid_angle_sr'] = float(om[valid].sum() * 16)
    out['field_of_view'] = fov
    print(fov)
    save(E / 'analysis/matching.json', out)


if __name__ == '__main__':
    main()
