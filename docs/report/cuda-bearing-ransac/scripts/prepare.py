#!/usr/bin/env python3
"""Prepare shared inputs. Ground truth is stored separately and used only for evaluation."""
import copy
import json
import math
import sys
from pathlib import Path

sys.dont_write_bytecode = True
B = Path('/home/recon/Git/04jones/insightat-branches/feature-fisheye')
W = B/'cuda-bearing-20261227'
TUM = Path('/home/recon/vrdata2/000_open_datasets/slam_dataset/TUM_VI')

import numpy as np
import yaml
from scipy.spatial.transform import Rotation, Slerp

def load(p):
    return json.loads(Path(p).read_text())

def save(p, x):
    p = Path(p)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(x, indent=2, ensure_ascii=False) + '\n')

def reference(images, room):
    src = TUM/f'dataset-room{room}_512_16'
    ts, rows = [], []
    for line in (src/'mav0/mocap0/data.csv').read_text().splitlines():
        if not line.strip() or line.startswith('#'):
            continue
        v = line.split(',')
        ts.append(int(v[0]))
        rows.append([float(x) for x in v[1:]])
    mt = np.array(ts, dtype=np.int64)
    mocap = np.array(rows)
    T = np.array(yaml.safe_load((src/'dso/camchain.yaml').read_text())['cam0']['T_cam_imu'])
    t0 = int(mt[0])
    m = (mt-t0)/1e9
    rotations = Slerp(m, Rotation.from_quat(mocap[:, [4, 5, 6, 3]]))
    gt = {}
    for im in images:
        name = Path(im['path']).name
        stamp = int(Path(name).stem)
        if stamp < mt[0] or stamp > mt[-1]:
            continue
        i = int(np.clip(np.searchsorted(mt, stamp)-1, 0, len(mt)-2))
        if stamp != mt[i] and stamp != mt[i+1] and (mt[i+1]-mt[i])/1e9 > .020:
            continue
        t = (stamp-t0)/1e9
        world = rotations([t]).as_matrix()[0]
        pos = np.array([np.interp(t, m, mocap[:, c]) for c in range(3)])
        C = pos - world @ T[:3, :3].T @ T[:3, 3]
        # Store world-to-camera rotation, consistent with the EuRoC evaluation data.
        R = (world @ T[:3, :3].T).T
        gt[name] = dict(C=C.tolist(), R=R.tolist())
    return gt

def link(dst, src):
    dst.parent.mkdir(parents=True, exist_ok=True)
    if not dst.exists() and not dst.is_symlink():
        dst.symlink_to(src)

def main():
    for name in ['euroc-v1-01', 'euroc-v1-03']:
        src = B/'pinhole-eval-20261227'/name
        d = W/name
        for part in ['images_all.json', 'feat', 'match']:
            link(d/'input'/part, src/'input'/part)
        save(d/'calibration.json', load(src/'calibration.json'))
        save(d/'dataset.json', load(src/'dataset.json'))
        save(d/'evaluation/ground_truth.json', load(src/'evaluation/ground_truth.json'))

    configs = [
        ('tumvi-room1', 1, B/'direct-match-out-20261225/room1-120', False, None),
        ('tumvi-room1-wide', 1, B/'direct-match-out-20261225/room1-120', False, 110),
        ('tumvi-room4-wide', 4, B/'fisheye-generalization-20261227/room4/input', True, 110),
    ]
    for name, room, src, subset, angle in configs:
        d = W/name
        project = copy.deepcopy(load(src/'images_all.json'))
        if angle is not None:
            project['cameras'][0]['theta_max'] = math.radians(angle)
        selection = {}
        if subset:
            n = len(project['images'])
            selected = [round(i*(n-1)/119) for i in range(120)]
            mapping = {old: new for new, old in enumerate(selected)}
            images = []
            for old, new in mapping.items():
                im = dict(project['images'][old])
                im['image_index'] = new
                im['id'] = new+1
                images.append(im)
                link(d/'input/feat'/f'{new}.isat_feat', src/'feat'/f'{old}.isat_feat')
            project['images'] = images
            pairs = []
            for p in load(src/'match/pairs_matched.json')['pairs']:
                a, b = p['image1_index'], p['image2_index']
                if a in mapping and b in mapping:
                    x, y = mapping[a], mapping[b]
                    pairs.append(dict(image1_index=x, image2_index=y))
                    link(d/'input/match'/f'{x}_{y}.isat_match', src/'match'/f'{a}_{b}.isat_match')
            save(d/'input/match/pairs_matched.json', dict(pairs=pairs))
            selection = dict(selected_original_indices=selected, sampling='uniform over full sequence')
        else:
            for part in ['feat', 'match']:
                link(d/'input'/part, src/part)
        save(d/'input/images_all.json', project)
        gt = reference(project['images'], room)
        save(d/'calibration.json', project['cameras'])
        save(d/'evaluation/ground_truth.json', gt)
        save(d/'dataset.json', dict(name=name, source=str(src), room=room,
             images=len(project['images']), ground_truth_images=len(gt),
             cameras=project['cameras'], theta_max_deg=angle, **selection))
        print(name, len(project['images']), len(gt),
              len(load(d/'input/match/pairs_matched.json')['pairs']))

if __name__ == '__main__':
    main()
