#!/usr/bin/env python3
"""Controlled reconstructions. Motion capture is read only after each run."""
import copy, json, os, shutil, subprocess, sys, time
from pathlib import Path
import cv2
import numpy as np
from common import *


def render(pin, source_names=None):
    meta = load(P / 'data/tumvi-mixed/dataset.json')['mapping']
    fish = load(P / 'data/tumvi-mixed/cameras.json')['cameras'][0]
    yy, xx = np.mgrid[0:pin['height'], 0:pin['width']].astype(np.float64)
    K = np.array([[pin['fx'], 0, pin['cx']], [0, pin['fy'], pin['cy']], [0, 0, 1.]])
    d = pin['distortion']
    dist = np.array([d['k1'], d['k2'], d['p1'], d['p2'], d['k3']])
    pts = np.stack([xx.ravel(), yy.ravel()], axis=1).reshape(-1, 1, 2)
    norm = cv2.undistortPointsIter(pts, K, dist, None, None,
                                  (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 30, 1e-12))
    norm = norm.reshape(-1, 2)
    rays = np.column_stack([norm, np.ones(len(norm))]).reshape(-1, 1, 3)
    FK = np.array([[fish['fx'], 0, fish['cx']], [0, fish['fy'], fish['cy']], [0, 0, 1.]])
    FD = np.array([fish['distortion'][k] for k in ['k1', 'k2', 'k3', 'k4']])
    uv = cv2.fisheye.projectPoints(rays, np.zeros(3), np.zeros(3), FK, FD)[0]
    uv = uv.reshape(pin['height'], pin['width'], 2)
    return uv


def prepare():
    cams = load(P / 'data/tumvi-mixed/cameras.json')['cameras']
    fish, pin = cams
    meta = load(P / 'data/tumvi-mixed/dataset.json')['mapping']
    names = sorted(meta)
    for kind in ['fisheye', 'pinhole']:
        (E / 'pool' / kind).mkdir(parents=True, exist_ok=True)
        (E / 'pool' / (kind + '-feat')).mkdir(parents=True, exist_ok=True)
    uv = render(pin)
    diff = []
    for n in names:
        src = Path(meta[n]['source'])
        dst = E / 'pool/fisheye' / n
        if not dst.exists():
            dst.symlink_to(src)
        im = cv2.imread(str(src), cv2.IMREAD_UNCHANGED)
        out = cv2.remap(im, uv[:, :, 0].astype(np.float32), uv[:, :, 1].astype(np.float32),
                        cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
        cv2.imwrite(str(E / 'pool/pinhole' / n), out)
        if meta[n]['group'] == 'pinhole':
            old = cv2.imread(str(P / 'data/tumvi-mixed/images/pinhole' / n), cv2.IMREAD_UNCHANGED)
            diff.append(int(np.max(np.abs(old.astype(int) - out.astype(int)))))

    sources = {}
    def collect(ds):
        d = F / 'features' / ds
        return {Path(im['path']).name: d / 'feat' / f"{im['image_index']}.isat_feat"
                for im in load(d / 'images_all.json')['images']}
    mixed, wide = collect('tumvi-mixed'), collect('tumvi-room1-wide')
    for kind, other in [('fisheye', wide), ('pinhole', None)]:
        for n in names:
            if meta[n]['group'] == kind:
                src = mixed[n]
            elif other is not None:
                src = other[n]
            else:
                continue
            shutil.copy2(src, E / 'pool' / (kind + '-feat') / (n + '.isat_feat'))
            sources[f'{kind}/{n}'] = dict(source=str(src), sha256=sha(src))

    # Extract only the 20 pinhole images that did not exist in the original mixed experiment.
    missing = [n for n in names if meta[n]['group'] != 'pinhole']
    extract_dir = E / 'extract-missing'
    if not (extract_dir / 'done').exists():
        extract_dir.mkdir(exist_ok=True)
        project = copy.deepcopy(load(F / 'features/tumvi-mixed/images_all.json'))
        project['cameras'] = [project['cameras'][1]]
        project['images'] = []
        for i, n in enumerate(missing):
            project['images'].append(dict(camera_id=1, camera_index=0, id=i + 1, image_index=i,
                                          path=str(E / 'pool/pinhole' / n)))
        save(extract_dir / 'images_all.json', project)
        args = load(F / 'runs/tumvi-mixed/fixed--calibrated/feature-reuse.json')['arguments']
        args = list(args)
        for key, value in [('-i', extract_dir / 'images_all.json'),
                           ('--image-list', extract_dir / 'images_all.json'),
                           ('-o', extract_dir / 'feat')]:
            args[args.index(key) + 1] = str(value)
        cmd = [str(R / 'build/isat_extract')] + args
        with open(extract_dir / 'extract.log', 'w') as log:
            subprocess.run(cmd, env=env(), cwd=E, stdout=log, stderr=subprocess.STDOUT, check=True)
        save(extract_dir / 'command.json', cmd)
        (extract_dir / 'done').write_text('done\n')
    for i, n in enumerate(missing):
        src = extract_dir / 'feat' / f'{i}.isat_feat'
        m, _ = read_idc(src)
        assert Path(m['metadata']['image_path']).name == n
        shutil.copy2(src, E / 'pool/pinhole-feat' / (n + '.isat_feat'))
        sources[f'pinhole/{n}'] = dict(source=str(src), sha256=sha(src), newly_extracted=True)
    save(E / 'features.json', dict(regenerated_pinhole_max_pixel_difference=max(diff), features=sources))

    tools = E / 'tools'
    tools.mkdir(exist_ok=True)
    for p in (R / 'build').iterdir():
        if p.is_file() and (p.name.startswith('isat') or '.so' in p.name) and p.name != 'isat_extract':
            dst = tools / p.name
            if not dst.exists():
                dst.symlink_to(p)
    wrapper = tools / 'isat_extract'
    wrapper.write_text(f"""#!{sys.executable}
import json, os, shutil, sys
from pathlib import Path
args = sys.argv[1:]
def opt(name):
    return args[args.index(name) + 1]
current = json.loads(Path(opt('-i')).read_text())
pool = Path(os.environ['ISAT_FEATURE_POOL'])
out = Path(opt('-o'))
out.mkdir(parents=True, exist_ok=True)
for im in current['images']:
    p = Path(im['path'])
    shutil.copy2(pool / (p.parent.name + '-feat') / (p.name + '.isat_feat'),
                 out / (str(im['image_index']) + '.isat_feat'))
meta = dict(images=[dict(image_index=im['image_index'], low_peak_matching=True)
                    for im in current['images']],
            min_matching_features_for_full_peak=10000,
            schema='insightat_matching_extract_meta_v1')
(out / 'matching_extract_meta.json').write_text(json.dumps(meta, indent=2))
""")
    wrapper.chmod(0o755)


def assignment(kind):
    meta = load(P / 'data/tumvi-mixed/dataset.json')['mapping']
    names = sorted(meta)
    original = {n: m['group'] for n, m in meta.items()}
    if kind in ['fisheye', 'pinhole']:
        return {n: kind for n in names}
    if kind == 'mixed':
        return original
    if kind == 'mixed-swapped':
        return {n: 'pinhole' if original[n] == 'fisheye' else 'fisheye' for n in names}
    if kind == 'mixed-chrono':
        return {n: 'fisheye' if i % 2 == 0 else 'pinhole' for i, n in enumerate(names)}
    if kind == 'mixed-chrono-swapped':
        return {n: 'pinhole' if i % 2 == 0 else 'fisheye' for i, n in enumerate(names)}
    if kind.startswith('mixed-pinhole-'):
        count = int(kind.rsplit('-', 1)[1])
        # Spread pinhole frames evenly over chronological time.
        chosen = {int((j + .5) * len(names) / count) for j in range(count)}
        return {n: 'pinhole' if i in chosen else 'fisheye' for i, n in enumerate(names)}
    raise ValueError(kind)


def run(name, kind, extra=(), seed=1, pool='pool', camera_override=None):
    out = E / 'runs' / name
    if (out / 'run.json').exists():
        return load(out / 'run.json')
    out.mkdir(parents=True, exist_ok=True)
    d = E / 'data' / name
    cams = load(P / 'data/tumvi-mixed/cameras.json')['cameras']
    if camera_override:
        cams = camera_override
    assign = assignment(kind)
    for n, k in assign.items():
        (d / 'images' / k).mkdir(parents=True, exist_ok=True)
        dst = d / 'images' / k / n
        if not dst.exists():
            dst.symlink_to(E / pool / k / n)
    used = [c for c in cams if c['images'] in set(assign.values())]
    save(d / 'cameras.json', dict(schema_version=1, cameras=used))
    work = out / 'work'
    cmd = [str(E / 'tools/isat_sfm'), '-i', str(d / 'images'), '-w', str(work),
           '--io-threads', '4', '--ba-threads', '4', '--random-seed', str(seed),
           '--exhaustive-match', '--camera', str(d / 'cameras.json'), *map(str, extra)]
    e = env()
    e['ISAT_FEATURE_POOL'] = str(E / pool)
    print(time.strftime('%H:%M:%S'), 'START', name, flush=True)
    start = time.time()
    with open(out / 'run.stdout', 'w') as so, open(out / 'run.stderr', 'w') as se:
        rc = subprocess.run(['/usr/bin/time', '-v', '-o', str(out / 'run.time'), *cmd],
                            stdout=so, stderr=se, env=e, cwd=E).returncode
    rec = dict(name=name, kind=kind, seed=seed, command=cmd, exit_code=rc,
               wall_s=time.time() - start, assignment=assign)
    for line in (out / 'run.time').read_text().splitlines():
        if line.strip().startswith('Maximum resident set size'):
            rec['peak_rss_mib'] = int(line.split(':')[1]) / 1024
    verified = True
    if (work / 'images_all.json').exists():
        for im in load(work / 'images_all.json')['images']:
            p = Path(im['path'])
            f = work / 'feat' / f"{im['image_index']}.isat_feat"
            verified &= f.exists() and sha(f) == sha(E / pool / (p.parent.name + '-feat') /
                                                     (p.name + '.isat_feat'))
    else:
        verified = False
    rec['shared_features_verified'] = bool(verified)
    gt = load(P / 'data/tumvi-mixed/evaluation/ground_truth.json')
    if (work / 'incremental_sfm/poses.json').exists():
        w = Work(work)
        ps = w.poses()
        p = load(work / 'incremental_sfm/poses.json')
        rec['registered'] = len(ps)
        rec['accuracy'] = ev.align(ps, gt)
        rec['before_accuracy'] = ev.align(w.poses(True), gt) if (
            work / 'incremental_sfm/final_refinement/checkpoint/checkpoint.json').exists() else None
        rec['structure'] = ev.structure(work / 'incremental_sfm', p, ps)
        rec['unregistered_time'] = [w.label(i) for i, n in w.names.items() if n not in ps]
        rec['registered_by_camera'] = {
            k: [sum(w.kind[i] == k and n in ps for i, n in w.names.items()),
                sum(w.kind[i] == k for i in w.names)] for k in ['F', 'P']}
        cfg = load(work / 'incremental_sfm/run_config.json')
        rec['initial_pair'] = cfg.get('initial_pair')
        rec['initial_pair_time'] = [w.label(i) for i in cfg.get('initial_pair', [])]
    save(out / 'run.json', rec)
    a = rec.get('accuracy')
    print(time.strftime('%H:%M:%S'), 'END', name, 'exit', rc, f"{rec['wall_s']:.1f}s",
          'registered', rec.get('registered'), rec.get('registered_by_camera'),
          'rmse', round(a['position_mm']['rmse'], 3) if a else None,
          'missing', rec.get('unregistered_time'), 'verified', verified, flush=True)
    if rc:
        print('\n'.join((out / 'run.stderr').read_text(errors='replace').splitlines()[-12:]), flush=True)
    return rec


if __name__ == '__main__':
    if sys.argv[1] == 'prepare':
        prepare()
    elif sys.argv[1] == 'base':
        for seed in [int(s) for s in sys.argv[2:]] or [1]:
            for kind in ['mixed', 'fisheye', 'pinhole', 'mixed-swapped']:
                run(kind if seed == 1 else f'{kind}-seed{seed}', kind, seed=seed)
    else:
        # name kind [extra arguments...]
        run(sys.argv[1], sys.argv[2], sys.argv[3:])
