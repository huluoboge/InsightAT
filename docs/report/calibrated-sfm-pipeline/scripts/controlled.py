#!/usr/bin/env python3
"""Compare old and new incremental reconstruction on identical EuRoC inputs."""
import hashlib
import re
import shutil
import subprocess
import time
from pathlib import Path

import numpy as np

from run import E, NEW, OLD, env, load, save


def feature_payload(p):
    b = Path(p).read_bytes()
    end = b'"task_type":"feature_extraction"}'
    i = b.find(end)
    return b[i + len(end):] if i >= 0 else b


def difference(a, b):
    pa = {p['image_index']: p for p in a['poses'] if p.get('registered', True)}
    pb = {p['image_index']: p for p in b['poses'] if p.get('registered', True)}
    if set(pa) != set(pb):
        return None
    return max(float(max(np.max(np.abs(np.array(pa[i][k]) - np.array(pb[i][k])))
                         for k in ['C', 'R'])) for i in pa)


def main():
    base = E/'runs/euroc-v1-01'
    out = E/'controlled'
    out.mkdir(exist_ok=True)
    result = {'features': {}, 'runs': {}}
    for ds in ['eth3d-office', 'euroc-v1-01']:
        a = E/'runs'/ds/'baseline/work/feat'
        b = E/'runs'/ds/'default/work/feat'
        files = sorted(a.glob('*.isat_feat'))
        result['features'][ds] = {
            'total': len(files),
            'identical_payloads': sum(feature_payload(p) == feature_payload(b/p.name) for p in files)}

    cfg = load(base/'baseline/work/incremental_sfm/run_config.json')
    poses = {}
    for name, binary in [('baseline', OLD), ('new', NEW), ('baseline-repeat', OLD)]:
        d = out/name
        if d.exists():
            shutil.rmtree(d)
        d.mkdir()
        w = d/'work'
        src = base/'baseline/work'
        w.mkdir()
        for item in ['feat', 'geo', 'tracks', 'match']:
            (w/item).symlink_to(src/item, target_is_directory=True)
        shutil.copy2(src/'images_all.json', w/'images_all.json')
        cmd = list(cfg['command'])
        cmd[0] = str(binary/'isat_incremental_sfm')
        cmd[cmd.index('-p')+1] = str(w/'images_all.json')
        cmd[cmd.index('-o')+1] = str(w/'incremental_sfm')
        start = time.time()
        p = subprocess.run(cmd, capture_output=True, text=True, env=env())
        (d/'run.stdout').write_text(p.stdout)
        (d/'run.stderr').write_text(p.stderr)
        rec = dict(command=cmd, exit_code=p.returncode, wall_s=time.time()-start)
        f = w/'incremental_sfm/poses.json'
        if f.exists():
            poses[name] = load(f)
            shutil.copy2(f, d/'poses.json')
            rec['registered'] = sum(q.get('registered', True) for q in poses[name]['poses'])
        result['runs'][name] = rec
        print(name, rec['exit_code'], round(rec['wall_s'], 2), flush=True)
    result['differences'] = {}
    original = load(base/'baseline/run-snapshot/incremental_sfm/poses.json')
    for name, p in poses.items():
        result['differences'][name+' vs original baseline'] = difference(original, p)
    if 'baseline' in poses:
        for name in ['new', 'baseline-repeat']:
            if name in poses:
                result['differences']['baseline vs '+name] = difference(poses['baseline'], poses[name])
                result['differences']['baseline vs '+name+' cameras identical'] = (
                    poses['baseline']['cameras'] == poses[name]['cameras'])
    save(E/'controlled.json', result)
    print(result['differences'], flush=True)


if __name__ == '__main__':
    main()
