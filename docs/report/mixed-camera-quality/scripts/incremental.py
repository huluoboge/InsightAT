#!/usr/bin/env python3
"""Rerun incremental reconstruction from a copied workspace."""
import shutil, subprocess, sys, time
from common import *


def set_opt(cmd, key, value=None):
    cmd = list(cmd)
    if key in cmd:
        i = cmd.index(key)
        if value is None:
            del cmd[i]
        else:
            cmd[i + 1] = str(value)
    else:
        cmd.append(key)
        if value is not None:
            cmd.append(str(value))
    return cmd


def run(name, source, options=None, binary=None):
    out = E / 'incremental' / name
    if (out / 'run.json').exists():
        return load(out / 'run.json')
    source = Path(source)
    work = out / 'work'
    work.mkdir(parents=True, exist_ok=True)
    for item in ['feat', 'geo', 'tracks', 'match']:
        if not (work / item).exists():
            shutil.copytree(source / item, work / item)
    for item in ['images_all.json', 'pipeline_config.json']:
        shutil.copy2(source / item, work / item)
    cfg = load(source / 'incremental_sfm/run_config.json')
    cmd = list(cfg['command'])
    cmd[0] = str(binary or R / 'build/isat_incremental_sfm')
    cmd = [c.replace(str(source), str(work)) for c in cmd]
    for k, v in (options or {}).items():
        cmd = set_opt(cmd, k, v)
    cmd += ['--pose-snapshots', str(out / 'poses.jsonl'), '--log-level', 'debug']
    start = time.time()
    with open(out / 'log.txt', 'w') as log:
        rc = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, env=env(), cwd=E).returncode
    rec = dict(name=name, source=str(source), command=cmd, exit_code=rc, wall_s=time.time() - start)
    gt = load(P / 'data/tumvi-mixed/evaluation/ground_truth.json')
    w = Work(work)
    if (work / 'incremental_sfm/poses.json').exists():
        ps = w.poses()
        p = load(work / 'incremental_sfm/poses.json')
        rec.update(registered=len(ps), accuracy=ev.align(ps, gt),
                   structure=ev.structure(work / 'incremental_sfm', p, ps),
                   unregistered_time=[w.label(i) for i, n in w.names.items() if n not in ps])
        c = load(work / 'incremental_sfm/run_config.json')
        rec['initial_pair'] = c.get('initial_pair')
        rec['initial_pair_time'] = [w.label(i) for i in c.get('initial_pair', [])]
    save(out / 'run.json', rec)
    a = rec.get('accuracy')
    print(name, 'exit', rc, 'registered', rec.get('registered'),
          'rmse', round(a['position_mm']['rmse'], 3) if a else None,
          'init', rec.get('initial_pair_time'), 'missing', rec.get('unregistered_time'), flush=True)
    return rec


if __name__ == '__main__':
    H = F / 'runs/tumvi-mixed/fixed--calibrated/work'
    run('historical-fixed', H)
