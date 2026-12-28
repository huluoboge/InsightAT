#!/usr/bin/env python3
"""Archive reports data, poses, commands and logs into the analysis worktree."""
import csv, gzip, json, platform, shutil, subprocess, tarfile
from pathlib import Path
import numpy as np
from summarize import targets
from common import *

W = B / 'InsightAT-mixed-camera-analysis'
D = W / 'docs/report/mixed-camera-quality'


def gz(path, obj):
    with gzip.GzipFile(path, 'wb', mtime=0) as f:
        f.write((json.dumps(obj, ensure_ascii=False, separators=(',', ':')) + '\n').encode())


def main():
    (D / 'data').mkdir(parents=True, exist_ok=True)
    (D / 'scripts').mkdir(exist_ok=True)
    data = D / 'data'
    for p in sorted((E / 'analysis').glob('*')):
        if p.suffix == '.json':
            gz(data / (p.name + '.gz'), load(p))
        elif p.suffix == '.csv':
            shutil.copy2(p, data / p.name)
    shutil.copy2(E / 'features.json', data / 'features.json')
    shutil.copy2(P / 'data/tumvi-mixed/dataset.json', data / 'dataset.json')
    shutil.copy2(P / 'data/tumvi-mixed/cameras.json', data / 'cameras.json')
    shutil.copy2(E / 'pool-wide/cameras.json', data / 'cameras-wide-pinhole.json')
    shutil.copy2(P / 'data/tumvi-mixed/evaluation/ground_truth.json', data / 'ground_truth.json')
    wide = {}
    for p in sorted((E / 'pool-wide/pinhole-feat').glob('*')):
        wide[p.name.removesuffix('.isat_feat')] = sha(p)
    save(data / 'features-wide-pinhole.json', wide)

    summary = load(E / 'analysis/summary.json')
    rows = []
    for n, r in summary['runs'].items():
        a = r.get('accuracy') or {}
        s = r.get('structure') or {}
        bc = r.get('registered_by_camera') or {}
        rows.append(dict(
            run=n, exit_code=r.get('exit_code', 0), registered=r.get('registered'),
            fisheye='/'.join(map(str, bc.get('F', []))), pinhole='/'.join(map(str, bc.get('P', []))),
            initial_pair=' '.join(r.get('initial_pair_time') or []),
            before_rmse_mm=(r.get('before_accuracy') or {}).get('position_mm', {}).get('rmse'),
            after_rmse_mm=a.get('position_mm', {}).get('rmse'),
            common30_rmse_mm=(r.get('common30') or {}).get('rmse_mm')
            if (r.get('common30') or {}).get('complete') else None,
            reference31_rmse_mm=(r.get('reference31') or {}).get('rmse_mm')
            if (r.get('reference31') or {}).get('complete') else None,
            rotation_median_deg=a.get('rotation_deg', {}).get('median'),
            points=s.get('points'), observations=s.get('observations'),
            wall_s=r.get('wall_s'), peak_rss_mib=r.get('peak_rss_mib'),
            unregistered=' '.join(r.get('unregistered') or [])))
    with open(data / 'summary.csv', 'w', newline='') as f:
        wr = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator='\n')
        wr.writeheader()
        wr.writerows(rows)

    with tarfile.open(data / 'results.tar.gz', 'w:gz') as tar:
        for n, (group, work, rec) in targets().items():
            files = []
            if group != 'historical':
                for fn in ['run.json', 'run.stdout', 'run.stderr', 'run.time', 'log.txt', 'poses.jsonl']:
                    if (work.parent / fn).exists():
                        files.append((work.parent / fn, fn))
            for fn in ['images_all.json', 'pipeline_config.json', 'result.json',
                       'incremental_sfm/poses.json', 'incremental_sfm/run_config.json',
                       'incremental_sfm/final_refinement/report.json',
                       'incremental_sfm/final_refinement/checkpoint/checkpoint.json']:
                if (work / fn).exists():
                    files.append((work / fn, 'work/' + fn))
            for p in sorted((work / 'seed_eval_all').glob('*/summary.json')):
                files.append((p, 'work/' + str(p.relative_to(work))))
            for p in sorted((work / 'incremental_sfm/colmap/sparse/0').glob('*')):
                if p.is_file():
                    files.append((p, 'work/' + str(p.relative_to(work))))
            for p, arc in files:
                tar.add(p, arcname=f'{n}/{arc}', recursive=False)
        for fn in ['base.log', 'ablations.log', 'additional.log', 'analyze.log', 'matching.log']:
            if (E / fn).exists():
                tar.add(E / fn, arcname='logs/' + fn)
        for fn in ['extract-missing/command.json', 'extract-missing/extract.log', 'pool-wide/extract.log']:
            if (E / fn).exists():
                tar.add(E / fn, arcname='extraction/' + fn.replace('/', '-'))

    for p in sorted(E.glob('*.py')):
        shutil.copy2(p, D / 'scripts' / p.name)
    shutil.copy2(E / 'tools/isat_extract', D / 'scripts/isat_extract_wrapper.py')

    binaries = {}
    for n in ['isat_sfm', 'isat_extract', 'isat_match', 'isat_geo', 'isat_geo_cuda', 'isat_tracks',
              'isat_seed_eval', 'isat_incremental_sfm']:
        p = R / 'build' / n
        if p.exists():
            binaries[n] = sha(p)
    commit = subprocess.check_output(['git', '-C', str(R), 'rev-parse', 'HEAD'], text=True).strip()
    save(data / 'environment.json', dict(
        date='2026-12-28', timezone='Asia/Shanghai', branch='cursor/calibrated-sfm-integration-b235',
        commit=commit, python=platform.python_version(), platform=platform.platform(),
        binaries_sha256=binaries, experiment_directory=str(E)))
    print('archived', sum(p.stat().st_size for p in D.rglob('*') if p.is_file()))


if __name__ == '__main__':
    main()
