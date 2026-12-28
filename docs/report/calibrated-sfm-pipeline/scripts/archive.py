#!/usr/bin/env python3
"""Archive first-hand experiment data without images or large intermediate files."""
import gzip
import hashlib
import json
import os
import platform
import shutil
import subprocess
import tarfile
from pathlib import Path

from run import E, NEW, OLD, R, load, save

D = R/'docs/report/calibrated-sfm-pipeline'


def sha(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def command(args):
    return subprocess.run(args, cwd=R, capture_output=True, text=True).stdout.strip()


def add_tree(tar, root, base):
    for p in sorted(root.rglob('*')):
        if p.is_file() and not p.is_symlink():
            tar.add(p, arcname=str(p.relative_to(base)), recursive=False)


def main():
    data = D/'data'
    scripts = D/'scripts'
    data.mkdir(parents=True, exist_ok=True)
    scripts.mkdir(parents=True, exist_ok=True)
    for ds in sorted((E/'data').iterdir()):
        if not ds.is_dir():
            continue
        out = data/ds.name
        out.mkdir(exist_ok=True)
        meta = load(ds/'dataset.json')
        for name, m in meta['mapping'].items():
            group = m.get('group')
            p = ds/'images'/group/name if group else ds/'images'/name
            m['sha256'] = sha(p)
        save(out/'dataset.json', meta)
        shutil.copy2(ds/'cameras.json', out/'cameras.json')
        shutil.copy2(ds/'evaluation/ground_truth.json', out/'ground_truth.json')

    shutil.copy2(E/'summary.csv', data/'summary.csv')
    shutil.copy2(E/'summary.json', data/'summary.json')
    shutil.copy2(E/'tables.md', data/'tables.md')
    for name in ['supplement.json', 'controlled.json']:
        if (E/name).exists():
            with gzip.GzipFile(data/(name+'.gz'), 'wb', mtime=0) as f:
                f.write((E/name).read_bytes())

    with tarfile.open(data/'results.tar.gz', 'w:gz') as tar:
        for ds in sorted((E/'data').iterdir()):
            if ds.is_dir():
                for rel in ['dataset.json', 'cameras.json', 'evaluation/ground_truth.json']:
                    tar.add(ds/rel, arcname=str((ds/rel).relative_to(E)))
        for kind in ['runs', 'supplement', 'controlled']:
            base = E/kind
            if not base.exists():
                continue
            for out in sorted(base.glob('*/*') if kind == 'runs' else base.glob('*')):
                if not out.is_dir():
                    continue
                for p in sorted(out.iterdir()):
                    if p.is_file() and (p.suffix in ['.json', '.stdout', '.stderr', '.time']):
                        tar.add(p, arcname=str(p.relative_to(E)))
                    elif p.is_dir() and p.name.endswith('-snapshot'):
                        add_tree(tar, p, E)
                w = out/'work'
                if w.is_dir():
                    fr = w/'incremental_sfm/final_refinement'
                    if fr.is_dir():
                        for p in sorted(fr.glob('rejected_candidate_*.json')):
                            tar.add(p, arcname=str(p.relative_to(E)))
                    logs = w/'logs'
                    if logs.is_dir():
                        add_tree(tar, logs, E)
                    cfg = w/'incremental_sfm/run_config.json'
                    if cfg.exists():
                        tar.add(cfg, arcname=str(cfg.relative_to(E)))
        for name in ['pilot.log', 'batch.log', 'supplement.log', 'controlled.log',
                     'build.log', 'ctest.log', 'gui-check.log', 'viewer-check.log',
                'ctest-initial.log', 'supplement-initial.log', 'supplement-initial.json',
                'main-run-binaries.sha256']:
            if (E/name).exists():
                tar.add(E/name, arcname=name)

    for name in ['run.py', 'evaluate.py', 'supplement.py', 'controlled.py', 'archive.py',
                 'batch.sh', 'tables.py']:
        if (E/name).exists():
            shutil.copy2(E/name, scripts/name)

    cpu = ''
    for line in Path('/proc/cpuinfo').read_text().splitlines():
        if line.startswith('model name'):
            cpu = line.split(':', 1)[1].strip()
            break
    binaries = {}
    for label, folder in [('before', OLD), ('current', NEW)]:
        binaries[label] = {}
        for p in sorted(OLD.iterdir()):
            q = folder/p.name
            if p.is_file() and p.name.startswith('isat') and q.is_file():
                binaries[label][p.name] = sha(q)
    source = {}
    changed = command(['git', 'diff', '--name-only', 'HEAD']).splitlines()
    changed += command(['git', 'ls-files', '--others', '--exclude-standard', 'src']).splitlines()
    for name in sorted(set(changed)):
        p = R/name
        if p.is_file() and (name.startswith('src/') or name.startswith('third_party/')):
            source[name] = sha(p)
    save(data/'environment.json', dict(
        base_commit=command(['git', 'rev-parse', 'HEAD']),
        branch=command(['git', 'branch', '--show-current']),
        cpu=cpu, logical_cpus=os.cpu_count(),
        gpu=command(['nvidia-smi', '--query-gpu=name,memory.total', '--format=csv,noheader']),
        platform=platform.platform(), threads=4, random_seed=1,
        gpu_sampling_interval_s=.5, binaries=binaries, source_sha256=source))
    print('archived', data)


if __name__ == '__main__':
    main()
