#!/usr/bin/env python3
import gzip, hashlib, io, os, platform, shutil, subprocess, tarfile
from experiment import *

REPO = B/'InsightAT-pinhole-calibrated'
OUT = REPO/'docs/report/pinhole-calibrated-geometry'

def write_gz(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    raw = (json.dumps(data, ensure_ascii=False, separators=(',', ':'))+'\n').encode()
    with open(path, 'wb') as f:
        with gzip.GzipFile(filename='', mode='wb', fileobj=f, mtime=0) as z:
            z.write(raw)

def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def collect(root, logs):
    result = dict(processes={}, poses={}, geometry={}, tracks={})
    for p in sorted(root.rglob('*')):
        if not p.is_file() or p.is_symlink():
            continue
        rel = str(p.relative_to(W))
        if any(part in ['feat', 'feat_retrieval', 'match', 'colmap', 'bundler', 'checkpoint']
               for part in p.relative_to(root).parts):
            continue
        if p.suffix == '.log':
            logs.append(p)
        if p.suffix != '.json':
            continue
        try:
            v = load(p)
        except (json.JSONDecodeError, UnicodeDecodeError):
            continue
        if isinstance(v, dict) and 'command' in v and 'exit_code' in v:
            result['processes'][rel] = v
        elif p.name == 'poses.json':
            result['poses'][rel] = v
        elif p.name in ['adjacency.json', 'pairs.json'] and p.parent.name == 'geo':
            result['geometry'][rel] = v
    return result

def main():
    data = OUT/'data'
    data.mkdir(parents=True, exist_ok=True)
    (OUT/'scripts').mkdir(exist_ok=True)
    (OUT/'figures').mkdir(exist_ok=True)
    logs = []
    details = load(W/'evaluation-details.json')
    for name in ['euroc-v1-01', 'euroc-v1-03', 'eth3d-office']:
        dst = data/name
        dst.mkdir(exist_ok=True)
        shutil.copy2(P/name/'dataset.json', dst/'dataset.json')
        shutil.copy2(P/name/'evaluation/ground_truth.json', dst/'ground_truth.json')
        write_gz(dst/'runs.json.gz', collect(W/name, logs))
        write_gz(dst/'evaluation.json.gz',
                 {k: v for k, v in details.items() if k.startswith(name+'/')})
    reg = collect(W/'regression', logs)
    reg['results'] = load(W/'regression/results.json')
    write_gz(data/'regression.json.gz', reg)
    for f in ['summary.csv', 'summary.json', 'diagnostic.json']:
        shutil.copy2(W/f, data/f)
    logs += [W/'unit-test.log', W/'experiment.log', W/'regression.log']
    with open(data/'logs.tar.gz', 'wb') as f:
        with gzip.GzipFile(filename='', mode='wb', fileobj=f, mtime=0) as z:
            with tarfile.open(fileobj=z, mode='w') as tar:
                for p in sorted(set(logs)):
                    if not p.exists():
                        continue
                    raw = p.read_bytes()
                    info = tarfile.TarInfo(str(p.relative_to(W)))
                    info.size = len(raw)
                    info.mode = 0o644
                    tar.addfile(info, io.BytesIO(raw))
    cpu = next((l.split(':', 1)[1].strip() for l in Path('/proc/cpuinfo').read_text().splitlines()
                if l.startswith('model name')), '')
    gpu = subprocess.run(['nvidia-smi', '--query-gpu=name,memory.total', '--format=csv,noheader'],
                         text=True, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL).stdout.strip()
    binaries = {}
    for label, folder in [('before', P/'baseline-bin'), ('previous-adaptation', P/'bin'),
                          ('current', BIN)]:
        binaries[label] = {n: sha(folder/n) for n in
                           ['isat_geo', 'isat_geo_cuda', 'isat_tracks', 'isat_incremental_sfm',
                            'isat_sfm', 'isat_retrieval_match'] if (folder/n).exists()}
    save(data/'environment.json', dict(
        base_commit=subprocess.check_output(['git', 'rev-parse', 'e74544f'], cwd=REPO, text=True).strip(),
        implementation_commit=subprocess.check_output(['git', 'rev-parse', '89bdf7e'], cwd=REPO, text=True).strip(),
        branch='cursor/pinhole-calibrated-geometry-b235', cpu=cpu, logical_cpus=os.cpu_count(),
        gpu=gpu, platform=platform.platform(), threads=THREADS, nice=10, binaries=binaries))
    for name in ['build.py', 'experiment.py', 'summarize.py', 'regression.py',
                 'diagnostic.py', 'plot.py', 'archive.py']:
        shutil.copy2(W/name, OUT/'scripts'/name)
    for name in ['common.py', 'evaluate.py']:
        shutil.copy2(P/name, OUT/'scripts'/name)
    for p in (W/'figures').glob('*.png'):
        shutil.copy2(p, OUT/'figures'/p.name)
    print('archived', OUT)

if __name__ == '__main__':
    main()
