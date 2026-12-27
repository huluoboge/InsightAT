#!/usr/bin/env python3
import gzip, hashlib, io, os, platform, shutil, subprocess, tarfile
from experiment import *

REPO = B/'InsightAT-cuda-bearing'
OUT = REPO/'docs/report/cuda-bearing-ransac'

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
    with gzip.open(W/'evaluation-details.json.gz', 'rt') as f:
        details = json.load(f)
    for name in DATASETS:
        dst = data/name
        dst.mkdir(exist_ok=True)
        shutil.copy2(W/name/'dataset.json', dst/'dataset.json')
        shutil.copy2(W/name/'evaluation/ground_truth.json', dst/'ground_truth.json')
        write_gz(dst/'runs.json.gz', collect(W/name, logs))
        write_gz(dst/'evaluation.json.gz',
                 {k: v for k, v in details.items() if k.startswith(name+'/')})
    repeated = collect(W/'repeats', logs)
    # Keep timing records and compare repeated geometry with the main 16 px run.
    repeated['geometry_comparison'] = {}
    for rel, value in repeated.pop('geometry').items():
        parts = Path(rel).parts
        name, run = parts[1], parts[2]
        method = run.rsplit('-', 1)[0]
        main = W/name/f'{method}-16'/'geo'/parts[-1]
        repeated['geometry_comparison'][rel] = dict(
            sha256=sha(W/rel),
            equal_to_main=main.exists() and load(main) == value)
    write_gz(data/'repeats.json.gz', repeated)
    reg = collect(W/'regression', logs)
    reg['results'] = load(W/'regression/results.json')
    write_gz(data/'regression.json.gz', reg)
    for f in ['summary.csv', 'summary.json', 'ray-statistics.json', 'tables.md']:
        shutil.copy2(W/f, data/f)
    logs += [W/'unit-test.log', W/'experiment.log', W/'regression.log', W/'repeats.log', W/'rear-experiment.log', W/'unit-test-after-fix.log',
             W/'sanitizer-after.log', *sorted((W/'fix-verification').rglob('*.log'))]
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
    for label, folder in [('before', B/'pinhole-calibrated-20261227/bin'),
                          ('current', BIN)]:
        binaries[label] = {n: sha(folder/n) for n in
                           ['isat_geo', 'isat_geo_cuda', 'isat_tracks', 'isat_incremental_sfm',
                            'isat_sfm', 'isat_retrieval_match'] if (folder/n).exists()}
    # Preserve the hashes of the binaries used for the main experiments.
    for n in ['isat_geo_cuda', 'test_cuda_bearing_ransac']:
        saved = Path('/tmp/cuda-bearing-before-fix')/n
        if saved.exists():
            binaries['current'][n] = sha(saved)
    write_gz(data/'fix-verification.json.gz', dict(
        commit=subprocess.check_output(['git', 'rev-parse', 'f82fe55'], cwd=REPO, text=True).strip(),
        results=load(W/'fix-verification/results.json'),
        binaries={n: sha(BIN/n) for n in ['isat_geo_cuda', 'test_cuda_bearing_ransac']}))
    save(data/'environment.json', dict(
        base_commit=subprocess.check_output(['git', 'rev-parse', '46364ba'], cwd=REPO, text=True).strip(),
        implementation_commit=subprocess.check_output(['git', 'rev-parse', '4a58f3e'], cwd=REPO, text=True).strip(),
        branch='cursor/cuda-bearing-ransac-b235', cpu=cpu, logical_cpus=os.cpu_count(),
        gpu=gpu, platform=platform.platform(), threads=THREADS, nice=10, binaries=binaries))
    for name in ['build.py', 'experiment.py', 'summarize.py', 'regression.py',
                 'prepare.py', 'prepare_wide.py', 'run_rear.py', 'plot.py', 'archive.py', 'verify_fix.py']:
        shutil.copy2(W/name, OUT/'scripts'/name)
    for name in ['common.py', 'evaluate.py']:
        shutil.copy2(B/'pinhole-eval-20261227'/name, OUT/'scripts'/name)
    for p in (W/'figures').glob('*.png'):
        shutil.copy2(p, OUT/'figures'/p.name)
    print('archived', OUT)

if __name__ == '__main__':
    main()
