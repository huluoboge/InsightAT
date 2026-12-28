#!/usr/bin/env python3
import csv, gzip, hashlib, io, tarfile, platform, subprocess
from evaluate import *

REPO = B/'InsightAT-pinhole-eval'
OUT = REPO/'docs/report/pinhole-refinement'
MEDIA = Path('/run/user/1000/cursor_agent_stores/bc-15321764-1267-47d4-b5f9-05db552b423c/files/media/pinhole-refinement')

def write_gz(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    raw = (json.dumps(data, ensure_ascii=False, separators=(',', ':'))+'\n').encode()
    with open(path, 'wb') as f:
        with gzip.GzipFile(filename='', mode='wb', fileobj=f, mtime=0) as z:
            z.write(raw)

def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def collect(root):
    processes, poses, refinement, configs, logs = {}, {}, {}, {}, []
    for p in sorted(root.rglob('*')):
        if not p.is_file():
            continue
        rel = p.relative_to(root)
        if any(x in rel.parts for x in ['images', 'feat', 'match', 'colmap', 'bundler']):
            continue
        if p.suffix == '.json' and p.stem in ['create', 'extract', 'match', 'geo', 'tracks', 'sfm', 'test']:
            try:
                v = load(p)
            except Exception:
                continue
            if isinstance(v, dict) and 'command' in v and 'exit_code' in v:
                processes[str(rel)] = v
                log = p.with_suffix('.log')
                if log.exists():
                    logs.append(log)
        elif p.name == 'poses.json' and p.parent.name == 'sfm':
            poses[str(rel)] = load(p)
        elif p.name == 'report.json' and p.parent.name == 'final_refinement':
            refinement[str(rel)] = load(p)
        elif p.name == 'run_config.json' and p.parent.name == 'sfm':
            v = load(p)
            v.pop('image_order', None)
            configs[str(rel)] = v
    return dict(processes=processes, poses=poses, refinement=refinement,
                run_configs=configs), logs

def main():
    data = OUT/'data'
    data.mkdir(parents=True, exist_ok=True)
    (OUT/'scripts').mkdir(exist_ok=True)
    (OUT/'figures').mkdir(exist_ok=True)
    all_logs = []
    rows = []
    for n in MAIN:
        d = W/n
        dst = data/n
        dst.mkdir(exist_ok=True)
        shutil.copy2(d/'dataset.json', dst/'dataset.json')
        shutil.copy2(d/'evaluation/ground_truth.json', dst/'ground_truth.json')
        result = load(d/'evaluation/results.json')
        write_gz(dst/'evaluation.json.gz', result)
        c, logs = collect(d)
        c['match_timing'] = load(d/'input/match_timing.json')
        cp = d/'runs/checkpoint/checkpoint.json'
        if cp.exists():
            v = load(cp)
            c['checkpoint'] = {k: v[k] for k in ['poses', 'cameras', 'initial_pair'] if k in v}
        write_gz(dst/'runs.json.gz', c)
        all_logs += logs
        for g, r in result['runs'].items():
            a, t = r['accuracy'], r['resources']
            rows.append(dict(
                dataset=n, group=g, input_images=r['input_images'], registered=r['registered'],
                evaluated=a['count'],
                position_median_mm=a['position_mm']['median'],
                position_rmse_mm=a['position_mm']['rmse'],
                position_p95_mm=a['position_mm']['p95'],
                position_max_mm=a['position_mm']['max'],
                rotation_median_deg=a['rotation_deg']['median'],
                rotation_p95_deg=a['rotation_deg']['p95'],
                **t))
    with open(data/'summary.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    c, logs = collect(W/'regression')
    c['results'] = load(W/'regression/results.json')
    write_gz(data/'regression.json.gz', c)
    all_logs += logs
    write_gz(data/'supplementary.json.gz', load(W/'supplement-results.json'))
    shutil.copy2(W/'supplement-summary.json', data/'supplement-summary.json')
    shutil.copy2(W/'analysis.json', data/'analysis.json')
    shutil.copy2(W/'diagnostic/results.json', data/'diagnostic.json')

    with open(data/'logs.tar.gz', 'wb') as f:
        with gzip.GzipFile(filename='', mode='wb', fileobj=f, mtime=0) as z:
            with tarfile.open(fileobj=z, mode='w') as tar:
                for p in sorted(set(all_logs)):
                    raw = p.read_bytes()
                    info = tarfile.TarInfo(str(p.relative_to(W)))
                    info.size = len(raw)
                    info.mode = 0o644
                    tar.addfile(info, io.BytesIO(raw))

    cpu = ''
    for line in Path('/proc/cpuinfo').read_text().splitlines():
        if line.startswith('model name'):
            cpu = line.split(':', 1)[1].strip()
            break
    gpu = subprocess.run(['nvidia-smi', '--query-gpu=name,memory.total', '--format=csv,noheader'],
                         text=True, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL).stdout.strip()
    binaries = {}
    for label, folder in [('baseline', BASE), ('adapted', BIN), ('diagnostic', W/'diagnostic')]:
        binaries[label] = {p.name: sha(p) for p in sorted(folder.glob('*'))
                           if p.is_file() and (p.name.startswith('isat_') or
                                               p.name == 'test_fisheye_final_refinement')}
    save(data/'environment.json', dict(
        base_commit=subprocess.check_output(['git', 'rev-parse', '0fff148'], cwd=REPO, text=True).strip(),
        adaptation_commit=subprocess.check_output(['git', 'rev-parse', 'fff80bb'], cwd=REPO, text=True).strip(),
        branch='cursor/pinhole-refinement-eval-b235', cpu=cpu, logical_cpus=os.cpu_count(),
        gpu=gpu, platform=platform.platform(), threads=THREADS, nice=10, binaries=binaries))

    for name in ['common.py', 'prepare.py', 'build.py', 'experiment.py', 'evaluate.py',
                 'supplement.py', 'summarize_supplement.py', 'tables.py', 'plot.py',
                 'analysis.py', 'diagnostic.py', 'archive.py']:
        shutil.copy2(W/name, OUT/'scripts'/name)
    diff = subprocess.run(['diff', '-u',
                           str(REPO/'src/algorithm/modules/sfm/fisheye_final_refinement.cpp'),
                           str(W/'diagnostic/fisheye_final_refinement.cpp')],
                          text=True, stdout=subprocess.PIPE).stdout
    (data/'diagnostic.patch').write_text(diff)
    for p in MEDIA.glob('*.png'):
        shutil.copy2(p, OUT/'figures'/p.name)
    print('archived', OUT)

if __name__ == '__main__':
    main()
