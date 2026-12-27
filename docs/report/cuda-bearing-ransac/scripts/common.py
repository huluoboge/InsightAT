#!/usr/bin/env python3
import json, os, subprocess, time, shutil
from pathlib import Path

B = Path('/home/recon/Git/04jones/insightat-branches/feature-fisheye')
W = B / 'pinhole-eval-20261227'
BASE = W / 'baseline-bin'
BIN = W / 'bin'
THREADS = 4
DATASETS = ['eth3d-office', 'eth3d-kicker', 'eth3d-courtyard', 'eth3d-facade',
            'euroc-v1-01', 'euroc-v1-03', 'tum-fr1-xyz']

def save(path, data):
    Path(path).write_text(json.dumps(data, indent=2, ensure_ascii=False) + '\n')

def load(path):
    return json.loads(Path(path).read_text())

def run(out, stage, cmd, check=True, timeout=1800):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    recfile = out / f'{stage}.json'
    if recfile.exists():
        rec = load(recfile)
        if rec['exit_code'] == 0:
            return rec
        if check:
            raise RuntimeError(f'Previous failure: {recfile}')
        return rec
    cmd = [str(x) for x in cmd]
    env = dict(os.environ)
    for k in ['OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'NUMEXPR_NUM_THREADS']:
        env[k] = str(THREADS)
    env['LD_LIBRARY_PATH'] = ':'.join([str(BASE), '/usr/local/cuda-12.8/lib64',
                                      env.get('LD_LIBRARY_PATH', '')])
    print(time.strftime('%H:%M:%S'), 'START', out.parent.name, out.name, stage, flush=True)
    loadavg = os.getloadavg()
    start = time.time()
    with open(out / f'{stage}.log', 'w') as f:
        proc = subprocess.Popen(['/usr/bin/time', '-v', '-o', str(out / f'{stage}.time'),
                                 'nice', '-n', '10', *cmd],
                                stdout=f, stderr=subprocess.STDOUT, env=env,
                                start_new_session=True)
        try:
            rc = proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            import signal
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()
            rc = 124
    rec = dict(command=cmd, exit_code=rc, wall_s=time.time() - start, load_average=loadavg,
               started=time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(start)) + ' UTC+8',
               threads=THREADS)
    tf = out / f'{stage}.time'
    if tf.exists():
        for line in tf.read_text().splitlines():
            line = line.strip()
            if line.startswith('Maximum resident set size'):
                rec['peak_rss_kib'] = int(line.split(':')[1])
                rec['peak_rss_mib'] = rec['peak_rss_kib'] / 1024
            elif line.startswith('User time'):
                rec['user_s'] = float(line.split(':')[1])
            elif line.startswith('System time'):
                rec['system_s'] = float(line.split(':')[1])
    save(recfile, rec)
    print(time.strftime('%H:%M:%S'), 'END', stage, rc, round(rec['wall_s'], 2), 's',
          round(rec.get('peak_rss_mib', 0), 1), 'MiB', flush=True)
    if rc and check:
        print((out / f'{stage}.log').read_text(errors='replace')[-3000:], flush=True)
        raise RuntimeError(f'{out} {stage} failed: {rc}')
    return rec
