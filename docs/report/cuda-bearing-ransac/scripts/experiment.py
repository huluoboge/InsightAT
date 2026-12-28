#!/usr/bin/env python3
import ctypes as c
import json
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

sys.dont_write_bytecode = True
B = Path('/home/recon/Git/04jones/insightat-branches/feature-fisheye')
W = B/'cuda-bearing-20261227'
BIN = W/'bin'
THREADS = 4
DATASETS = ['euroc-v1-01', 'euroc-v1-03', 'tumvi-room1', 'tumvi-room1-wide', 'tumvi-room4-wide', 'tumvi-room1-rear']

def load(p):
    return json.loads(Path(p).read_text())

def save(p, x):
    Path(p).write_text(json.dumps(x, indent=2, ensure_ascii=False) + '\n')

class ProcessInfo(c.Structure):
    _fields_ = [('pid', c.c_uint), ('used', c.c_ulonglong), ('gi', c.c_uint), ('ci', c.c_uint)]

class GpuMonitor:
    def __init__(self):
        self.nv = c.CDLL('libnvidia-ml.so.1')
        if self.nv.nvmlInit_v2() != 0:
            raise RuntimeError('NVML initialization failed')
        self.h = c.c_void_p()
        if self.nv.nvmlDeviceGetHandleByIndex_v2(0, c.byref(self.h)) != 0:
            raise RuntimeError('NVML device unavailable')

    def memory(self, group):
        count = c.c_uint(128)
        arr = (ProcessInfo*128)()
        rc = self.nv.nvmlDeviceGetComputeRunningProcesses_v2(self.h, c.byref(count), arr)
        if rc != 0:
            return None
        total = 0
        for i in range(count.value):
            try:
                if os.getpgid(arr[i].pid) == group:
                    total += arr[i].used
            except ProcessLookupError:
                pass
        return total

GPU = None

def run(out, stage, cmd, check=True, timeout=1800):
    global GPU
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    recfile = out/f'{stage}.json'
    if recfile.exists():
        rec = load(recfile)
        if rec['exit_code'] == 0 or not check:
            return rec
        raise RuntimeError(f'Previous failure: {recfile}')
    if GPU is None:
        GPU = GpuMonitor()
    cmd = [str(x) for x in cmd]
    env = dict(os.environ)
    for k in ['OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'NUMEXPR_NUM_THREADS']:
        env[k] = str(THREADS)
    env['LD_LIBRARY_PATH'] = ':'.join([str(BIN), '/usr/local/cuda-12.8/lib64',
                                      env.get('LD_LIBRARY_PATH', '')])
    print(time.strftime('%H:%M:%S'), 'START', out, stage, flush=True)
    loadavg = os.getloadavg()
    peak = [0]
    samples = [0]
    stop = threading.Event()
    start = time.time()
    with open(out/f'{stage}.log', 'w') as f:
        proc = subprocess.Popen(['/usr/bin/time', '-v', '-o', str(out/f'{stage}.time'),
                                 'nice', '-n', '10', *cmd],
                                stdout=f, stderr=subprocess.STDOUT, env=env,
                                start_new_session=True)
        def monitor():
            while not stop.is_set():
                value = GPU.memory(proc.pid)
                if value is not None:
                    peak[0] = max(peak[0], value)
                    samples[0] += 1
                stop.wait(.01)
        thread = threading.Thread(target=monitor)
        thread.start()
        try:
            rc = proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()
            rc = 124
        wall = time.time()-start
        stop.set()
        thread.join()
    rec = dict(command=cmd, exit_code=rc, wall_s=wall, load_average=loadavg,
               started=time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(start))+' UTC+8',
               threads=THREADS, peak_gpu_mib=peak[0]/1024**2, gpu_samples=samples[0])
    tf = out/f'{stage}.time'
    if tf.exists():
        for line in tf.read_text().splitlines():
            line = line.strip()
            if line.startswith('Maximum resident set size'):
                rec['peak_rss_kib'] = int(line.split(':')[1])
                rec['peak_rss_mib'] = rec['peak_rss_kib']/1024
            elif line.startswith('User time'):
                rec['user_s'] = float(line.split(':')[1])
            elif line.startswith('System time'):
                rec['system_s'] = float(line.split(':')[1])
    save(recfile, rec)
    print(time.strftime('%H:%M:%S'), 'END', stage, rc, round(wall, 2), 's',
          round(rec.get('peak_rss_mib', 0), 1), 'MiB RAM',
          round(rec['peak_gpu_mib'], 1), 'MiB GPU', flush=True)
    if rc and check:
        print((out/f'{stage}.log').read_text(errors='replace')[-3000:], flush=True)
        raise RuntimeError(f'{out} {stage} failed: {rc}')
    return rec

def event(path, kind):
    found = {}
    if Path(path).exists():
        for line in Path(path).read_text(errors='replace').splitlines():
            if line.startswith('ISAT_EVENT '):
                try:
                    e = json.loads(line[len('ISAT_EVENT '):])
                except json.JSONDecodeError:
                    continue
                if e.get('type') == kind:
                    found = e.get('data', {})
    return found

def is_fisheye(name):
    return name.startswith('tumvi')

def methods(name):
    return ['cpu', 'cuda', 'bearing-cuda'] if is_fisheye(name) else [
        'cpu', 'cuda', 'bearing-cuda', 'default-cpu']

def geometry_cmd(name, out, method, threshold, binary=BIN):
    inp = W/name/'input'
    cuda = method in ('cuda', 'bearing-cuda')
    cmd = [binary/('isat_geo_cuda' if cuda else 'isat_geo'),
           '-i', inp/'match/pairs_matched.json', '-m', inp/'match', '-o', out,
           '-l', inp/'images_all.json', '-t', str(threshold), '--min-inliers', '10',
           '-j', str(THREADS), '-n', '2000']
    if not cuda:
        cmd += ['--backend', 'poselib', '--estimate-h', '--twoview']
        if is_fisheye(name):
            cmd += ['--camera-model', 'opencv_fisheye']
        elif method == 'cpu':
            cmd += ['--calibrated-pinhole']
    if method == 'bearing-cuda':
        cmd += ['--bearing-cuda']
    return cmd

def tracks_cmd(name, out, method, binary=BIN):
    inp = W/name/'input'
    geo = out/'geo'
    cmd = [binary/'isat_tracks', '-i', geo/'pairs.json', '-m', inp/'match', '-g', geo,
           '-l', inp/'images_all.json', '-o', out/'tracks.isat_tracks',
           '--min-track-length', '2', '--num-threads', str(THREADS),
           '--hierarchical-uf', '-v']
    if not is_fisheye(name):
        cmd += ['--pinhole-direct-match']
        if method == 'cpu':
            cmd += ['--calibrated-pinhole']
    if method == 'bearing-cuda':
        cmd += ['--bearing-cuda']
    return cmd

def sfm_cmd(name, out, geo, tracks, extra, binary=BIN):
    (out/'sfm').mkdir(parents=True, exist_ok=True)
    inp = W/name/'input'
    cmd = [binary/'isat_incremental_sfm', '-t', tracks, '-p', inp/'images_all.json',
           '-m', geo/'pairs.json', '-g', geo, '-f', inp/'feat', '-o', out/'sfm',
           '--fix-intrinsics', '--ba-threads', str(THREADS), '--random-seed', '1', '-v',
           '--track-mode', 'prebuilt', '--logical-tracks']
    if is_fisheye(name):
        cmd += ['--init-min-inliers', '100', '--init-max-forward-motion', '0.95',
                '--init-min-angle-deg', '2', '--init-min-median-angle-deg', '20',
                '--resection-min-inliers', '30', '--weak-image-recovery', 'off']
    else:
        cmd += ['--pinhole-direct-match']
    return cmd + extra

def one(name, method, threshold):
    out = W/name/f'{method}-{threshold}'
    geo = out/'geo'
    geo.mkdir(parents=True, exist_ok=True)
    run(out, 'geo', geometry_cmd(name, geo, method, threshold))
    if run(out, 'tracks', tracks_cmd(name, out, method), check=False)['exit_code']:
        return
    tr = out/'tracks.isat_tracks'
    saved = run(out, 'sfm', sfm_cmd(name, out, geo, tr, [
        '--final-refinement-save', out/'checkpoint',
        '--final-refinement-stop-after-save', 'on']), check=False)
    if saved['exit_code'] == 0 and (out/'checkpoint').exists():
        final = out/'final'
        run(final, 'sfm', sfm_cmd(name, final, geo, tr, [
            '--final-refinement-resume', out/'checkpoint',
            '--final-reregistration', 'on', '--high-precision-refinement', 'on']), check=False)

def repeats():
    # Repeat geometry only, reversing order on alternate repetitions.
    for name in DATASETS:
        for rep in range(1, 4):
            order = methods(name)
            if rep % 2 == 0:
                order = list(reversed(order))
            for method in order:
                out = W/'repeats'/name/f'{method}-{rep}'
                geo = out/'geo'
                geo.mkdir(parents=True, exist_ok=True)
                run(out, 'geo', geometry_cmd(name, geo, method, 16))

if __name__ == '__main__':
    args = sys.argv[1:]
    if args and args[0] == 'one':
        one(args[1], args[2], int(args[3]))
    elif args and args[0] == 'repeats':
        repeats()
    else:
        for name in args or DATASETS:
            for threshold in [16, 4]:
                for method in methods(name):
                    try:
                        one(name, method, threshold)
                    except Exception:
                        import traceback
                        traceback.print_exc()
        print('ALL DONE', flush=True)
