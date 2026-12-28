#!/usr/bin/env python3
import copy, csv, gzip, hashlib, json, math, os, shutil, signal, subprocess, sys, threading, time
from pathlib import Path

import cv2
import numpy as np

B = Path('/home/recon/Git/04jones/insightat-branches/feature-fisheye')
R = B/'InsightAT-calibrated-sfm-integration'
E = Path(__file__).resolve().parent
NEW = R/'build'
OLD = B/'pipeline-baseline-b235'

def load(p):
    return json.loads(Path(p).read_text())

def save(p, x):
    p = Path(p)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(x, indent=2, ensure_ascii=False)+'\n')

def public(c, images='.'):
    out = dict(images=images, camera_model=c['camera_model'], width=c['width'], height=c['height'])
    for k in ['fx','fy','cx','cy']:
        out[k] = c[k]
    if c['camera_model'] == 'brown':
        # Internal ContextCapture tangential order is the reverse of OpenCV.
        out['distortion'] = dict(k1=c.get('k1',0), k2=c.get('k2',0), k3=c.get('k3',0),
                                 p1=c.get('p2',0), p2=c.get('p1',0))
    else:
        out['distortion'] = {k:c.get(k,0) for k in ['k1','k2','k3','k4']}
    out['intrinsics_mode'] = 'fixed'
    return out

def prepare():
    sources = {
        'eth3d-office': (B/'pinhole-eval-20261227/eth3d-office', 26),
        'euroc-v1-01': (B/'pinhole-eval-20261227/euroc-v1-01', 40),
        'tumvi-room1': (B/'cuda-bearing-20261227/tumvi-room1', 40),
        'tumvi-room1-wide': (B/'cuda-bearing-20261227/tumvi-room1-wide', 40),
    }
    for name,(src,n) in sources.items():
        d=E/'data'/name
        if (d/'dataset.json').exists():
            continue
        project=load(src/'input/images_all.json')
        images=project['images']
        idx=[round(i*(len(images)-1)/(n-1)) for i in range(n)]
        gt=load(src/'evaluation/ground_truth.json')
        cam=load(src/'calibration.json')[0]
        pc=public(cam)
        if name.endswith('-wide'):
            pc['theta_max']=math.radians(110)
        (d/'images').mkdir(parents=True,exist_ok=True)
        mapping={}
        selected={}
        for i in idx:
            p=Path(images[i]['path'])
            (d/'images'/p.name).symlink_to(p.resolve())
            mapping[p.name]=dict(source=str(p.resolve()),original_index=i)
            if p.name in gt:
                selected[p.name]=gt[p.name]
        save(d/'cameras.json',dict(schema_version=1,cameras=[pc]))
        save(d/'evaluation/ground_truth.json',selected)
        save(d/'dataset.json',dict(name=name,source=str(src),images=n,mapping=mapping))

    d=E/'data/tumvi-mixed'
    if not (d/'dataset.json').exists():
        src=E/'data/tumvi-room1-wide'
        meta=load(src/'dataset.json')
        fish=load(src/'cameras.json')['cameras'][0]
        gt=load(src/'evaluation/ground_truth.json')
        pin=dict(images='pinhole',camera_model='brown',width=640,height=480,
                 fx=320.,fy=320.,cx=319.5,cy=239.5,
                 distortion=dict(k1=-0.08,k2=0.02,k3=0.,p1=0.001,p2=-0.0005),
                 intrinsics_mode='fixed')
        fish=copy.deepcopy(fish); fish['images']='fisheye'
        yy,xx=np.mgrid[0:480,0:640].astype(np.float64)
        K=np.array([[pin['fx'],0,pin['cx']],[0,pin['fy'],pin['cy']],[0,0,1.]])
        ds=pin['distortion']
        dist=np.array([ds['k1'],ds['k2'],ds['p1'],ds['p2'],ds['k3']])
        pts=np.stack([xx.ravel(),yy.ravel()],axis=1).reshape(-1,1,2)
        if hasattr(cv2,'undistortPointsIter'):
            norm=cv2.undistortPointsIter(pts,K,dist,None,None,
                (cv2.TERM_CRITERIA_COUNT|cv2.TERM_CRITERIA_EPS,30,1e-12))
        else:
            norm=cv2.undistortPoints(pts,K,dist)
        norm=norm.reshape(-1,2)
        rays=np.column_stack([norm,np.ones(len(norm))]).reshape(-1,1,3)
        FK=np.array([[fish['fx'],0,fish['cx']],[0,fish['fy'],fish['cy']],[0,0,1.]])
        FD=np.array([fish['distortion'][k] for k in ['k1','k2','k3','k4']])
        uv=cv2.fisheye.projectPoints(rays,np.zeros(3),np.zeros(3),FK,FD)[0].reshape(480,640,2)
        mapping={}
        for i,(name,m) in enumerate(meta['mapping'].items()):
            group='pinhole' if i%2 else 'fisheye'
            (d/'images'/group).mkdir(parents=True,exist_ok=True)
            dst=d/'images'/group/name
            if group=='pinhole':
                im=cv2.imread(m['source'],cv2.IMREAD_UNCHANGED)
                out=cv2.remap(im,uv[:,:,0].astype(np.float32),uv[:,:,1].astype(np.float32),
                              cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT)
                cv2.imwrite(str(dst),out)
            else:
                dst.symlink_to(m['source'])
            mapping[name]=dict(m,group=group)
        save(d/'cameras.json',dict(schema_version=1,cameras=[fish,pin]))
        save(d/'evaluation/ground_truth.json',gt)
        save(d/'dataset.json',dict(name='tumvi-mixed',source=str(src),images=len(mapping),
             description='Alternating TUM-VI frames: even indices retain the original fisheye image; '
                         'odd indices are remapped to a distorted Brown pinhole camera with the same orientation.',
             mapping=mapping))

def env():
    e=dict(os.environ)
    e['LD_LIBRARY_PATH']='/usr/lib/x86_64-linux-gnu/libcudss/12:/usr/local/cuda-12.8/lib64'
    for k in ['OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS']:
        e[k]='4'
    return e

def execute(out,cmd,stage='run',work=None):
    out=Path(out); out.mkdir(parents=True,exist_ok=True)
    work=Path(work) if work else out/'work'
    cmd=[str(x) for x in cmd]
    print(time.strftime('%H:%M:%S'),'START',out.relative_to(E),stage,flush=True)
    samples=[]
    stop=threading.Event()
    start=time.time()
    loadavg=os.getloadavg()
    tf=out/f'{stage}.time'
    with open(out/f'{stage}.stdout','w') as so, open(out/f'{stage}.stderr','w') as se:
        p=subprocess.Popen(['/usr/bin/time','-v','-o',str(tf),*cmd],stdout=so,stderr=se,
                           env=env(),cwd=R,start_new_session=True)
        def sample():
            while not stop.is_set():
                try:
                    r=subprocess.run(['nvidia-smi','--query-compute-apps=pid,used_memory',
                                      '--format=csv,noheader,nounits'],capture_output=True,text=True,timeout=5)
                    total=0
                    for line in r.stdout.splitlines():
                        parts=[x.strip() for x in line.split(',')]
                        if len(parts)==2:
                            try:
                                if os.getpgid(int(parts[0]))==p.pid:
                                    total+=float(parts[1])
                            except (ValueError,ProcessLookupError):
                                pass
                    samples.append(total)
                except Exception:
                    pass
                stop.wait(.5)
        th=threading.Thread(target=sample,daemon=True); th.start()
        try:
            rc=p.wait(timeout=1800)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid,signal.SIGKILL); p.wait(); rc=124
        stop.set(); th.join()
    rec=dict(command=cmd,exit_code=rc,wall_s=time.time()-start,
             started=time.strftime('%Y-%m-%d %H:%M:%S',time.localtime(start))+' UTC+8',
             load_average=loadavg,peak_gpu_mib=max(samples) if samples else None)
    if tf.exists():
        for line in tf.read_text().splitlines():
            line=line.strip()
            if line.startswith('Maximum resident set size'):
                rec['peak_rss_mib']=int(line.split(':')[1])/1024
            elif line.startswith('User time'):
                rec['user_s']=float(line.split(':')[1])
            elif line.startswith('System time'):
                rec['system_s']=float(line.split(':')[1])
    stdout=(out/f'{stage}.stdout').read_text(errors='replace')
    rec['non_event_stdout_lines']=[l for l in stdout.splitlines() if l.strip() and not l.startswith('ISAT_EVENT ')]
    snap=out/f'{stage}-snapshot'
    snap.mkdir(exist_ok=True)
    for rel in ['result.json','pipeline_config.json','sfm_timing.json','images_all.json',
                'incremental_sfm/poses.json','incremental_sfm/final_refinement/report.json',
                'incremental_sfm/final_refinement/checkpoint/checkpoint.json',
                'incremental_tracks/incremental_sfm/poses.json']:
        f=work/rel
        if f.exists():
            dst=snap/rel; dst.parent.mkdir(parents=True,exist_ok=True); shutil.copy2(f,dst)
    for rel in ['incremental_sfm/colmap/sparse/0','incremental_tracks/incremental_sfm/colmap/sparse/0']:
        if (work/rel).exists():
            shutil.copytree(work/rel,snap/rel,dirs_exist_ok=True)
    save(out/f'{stage}.json',rec)
    summary=''
    if (work/'result.json').exists():
        r=load(work/'result.json')
        summary=json.dumps({k:r.get(k) for k in ['status','strategy','geometry_backend','registered_images',
                                                'sparse_points','postprocessing','error']},ensure_ascii=False)
    print(time.strftime('%H:%M:%S'),'END',out.relative_to(E),stage,'exit',rc,
          f"{rec['wall_s']:.1f}s",summary,flush=True)
    if rc:
        print('\n'.join((out/f'{stage}.stderr').read_text(errors='replace').splitlines()[-20:]),flush=True)
    return rec

def full(dataset,variant):
    d=E/'data'/dataset
    out=E/'runs'/dataset/variant
    if (out/'run.json').exists():
        return load(out/'run.json')
    binary=OLD if variant=='baseline' else NEW
    cmd=[binary/'isat_sfm','-i',d/'images','-w',out/'work',
         '--io-threads','4','--ba-threads','4','--random-seed','1','--exhaustive-match']
    cal=['--camera',d/'cameras.json']
    variants={
        'baseline':[],
        'default':[],
        'default-on':['--refine','on'],
        'default-record':['--refine','record'],
        'default-reregister':['--final-reregistration','on'],
        'default-refine':['--high-precision-refinement','on'],
        'calibrated':cal,
        'calibrated-off':cal+['--refine','off'],
        'calibrated-cpu':cal+['--geometry-backend','cpu'],
        'calibrated-legacy-cuda':cal+['--geometry-backend','legacy-cuda'],
    }
    if variant in ['baseline-fisheye','legacy-fisheye']:
        c=load(d/'cameras.json')['cameras'][0]
        legacy=dict(camera_model='opencv_fisheye',width=c['width'],height=c['height'],
                    fx=c['fx'],fy=c['fy'],cx=c['cx'],cy=c['cy'],**c['distortion'])
        if 'theta_max' in c: legacy['theta_max']=c['theta_max']
        save(d/'legacy-fisheye.json',legacy)
        cmd += ['--camera-model','opencv_fisheye','--from-k',d/'legacy-fisheye.json']
        binary=OLD if variant=='baseline-fisheye' else NEW
        cmd[0]=binary/'isat_sfm'
    else:
        cmd += variants[variant]
    return execute(out,cmd)

if __name__=='__main__':
    if sys.argv[1]=='prepare':
        prepare()
    else:
        for arg in sys.argv[1:]:
            dataset,variant=arg.split(':')
            full(dataset,variant)
