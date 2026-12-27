#!/usr/bin/env python3
import os, subprocess, shlex, shutil, sys
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor

B = Path('/home/recon/Git/04jones/insightat-branches/feature-fisheye')
OLD = B/'InsightAT'
NEW = B/'InsightAT-cuda-bearing'
OB = OLD/'build'
PREV = B/'pinhole-eval-20261227'/'bin'
OUT = B/'cuda-bearing-20261227'/'bin'
OUT.mkdir(exist_ok=True)

units = {
 'calibrated_pinhole_geometry': ('src/algorithm/modules/sfm/calibrated_pinhole_geometry.cpp','src/algorithm/CMakeFiles/InsightATAlgorithm.dir'),
}
for t in ['isat_geo','isat_geo_cuda','isat_tracks','isat_sfm','isat_retrieval_match']:
    units[t] = (f'src/cli/{t}.cpp', f'src/cli/CMakeFiles/{t}.dir')
test = NEW/'src/algorithm/modules/sfm/calibrated_pinhole_geometry_test.cpp'
if test.exists():
    units['test_calibrated_pinhole_geometry'] = (
        'src/algorithm/modules/sfm/calibrated_pinhole_geometry_test.cpp',
        'src/algorithm/CMakeFiles/test_calibrated_fisheye_geometry.dir')

units['test_cuda_bearing_ransac'] = (
 'src/algorithm/modules/sfm/cuda_bearing_ransac_test.cpp',
 'src/algorithm/CMakeFiles/test_calibrated_fisheye_geometry.dir')

def remap(s):
    s = s.replace(str(OB), '@@BUILD@@')
    s = s.replace(str(OLD)+'/', str(NEW)+'/')
    return s.replace('@@BUILD@@', str(OB))

def compile_one(name):
    src, d = units[name]
    flags=[]
    for line in (OB/d/'flags.make').read_text().splitlines():
        if line.startswith(('CXX_DEFINES','CXX_INCLUDES','CXX_FLAGS')):
            flags += shlex.split(remap(line.split('=',1)[1]))
    cmd=['nice','-n','10','/usr/bin/c++',*flags,'-fopenmp','-c',str(NEW/src),'-o',str(OUT/(name+'.o'))]
    print('compile',name,flush=True)
    r=subprocess.run(cmd,cwd=OUT,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    (OUT/(name+'.compile.log')).write_text(r.stdout)
    print(r.stdout,flush=True)
    if r.returncode:
        raise RuntimeError(name)
    print('compiled',name,flush=True)

cuda_src = NEW/'src/algorithm/modules/geometry/cuda_bearing_ransac.cu'
cuda_obj = OUT/'cuda_bearing_ransac.cu.o'
if (not cuda_obj.exists() or cuda_obj.stat().st_mtime < cuda_src.stat().st_mtime or
    cuda_obj.stat().st_mtime < cuda_src.with_suffix('.h').stat().st_mtime):
    print('compile cuda_bearing_ransac', flush=True)
    rr = subprocess.run(['nice','-n','10','/usr/local/cuda-12.8/bin/nvcc','-O3','-DNDEBUG',
        '-std=c++17','-arch=sm_86','-Xptxas=-v','-c',str(cuda_src),'-o',str(cuda_obj)],
        text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    (OUT/'cuda_bearing_ransac.compile.log').write_text(rr.stdout)
    print(rr.stdout,flush=True)
    if rr.returncode: sys.exit(rr.returncode)

selected = [] if sys.argv[1:] == ['--link-only'] else (sys.argv[1:] or list(units))
errors=[]
with ThreadPoolExecutor(4) as ex:
    fs=[ex.submit(compile_one,n) for n in selected]
    for f in fs:
        try: f.result()
        except Exception as e: errors.append(str(e))
if errors:
    sys.exit('failed: '+', '.join(errors))

shutil.copy2(PREV/'libInsightATAlgorithm.a', OUT/'libInsightATAlgorithm.a')
shutil.copy2(OUT/'calibrated_pinhole_geometry.o', OUT/'calibrated_pinhole_geometry.cpp.o')
subprocess.run(['ar','r',str(OUT/'libInsightATAlgorithm.a'),str(OUT/'calibrated_pinhole_geometry.cpp.o')],check=True)
subprocess.run(['ranlib',str(OUT/'libInsightATAlgorithm.a')],check=True)

for target,(src,d) in units.items():
    if target=='calibrated_pinhole_geometry' or not (OUT/(target+'.o')).exists():
        continue
    cwd=(OB/d/'..'/'..').resolve()
    args=shlex.split((OB/d/'link.txt').read_text())
    out=[]
    i=0
    while i<len(args):
        a=args[i]
        if a=='-o':
            out += ['-o',str(OUT/target)]; i+=2; continue
        if not a.startswith('-') and (a.endswith('.o') or a.endswith('.a') or '.so' in a):
            p=(cwd/a).resolve()
            if a.endswith('.cpp.o') and (target in a or target in ('test_calibrated_pinhole_geometry','test_cuda_bearing_ransac')):
                a=str(OUT/(target+'.o'))
            elif p==OB/'libInsightATAlgorithm.a':
                a=str(OUT/'libInsightATAlgorithm.a')
            else:
                a=str(p)
        out.append(a); i+=1
    if target in ('isat_geo_cuda','test_cuda_bearing_ransac'):
        idx = out.index('-o') + 2
        out[idx:idx] = [str(cuda_obj), '-L/usr/local/cuda-12.8/lib64', '-lcudart']
    print('link',target,flush=True)
    subprocess.run(['nice','-n','10',*out],cwd=OUT,check=True)

for base in [B/'pinhole-calibrated-20261227'/'bin', PREV, B/'pinhole-eval-20261227'/'baseline-bin']:
    for p in base.iterdir():
        dst=OUT/p.name
        if not dst.exists() and (p.name.startswith('isat_') or p.name.startswith('lib') and p.suffix=='.so' or p.name=='data'):
            dst.symlink_to(p)
print('done')
