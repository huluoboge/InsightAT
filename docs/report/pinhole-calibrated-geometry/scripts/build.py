#!/usr/bin/env python3
import os, subprocess, shlex, shutil, sys
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor

B = Path('/home/recon/Git/04jones/insightat-branches/feature-fisheye')
OLD = B/'InsightAT'
NEW = B/'InsightAT-pinhole-calibrated'
OB = OLD/'build'
PREV = B/'pinhole-eval-20261227'/'bin'
OUT = B/'pinhole-calibrated-20261227'/'bin'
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
            if a.endswith('.cpp.o') and (target in a or target=='test_calibrated_pinhole_geometry'):
                a=str(OUT/(target+'.o'))
            elif p==OB/'libInsightATAlgorithm.a':
                a=str(OUT/'libInsightATAlgorithm.a')
            else:
                a=str(p)
        out.append(a); i+=1
    print('link',target,flush=True)
    subprocess.run(['nice','-n','10',*out],cwd=OUT,check=True)

for base in [PREV, B/'pinhole-eval-20261227'/'baseline-bin']:
    for p in base.iterdir():
        dst=OUT/p.name
        if not dst.exists() and (p.name.startswith('isat_') or p.name.startswith('lib') and p.suffix=='.so' or p.name=='data'):
            dst.symlink_to(p)
print('done')
