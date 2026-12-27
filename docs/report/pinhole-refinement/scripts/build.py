#!/usr/bin/env python3
import os, subprocess, shlex, shutil, sys
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor

B = Path('/home/recon/Git/04jones/insightat-branches/feature-fisheye')
OLD = B/'InsightAT'
NEW = B/'InsightAT-pinhole-eval'
OB = OLD/'build'
OUT = B/'pinhole-eval-20261227'/'bin'
OUT.mkdir(exist_ok=True)

units = {
 'incremental_sfm_pipeline': ('src/algorithm/modules/sfm/incremental_sfm_pipeline.cpp','src/algorithm/CMakeFiles/InsightATAlgorithm.dir'),
 'fisheye_final_refinement': ('src/algorithm/modules/sfm/fisheye_final_refinement.cpp','src/algorithm/CMakeFiles/InsightATAlgorithm.dir'),
 'isat_incremental_sfm': ('src/cli/isat_incremental_sfm.cpp','src/cli/CMakeFiles/isat_incremental_sfm.dir'),
 'isat_tracks': ('src/cli/isat_tracks.cpp','src/cli/CMakeFiles/isat_tracks.dir'),
 'test_fisheye_final_refinement': ('src/algorithm/modules/sfm/test_fisheye_final_refinement.cpp','src/algorithm/CMakeFiles/test_fisheye_final_refinement.dir'),
}
selected = [] if sys.argv[1:] == ['--link-only'] else (sys.argv[1:] or list(units))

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
    if r.returncode:
        print(r.stdout,flush=True)
        raise RuntimeError(name)
    print('compiled',name,flush=True)

with ThreadPoolExecutor(4) as ex:
    list(ex.map(compile_one, selected))

shutil.copy2(OB/'libInsightATAlgorithm.a', OUT/'libInsightATAlgorithm.a')
for name in ['incremental_sfm_pipeline','fisheye_final_refinement']:
    shutil.copy2(OUT/(name+'.o'), OUT/(name+'.cpp.o'))
subprocess.run(['ar','r',str(OUT/'libInsightATAlgorithm.a'),str(OUT/'incremental_sfm_pipeline.cpp.o'),str(OUT/'fisheye_final_refinement.cpp.o')],check=True)
subprocess.run(['ranlib',str(OUT/'libInsightATAlgorithm.a')],check=True)

for target in ['isat_incremental_sfm','isat_tracks','test_fisheye_final_refinement']:
    src,d=units[target]
    cwd=OB/d/'..'/'..'
    cwd=cwd.resolve()
    args=shlex.split((OB/d/'link.txt').read_text())
    out=[]
    i=0
    while i<len(args):
        a=args[i]
        if a=='-o':
            out += ['-o',str(OUT/target)]; i+=2; continue
        if not a.startswith('-') and (a.endswith('.o') or a.endswith('.a') or '.so' in a):
            p=(cwd/a).resolve()
            if a.endswith('/'+target+'.cpp.o'):
                a=str(OUT/(target+'.o'))
            elif p==OB/'libInsightATAlgorithm.a':
                a=str(OUT/'libInsightATAlgorithm.a')
            else:
                a=str(p)
        out.append(a); i+=1
    print('link',target,flush=True)
    subprocess.run(['nice','-n','10',*out],cwd=OUT,check=True)
print('done')
