#!/usr/bin/env python3
# Offline mocap consistency breakdown for the four tested sequences.
# Requires the original track stores and the evaluation scripts saved in the archives.
import sys, json, struct, tempfile, subprocess, os
sys.dont_write_bytecode=True
from pathlib import Path
import numpy as np
B=Path('/home/recon/Git/04jones/insightat-branches/feature-fisheye')
sys.path.insert(0,str(B/'dual-track-out-20261226/eval'))
import evaluate as E

def count(x): return int(np.sum(x))
allout={}
sys.path.insert(0,str(B/'fisheye-generalization-20261227'))
from evaluation import make_reference
for k in [1,2,4,6]:
 if k in [1,2]:
  d=dict(np.load(B/f'dual-track-out-20261226/eval/reference{k}.npz'))
  pairs=[('before',B/f'dual-track-out-20261226/room{k}-full-A'),('after',B/f'fisheye-final-refinement-20261227/room{k}-combined')]
 else:
  r=B/f'fisheye-generalization-20261227/room{k}'
  d=make_reference(r/'input/images_all.json',r/'mocap.csv',r/'camchain.yaml')
  pairs=[('before',r/'baseline'),('after',r/'combined')]
 E.REF[k]=d
 data={}
 for label,base in pairs:
  E.path_of=lambda name,kk,base=base:base
  reg,C,R,cam=E.poses('',k)
  meta,arr=E.idc(base/'sfm/tracks.isat_tracks')
  off=np.asarray(arr['track_obs_offset']).astype(np.int64); nt=len(off)-1
  tid=np.repeat(np.arange(nt),np.diff(off))
  im=np.asarray(arr['obs_image_index']).astype(np.int64)
  tf=np.asarray(arr['track_flags']); of=np.asarray(arr['obs_flags'])
  valid=((tf[tid]&1)>0)&((tf[tid]&4)>0)&((of&1)>0)&reg[im]
  tid,im=tid[valid],im[valid]
  feat=np.asarray(arr['obs_feature_id']).astype(np.int64)[valid]
  uv=np.stack([arr['obs_u'][valid],arr['obs_v'][valid]],1).astype(float)
  keep=d['keep']
  Rg=np.tile(np.eye(3),(len(reg),1,1)); Rg[keep]=d['gt_cam'][keep].transpose(0,2,1)
  Cg=np.nan_to_num(d['ref'])
  rays=E.unproject(uv,cam)
  bw=np.einsum('nji,nj->ni',Rg[im],rays)
  n=len(tid)
  with tempfile.TemporaryDirectory() as tmp:
   inp,out=Path(tmp)/'in',Path(tmp)/'out'
   with open(inp,'wb') as f:
    f.write(struct.pack('<iii',n,nt,len(reg)))
    f.write(np.array([cam[x] for x in ['fx','fy','cx','cy','k1','k2','k3','k4']],np.float64).tobytes())
    for v,dt in [(tid,np.int32),(im,np.int32),(uv,np.float64),(bw,np.float64),(Cg,np.float64),(Rg,np.float64),(keep,np.uint8),(np.ones(n),np.uint8),(tid,np.int32)]:
     f.write(np.ascontiguousarray(v,dtype=dt).tobytes())
    subprocess.run(['nice','-n','15',str(B/'dual-track-out-20261226/eval/decomp'),str(inp),str(out),'initial'],check=True,env=dict(os.environ,OMP_NUM_THREADS='2'))
   lab=np.frombuffer(out.read_bytes(),np.int16,n).copy()
  q=keep[im]
  lens=np.bincount(tid,minlength=nt)
  mlens=np.bincount(tid[q],minlength=nt)
  X=np.asarray(arr['track_xyz'],float)[tid]
  err=np.empty(n)
  for s in range(0,n,200000):
   sl=slice(s,min(n,s+200000))
   pc=np.einsum('nij,nj->ni',R[im[sl]],X[sl]-C[im[sl]])
   err[sl]=np.linalg.norm(E.project(pc,cam)-uv[sl],axis=1)
  cats=dict(primary=lab==0,secondary=(lab>0)&(lab<1000),low_parallax=lab>=1000,unexplained=lab==-2)
  o=dict(total=n,evaluated=count(q),excluded=count(~q))
  for name,m in cats.items():
   m=m&q
   o[name]=dict(count=count(m),fraction=float(m.sum()/q.sum()),
      mocap_track_lt3=count(m&(mlens[tid]<3)),
      mocap_track_ge3=count(m&(mlens[tid]>=3)),
      final_track_2=count(m&(lens[tid]==2)),
      sfm_reproj_le4=count(m&(err<=4)),
      sfm_reproj_gt4=count(m&(err>4)),
      sfm_reproj_median=float(np.nanmedian(err[m])) if m.any() else None)
  o['by_final_track_length']={}
  for group,gm in [('two_view',lens[tid]==2),('three_or_more',lens[tid]>=3),('one',lens[tid]==1)]:
   gm=gm&q
   o['by_final_track_length'][group]=dict(total=count(gm),**{name:count(gm&m) for name,m in cats.items()})
  o['mocap_track_ge3']=dict(total=count(q&(mlens[tid]>=3)),
      primary=count(q&(mlens[tid]>=3)&(lab==0)),
      unexplained=count(q&(mlens[tid]>=3)&(lab==-2)))
  allout[f'room{k}-{label}']=o
  print(k,label,json.dumps(o),flush=True)
  data[label]=(im[q]*100000+feat[q],lab[q])

 kb,lb=data['before']; ka,la=data['after']
 _,ib=np.unique(kb,return_index=True); _,ia=np.unique(ka,return_index=True)
 kb,lb=kb[ib],lb[ib]; ka,la=ka[ia],la[ia]
 _,i,j=np.intersect1d(kb,ka,assume_unique=True,return_indices=True)
 new=~np.isin(ka,kb,assume_unique=True)
 removed=~np.isin(kb,ka,assume_unique=True)
 def dist(l):
  return dict(total=len(l),primary=count(l==0),secondary=count((l>0)&(l<1000)),low_parallax=count(l>=1000),unexplained=count(l==-2))
 trans=dict(common_before=dist(lb[i]),common_after=dist(la[j]),new=dist(la[new]),removed=dist(lb[removed]))
 allout[f'room{k}-transitions']=trans
 print(k,'transitions',json.dumps(trans),flush=True)
(Path(__file__).resolve().parent/'consistency-breakdown.json').write_text(json.dumps(allout,indent=2))
