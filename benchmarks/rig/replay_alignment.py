"""Inject known scales into a disposable two-slot camera pose export."""
from pathlib import Path
import csv
import json
import sys

import numpy as np
from rig_align import run
w = Path(sys.argv[1])
poses=json.loads((w/'rig/camera_poses.json').read_text())['poses']
rows = {int(r["image_index"]): r for r in csv.DictReader((w/"rig/captures.csv").open())
        if r["image_index"]}
maps=[]
for slot,scale in [(0,2),(1,3)]:
    path = w / 'rig' / f'replay-slot-{slot}.json'
    subset=[]
    for p in poses:
        if int(rows[p['image_index']]['camera_index']) != slot:
            continue
        p['C']=((np.array(p['C'])-slot)/scale).tolist()
        subset.append(p)
    path.write_text(json.dumps(dict(poses=subset)))
    maps.append([path])
r=run(w,maps)
print({k:v for k,v in r.items() if k not in ('poses','maps','transforms')})
print([p['scale'] for p in r.get('transforms',[])])
