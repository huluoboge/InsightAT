"""Check timestamp rounding at the reference boundaries without interpolating gaps."""
import json
from pathlib import Path
import sys
import tempfile

try:
    import cv2
    import numpy as np
except ImportError:
    sys.exit(77)

from rig_truth import evaluate

with tempfile.TemporaryDirectory() as tmp:
    work = Path(tmp)
    (work / "rig").mkdir()
    start = 1403715273262142976
    reference = work / "reference.csv"
    rows, poses = [], []
    for i, (x, y) in enumerate(((0, 0), (1, 0), (0, 1), (1, 1))):
        t = start + (i*50000000 if i < 3 else 1000000000)
        rows.append(f"{t},{x},{y},0,1,0,0,0")
        poses.append(dict(group_id=t+(-256, 0, 256, 256)[i], C=[x, y, 0], R=np.eye(3).ravel().tolist()))
    poses.append(dict(group_id=start+25000000, C=[99]*3, R=np.eye(3).ravel().tolist()))
    reference.write_text("\n".join(rows))
    (work / "rig/body_poses.json").write_text(json.dumps(dict(summary={}, poses=poses)))
    result = evaluate(work, work, reference=reference)
    assert result["metric"]["count"] == 4 and result["metric"]["rmse_mm"] < 1e-6
    assert result["reference_csv"] == str(reference)
    one = result["metric"]["relative"]["1s"]
    assert one["count"] == 1 and one["rmse_mm"] == 0
    assert result["metric"]["relative"]["10s"]["count"] == 0
