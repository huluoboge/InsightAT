"""Check timestamp rounding at the reference boundaries without interpolating gaps."""
import json
from pathlib import Path
import sys
import tempfile

try:
    import cv2
    import numpy as np
    import yaml
except ImportError:
    sys.exit(77)

from rig_truth import evaluate
from imu_truth import evaluate as evaluate_imu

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

# Camera orientation and lever arm both matter when scoring at the IMU origin.
with tempfile.TemporaryDirectory() as tmp:
    work = Path(tmp)
    for child in ("video", "imu", "dso"):
        (work / child).mkdir()
    mount = np.eye(4)
    mount[:3, :3] = cv2.Rodrigues(np.array([.4, .2, -.3]))[0]
    mount[:3, 3] = [.12, .03, -.05]
    (work / "dso/camchain.yaml").write_text(yaml.safe_dump(
        dict(cam0=dict(T_cam_imu=np.linalg.inv(mount).tolist()))))
    poses, rows = [], []
    for i in range(6):
        t = i*50000000
        a = i*.25
        r = cv2.Rodrigues(np.array([0., 0., a]))[0]
        rows.append(f"{t},{i},{a*a},0,{np.cos(a/2)},0,0,{np.sin(a/2)}")
        poses.append(dict(frame=i, timestamp_ns=t, status="solved",
                          C=([i, a*a, 0]+r @ mount[:3, 3]).tolist(),
                          R=(r @ mount[:3, :3]).T.ravel().tolist()))
    reference = work / "reference.csv"
    reference.write_text("\n".join(rows))
    (work / "video/poses.json").write_text(json.dumps(dict(frames=poses)))
    summary = dict(offset_ns=500000, clock_correction_ns=500000)
    (work / "imu/joint.json").write_text(json.dumps(dict(
        frame="camera", summary=summary, poses=poses)))
    metrics = evaluate_imu(work, work, tight=True, reference=reference)
    for key in ("fused_metric", "fused_body_metric"):
        assert metrics[key]["count"] == 6 and metrics[key]["rmse_mm"] < 1e-6
        assert metrics[key]["rmse_deg"] < 1e-5
