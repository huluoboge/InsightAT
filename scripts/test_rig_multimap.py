"""Shuffled captures with repeated IDs, a missing slot and two independent scenes."""
import json
from pathlib import Path
import sys
import tempfile

try:
    import cv2
    import numpy as np
except ImportError:
    sys.exit(77)

from rig_multimap import reconstruct

cv2.setNumThreads(2)
rng = np.random.default_rng(83)
camera = dict(camera_model="brown", width=320, height=240, fx=240, fy=240, cx=160, cy=120)
table, rigs = {}, []
for rig in ("a", "b"):
    slots = []
    for slot in range(2):
        table[rig, str(slot)] = camera
        slots.append(dict(id=str(slot), q_body_to_sensor_xyzw=[0, 0, 0, 1],
                          center_in_body_m=[.1*slot, 0, 0]))
    rigs.append(dict(id=rig, slots=slots))

with tempfile.TemporaryDirectory() as tmp:
    work = Path(tmp)
    (work / "rig").mkdir()
    (work / "result.json").write_text('{"artifacts":{}}')
    rows = []
    for scene in range(2):
        texture = rng.integers(0, 256, (240, 420), dtype=np.uint8)
        for frame in range(3):
            for slot in range(2):
                if frame == 2 and slot == 1:
                    continue
                offset = frame*8 + slot*10
                path = work / f"{len(rows)}.png"
                assert cv2.imwrite(str(path), texture[:, offset:offset+320])
                rows.append(dict(session_id=str(scene), rig_id="aba"[frame],
                                 group_id=str(frame//2), slot_id=str(slot), timestamp_ns="",
                                 status="imported", path=str(path), image_index=len(rows)))
    rows.append(dict(rows[0], group_id="missing", status="missing"))
    rng.shuffle(rows)
    reconstruct(work, Path(sys.argv[1]), dict(rigs=rigs), table, rows)
    report = json.loads((work / "rig/components.json").read_text())
    assert report["solved"] == 6 and len(report["maps"]) == 2
    assert [g["group_id"] for g in report["unresolved"]] == ["missing"]
    for item in report["maps"]:
        poses = json.loads((work / item["path"] / "body_poses.json").read_text())["poses"]
        assert len({p["session_id"] for p in poses}) == 1
        np.testing.assert_allclose(sorted(p["C"][0] for p in poses), [0, .08, .16], atol=.002)

    # Coincident cameras cannot supply scale even with identical scene texture.
    for rig in rigs:
        rig["slots"][1]["center_in_body_m"] = [0, 0, 0]
    try:
        reconstruct(work, Path(sys.argv[1]), dict(rigs=rigs), table, rows)
    except ValueError as error:
        assert "no verified metric maps" in str(error)
    else:
        raise AssertionError("zero baseline declared metric")
