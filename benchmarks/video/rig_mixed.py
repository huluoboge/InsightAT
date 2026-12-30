"""Prepare an unordered TUM-VI room1 + EuRoC V1_01_easy rig fixture from P1 inputs."""
import argparse
import csv
import json
import random
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
for name in ("tum", "euroc", "output"):
    parser.add_argument(name, type=Path)
parser.add_argument("--drop-right", type=float, default=0, help="fraction removed per session")
args = parser.parse_args()
if not 0 <= args.drop_right <= 1:
    parser.error("--drop-right must be in [0,1]")
doc = dict(schema_version=1, cameras=[], rigs=[])
rows = []
for folder, begin, count in [(args.tum, 180, 24), (args.euroc, 320, 48)]:
    source = json.loads((folder / "rigs.json").read_text())
    rig, = source["rigs"]
    for camera in source["cameras"]:
        camera["id"] = rig["id"] + camera["id"]
        doc["cameras"].append(camera)
    for slot in rig["slots"]:
        slot["camera_id"] = rig["id"] + slot["camera_id"]
    doc["rigs"].append(rig)
    if folder == args.tum:
        doc["rigs"].append(dict(rig, id="second"))
    with (folder / "captures.csv").open() as stream:
        records = list(csv.DictReader(stream))
    selected = sorted({r["group_id"] for r in records})[begin:begin+5*count:5]
    for row in records:
        if row["group_id"] not in selected:
            continue
        i = selected.index(row["group_id"])
        if folder == args.tum:
            if i == 7 and row["slot_id"] == "cam1":
                continue
            if i % 3 == 1:
                row["rig_id"] = "second"
            row["session_id"] = "abc"[i % 3]
        row["timestamp_ns"] = ""
        rows.append(row)
random.Random(42).shuffle(rows)
rng = random.Random(19)
for session in sorted({r["session_id"] for r in rows}):
    right = sorted((r for r in rows if r["session_id"] == session and r["slot_id"] == "cam1"),
                   key=lambda r: r["group_id"])
    for row in rng.sample(right, int(len(right)*args.drop_right)):
        rows.remove(row)
args.output.mkdir(parents=True, exist_ok=True)
(args.output / "rigs.json").write_text(json.dumps(doc))
with (args.output / "captures.csv").open("w") as stream:
    writer = csv.DictWriter(stream, list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
