"""Isolate two visits in one scene.py retrieval run and verify actual track merging."""
import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
from isat_report import _read_idc_blobs


def tracks(binary, work, pairs):
    with tempfile.TemporaryDirectory() as temp:
        source = Path(temp) / "pairs.json"
        output = Path(temp) / "subset.isat_tracks"
        source.write_text(json.dumps(dict(pairs=pairs)))
        subprocess.run([binary, "-i", source, "-o", output, "-m", work / "match",
                        "-g", work / "geo", "-l", work / "images_all.json",
                        "--calibrated-tracks", "--min-track-length", "2"],
                       check=True, stdout=subprocess.DEVNULL)
        data = _read_idc_blobs(output, {"track_obs_offset", "obs_image_index", "obs_feature_id"})
        nodes = list(zip(data["obs_image_index"], data["obs_feature_id"]))
        offsets = data["track_obs_offset"]
        return {tuple(nodes[a:b]) for a, b in zip(offsets, offsets[1:])}


def check(binary, work):
    visible = {0, 1, 14, 15}
    candidates = json.loads((work / "match/pairs_retrieve.json").read_text())["pairs"]
    pairs = [p for p in candidates if {p["image1_index"], p["image2_index"]} <= visible]
    short = tracks(binary, work, [p for p in pairs if p["temporal"]])
    merged = tracks(binary, work, pairs)
    joined = [t for t in merged if len(t) == 4 and t[:2] in short and t[2:] in short]
    if not joined:
        raise ValueError("No pair of two-view tracks became one four-view track")
    print(work.name, len(short), len(merged), len(joined), min(joined))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("work", type=Path)
    args = parser.parse_args()
    check(args.binary, args.work)
