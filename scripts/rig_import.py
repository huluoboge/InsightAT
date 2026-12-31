"""Import calibrated rigs through the existing InsightAT create stage."""
import argparse
import csv
import hashlib
import json
import math
import shutil
import statistics
import subprocess
from collections import defaultdict
from pathlib import Path

from decode_video import decode

CAPTURES = "session_id rig_id group_id slot_id timestamp_ns path".split()
VIDEOS = "session_id rig_id slot_id path start_time_ns".split()


def index_by_id(items):
    result = {}
    if not isinstance(items, list) or not items or not all(isinstance(i, dict) for i in items):
        raise ValueError("expected a nonempty list of devices")
    for item in items:
        key = item["id"]
        if not isinstance(key, str) or not key.strip() or key in result:
            raise ValueError(f"invalid or duplicate id {key!r}")
        result[key] = item
    return result


def finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def calibration(doc):
    if (not isinstance(doc, dict) or type(doc.get("schema_version")) is not int or
            doc["schema_version"] != 1):
        raise ValueError("expected Rig schema_version 1")
    cameras = index_by_id(doc["cameras"])
    for cam in cameras.values():
        if any(type(cam[k]) is not int or cam[k] <= 0 for k in ("width", "height")):
            raise ValueError("invalid camera dimensions")
        if not all(finite(cam[k]) for k in ("fx", "fy", "cx", "cy")) or min(cam["fx"], cam["fy"]) <= 0:
            raise ValueError("invalid camera parameters")
        if cam["camera_model"] not in ("brown", "opencv_fisheye") or cam.get(
                "intrinsics_mode", "fixed") != "fixed" or "images" in cam:
            raise ValueError("expected fixed brown or opencv_fisheye calibration without images")
    slots = {}
    for rid, rig in index_by_id(doc["rigs"]).items():
        group = index_by_id(rig["slots"])
        ref = rig["reference_slot"]
        if not isinstance(ref, str) or ref not in group or group[ref].get("offset_ms", 0) != 0:
            raise ValueError(f"{rid}: expected a reference slot with zero offset")
        if not isinstance(rig["body_frame"], str) or not rig["body_frame"].strip():
            raise ValueError(f"{rid}: invalid body frame")
        for sensor in rig["slots"] + rig.get("imus", []):
            q, c = sensor["q_body_to_sensor_xyzw"], sensor["center_in_body_m"]
            if (not isinstance(q, list) or not isinstance(c, list) or len(q) != 4 or len(c) != 3
                    or not all(map(finite, q + c)) or abs(math.hypot(*q) - 1) > 1e-5):
                raise ValueError(f"{rid}/{sensor['id']}: invalid xyzw quaternion or center")
            sensor["q_body_to_sensor_xyzw"] = [v / math.hypot(*q) for v in q]
        if rig.get("imus") and group.keys() & index_by_id(rig["imus"]).keys():
            raise ValueError(f"{rid}: camera and IMU IDs must be distinct")
        for sid, slot in group.items():
            for field in ("offset_ms", "readout_ms"):
                value = slot.get(field, 0)
                if value != "auto" and not finite(value):
                    raise ValueError(f"{rid}/{sid}: invalid {field}")
            slots[rid, sid] = cameras[slot["camera_id"]]
    return slots


def records(path, fields, slots):
    seen = set()
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream, strict=True)
        if sorted(reader.fieldnames or []) != sorted(fields):
            raise ValueError(f"expected CSV fields {fields}")
        for row in reader:
            try:
                if None in row or any(not (row[k] or "").strip() for k in fields
                                      if k != "timestamp_ns"):
                    raise ValueError("empty field or wrong number of columns")
                if row.get("timestamp_ns", "") is None:
                    raise ValueError("missing column")
                if (row["rig_id"], row["slot_id"]) not in slots:
                    raise ValueError("unknown rig or slot")
                key = tuple(row[k] for k in fields if k.endswith("_id"))
                if key in seen:
                    raise ValueError(f"duplicate {key}")
                seen.add(key)
                field = "timestamp_ns" if fields == CAPTURES else "start_time_ns"
                if row[field]:
                    row[field] = int(row[field])
                    if not -(2**63) <= row[field] < 2**63:
                        raise ValueError("timestamp outside int64")
                row["path"] = str((path.parent / row["path"]).resolve())
                row["line"] = reader.line_num
                yield row
            except ValueError as error:
                raise ValueError(f"{path}:{reader.line_num}: {error}") from error


def synchronize(streams, reference):
    """Use each image once, with the earliest leftover frame anchoring extra groups."""
    periods = {}
    for slot, frames in streams.items():
        times = [f["timestamp_ns"] for f in frames]
        periods[slot] = statistics.median(b-a for a, b in zip(times, times[1:]))
    cursor = dict.fromkeys(streams, 0)
    groups = []
    while cursor:
        anchor = min(cursor, key=lambda s: streams[s][cursor[s]]["timestamp_ns"])
        earliest = streams[anchor][cursor[anchor]]["timestamp_ns"]
        if reference in cursor:
            ref = streams[reference][cursor[reference]]["timestamp_ns"]
            if ref - earliest <= 0.45 * min(periods[anchor], periods[reference]):
                anchor = reference
        time = streams[anchor][cursor[anchor]]["timestamp_ns"]
        group = []
        for slot, i in list(cursor.items()):
            frames = streams[slot]
            delta = frames[i]["timestamp_ns"] - time
            if abs(delta) > 0.45 * min(periods[slot], periods[anchor]):
                continue
            group.append(frames[i])
            cursor[slot] += 1
            if cursor[slot] == len(frames):
                del cursor[slot]
        groups.append(group)
    for number, group in enumerate(groups):
        for frame in group:
            yield dict(frame, group_id=str(number))


def video_rows(manifest, slots, rigs, root):
    sessions = defaultdict(dict)
    for i, row in enumerate(records(manifest, VIDEOS, slots)):
        session, rid, sid = row["session_id"], row["rig_id"], row["slot_id"]
        folder = root / "decoded" / str(i)
        config = root / f"video-{i}.json"
        config.write_text(json.dumps({"cameras": [slots[rid, sid]]}))
        decode(Path(row["path"]), folder, config, relative_ns=True)
        frames = json.loads((folder / "frames.json").read_text())["frames"]
        start = row["start_time_ns"]
        sessions[session, rid][sid] = [
            dict(session_id=session, rig_id=rid, slot_id=sid, line=row["line"],
                 timestamp_ns=start + f["relative_ns"],
                 path=str(folder / f["path"])) for f in frames]
    for (_, rid), streams in sessions.items():
        yield from synchronize(streams, rigs[rid]["reference_slot"])


def prepare(rows, slots, rigs, directory):
    try:
        import cv2
    except ImportError as error:
        raise ValueError("Rig image validation requires Python OpenCV") from error
    images = directory / "images"
    mapping = {}
    sessions = defaultdict(set)
    for index, row in enumerate(rows):
        rid, sid = row["rig_id"], row["slot_id"]
        camera = slots[rid, sid]
        if row["timestamp_ns"] != "" and not -(2**63) <= row["timestamp_ns"] < 2**63:
            raise ValueError(f"line {row['line']}: timestamp outside int64")
        source = Path(row["path"])
        row.update(status="missing", image_index="", image_id="", camera_index="", camera_id="")
        if not source.exists():
            continue
        image = cv2.imread(str(source), cv2.IMREAD_UNCHANGED)
        if image is None or image.shape[:2] != (camera["height"], camera["width"]):
            raise ValueError(f"line {row['line']}: unreadable image or wrong stored size {source}")
        sessions[row["session_id"], rid].add(sid)
        key = rid, sid
        if key not in mapping:
            folder = images / f"slot{len(mapping):06d}"
            folder.mkdir(parents=True)
            mapping[key] = folder
        # Video frames from the same stream share one manifest line.
        target = mapping[key] / (str(index).zfill(12) + source.suffix.lower())
        if target.suffix not in (".jpg", ".jpeg", ".tif", ".tiff", ".png"):
            raise ValueError(f"line {row['line']}: unsupported extension {source}")
        try:
            target.symlink_to(source)
        except OSError:
            shutil.copyfile(source, target)
        row.update(status="imported", project_path=str(target))
    if not mapping:
        raise ValueError("no available images")
    for (session, rid), active in sessions.items():
        if rigs[rid]["reference_slot"] not in active and not any(
                s["id"] in active and s.get("offset_ms", 0) != "auto" for s in rigs[rid]["slots"]):
            raise ValueError(f"{session}/{rid}: missing time reference, specify a known offset")
    cameras = []
    for key, folder in mapping.items():
        cam = dict(slots[key], images=folder.name)
        del cam["id"]
        cameras.append(cam)
    (directory / "cameras.json").write_text(json.dumps(dict(schema_version=1, cameras=cameras)))


def associate(rows, project):
    paths = {r["project_path"]: r for r in rows if r["status"] == "imported"}
    if len(paths) != sum(r["status"] == "imported" for r in rows):
        raise ValueError("duplicate project image path")
    groups = {}
    ids = set()
    for index, image in enumerate(project["images"]):
        row = paths.pop(image["path"])
        key = row["rig_id"], row["slot_id"]
        group = image["camera_id"], image["camera_index"]
        identity = image["camera_id"], image["id"]
        if (image["image_index"] != index or identity in ids or
                groups.setdefault(key, group) != group or
                not 0 <= image["camera_index"] < len(project["cameras"])):
            raise ValueError(f"inconsistent project mapping at image {index}")
        ids.add(identity)
        row.update(image_index=index, image_id=image["id"], camera_index=image["camera_index"],
                   camera_id=image["camera_id"])
    if (paths or len({g[0] for g in groups.values()}) != len(groups) or
            len({g[1] for g in groups.values()}) != len(groups)):
        raise ValueError("incomplete image or group mapping")


def digest(path):
    sha = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            sha.update(block)
    return sha.hexdigest()


def run(args):
    work = args.work.resolve()
    doc = json.loads(args.rig.read_text(encoding="utf-8"))
    slots = calibration(doc)
    rigs = index_by_id(doc["rigs"])
    work.mkdir(parents=True, exist_ok=True)
    if any(entry.name != "logs" or not entry.is_dir() for entry in work.iterdir()):
        raise ValueError("Rig import requires an empty work directory")
    directory = work / "rig"
    directory.mkdir()
    try:
        rows = list(records(args.captures, CAPTURES, slots) if args.captures else
                    video_rows(args.videos, slots, rigs, directory))
        prepare(rows, slots, rigs, directory)
        (directory / "calibration.json").write_text(json.dumps(doc, allow_nan=False, indent=2))
        subprocess.run([args.sfm, "-i", directory / "images", "-w", work, "--camera",
                        directory / "cameras.json", "--steps", "create", "--ext",
                        ".jpg,.jpeg,.png,.tif,.tiff"], check=True)
        project = json.loads((work / "images_all.json").read_text())
        associate(rows, project)
        manifest = directory / "captures.csv"
        with manifest.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, CAPTURES + ["status", "image_index", "image_id",
                                                        "camera_id", "camera_index"], extrasaction="ignore")
            writer.writeheader()
            writer.writerows(rows)
        files = [manifest, directory / "calibration.json", work / "images_all.json"]
        config = work / "pipeline_config.json"
        pipeline = json.loads(config.read_text())
        pipeline["rig"] = {p.name: digest(p) for p in files}
        config.write_text(json.dumps(pipeline, indent=2))
        result = work / "result.json"
        report = json.loads(result.read_text())
        report["artifacts"].update(rig_calibration="rig/calibration.json",
                                   rig_captures="rig/captures.csv")
        result.write_text(json.dumps(report, indent=2))
        print("ISAT_EVENT " + json.dumps(dict(type="rig.import", ok=True, data=dict(
            captures=str(manifest), images=len(project["images"]),
            missing=len(rows) - len(project["images"])))))
    except BaseException:
        # This create stage owns the new project's outputs. Keep diagnostic logs.
        shutil.rmtree(directory, ignore_errors=True)
        for name in ("project.iat", "images_all.json", "pipeline_config.json", "result.json",
                     "sfm_timing.json"):
            (work / name).unlink(missing_ok=True)
        raise


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sfm", type=Path, required=True)
    parser.add_argument("--rig", type=Path, required=True)
    parser.add_argument("-w", dest="work", type=Path, required=True)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--captures", type=Path)
    source.add_argument("--videos", type=Path)
    try:
        run(parser.parse_args())
    except (OSError, ValueError, TypeError, KeyError, csv.Error, subprocess.CalledProcessError) as exc:
        parser.error(str(exc))
