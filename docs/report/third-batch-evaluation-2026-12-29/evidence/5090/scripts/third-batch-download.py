#!/usr/bin/env python3
"""TLS-verified, subset-only acquisition for the third-batch pilot."""

import hashlib
import json
import os
import pathlib
import re
import ssl
import struct
import tempfile
import time
import urllib.request
import zlib
from concurrent.futures import ThreadPoolExecutor


ROOT = pathlib.Path("/tmp/insightat-third-batch/5090")
HF_REPO = "heig-vd-geo/scop-datasets"
HF_REV = "5f7d2055e75981d829a7bfa5b11b5399d1bbf521"
DTU_URL = "https://roboimagedata2.compute.dtu.dk/data/MVS/SampleSet.zip"
DTU_SIZE = 6_905_656_531
TLS = ssl.create_default_context()
UA = "InsightAT-third-batch-benchmark/1.0"
DOWNLOADS = []


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def request(url, headers=None, limit=None):
    req = urllib.request.Request(
        url, headers={"User-Agent": UA, **(headers or {})}
    )
    for attempt in range(4):
        try:
            with urllib.request.urlopen(req, context=TLS, timeout=90) as response:
                body = response.read() if limit is None else response.read(limit + 1)
                if limit is not None and len(body) > limit:
                    raise RuntimeError(f"Response exceeded read bound for {url}")
                return body, {
                    "status": response.status,
                    "url": response.url,
                    "headers": dict(response.headers.items()),
                }
        except (OSError, urllib.error.URLError):
            if attempt == 3:
                raise
            time.sleep(2 ** attempt)


def get_json(url):
    body, meta = request(url, limit=8 * 1024 * 1024)
    if meta["status"] != 200:
        raise RuntimeError(f"Unexpected status for {url}: {meta['status']}")
    return json.loads(body), meta


def hf_tree(dataset_path):
    url = (
        f"https://huggingface.co/api/datasets/{HF_REPO}/tree/{HF_REV}/"
        f"{dataset_path}?recursive=true&expand=false"
    )
    return get_json(url)[0]


def hf_download(repo_path, destination, tree_item):
    expected_size = tree_item.get("size")
    if destination.exists():
        body = destination.read_bytes()
        if expected_size is not None and len(body) != expected_size:
            raise RuntimeError(
                f"Existing file size mismatch for {repo_path}: "
                f"{len(body)} != {expected_size}"
            )
        row = {
            "repo_path": repo_path,
            "bytes": len(body),
            "sha256": sha256(body),
            "tree_oid": tree_item.get("oid"),
            "status": "reused-existing-verified-size",
            "tls_verification": "file acquired earlier in this run with default CA validation",
            "destination": str(destination),
        }
        DOWNLOADS.append(row)
        return row
    url = (
        f"https://huggingface.co/datasets/{HF_REPO}/resolve/{HF_REV}/"
        f"{repo_path}"
    )
    body, meta = request(url, limit=100 * 1024 * 1024)
    if expected_size is not None and len(body) != expected_size:
        raise RuntimeError(
            f"Size mismatch for {repo_path}: {len(body)} != {expected_size}"
        )
    etag = meta["headers"].get("ETag", "").strip('"')
    if re.fullmatch(r"[a-fA-F0-9]{64}", etag) and sha256(body) != etag.lower():
        raise RuntimeError(f"SHA256/ETag mismatch for {repo_path}")
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_bytes(body)
    row = {
        "repo_path": repo_path,
        "bytes": len(body),
        "sha256": sha256(body),
        "tree_oid": tree_item.get("oid"),
        "etag": etag or None,
        "status": meta["status"],
        "final_url": meta["url"].split("?", 1)[0],
        "tls_verification": "default CA validation enabled",
        "destination": str(destination),
    }
    DOWNLOADS.append(row)
    return destination


def get_item_map(items):
    return {item["path"]: item for item in items if item.get("type") == "file"}


def download_many(paths, item_map, root, relative_root):
    with ThreadPoolExecutor(max_workers=4) as pool:
        futures = [
            pool.submit(
                hf_download,
                path,
                root / pathlib.Path(path).relative_to(relative_root),
                item_map[path],
            )
            for path in paths
        ]
        for future in futures:
            future.result()


def download_heig():
    aerial_rel = "datasets/p4rtk_yverdon_2020"
    aerial_items = hf_tree(aerial_rel)
    aerial_map = get_item_map(aerial_items)
    aerial_root = ROOT / "data/heig-p4rtk-yverdon"
    metadata_paths = [
        f"{aerial_rel}/README.md",
        f"{aerial_rel}/gcp/coord_points.csv",
        f"{aerial_rel}/gcp/markers.xml",
        f"{aerial_rel}/processed/coord_photos_NF02.csv",
    ]
    for path in metadata_paths:
        hf_download(path, aerial_root / pathlib.Path(path).relative_to(aerial_rel),
                    aerial_map[path])
    candidates = sorted(
        path for path in aerial_map
        if path.startswith(f"{aerial_rel}/images/100_0045/")
        and path.lower().endswith(".jpg")
    )
    if len(candidates) < 32:
        raise RuntimeError(f"Only {len(candidates)} images listed for aerial flight")
    picks = [
        candidates[round(i * (len(candidates) - 1) / 31)]
        for i in range(32)
    ]
    download_many(picks, aerial_map, aerial_root, aerial_rel)
    (aerial_root / "image-manifest.json").write_text(
        json.dumps(
            {
                "dataset": HF_REPO,
                "revision": HF_REV,
                "dataset_path": aerial_rel,
                "scene": "DJI Phantom 4 RTK Yverdon flight 100_0045",
                "sample_policy": "32 source images evenly spaced through sorted available flight images",
                "camera_mapping": {"images/100_0045/": "DJI FC6310R single camera"},
                "images": [
                    row for row in DOWNLOADS
                    if row["repo_path"] in picks
                ],
            },
            indent=2,
        ) + "\n"
    )

    stereo_rel = "datasets/banc_stereo_voute"
    stereo_items = hf_tree(stereo_rel)
    stereo_map = get_item_map(stereo_items)
    stereo_root = ROOT / "data/heig-banc-stereo-voute"
    for path in [
        f"{stereo_rel}/README.md",
        f"{stereo_rel}/gcp/gcp_local.txt",
        f"{stereo_rel}/_ms/proj.psx",
        f"{stereo_rel}/_ms/proj.files/0/chunk.zip",
    ]:
        hf_download(path, stereo_root / pathlib.Path(path).relative_to(stereo_rel),
                    stereo_map[path])
    pair_ids = sorted({
        int(re.search(r"_(\d{4})\.jpg$", path, re.I).group(1))
        for path in stereo_map
        if re.search(r"images/cam_0/Cam_0_(\d{4})\.jpg$", path, re.I)
    })
    if len(pair_ids) < 20:
        raise RuntimeError(f"Only {len(pair_ids)} stereo pairs listed")
    selected_pairs = [
        pair_ids[round(i * (len(pair_ids) - 1) / 19)]
        for i in range(20)
    ]
    selected_names = []
    for pair in selected_pairs:
        for camera in ("cam_0", "cam_1"):
            path = f"{stereo_rel}/images/{camera}/Cam_{camera[-1]}_{pair:04d}.jpg"
            selected_names.append(path)
    download_many(selected_names, stereo_map, stereo_root, stereo_rel)
    (stereo_root / "image-manifest.json").write_text(
        json.dumps(
            {
                "dataset": HF_REPO,
                "revision": HF_REV,
                "dataset_path": stereo_rel,
                "scene": "low-cost stereo rig, masonry vault",
                "sample_policy": "20 evenly spaced synchronized pairs from 59 source pairs",
                "camera_mapping": {
                    "images/cam_0/": "camera 0, right",
                    "images/cam_1/": "camera 1, left",
                },
                "calibration_note": "Metashape adjusted common f=3640 px; not an independent laboratory calibration",
                "pairs": selected_pairs,
                "images": [
                    row for row in DOWNLOADS
                    if row["repo_path"] in selected_names
                ],
            },
            indent=2,
        ) + "\n"
    )


def range_get(start, end):
    body, meta = request(
        DTU_URL,
        headers={"Range": f"bytes={start}-{end}"},
        limit=end - start + 1,
    )
    if meta["status"] != 206 or len(body) != end - start + 1:
        raise RuntimeError(
            f"DTU range request invalid: status={meta['status']} bytes={len(body)}"
        )
    content_range = meta["headers"].get("Content-Range", "")
    if not content_range.startswith(f"bytes {start}-{end}/"):
        raise RuntimeError(f"Unexpected Content-Range: {content_range}")
    return body, meta


def read_dtu_index():
    tail, tail_meta = range_get(DTU_SIZE - 131072, DTU_SIZE - 1)
    locator = tail.rfind(b"PK\x06\x07")
    if locator < 0:
        raise RuntimeError("DTU ZIP64 locator not found")
    _, _, zip64_offset, _ = struct.unpack_from("<4sIQI", tail, locator)
    record, _ = range_get(zip64_offset, zip64_offset + 55)
    fields = struct.unpack_from("<4sQ2H2I4Q", record)
    entry_count, cd_size, cd_offset = fields[6], fields[8], fields[9]
    if cd_size > 2 * 1024 * 1024:
        raise RuntimeError(f"DTU central directory too large: {cd_size}")
    central, _ = range_get(cd_offset, cd_offset + cd_size - 1)
    entries = {}
    offset = 0
    while offset < len(central):
        f = struct.unpack_from("<4s6H3L5H2L", central, offset)
        if f[0] != b"PK\x01\x02":
            raise RuntimeError(f"Bad central-directory signature at {offset}")
        name_len, extra_len, comment_len = f[10:13]
        name = central[offset + 46:offset + 46 + name_len].decode("utf-8")
        extra = central[offset + 46 + name_len:offset + 46 + name_len + extra_len]
        extra_vals = {}
        cursor = 0
        while cursor + 4 <= len(extra):
            tag, length = struct.unpack_from("<HH", extra, cursor)
            blob = extra[cursor + 4:cursor + 4 + length]
            if tag == 1:
                pos = 0
                for key, needed in (
                    ("usize", f[9] == 0xFFFFFFFF),
                    ("csize", f[8] == 0xFFFFFFFF),
                    ("offset", f[16] == 0xFFFFFFFF),
                ):
                    if needed:
                        extra_vals[key] = struct.unpack_from("<Q", blob, pos)[0]
                        pos += 8
            cursor += 4 + length
        entries[name] = {
            "usize": extra_vals.get("usize", f[9]),
            "csize": extra_vals.get("csize", f[8]),
            "offset": extra_vals.get("offset", f[16]),
            "crc32": f[7],
            "method": f[4],
        }
        offset += 46 + name_len + extra_len + comment_len
    if len(entries) != entry_count:
        raise RuntimeError(f"DTU entry count mismatch: {len(entries)} != {entry_count}")
    return entries, tail_meta


def read_dtu_member(path, entry):
    offset = entry["offset"]
    header, _ = range_get(offset, offset + 29)
    name_len, extra_len = struct.unpack_from("<HH", header, 26)
    start = offset + 30 + name_len + extra_len
    if entry["csize"] == 0:
        payload = b""
    else:
        payload, _ = range_get(start, start + entry["csize"] - 1)
    if entry["method"] == 8:
        payload = zlib.decompress(payload, -15)
    elif entry["method"] != 0:
        raise RuntimeError(f"Unsupported DTU ZIP method {entry['method']} for {path}")
    if len(payload) != entry["usize"]:
        raise RuntimeError(f"DTU uncompressed size mismatch: {path}")
    if zlib.crc32(payload) & 0xFFFFFFFF != entry["crc32"]:
        raise RuntimeError(f"DTU CRC32 mismatch: {path}")
    return payload


def download_dtu():
    entries, range_meta = read_dtu_index()
    wanted = [
        "SampleSet/ReadMe.txt",
        "SampleSet/MVS Data/Calibration/cal18/Calib_Results_left.m",
        "SampleSet/MVS Data/Calibration/cal18/Calib_Results_right.m",
    ]
    for index in range(1, 50):
        wanted.append(
            f"SampleSet/MVS Data/Calibration/cal18/pos_{index:03d}.txt"
        )
    image_names = []
    for scan in (1, 6):
        for index in range(1, 50):
            image_names.append(
                f"SampleSet/MVS Data/Rectified/scan{scan}/rect_{index:03d}_3_r5000.png"
            )
    wanted.extend(image_names)
    if any(path not in entries for path in wanted):
        missing = [path for path in wanted if path not in entries]
        raise RuntimeError(f"DTU ZIP lacks requested members: {missing[:5]}")
    dtu_root = ROOT / "data/dtu-sampleset"
    def fetch_member(path):
        target = dtu_root / pathlib.Path(path).relative_to("SampleSet")
        entry = entries[path]
        if target.is_file():
            payload = target.read_bytes()
            if len(payload) != entry["usize"] or (
                zlib.crc32(payload) & 0xFFFFFFFF != entry["crc32"]
            ):
                raise RuntimeError(f"Existing DTU member failed size/CRC: {path}")
            status = "reused-existing-verified-size-and-crc32"
        else:
            payload = read_dtu_member(path, entry)
            target.parent.mkdir(parents=True, exist_ok=True)
            status = "downloaded-and-verified-crc32"
            with tempfile.NamedTemporaryFile(
                mode="wb", prefix=".dtu-member-", dir=target.parent, delete=False
            ) as temporary:
                temporary.write(payload)
                temporary.flush()
                os.fsync(temporary.fileno())
                temporary_path = pathlib.Path(temporary.name)
            try:
                os.link(temporary_path, target)
            except FileExistsError:
                existing = target.read_bytes()
                if len(existing) != entry["usize"] or (
                    zlib.crc32(existing) & 0xFFFFFFFF != entry["crc32"]
                ):
                    raise RuntimeError(
                        f"Destination appeared with invalid content; not replacing: {target}"
                    )
                payload = existing
                status = "reused-concurrent-existing-verified-size-and-crc32"
            finally:
                temporary_path.unlink(missing_ok=True)
        return {
            "archive_member": path,
            "bytes": len(payload),
            "sha256": sha256(payload),
            "crc32": f'{entry["crc32"]:08x}',
            "status": status,
            "destination": str(target),
        }

    member_rows = []
    with ThreadPoolExecutor(max_workers=4) as pool:
        futures = {path: pool.submit(fetch_member, path) for path in wanted}
        for index, path in enumerate(wanted, 1):
            member_rows.append(futures[path].result())
            print(f"DTU verified {index}/{len(wanted)}: {path}", flush=True)
    (dtu_root / "source-manifest.json").write_text(
        json.dumps(
            {
                "source_url": DTU_URL,
                "tls_verification": "default CA validation enabled",
                "archive_bytes": DTU_SIZE,
                "archive_etag": range_meta["headers"].get("ETag"),
                "download_method": "bounded HTTPS byte ranges; extracted only scan1/scan6 rectified light-3 images and calibration members",
                "sample_policy": "all 49 official acquisition viewpoints for scan1 and scan6, one diffuse-light image per viewpoint",
                "camera_mapping": {
                    "scan1/rect_###_3_r5000.png": "DTU scan1, calibrated camera view ###",
                    "scan6/rect_###_3_r5000.png": "DTU scan6, calibrated camera view ###",
                },
                "members": member_rows,
            },
            indent=2,
        ) + "\n"
    )


def main():
    ROOT.mkdir(parents=True, exist_ok=True)
    print("HEIG metadata and subset preflight/download", flush=True)
    download_heig()
    print("HEIG subset ready; reading DTU SampleSet ZIP index", flush=True)
    download_dtu()
    print("DTU subset ready; writing download evidence", flush=True)
    (ROOT / "download-manifest.json").write_text(
        json.dumps(
            {
                "tls": "ssl.create_default_context; certificate verification enabled",
                "heig_dataset": {"revision": HF_REV, "dataset": HF_REPO},
                "dtu_sample_set": DTU_URL,
                "downloads": DOWNLOADS,
            },
            indent=2,
        ) + "\n"
    )
    print(f"Downloaded {len(DOWNLOADS)} HEIG files; DTU manifest recorded.")


if __name__ == "__main__":
    main()
