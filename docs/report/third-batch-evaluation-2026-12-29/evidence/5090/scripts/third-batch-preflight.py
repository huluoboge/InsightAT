#!/usr/bin/env python3
"""Audit downloaded third-batch inputs and freeze point/camera mappings."""

import csv
import hashlib
import json
import pathlib
import re
import statistics
import xml.etree.ElementTree as ET

from PIL import Image


ROOT = pathlib.Path("/tmp/insightat-third-batch/5090")
DATA = ROOT / "data"


def sha256(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def image_info(paths):
    result = []
    for path in paths:
        with Image.open(path) as im:
            result.append(
                {
                    "path": str(path),
                    "width": im.width,
                    "height": im.height,
                    "mode": im.mode,
                    "bytes": path.stat().st_size,
                    "sha256": sha256(path),
                }
            )
    return result


def audit_yverdon():
    root = DATA / "heig-p4rtk-yverdon"
    manifest = json.loads((root / "image-manifest.json").read_text())
    images = [root / row["repo_path"].split("datasets/p4rtk_yverdon_2020/", 1)[1]
              for row in manifest["images"]]
    if len(images) != 32 or any(not path.is_file() for path in images):
        raise RuntimeError("Yverdon sample is missing images or has wrong count")
    infos = image_info(images)
    if {(i["width"], i["height"]) for i in infos} != {(5472, 3648)}:
        raise RuntimeError("Unexpected Yverdon image dimensions")

    tree = ET.parse(root / "gcp/markers.xml")
    xml_root = tree.getroot()
    cameras = {
        int(node.attrib["id"]): node.attrib["label"]
        for node in xml_root.findall(".//cameras/camera")
    }
    image_stems = {path.stem for path in images}
    marker_labels = {}
    marker_reference_enabled = {}
    for marker in xml_root.findall(".//chunk/markers/marker"):
        label = marker.attrib["label"]
        marker_id = int(marker.attrib["id"])
        ref = marker.find("reference")
        if ref is None:
            continue
        marker_labels[marker_id] = int(label)
        marker_reference_enabled[marker_id] = ref.attrib.get("enabled", "true").lower() == "true"

    coordinates = {}
    with (root / "gcp/coord_points.csv").open(newline="") as stream:
        for row in csv.DictReader(stream, delimiter=";"):
            coordinates[int(row["Point"])] = [
                float(row["E"]), float(row["N"]), float(row["H"])
            ]
    if any(label not in coordinates for label in marker_labels.values()):
        raise RuntimeError("Marker IDs and surveyed coordinate file do not match")

    observations = {}
    for frame in xml_root.findall(".//frames/frame"):
        for point in frame.findall("./markers/marker"):
            point_id = marker_labels[int(point.attrib["marker_id"])]
            for loc in point.findall("location"):
                image_label = cameras[int(loc.attrib["camera_id"])]
                if image_label in image_stems:
                    observations.setdefault(str(point_id), []).append(
                        {
                            "image": image_label,
                            "x": float(loc.attrib["x"]),
                            "y": float(loc.attrib["y"]),
                            "source_pinned": loc.attrib.get("pinned"),
                        }
                    )

    point_ids = sorted(map(int, observations))
    if len(point_ids) < 16:
        raise RuntimeError(f"Too few observed Yverdon CPs in fixed sample: {len(point_ids)}")
    obs_counts = {pid: len(observations[str(pid)]) for pid in point_ids}
    eligible_ids = [pid for pid in point_ids if obs_counts[pid] >= 2]
    excluded_ids = [pid for pid in point_ids if obs_counts[pid] < 2]
    if len(eligible_ids) < 10:
        raise RuntimeError(
            f"Too few Yverdon points with at least two views: {len(eligible_ids)}"
        )
    # Freeze 8 controls evenly across IDs that can be triangulated.
    control_indices = {
        round(i * (len(eligible_ids) - 1) / 7) for i in range(8)
    }
    control_ids = [eligible_ids[i] for i in sorted(control_indices)]
    holdout_ids = [pid for pid in eligible_ids if pid not in control_ids]
    unavailable = {
        str(pid): count for pid, count in obs_counts.items() if count < 2
    }
    gcp_disabled = all(not enabled for enabled in marker_reference_enabled.values())

    result = {
        "scene": "HEIG-VD DJI Phantom 4 RTK Yverdon flight 100_0045",
        "dataset_revision": manifest["revision"],
        "image_count": len(images),
        "image_dimensions": [5472, 3648],
        "camera_mapping": manifest["camera_mapping"],
        "sample_images": infos,
        "input_image_sha256": hashlib.sha256(
            "\n".join(f"{i['path']} {i['sha256']}" for i in infos).encode()
        ).hexdigest(),
        "gcp_reference_flags_enabled": sum(marker_reference_enabled.values()),
        "gcp_reference_flags_disabled": sum(not x for x in marker_reference_enabled.values()),
        "2d_observations": observations,
        "coordinate_points": {
            str(pid): coordinates[pid] for pid in point_ids
        },
        "control_ids": control_ids,
        "holdout_cp_ids": holdout_ids,
        "excluded_ids_fewer_than_two_observations": excluded_ids,
        "point_split_policy": (
            "8 controls selected at even point-ID intervals from points with "
            "at least two image observations; remaining eligible points are "
            "held out; split frozen before SfM"
        ),
        "control_holdout_disjoint": not set(control_ids) & set(holdout_ids),
        "observation_counts": obs_counts,
        "holdout_with_less_than_two_observations": {
            str(pid): count for pid, count in unavailable.items() if pid in holdout_ids
        },
        "project_marker_coordinates_enabled": gcp_disabled,
        "coordinate_frame": "surveyed LV95 / LN02 heights",
        "calibration_note": {
            "source": "markers.xml sensor FC6310R, type fisheye, class adjusted",
            "focal_px": 3668.92266486471,
            "principal_point_offsets_px": [7.38327360055313, 5.76903030811569],
            "distortion": {
                "k1": 0.0576123438262836,
                "k2": 0.0165329896517129,
                "k3": -0.0365038543828347,
                "p1": -0.000155421876813675,
                "p2": -0.000202774570256283,
            },
            "limitation": "Metashape-adjusted within source project, not independent laboratory calibration; not passed as known calibration to this SfM run",
        },
        "pose_reference_note": "coord_photos_NF02.csv contains an externally derived PPK camera-center reference but is not passed to SfM or used for Sim(3)",
    }
    if not gcp_disabled:
        raise RuntimeError("Some surveyed markers are enabled in source Metashape project")
    if set(control_ids) & set(holdout_ids):
        raise RuntimeError("Yverdon split overlaps")
    path = ROOT / "inputs/yverdon-evaluation-input.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(result, indent=2) + "\n")
    return {
        "scene": result["scene"],
        "images": len(images),
        "observed_points": len(point_ids),
        "control_ids": control_ids,
        "holdout_ids": holdout_ids,
        "excluded_ids_fewer_than_two_observations": excluded_ids,
        "holdout_lt_2_obs": result["holdout_with_less_than_two_observations"],
        "marker_reference_coordinates_disabled_in_source_project": gcp_disabled,
    }


def audit_vault():
    root = DATA / "heig-banc-stereo-voute"
    manifest = json.loads((root / "image-manifest.json").read_text())
    paths = sorted((root / "images").rglob("*.jpg"))
    if len(paths) != 40:
        raise RuntimeError(f"Expected 40 stereo images, found {len(paths)}")
    infos = image_info(paths)
    if {(i["width"], i["height"]) for i in infos} != {(2448, 2048)}:
        raise RuntimeError("Unexpected stereo-rig dimensions")
    result = {
        "scene": manifest["scene"],
        "dataset_revision": manifest["revision"],
        "image_count": len(paths),
        "camera_mapping": manifest["camera_mapping"],
        "selected_pairs": manifest["pairs"],
        "image_sha256": infos,
        "calibration_note": manifest["calibration_note"],
        "check_point_limitation": "Three top targets are explicitly unreferenced; no independent 3D check-point coordinates are supplied.",
    }
    path = ROOT / "inputs/vault-input-audit.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(result, indent=2) + "\n")
    return {
        "scene": result["scene"],
        "images": len(paths),
        "pairs": len(manifest["pairs"]),
        "dimension": [2448, 2048],
    }


def rq_decomposition(matrix):
    import numpy as np

    q, r = np.linalg.qr(np.flipud(matrix).T)
    upper = np.fliplr(np.flipud(r.T))
    rotation = q.T[::-1, :]
    signs = np.sign(np.diag(upper))
    signs[signs == 0] = 1
    diagonal = np.diag(signs)
    intrinsic = upper @ diagonal
    rotation = diagonal @ rotation
    intrinsic /= intrinsic[2, 2]
    if np.linalg.det(rotation) < 0:
        intrinsic *= -1
        rotation *= -1
    return intrinsic, rotation


def matlab_vector(path, variable):
    text = path.read_text()
    match = re.search(
        rf"(?m)^\s*{re.escape(variable)}\s*=\s*\[\s*([^]]+)\]",
        text,
    )
    if not match:
        raise RuntimeError(f"Could not parse {variable} from {path}")
    return [float(value) for value in re.findall(
        r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?",
        match.group(1),
    )]


def audit_dtu():
    import numpy as np

    root = DATA / "dtu-sampleset"
    if not root.is_dir():
        return {"scene": "DTU SampleSet", "status": "download pending"}
    calibration_root = root / "MVS Data/Calibration/cal18"
    right_fc = matlab_vector(
        calibration_root / "Calib_Results_right.m", "fc"
    )
    right_cc = matlab_vector(
        calibration_root / "Calib_Results_right.m", "cc"
    )
    right_kc = matlab_vector(
        calibration_root / "Calib_Results_right.m", "kc"
    )
    if len(right_fc) != 2 or len(right_cc) != 2:
        raise RuntimeError("Unexpected DTU right-camera calibration vector size")
    result = {}
    for scan in (1, 6):
        image_dir = root / "MVS Data/Rectified" / f"scan{scan}"
        paths = sorted(image_dir.glob("rect_*_3_r5000.png"))
        if len(paths) != 49:
            raise RuntimeError(f"scan{scan}: expected 49 images, got {len(paths)}")
        infos = image_info(paths)
        if {(i["width"], i["height"]) for i in infos} != {(1600, 1200)}:
            raise RuntimeError(f"scan{scan}: unexpected image dimensions")
        intrinsics = []
        camera_centres = []
        camera_rotations = []
        projection_reconstruction_errors = []
        orthogonality_errors = []
        for index in range(1, 50):
            pos_path = root / "MVS Data/Calibration/cal18" / f"pos_{index:03d}.txt"
            P = np.loadtxt(pos_path)
            if P.shape != (3, 4):
                raise RuntimeError(f"Unexpected DTU projection matrix: {pos_path}")
            K, R = rq_decomposition(P[:, :3])
            t = np.linalg.solve(K, P[:, 3])
            reconstructed = K @ R
            scale = float(
                np.sum(reconstructed * P[:, :3])
                / np.sum(reconstructed * reconstructed)
            )
            projection_reconstruction_errors.append(
                float(np.linalg.norm(scale * reconstructed - P[:, :3])
                      / np.linalg.norm(P[:, :3]))
            )
            orthogonality_errors.append(
                float(np.linalg.norm(R @ R.T - np.eye(3)))
            )
            intrinsics.append([K[0, 0], K[1, 1], K[0, 2], K[1, 2]])
            camera_centres.append(((-R.T @ t) / 1000.0).tolist())
            camera_rotations.append(R.tolist())
        values = np.asarray(intrinsics)
        rectified_k = np.median(values, axis=0)
        result[f"scan{scan}"] = {
            "image_count": len(paths),
            "images": infos,
            "view_ids": list(range(1, 50)),
            "projection_intrinsics_median": np.median(values, axis=0).tolist(),
            "projection_intrinsics_min": values.min(axis=0).tolist(),
            "projection_intrinsics_max": values.max(axis=0).tolist(),
            "rectified_input_intrinsics_used_for_known_run": {
                "source": "median RQ decomposition of the 49 matching pos_###.txt projection matrices",
                "fx": float(rectified_k[0]),
                "fy": float(rectified_k[1]),
                "cx": float(rectified_k[2]),
                "cy": float(rectified_k[3]),
                "distortion": {
                    "k1": 0.0, "k2": 0.0, "k3": 0.0, "p1": 0.0, "p2": 0.0
                },
                "reason": "The input PNGs are rectified; the raw camera calibration below is not the rectified pixel K.",
            },
            "laboratory_calibrated_right_camera_intrinsics": {
                "source": "Calibration/cal18/Calib_Results_right.m",
                "fx": right_fc[0],
                "fy": right_fc[1],
                "cx": right_cc[0],
                "cy": right_cc[1],
                "distortion_original_camera": {
                    "k1": right_kc[0],
                    "k2": right_kc[1],
                    "p1": right_kc[2],
                    "p2": right_kc[3],
                },
                "rectified_input_residual_distortion": {
                    "k1": 0.0, "k2": 0.0, "k3": 0.0, "p1": 0.0, "p2": 0.0
                },
            },
            "pose_matrix_audit": {
                "max_relative_KR_reconstruction_error": max(
                    projection_reconstruction_errors
                ),
                "max_rotation_orthogonality_error": max(orthogonality_errors),
                "camera_center_unit_from_source": "millimetres; converted to metres",
            },
            "camera_centres": camera_centres,
            "world_to_camera_rotations": camera_rotations,
            "pose_control_view_ids": [1, 8, 15, 22, 29, 36, 43, 49],
            "pose_holdout_view_ids": [i for i in range(1, 50)
                                      if i not in {1, 8, 15, 22, 29, 36, 43, 49}],
            "rectification_note": "Rectified light-3 images, hence known-intrinsic run uses zero residual distortion.",
        }
        camera_json = {
            "schema_version": 1,
            "cameras": [
                {
                    "camera_model": "brown",
                    "images": ".",
                    "width": 1600,
                    "height": 1200,
                    "fx": float(rectified_k[0]),
                    "fy": float(rectified_k[1]),
                    "cx": float(rectified_k[2]),
                    "cy": float(rectified_k[3]),
                    "distortion": {
                        "k1": 0.0, "k2": 0.0, "k3": 0.0, "p1": 0.0, "p2": 0.0
                    },
                    "intrinsics_mode": "fixed",
                }
            ],
        }
        (ROOT / "inputs" / f"scan{scan}-camera.json").write_text(
            json.dumps(camera_json, indent=2) + "\n"
        )
    out = ROOT / "inputs/dtu-input-audit.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=2) + "\n")
    return {
        f"scan{scan}": {
            "images": data["image_count"],
            "intrinsics_median": data["projection_intrinsics_median"],
            "width_height": [1600, 1200],
        }
        for scan, data in ((1, result["scan1"]), (6, result["scan6"]))
    }


def main():
    results = {
        "yverdon": audit_yverdon(),
        "vault": audit_vault(),
        "dtu": audit_dtu(),
    }
    (ROOT / "inputs/preflight-summary.json").write_text(
        json.dumps(results, indent=2) + "\n"
    )
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
