#!/usr/bin/env python3
"""Hash and inspect the local WAI ETH3D images without copying source images."""

from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path
from typing import Any

from PIL import Image


ROOT = Path("/home/recon/vrdata2/000_open_datasets/ETH3D/wai_eth3d")
OUT = Path(
    "/run/user/1000/cursor_agent_stores/"
    "bc-15321764-1267-47d4-b5f9-05db552b423c/files/internal/"
    "third-batch/recon/input-manifest.json"
)


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def valid_transform(frame: dict[str, Any]) -> bool:
    matrix = frame.get("transform_matrix")
    return (
        isinstance(matrix, list)
        and len(matrix) == 4
        and all(isinstance(row, list) and len(row) == 4 for row in matrix)
    )


def main() -> int:
    scenes: list[dict[str, Any]] = []
    for meta_path in sorted(ROOT.glob("*/scene_meta.json")):
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        images: list[dict[str, Any]] = []
        image_digest = hashlib.sha256()
        errors: list[str] = []
        for frame in meta.get("frames", []):
            image_value = frame.get("file_path") or frame.get("image")
            if not isinstance(image_value, str):
                errors.append("frame missing file_path/image")
                continue
            image_path = (meta_path.parent / image_value).resolve()
            if not image_path.is_file():
                errors.append(f"missing image: {image_path}")
                continue
            try:
                with Image.open(image_path) as image:
                    image.verify()
                with Image.open(image_path) as image:
                    width, height = image.size
                    image_format = image.format
                    mode = image.mode
            except Exception as error:  # evidence collection must record decode failures
                errors.append(f"decode failed: {image_path}: {error}")
                continue
            file_hash = sha256(image_path)
            image_digest.update(image_path.name.encode("utf-8") + b"\0")
            image_digest.update(file_hash.encode("ascii") + b"\n")
            images.append(
                {
                    "name": image_path.name,
                    "relative_path": str(image_path.relative_to(meta_path.parent)),
                    "absolute_path": str(image_path),
                    "sha256": file_hash,
                    "bytes": image_path.stat().st_size,
                    "width": width,
                    "height": height,
                    "format": image_format,
                    "mode": mode,
                }
            )
        frame_count = len(meta.get("frames", []))
        camera_models = sorted(
            {
                str(frame.get("camera_model", frame.get("camera_type", "metadata-only")))
                for frame in meta.get("frames", [])
                if isinstance(frame, dict)
            }
        )
        scenes.append(
            {
                "scene": meta_path.parent.name,
                "source_scene": str(meta_path.parent),
                "scene_meta": str(meta_path),
                "scene_meta_sha256": sha256(meta_path),
                "image_count_expected": frame_count,
                "image_count_verified": len(images),
                "image_bytes_total": sum(item["bytes"] for item in images),
                "ordered_image_list_sha256": image_digest.hexdigest(),
                "ground_truth_pose_count": sum(
                    1 for frame in meta.get("frames", []) if valid_transform(frame)
                ),
                "gt_source": (
                    "WAI scene_meta.json transform_matrix; external SfM reference, "
                    "not independent survey camera-pose GT"
                ),
                "camera_model_labels": camera_models,
                "scale_type": meta.get("scale_type"),
                "distortion_fields_present": any(
                    any(
                        key in frame
                        for key in ("distortion", "distortion_coefficients", "k1", "k2", "p1", "p2")
                    )
                    for frame in meta.get("frames", [])
                    if isinstance(frame, dict)
                ),
                "errors": errors,
                "images": images,
            }
        )
    result = {
        "schema": "insightat_eth3d_third_batch_input_manifest_v1",
        "dataset_root": str(ROOT),
        "target_branch": "feature/pinhole",
        "target_commit": "89fb31ef03fc309cff9bab7780ae42b0fcde09d8",
        "generated_local": __import__("datetime").datetime.now().astimezone().isoformat(),
        "source_data_is_read_only": True,
        "scenes": scenes,
    }
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(
        [
            {
                "scene": scene["scene"],
                "images": scene["image_count_verified"],
                "bytes": scene["image_bytes_total"],
                "gt": scene["ground_truth_pose_count"],
                "errors": scene["errors"],
            }
            for scene in scenes
        ],
        indent=2,
    ))
    return 0 if all(not scene["errors"] for scene in scenes) else 1


if __name__ == "__main__":
    raise SystemExit(main())
