#!/usr/bin/env python3
"""Fail if product version metadata is not aligned with the root VERSION file."""

from __future__ import annotations

import json
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]


def read(path: str) -> str:
    return (ROOT / path).read_text(encoding="utf-8")


def fail(message: str) -> None:
    print(f"ERROR: {message}", file=sys.stderr)
    raise SystemExit(1)


def main() -> None:
    version = read("VERSION").strip()
    if not re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+([.-].+)?", version):
        fail(f"VERSION looks invalid: {version!r}")

    cmake = read("CMakeLists.txt")
    if 'file(READ "${CMAKE_CURRENT_SOURCE_DIR}/VERSION" INSIGHTAT_VERSION_RAW)' not in cmake:
        fail("CMakeLists.txt does not read the root VERSION file")

    for package in ("sfm-gui", "sfm-viewer"):
        pkg = json.loads(read(f"{package}/package.json"))
        lock = json.loads(read(f"{package}/package-lock.json"))
        if pkg.get("version") != version:
            fail(f"{package}/package.json version {pkg.get('version')!r} != {version}")
        if lock.get("version") != version:
            fail(f"{package}/package-lock.json version {lock.get('version')!r} != {version}")
        lock_root = (lock.get("packages") or {}).get("", {})
        if lock_root.get("version") != version:
            fail(
                f"{package}/package-lock.json packages[''].version "
                f"{lock_root.get('version')!r} != {version}"
            )

    dockerfile = read("packaging/Dockerfile")
    expected_docker = f"ARG INSIGHTAT_VERSION={version}-cuda12.8"
    if expected_docker not in dockerfile:
        fail(f"packaging/Dockerfile is missing {expected_docker}")

    changelog = read("CHANGELOG.md")
    if f"## {version} " not in changelog:
        fail(f"CHANGELOG.md has no heading for {version}")

    status_zh = read("docs/TECHNICAL_STATUS.md")
    status_en = read("docs/TECHNICAL_STATUS_EN.md")
    if f"`{version}`" not in status_zh:
        fail("docs/TECHNICAL_STATUS.md does not mention the current VERSION")
    if f"`{version}`" not in status_en:
        fail("docs/TECHNICAL_STATUS_EN.md does not mention the current VERSION")

    print(f"OK: GUI, Viewer, CLI, changelog, and status docs match VERSION={version}")


if __name__ == "__main__":
    main()
