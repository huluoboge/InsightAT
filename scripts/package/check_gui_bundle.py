#!/usr/bin/env python3
"""Verify a GUI package contains the GUI, CLI runtime and Viewer."""

from __future__ import annotations

import argparse
import subprocess
import tempfile
import zipfile
from pathlib import Path


def require_payload(paths: list[str], artifact: Path) -> None:
    if not any(path.endswith(("insightat-sfm-gui", "insightat-sfm-gui.exe", "/insightat.exe")) for path in paths):
        raise SystemExit(f"{artifact}: GUI executable is missing")
    if not any(path.endswith(("isat_sfm", "isat_sfm.exe")) for path in paths):
        raise SystemExit(f"{artifact}: bundled CLI executable is missing")
    if not any(path.endswith(("insightat-sfm-viewer", "insightat-sfm-viewer.exe")) for path in paths):
        raise SystemExit(f"{artifact}: bundled Viewer executable is missing")


def check_zip(artifact: Path) -> None:
    with zipfile.ZipFile(artifact) as package:
        require_payload(package.namelist(), artifact)


def check_deb(artifact: Path) -> None:
    result = subprocess.run(["dpkg-deb", "--contents", str(artifact)], check=True, capture_output=True, text=True)
    require_payload(result.stdout.splitlines(), artifact)


def check_appimage(artifact: Path) -> None:
    with tempfile.TemporaryDirectory(prefix="insightat-gui-check-") as temp:
        subprocess.run([str(artifact.resolve()), "--appimage-extract"], cwd=temp, check=True, stdout=subprocess.DEVNULL)
        root = Path(temp) / "squashfs-root"
        if not root.is_dir():
            raise SystemExit(f"{artifact}: AppImage extraction did not produce an AppDir")
        paths = [str(path.relative_to(root)) for path in root.rglob("*") if path.is_file()]
        require_payload(paths, artifact)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("artifact", type=Path)
    artifact = parser.parse_args().artifact
    if not artifact.is_file():
        raise SystemExit(f"GUI package not found: {artifact}")
    if artifact.suffix == ".zip":
        check_zip(artifact)
    elif artifact.suffix == ".deb":
        check_deb(artifact)
    elif artifact.suffix == ".AppImage":
        check_appimage(artifact)
    else:
        raise SystemExit(f"Unsupported GUI package format: {artifact.suffix}")
    print(f"GUI package contains GUI, CLI and Viewer: {artifact}")


if __name__ == "__main__":
    main()
