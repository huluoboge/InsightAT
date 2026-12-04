#!/usr/bin/env python3
"""Check the AppDir desktop entry used by AppImage Catalog and launchers."""

from __future__ import annotations

import argparse
import subprocess
import sys
import tempfile
from pathlib import Path


def check_appimage(appimage: Path) -> None:
    appimage = appimage.resolve()
    if not appimage.is_file():
        raise ValueError(f"AppImage does not exist: {appimage}")

    with tempfile.TemporaryDirectory(prefix="insightat-appimage-check-") as temp_dir:
        result = subprocess.run(
            [str(appimage), "--appimage-extract"],
            cwd=temp_dir,
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        if result.returncode != 0:
            details = result.stdout.strip()
            raise ValueError(
                f"could not extract {appimage.name} (exit {result.returncode})"
                + (f":\n{details}" if details else "")
            )

        appdir = Path(temp_dir) / "squashfs-root"
        if not appdir.is_dir():
            raise ValueError(f"{appimage.name} did not produce an AppDir")

        # Include symlinks: linuxdeploy can create a root desktop symlink beside
        # a manually copied desktop file, which Catalog counts as a duplicate.
        desktop_files = sorted(appdir.glob("*.desktop"))
        if len(desktop_files) != 1:
            names = ", ".join(path.name for path in desktop_files) or "none"
            raise ValueError(
                f"{appimage.name} must have exactly one root .desktop file; "
                f"found {len(desktop_files)} ({names})"
            )

        desktop_file = desktop_files[0]
        if not desktop_file.is_file():
            raise ValueError(f"{appimage.name} has a broken root desktop entry: {desktop_file.name}")

        sections: dict[str, dict[str, str]] = {}
        current_section = ""
        for raw_line in desktop_file.read_text(encoding="utf-8").splitlines():
            line = raw_line.strip()
            if not line or line.startswith("#"):
                continue
            if line.startswith("[") and line.endswith("]"):
                current_section = line[1:-1]
                sections.setdefault(current_section, {})
                continue
            key, separator, value = line.partition("=")
            if separator and current_section:
                sections[current_section][key] = value

        entry = sections.get("Desktop Entry")
        if not entry:
            raise ValueError(f"{appimage.name} root desktop entry has no [Desktop Entry] section")
        missing = [key for key in ("Type", "Name", "Exec") if not entry.get(key)]
        if missing:
            raise ValueError(f"{appimage.name} root desktop entry is missing: {', '.join(missing)}")
        if entry["Type"] != "Application":
            raise ValueError(f"{appimage.name} root desktop Type must be Application, found {entry['Type']!r}")

    print(f"OK: {appimage.name}: one valid root desktop entry ({desktop_file.name})")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("appimages", nargs="+", type=Path, help="AppImage files to check")
    args = parser.parse_args()
    failed = False
    for appimage in args.appimages:
        try:
            check_appimage(appimage)
        except (OSError, ValueError, subprocess.SubprocessError) as error:
            print(f"ERROR: {error}", file=sys.stderr)
            failed = True
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
