#!/usr/bin/env python3
"""Merge store-sync conflict copies of resource samples and remove sidecars."""

from __future__ import annotations

import csv
import re
import tempfile
from pathlib import Path


ROOT = Path(
    "/run/user/1000/cursor_agent_stores/"
    "bc-15321764-1267-47d4-b5f9-05db552b423c/files/internal/"
    "third-batch/recon"
)
PATTERN = re.compile(r"^(.*)\.\d{4}-\d{2}-\d{2}T[^.]+\.[^.]+\.conflict\.csv$")


def read_csv(path: Path) -> tuple[list[str], dict[str, list[str]]]:
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.reader(stream)
        header = next(reader)
        rows = {row[0]: row for row in reader if row}
    return header, rows


def main() -> None:
    merged_files = 0
    recovered_rows = 0
    for conflict in sorted(ROOT.rglob("*.conflict.csv")):
        match = PATTERN.match(conflict.name)
        if not match:
            print(f"UNRECOGNIZED_CONFLICT {conflict}")
            continue
        winner = conflict.with_name(match.group(1) + ".csv")
        if not winner.is_file():
            raise FileNotFoundError(f"winner missing for {conflict}: {winner}")
        winner_header, winner_rows = read_csv(winner)
        conflict_header, conflict_rows = read_csv(conflict)
        if winner_header != conflict_header:
            raise ValueError(f"CSV headers differ: {winner} vs {conflict}")
        additions = {
            timestamp: row
            for timestamp, row in conflict_rows.items()
            if timestamp not in winner_rows
        }
        winner_rows.update(additions)
        ordered = [winner_rows[key] for key in sorted(winner_rows)]
        with tempfile.NamedTemporaryFile(
            "w",
            newline="",
            encoding="utf-8",
            dir=winner.parent,
            prefix=winner.name + ".",
            suffix=".tmp",
            delete=False,
        ) as stream:
            writer = csv.writer(stream)
            writer.writerow(winner_header)
            writer.writerows(ordered)
            temp_path = Path(stream.name)
        temp_path.replace(winner)
        conflict.unlink()
        merged_files += 1
        recovered_rows += len(additions)
        print(
            f"MERGED {conflict.name}: added={len(additions)} "
            f"total_samples={len(winner_rows)}"
        )
    print(f"CONFLICT_RECONCILIATION files={merged_files} recovered_rows={recovered_rows}")


if __name__ == "__main__":
    main()
