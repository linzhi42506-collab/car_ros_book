"""Pack a XINGYING marker CSV export without absolute time or room origin."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def pack(directory: Path, output: Path) -> None:
    name = directory.name
    meta = json.loads((directory / f"{name}_metadata.json").read_text(encoding="utf8"))
    local = meta["body_frame"]["local_markers_mm"]
    template = np.array([local[str(i + 1)] for i in range(len(local))])
    n = meta["counts"]["frames"]
    xyz = np.full((n, len(template), 3), np.nan)
    time_ms = np.full(n, -1, dtype=np.int64)
    seen = np.zeros(xyz.shape[:2], dtype=bool)
    with (directory / f"{name}_markers.csv").open(encoding="utf8", newline="") as stream:
        for row in csv.DictReader(stream):
            f, m = int(row["frame"]) - 1, int(row["marker_id"]) - 1
            if not (0 <= f < n and 0 <= m < len(template)) or seen[f, m]:
                raise ValueError("Invalid or duplicate frame / marker ID")
            seen[f, m] = True
            stamp = int(row["timestamp_ms"])
            if time_ms[f] not in (-1, stamp):
                raise ValueError("Inconsistent time within a frame")
            time_ms[f] = stamp
            if row.get("present", "true").lower() not in ("false", "0"):
                point = [float(row[f"{axis}_mm"]) for axis in "xyz"]
                if not np.isfinite(point).all():
                    raise ValueError("Visible marker without finite coordinates")
                xyz[f, m] = point
    if not seen.all() or np.any(np.diff(time_ms) <= 0):
        raise ValueError("Incomplete CSV grid or non-increasing timestamps")
    # Changing the world origin preserves inter-marker distances and relative motion.
    origin = np.nanmean(xyz[0], axis=0)
    if not np.isfinite(origin).all():
        raise ValueError("No visible markers in the first frame")
    np.savez_compressed(output, template_mm=template, elapsed_ms=time_ms - time_ms[0],
                        markers_mm=(xyz - origin).astype(np.float32))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    pack(args.directory, args.output)
