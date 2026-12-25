"""Readers for XINGYING 3.4 marker-set assets and post-process track files.

A named frame block has a 24-byte header followed by 36-byte marker records.
In post-processed captures all markers are normally present (10 records =
384 bytes per frame).  Live captures can omit markers that were not recognised
in a particular frame, so the number of marker records can vary from frame to
frame; marker record order can also differ.  This module therefore locates
frames by their validated headers and stores markers by ID, using NaN for
missing markers.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import struct
from typing import Union
import warnings

import numpy as np

FRAME_PREFIX = bytes.fromhex("0200000000000006")
FRAME_HEADER_BYTES = 24
MARKER_RECORD_BYTES = 36
_UNIX_MS_MIN = 1_000_000_000_000
_UNIX_MS_MAX = 4_000_000_000_000


@dataclass
class MarkerSetTemplate:
    path: Path
    positions_mm: np.ndarray  # (n_markers, 3)
    marker_names: list[str]
    linkage_count: int
    segment_count: int
    template_type: int


@dataclass
class NamedTrack:
    path: Path
    timestamps_ms: np.ndarray
    frame_numbers: np.ndarray
    markers_mm: np.ndarray  # (n_frames, n_markers, 3), NaN when missing
    marker_names: list[str]
    header_offset: int
    frame_record_bytes: int | None  # None when frame record sizes vary
    trailing_bytes: int
    marker_present: np.ndarray  # (n_frames, n_markers) bool
    marker_counts: np.ndarray  # (n_frames,) int
    frame_sizes_bytes: np.ndarray  # (n_frames,) int
    frame_offsets: np.ndarray  # (n_frames,) int


def _parse_ini_sections(path: Path) -> dict[str, list[str]]:
    sections: dict[str, list[str]] = {}
    current = None
    for raw in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = raw.strip()
        if not line:
            continue
        if line.startswith("[") and line.endswith("]"):
            current = line[1:-1].strip()
            sections.setdefault(current, [])
            continue
        if current is not None:
            sections[current].append(line)
    return sections


def _section_number(lines: list[str], key: str = "NumberOf") -> int:
    for line in lines:
        if line.startswith(key + "="):
            try:
                return int(line.split("=", 1)[1].strip())
            except ValueError:
                return 0
    return 0


def read_mars(path: Union[str, Path], marker_count: int | None = None) -> MarkerSetTemplate:
    """Read a .mars MarkerSet/Rigid template (ModelPose + marker names)."""
    path = Path(path)
    sections = _parse_ini_sections(path)

    pose_rows: list[tuple[int, np.ndarray]] = []
    for line in sections.get("ModelPose", []):
        if not line or line[0] not in "0123456789":
            continue
        parts = [p.strip() for p in line.split(",")]
        if len(parts) < 4:
            continue
        try:
            marker_id = int(parts[0])
            xyz = np.array([float(parts[1]), float(parts[2]), float(parts[3])])
        except ValueError:
            continue
        pose_rows.append((marker_id, xyz))

    if not pose_rows:
        raise ValueError(f"{path}: no [ModelPose] rows found")
    ids = np.array([m for m, _ in pose_rows], dtype=int)
    positions = np.array([p for _, p in pose_rows], dtype=float)
    n_pose = _section_number(sections.get("ModelPose", []))
    if n_pose and len(pose_rows) != n_pose:
        warnings.warn(f"{path}: ModelPose NumberOf={n_pose}, parsed {len(pose_rows)} rows")
    if marker_count is not None and len(pose_rows) != marker_count:
        raise ValueError(
            f"{path}: expected {marker_count} markers from the capture, "
            f"asset ModelPose has {len(pose_rows)}"
        )

    order = np.argsort(ids)
    ids = ids[order]
    positions = positions[order]
    if not np.array_equal(ids, np.arange(1, len(ids) + 1)):
        raise ValueError(f"{path}: ModelPose marker IDs are not a contiguous 1..N sequence")

    names: list[str] = []
    for line in sections.get("Markers", []):
        if not line or line[0] not in "0123456789":
            continue
        parts = [p.strip() for p in line.split(",")]
        if len(parts) >= 2:
            names.append(parts[1])
    if len(names) != len(ids):
        names = [str(i) for i in range(1, len(ids) + 1)]

    template_type = 0
    for line in sections.get("TemplateType", []):
        if line.startswith("TemplateType="):
            try:
                template_type = int(line.split("=", 1)[1].strip())
            except ValueError:
                pass

    return MarkerSetTemplate(
        path=path,
        positions_mm=positions,
        marker_names=names,
        linkage_count=_section_number(sections.get("Linkages", [])),
        segment_count=_section_number(sections.get("Segments", [])),
        template_type=template_type,
    )


def _parse_frame_header(data: bytes, offset: int) -> tuple[int, int, int] | None:
    """Return (frame_id, timestamp_ms, header_field) for a valid frame header."""
    if offset < 0 or offset + FRAME_HEADER_BYTES > len(data):
        return None
    if data[offset : offset + 8] != FRAME_PREFIX:
        return None
    frame_type, flags, frame_id, header_field, timestamp_ms = struct.unpack_from(
        "<IIIIQ", data, offset
    )
    if frame_type != 2 or flags != 0x06000000 or frame_id <= 0:
        return None
    if not (_UNIX_MS_MIN <= timestamp_ms < _UNIX_MS_MAX):
        return None
    return int(frame_id), int(timestamp_ms), int(header_field)


def _parse_marker_block(
    data: bytes,
    frame_start: int,
    next_frame_start: int,
    marker_count: int,
) -> list[tuple[int, float, float, float]] | None:
    """Parse the marker records of one frame, or return None if malformed."""
    span = next_frame_start - frame_start - FRAME_HEADER_BYTES
    if span < 0 or span % MARKER_RECORD_BYTES != 0:
        return None
    n_records = span // MARKER_RECORD_BYTES
    if n_records > marker_count:
        return None
    records: list[tuple[int, float, float, float]] = []
    seen: set[int] = set()
    for i in range(n_records):
        rec = frame_start + FRAME_HEADER_BYTES + i * MARKER_RECORD_BYTES
        marker_id, x, y, z = struct.unpack_from("<Ifff", data, rec)
        if not (1 <= marker_id <= marker_count) or marker_id in seen:
            return None
        if not (np.isfinite(x) and np.isfinite(y) and np.isfinite(z)):
            return None
        seen.add(marker_id)
        records.append((int(marker_id), float(x), float(y), float(z)))
    return records


def _find_frame_chain(
    data: bytes,
    marker_count: int,
) -> tuple[list[tuple[int, int, int, list[tuple[int, float, float, float]]]], int]:
    """Find the valid sequential frame chain and return (frames, trailing bytes).

    Each frame tuple is (offset, frame_id, timestamp_ms, marker_records).
    """
    candidates: list[tuple[int, int, int]] = []
    cursor = 0
    while True:
        idx = data.find(FRAME_PREFIX, cursor)
        if idx < 0:
            break
        cursor = idx + 1
        header = _parse_frame_header(data, idx)
        if header is not None:
            candidates.append((idx, header[0], header[1]))
    if not candidates:
        raise ValueError("could not locate any XINGYING frame headers")

    by_id: dict[int, list[tuple[int, int]]] = {}
    for offset, frame_id, timestamp in candidates:
        by_id.setdefault(frame_id, []).append((offset, timestamp))
    for values in by_id.values():
        values.sort()

    start_candidates = by_id.get(1, [])
    if not start_candidates:
        raise ValueError("XINGYING frame sequence does not start at frame 1")

    best: list[tuple[int, int, int, list[tuple[int, float, float, float]]]] = []
    for start_offset, start_timestamp in start_candidates:
        previous_offset = start_offset
        previous_timestamp = start_timestamp
        frame_id = 1
        valid = True
        blocks: list[list[tuple[int, float, float, float]]] = []
        offsets: list[tuple[int, int, int]] = [(start_offset, 1, start_timestamp)]
        # A non-empty frame chain must at least have its first frame fully
        # parseable; the next frame or EOF provides its endpoint.
        while True:
            next_candidates = [
                (offset, ts)
                for offset, ts in by_id.get(frame_id + 1, [])
                if offset > previous_offset and ts > previous_timestamp
            ]
            chosen = None
            for next_offset, next_timestamp in next_candidates:
                records = _parse_marker_block(data, previous_offset, next_offset, marker_count)
                if records is None:
                    continue
                # This candidate is only accepted when the current block is
                # well formed; it becomes the next frame.
                chosen = (next_offset, next_timestamp, records)
                break
            if chosen is None:
                break
            next_offset, next_timestamp, records = chosen
            blocks.append(records)
            offsets.append((next_offset, frame_id + 1, next_timestamp))
            previous_offset = next_offset
            previous_timestamp = next_timestamp
            frame_id += 1

        # Parse the final frame, whose endpoint is EOF.
        last_records = _parse_marker_block(data, previous_offset, len(data), marker_count)
        if last_records is None:
            # Maybe this chain stopped before the actual last frame; only
            # accept it if it reaches EOF cleanly.
            continue

        # Reconstruct the chain with marker records for all frames.
        full_chain = []
        for index, (offset, fid, timestamp) in enumerate(offsets):
            records = blocks[index] if index < len(blocks) else last_records
            full_chain.append((offset, fid, timestamp, records))
        # Ensure no later plausible frame header exists after this chain.
        later = [
            c for c in candidates
            if c[0] > offsets[-1][0] and c[1] > offsets[-1][1]
        ]
        if later:
            # A false prefix inside marker data is possible in principle.  Only
            # accept a chain that includes all headers with greater frame IDs
            # (for legitimate files this is empty).
            valid = False
        if valid and len(full_chain) > len(best):
            best = full_chain

    if not best:
        raise ValueError("could not identify a complete, contiguous XINGYING frame sequence")

    last_offset, last_id, last_timestamp, last_records = best[-1]
    end = last_offset + FRAME_HEADER_BYTES + len(last_records) * MARKER_RECORD_BYTES
    trailing = len(data) - end
    if trailing < 0:
        raise ValueError("malformed frame chain")
    return best, trailing


def read_named_track(
    path: Union[str, Path],
    marker_count: int,
    marker_names: list[str] | None = None,
) -> NamedTrack:
    """Read named-marker records from a .trb (fixed or variable frame size)."""
    path = Path(path)
    data = path.read_bytes()

    frames, trailing = _find_frame_chain(data, marker_count)
    n_frames = len(frames)
    if n_frames <= 0:
        raise ValueError(f"{path}: no complete frames found")
    header_offset = frames[0][0]
    if header_offset % 4 != 0:
        warnings.warn(f"{path}: unusual frame header offset {header_offset}")

    timestamps = np.empty(n_frames, dtype=np.int64)
    frame_numbers = np.empty(n_frames, dtype=np.int64)
    markers = np.full((n_frames, marker_count, 3), np.nan, dtype=np.float64)
    marker_present = np.zeros((n_frames, marker_count), dtype=bool)
    marker_counts = np.empty(n_frames, dtype=np.int64)
    frame_offsets = np.empty(n_frames, dtype=np.int64)
    frame_sizes = np.empty(n_frames, dtype=np.int64)

    next_offsets = [f[0] for f in frames[1:]] + [len(data)]
    for f, (offset, frame_id, timestamp_ms, records) in enumerate(frames):
        timestamps[f] = timestamp_ms
        frame_numbers[f] = frame_id
        frame_offsets[f] = offset
        frame_sizes[f] = next_offsets[f] - offset
        marker_counts[f] = len(records)
        for marker_id, x, y, z in records:
            markers[f, marker_id - 1] = (x, y, z)
            marker_present[f, marker_id - 1] = True

    if not np.array_equal(frame_numbers, np.arange(1, n_frames + 1)):
        raise ValueError(f"{path}: frame numbers are not a contiguous 1..{n_frames} sequence")
    if trailing != 0:
        warnings.warn(f"{path}: {trailing} trailing bytes after the last frame")

    unique_sizes = np.unique(frame_sizes)
    frame_record_bytes = int(unique_sizes[0]) if len(unique_sizes) == 1 else None

    return NamedTrack(
        path=path,
        timestamps_ms=timestamps,
        frame_numbers=frame_numbers,
        markers_mm=markers,
        marker_names=marker_names or [str(i) for i in range(1, marker_count + 1)],
        header_offset=header_offset,
        frame_record_bytes=frame_record_bytes,
        trailing_bytes=trailing,
        marker_present=marker_present,
        marker_counts=marker_counts,
        frame_sizes_bytes=frame_sizes,
        frame_offsets=frame_offsets,
    )


def seconds_from_start(timestamps_ms: np.ndarray) -> np.ndarray:
    ts = timestamps_ms.astype(np.float64)
    return (ts - ts[0]) / 1000.0
