"""Estimate vehicle poses from a ten-marker capture and audit occlusion sensitivity."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from build_trajectory import build_body_frame, build_derived, compute_raw_poses
from xingying_io import read_mars, read_named_track, seconds_from_start

ROOT = Path(__file__).resolve().parents[1]
# The most common six-marker visibility pattern in nav_teb11.
KEEP = (1, 2, 3, 7, 8, 9)


def load_sample(path: Path):
    with np.load(path, allow_pickle=False) as data:
        return data["template_mm"], data["markers_mm"].astype(float), data["elapsed_ms"]


def angular_difference(a, b):
    """Return magnitude of the shortest angular difference, in radians."""
    return np.abs(np.arctan2(np.sin(a - b), np.cos(a - b)))


def evaluate(template, observations, timestamps_ms):
    if template.shape != (10, 3) or len(observations) != len(timestamps_ms):
        raise ValueError("Expected a ten-marker template and one timestamp per frame")
    time = seconds_from_start(timestamps_ms)
    body = build_body_frame(template, [1, 2, 3, 4, 5, 6], 7, [8, 9, 10])
    xyz, axes, rmse = compute_raw_poses(template, observations, body)
    pose = build_derived(xyz, axes, time, rmse, window=21, polyorder=3)
    visible = np.isfinite(observations).all(axis=2)
    counts = visible.sum(axis=1)
    full = counts == 10
    xy = pose["positions"][:, :2]
    report = {
        "frames": len(time),
        "duration_s": float(time[-1]),
        "mean_hz": float((len(time) - 1) / time[-1]),
        "complete_frames": int(full.sum()),
        "partial_frames": int((~full).sum()),
        "min_visible": int(counts.min()),
        "path_xy_m": float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()),
        "fit_rmse_mm": {
            "mean": float(rmse.mean()),
            "p95": float(np.percentile(rmse, 95)),
            "max": float(rmse.max()),
            "peak_time_s": float(time[rmse.argmax()]),
            "frames_over_5mm": int((rmse > 5).sum()),
        },
    }

    # Compare both estimates on the same fully visible frames before any filtering.
    # A full fit is a baseline, not an independent measurement of absolute accuracy.
    if full.any():
        mask = np.isin(np.arange(1, 11), KEEP)
        partial = observations[full].copy()
        partial[:, ~mask] = np.nan
        alt_xyz, alt_axes, _ = compute_raw_poses(template, partial, body)
        delta_xy = np.linalg.norm(alt_xyz[:, :2] - xyz[full, :2], axis=1) * 1000
        yaw = np.arctan2(axes[full, 1, 0], axes[full, 0, 0])
        alt_yaw = np.arctan2(alt_axes[:, 1, 0], alt_axes[:, 0, 0])
        delta_yaw = np.rad2deg(angular_difference(alt_yaw, yaw))
        report["occlusion_replay"] = {
            "kept_marker_ids": KEEP,
            "observed_frames_with_exact_mask": int(np.all(visible == mask, axis=1).sum()),
            "paired_frames": int(full.sum()),
            "xy_difference_p95_mm": float(np.percentile(delta_xy, 95)),
            "yaw_difference_p95_deg": float(np.percentile(delta_yaw, 95)),
        }
    return time, counts, pose, report


def export_csv(path, time, counts, pose, absolute_ms=None):
    columns = {
        "time_s": time, "visible": counts, "fit_rmse_mm": pose["fit_rmse_mm"],
        "yaw_rad": pose["yaw"], "yaw_rate_radps": pose["yaw_rate"],
        "course_rad": pose["course"], "sideslip_rad": pose["sideslip"],
        "speed_mps": pose["speed"], "accel_mps2": pose["accel_norm"],
        "v_forward_mps": pose["v_body"][:, 0], "v_left_mps": pose["v_body"][:, 1],
    }
    for field, labels in [
        ("positions", "x_m y_m z_m"), ("quaternions", "qx qy qz qw"),
        ("velocity", "vx_mps vy_mps vz_mps"), ("acceleration", "ax_mps2 ay_mps2 az_mps2"),
        ("omega_world", "omega_x_radps omega_y_radps omega_z_radps"),
    ]:
        columns.update(zip(labels.split(), pose[field].T))
    if absolute_ms is not None:
        columns["timestamp_ms"] = absolute_ms
    formats = ["%d" if name in ("visible", "timestamp_ms") else "%.10g" for name in columns]
    np.savetxt(path, np.column_stack(list(columns.values())), fmt=formats,
               delimiter=",", header=",".join(columns), comments="")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--sample", type=Path, help="Portable NPZ, defaults to nav_teb11")
    source.add_argument("--raw", nargs=2, type=Path, metavar=("ASSET.mars", "TRACK.trb"))
    parser.add_argument("--out", type=Path, default=ROOT / "output")
    parser.add_argument("--plot", action="store_true", help="Also render a diagnostic PNG")
    args = parser.parse_args()
    if args.raw:
        asset, track = args.raw
        template = read_mars(asset, marker_count=10)
        named = read_named_track(track, 10, template.marker_names)
        inputs = template.positions_mm, named.markers_mm, named.timestamps_ms
        prefix = track.stem
    else:
        sample = args.sample or ROOT / "samples/nav_teb11.npz"
        inputs = load_sample(sample)
        prefix = sample.stem
    time, counts, pose, report = evaluate(*inputs)
    args.out.mkdir(parents=True, exist_ok=True)
    export_csv(args.out / f"{prefix}_pose.csv", time, counts, pose, inputs[2] if args.raw else None)
    text = json.dumps(report, indent=2, allow_nan=False)
    (args.out / f"{prefix}_summary.json").write_text(text + "\n", encoding="utf8")
    print(text)
    if args.plot:
        from plot_report import plot
        plot(args.out / f"{prefix}.png", time, counts, pose)


if __name__ == "__main__":
    main()
