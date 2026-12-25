"""Reconstruct right-handed body poses and kinematics from ordered marker observations."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.signal import savgol_filter
from scipy.spatial.transform import Rotation


@dataclass
class BodyFrame:
    origin_local_mm: np.ndarray
    axes_local: np.ndarray  # columns: forward, left, up
    base_markers: list[int]
    front_marker: int
    top_markers: list[int]


def build_body_frame(
    template: np.ndarray,
    base_markers: list[int],
    front_marker: int,
    top_markers: list[int],
) -> BodyFrame:
    n_markers = len(template)
    ids = base_markers + [front_marker] + top_markers
    if len(base_markers) < 3 or not top_markers or len(ids) != len(set(ids)):
        raise ValueError("Use disjoint base, front and upper marker IDs")
    if template.ndim != 2 or template.shape[1] != 3 or not np.isfinite(template).all():
        raise ValueError("Expected a finite M x 3 marker template")
    if min(ids) < 1 or max(ids) > n_markers:
        raise ValueError(f"marker IDs {ids} outside asset range 1..{n_markers}")

    base = template[np.asarray(base_markers) - 1]
    origin = base.mean(axis=0)

    # Fit the plane of the base markers and choose the normal that points
    # toward the upper markers.
    _, values, vt = np.linalg.svd(base - origin, full_matrices=False)
    if values[1] < 1e-8:
        raise ValueError("Collinear base markers cannot define the body plane")
    up = vt[2]
    top = template[np.asarray(top_markers) - 1]
    top_center = top.mean(axis=0)
    height = np.dot(up, top_center - origin)
    if abs(height) < 1e-6:
        raise ValueError("Upper markers do not distinguish the two plane normals")
    if height < 0:
        up = -up
    up = up / np.linalg.norm(up)

    front_point = template[front_marker - 1]
    forward = front_point - origin
    forward = forward - np.dot(forward, up) * up
    if np.linalg.norm(forward) < 1e-6:
        raise ValueError("front marker projects onto the base centre; cannot define forward")
    forward = forward / np.linalg.norm(forward)

    # x forward, y left, z up is right handed (x cross y = z).
    left = np.cross(up, forward)
    left = left / np.linalg.norm(left)
    axes = np.column_stack([forward, left, up])
    if np.linalg.det(axes) < 0:
        axes[:, 1] *= -1

    return BodyFrame(
        origin_local_mm=origin,
        axes_local=axes,
        base_markers=base_markers,
        front_marker=front_marker,
        top_markers=top_markers,
    )


def kabsch(reference: np.ndarray, observed: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Rigid transform reference -> observed and per-point residual (mm)."""
    if reference.shape != observed.shape or reference.ndim != 2 or reference.shape[1] != 3:
        raise ValueError("Expected two matching N x 3 point sets")
    if len(reference) < 3 or not np.isfinite(reference).all() or not np.isfinite(observed).all():
        raise ValueError("At least three finite coordinate pairs are required")
    cr = reference.mean(axis=0)
    co = observed.mean(axis=0)
    cov = (reference - cr).T @ (observed - co)
    u, singular, vt = np.linalg.svd(cov)
    if singular[1] <= 1e-10 * singular[0]:
        raise ValueError("Collinear observations do not determine a unique rotation")
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt[-1, :] *= -1
        rotation = vt.T @ u.T
    translation = co - rotation @ cr
    predicted = (rotation @ reference.T).T + translation
    residual = np.linalg.norm(predicted - observed, axis=1)
    return rotation, translation, residual


def compute_raw_poses(
    template: np.ndarray,
    markers_mm: np.ndarray,
    body_frame: BodyFrame,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return body origin (m), body axes in world, and fit RMSE (mm)."""
    if markers_mm.ndim != 3 or markers_mm.shape[1:] != template.shape:
        raise ValueError("Frame and template marker dimensions differ")
    n_frames = len(markers_mm)
    positions_m = np.full((n_frames, 3), np.nan, dtype=float)
    body_axes = np.full((n_frames, 3, 3), np.nan, dtype=float)
    residuals = np.full(n_frames, np.nan, dtype=float)
    for f in range(n_frames):
        observed = markers_mm[f]
        present = np.isfinite(observed).all(axis=1)
        try:
            rotation, translation, residual = kabsch(template[present], observed[present])
        except ValueError as exc:
            raise ValueError(f"Frame {f+1}: {exc}") from exc
        origin_world_mm = rotation @ body_frame.origin_local_mm + translation
        positions_m[f] = origin_world_mm / 1000.0
        body_axes[f] = rotation @ body_frame.axes_local
        residuals[f] = float(np.sqrt(np.mean(residual * residual)))
    return positions_m, body_axes, residuals


def project_to_rotations(matrices: np.ndarray) -> np.ndarray:
    out = np.empty_like(matrices)
    for i, matrix in enumerate(matrices):
        u, _, vt = np.linalg.svd(matrix)
        rotation = u @ vt
        if np.linalg.det(rotation) < 0:
            u[:, -1] *= -1
            rotation = u @ vt
        out[i] = rotation
    return out


def smooth_body_axes(body_axes: np.ndarray, window: int, polyorder: int) -> np.ndarray:
    if window % 2 == 0:
        raise ValueError("savgol window must be odd")
    if window > len(body_axes):
        window = len(body_axes) if len(body_axes) % 2 else len(body_axes) - 1
    smoothed = np.empty_like(body_axes)
    for i in range(3):
        smoothed[:, :, i] = savgol_filter(body_axes[:, :, i], window, polyorder, axis=0, mode="interp")
    return project_to_rotations(smoothed)


def make_quaternions(rotations: np.ndarray) -> np.ndarray:
    """Body -> world rotations to continuous xyzw quaternions."""
    quats = Rotation.from_matrix(rotations).as_quat()
    for i in range(1, len(quats)):
        if np.dot(quats[i], quats[i - 1]) < 0:
            quats[i] *= -1
    return quats


def angular_velocity_world(rotations: np.ndarray, time_s: np.ndarray) -> np.ndarray:
    """World-frame angular velocity from body->world rotations."""
    n = len(rotations)
    omega = np.zeros((n, 3), dtype=float)
    for i in range(n):
        if i == 0:
            rel = rotations[1] @ rotations[0].T
            dt = time_s[1] - time_s[0]
        elif i == n - 1:
            rel = rotations[-1] @ rotations[-2].T
            dt = time_s[-1] - time_s[-2]
        else:
            rel = rotations[i + 1] @ rotations[i - 1].T
            dt = time_s[i + 1] - time_s[i - 1]
        omega[i] = Rotation.from_matrix(rel).as_rotvec() / dt
    return omega


def build_derived(
    raw_positions_m: np.ndarray,
    raw_body_axes: np.ndarray,
    time_s: np.ndarray,
    raw_fit_rmse_mm: np.ndarray,
    window: int,
    polyorder: int,
) -> dict[str, np.ndarray]:
    n = len(time_s)
    if n < 3 or not np.isfinite(time_s).all() or np.any(np.diff(time_s) <= 0):
        raise ValueError("Need at least three strictly increasing, finite timestamps")
    if window <= 0 or window % 2 == 0 or polyorder < 0:
        raise ValueError("Window must be positive and odd, order nonnegative")
    if n < window:
        window = n if n % 2 else n - 1
    if window <= polyorder:
        raise ValueError("Savitzky-Golay window must exceed polynomial order")
    positions = savgol_filter(raw_positions_m, window, polyorder, axis=0, mode="interp")
    axes = smooth_body_axes(raw_body_axes, window, polyorder)

    velocity = np.gradient(positions, time_s, axis=0, edge_order=2)
    acceleration = np.gradient(velocity, time_s, axis=0, edge_order=2)
    speed = np.linalg.norm(velocity, axis=1)
    accel_norm = np.linalg.norm(acceleration, axis=1)

    quats = make_quaternions(axes)
    euler = Rotation.from_matrix(axes).as_euler("ZYX")
    yaw_wrapped = euler[:, 0]
    yaw_unwrapped = np.unwrap(euler[:, 0])
    pitch = euler[:, 1]
    roll = euler[:, 2]
    yaw_rate = np.gradient(yaw_unwrapped, time_s, edge_order=2)

    omega_world = angular_velocity_world(axes, time_s)
    ang_speed = np.linalg.norm(omega_world, axis=1)

    # Course is meaningful only while moving.  Keep it wrapped because a
    # navigation algorithm's heading is normally reported in [-pi, pi].
    course = np.full(n, np.nan, dtype=float)
    moving = np.hypot(velocity[:, 0], velocity[:, 1]) >= 0.05
    course[moving] = np.arctan2(velocity[moving, 1], velocity[moving, 0])
    sideslip = np.full(n, np.nan, dtype=float)
    sideslip[moving] = np.arctan2(
        np.sin(course[moving] - yaw_wrapped[moving]),
        np.cos(course[moving] - yaw_wrapped[moving]),
    )

    # Express planar velocity in the car body frame (x forward, y left).
    v_body = np.einsum("nij,nj->ni", np.transpose(axes, (0, 2, 1)), velocity)

    return {
        "positions": positions,
        "axes": axes,
        "quaternions": quats,
        "yaw": yaw_wrapped,
        "yaw_unwrapped": yaw_unwrapped,
        "pitch": pitch,
        "roll": roll,
        "yaw_rate": yaw_rate,
        "velocity": velocity,
        "speed": speed,
        "acceleration": acceleration,
        "accel_norm": accel_norm,
        "omega_world": omega_world,
        "ang_speed": ang_speed,
        "course": course,
        "sideslip": sideslip,
        "v_body": v_body,
        "fit_rmse_mm": raw_fit_rmse_mm,
    }
