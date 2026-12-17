"""Rigid-body helpers shared by the simulator and the autonomy stack.

Poses are 4x4 homogeneous matrices in the hangar world frame (metres). Camera
convention: +z is the optical axis, +x is image right, +y is image down.
"""

from __future__ import annotations

import numpy as np


def look_at(eye: np.ndarray, target: np.ndarray, up_hint: np.ndarray | None = None) -> np.ndarray:
    """Return a camera pose at ``eye`` whose optical axis (+z) points at ``target``."""
    eye = np.asarray(eye, float)
    z = np.asarray(target, float) - eye
    z /= np.linalg.norm(z)
    up = np.array([0.0, 0.0, 1.0]) if up_hint is None else np.asarray(up_hint, float)
    if abs(np.dot(up, z)) > 0.98:
        up = np.array([1.0, 0.0, 0.0])
    x = np.cross(z, up)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, z, eye
    return T


def rot_from_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Rotation matrix from roll, pitch, yaw in radians (Z-Y-X order)."""
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def small_rotation(rx: float, ry: float, rz: float) -> np.ndarray:
    """Rotation for a small rotation vector (radians) via Rodrigues' formula."""
    v = np.array([rx, ry, rz], float)
    th = np.linalg.norm(v)
    if th < 1e-12:
        return np.eye(3)
    k = v / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


def perturb_pose(T: np.ndarray, pos_sigma, rot_sigma_rad, rng: np.random.Generator) -> np.ndarray:
    """Apply Gaussian position noise (world frame) and rotation noise (body frame) to a pose."""
    out = T.copy()
    out[:3, 3] += rng.normal(0.0, 1.0, 3) * np.broadcast_to(pos_sigma, 3)
    dr = rng.normal(0.0, 1.0, 3) * np.broadcast_to(rot_sigma_rad, 3)
    out[:3, :3] = T[:3, :3] @ small_rotation(*dr)
    return out


def transform(T: np.ndarray, pts: np.ndarray) -> np.ndarray:
    """Apply a 4x4 transform to an (N, 3) point array."""
    return pts @ T[:3, :3].T + T[:3, 3]


def invert(T: np.ndarray) -> np.ndarray:
    """Inverse of a rigid transform."""
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def pose_error(T_est: np.ndarray, T_true: np.ndarray) -> tuple[float, float]:
    """Translation (m) and rotation (deg) difference between two poses."""
    dt = float(np.linalg.norm(T_est[:3, 3] - T_true[:3, 3]))
    R = T_est[:3, :3].T @ T_true[:3, :3]
    ang = float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))
    return dt, ang
