"""Scan localisation against the hangar map.

Every station scan includes a full-dome coarse sweep that sees the floor, walls,
roof, catwalks and crane runways. Those surfaces are known exactly from the
hangar STL, so robust point-to-plane ICP from the platform's prior pose (survey,
crane encoders or Spot odometry) recovers the scanner pose to millimetre level.
This is map-based localisation; the simulator's true pose is never used.

The solver is a Gauss-Newton point-to-plane ICP with a Tukey robust weight and a
pre-built KD-tree of the map, so each scan localises in well under a second.
"""

from __future__ import annotations

import numpy as np

from ..geometry import small_rotation
from .hangar_map import HangarMap


def _voxel_subsample(p: np.ndarray, v: float) -> np.ndarray:
    import open3d as o3d
    return np.asarray(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(p)).voxel_down_sample(v).points)


def localize(pts_scanner: np.ndarray, T_prior: np.ndarray, hmap: HangarMap,
             schedule=((1.5, 0.50), (0.6, 0.20), (0.25, 0.08), (0.08, 0.03), (0.03, 0.012), (0.012, 0.006))) -> tuple[np.ndarray, dict]:
    """Return the refined scanner pose (4x4) and fit statistics.

    ``schedule`` lists (max correspondence distance, Tukey width) per stage.
    Points that the map does not explain (the object, people, clutter) get zero
    weight once the correspondence gate shrinks.
    """
    src = _voxel_subsample(pts_scanner, 0.10)
    if len(src) > 60_000:
        src = src[np.random.default_rng(0).choice(len(src), 60_000, replace=False)]
    T = T_prior.copy()
    info = {"inlier_fraction": 0.0, "rmse_m": float("nan"), "ok": False}
    r = np.zeros(0)
    ok = np.zeros(0, bool)
    for max_d, c in schedule:
        for _ in range(12):
            R, t = T[:3, :3], T[:3, 3]
            w = src @ R.T + t
            d, j = hmap.tree.query(w, k=1, distance_upper_bound=max_d, workers=-1)
            ok = np.isfinite(d)
            if ok.sum() < 50:
                break
            q, n, p = hmap.pts[j[ok]], hmap.normals[j[ok]], w[ok]
            r = np.einsum("ij,ij->i", p - q, n)
            u = np.clip(r / c, -1, 1)
            wt = (1 - u ** 2) ** 2 * (np.abs(r) < c)
            J = np.hstack([np.cross(p - t, n), n])          # d r / d [omega, delta]
            H = (J * wt[:, None]).T @ J + np.eye(6) * 1e-9
            g = (J * wt[:, None]).T @ r
            x = -np.linalg.solve(H, g)
            dR = small_rotation(*x[:3])
            Tn = np.eye(4)
            Tn[:3, :3] = dR @ R
            Tn[:3, 3] = t + x[3:]      # rotation is applied about the current scanner centre
            T = Tn
            if np.linalg.norm(x[3:]) < 1e-5 and np.linalg.norm(x[:3]) < 1e-6:
                break
        if len(r) == 0:
            continue
        inl = np.abs(r) < c
        info = {"inlier_fraction": float(inl.mean()),
                "rmse_m": float(np.sqrt(np.mean(r[inl] ** 2))) if inl.any() else float("nan"),
                "ok": bool(inl.sum() > 500)}
    if not info["ok"]:
        return T_prior.copy(), info      # keep the platform prior; the caller logs it
    return T, info
