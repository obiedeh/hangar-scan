"""Post-run scoring against the ground-truth object (simulator side only).

Implements the challenge metric: a surface sample is covered when a point of the
output cloud lies within 3 mm of it. Points further than 100 mm from the true
surface are rejected; points between 3 and 100 mm count in the RMS error.
"""

from __future__ import annotations

import numpy as np
import trimesh
from scipy.spatial import cKDTree


def score(object_mesh: trimesh.Trimesh, cloud: np.ndarray, n_samples: int = 400_000, seed: int = 0) -> dict:
    """Coverage at 3 mm and 100 mm (area weighted) and RMS point error in mm."""
    rng = np.random.default_rng(seed)
    samples, _ = trimesh.sample.sample_surface(object_mesh, n_samples, seed=int(rng.integers(1 << 31)))
    if len(cloud) == 0:
        return {"coverage_3mm": 0.0, "coverage_100mm": 0.0, "rms_mm": None, "points": 0}
    # tile-by-tile nearest-neighbour search keeps memory bounded for 100 M+ point clouds
    d = np.full(len(samples), np.inf)
    tile = 4.0
    cloud = np.asarray(cloud, np.float32)
    key = (np.floor(cloud[:, 0] / tile).astype(np.int64) + 1000) * 10000 + (np.floor(cloud[:, 1] / tile).astype(np.int64) + 1000)
    order = np.argsort(key, kind="stable")
    key = key[order]
    uk, starts = np.unique(key, return_index=True)
    ends = np.r_[starts[1:], len(order)]
    index = dict(zip(uk.tolist(), zip(starts.tolist(), ends.tolist())))
    del key
    sx = np.floor(samples[:, 0] / tile).astype(np.int64) + 1000
    sy = np.floor(samples[:, 1] / tile).astype(np.int64) + 1000
    skey = sx * 10000 + sy
    for k in np.unique(skey):
        sel = skey == k
        kx, ky = divmod(int(k), 10000)
        parts = [order[a:b] for dx in (-1, 0, 1) for dy in (-1, 0, 1)
                 for (a, b) in [index.get((kx + dx) * 10000 + ky + dy, (0, 0))] if b > a]
        if not parts:
            continue
        sub = cloud[np.concatenate(parts)]
        lo, hi = samples[sel].min(0) - 0.11, samples[sel].max(0) + 0.11
        sub = sub[np.all((sub >= lo) & (sub <= hi), axis=1)]
        if len(sub):
            d[sel], _ = cKDTree(sub).query(samples[sel], k=1, distance_upper_bound=0.1, workers=-1)
    # point-to-surface error: nearest surface sample is a proxy; refine with exact closest point on a subset
    sub = cloud[rng.choice(len(cloud), size=min(len(cloud), 60_000), replace=False)]
    _, dist, _ = trimesh.proximity.closest_point(object_mesh, sub)
    acc = dist <= 0.1
    return {
        "coverage_3mm": float(np.mean(d <= 0.003)),
        "coverage_100mm": float(np.mean(d <= 0.1)),
        "rms_mm": float(np.sqrt(np.mean(dist[acc] ** 2)) * 1000) if acc.any() else None,
        "median_point_error_mm": float(np.median(dist[acc]) * 1000) if acc.any() else None,
        "outlier_fraction": float(np.mean(~acc)),
        "points": int(len(cloud)),
        # coverage as a function of the distance threshold, for the sensitivity chart
        "coverage_curve": {f"{t}mm": float(np.mean(d <= t / 1000)) for t in (1, 2, 3, 5, 10, 25, 50, 100)},
    }
