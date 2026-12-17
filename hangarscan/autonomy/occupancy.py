"""World model for safe motion, built only from sensed data.

:class:`Occupancy` holds the cells near sensed object points. :class:`FreeSpace`
holds the cells that a finished scan has looked *through*. Space that is in
neither is unknown, and neither the Spots nor the crane may enter it: a surface
that no scanner has seen yet must not be mistaken for an empty floor.
"""

from __future__ import annotations

import numpy as np
from scipy.ndimage import distance_transform_edt, minimum_filter
from scipy.spatial import cKDTree


class Occupancy:
    """Point-based occupancy with fast clearance queries."""

    def __init__(self, voxel: float = 0.15):
        self.voxel = voxel
        self._keys: set = set()
        self._tree = None
        self._pts = np.zeros((0, 3))
        self._dirty = False

    def add(self, pts: np.ndarray):
        """Insert sensed object or obstacle points."""
        if len(pts) == 0:
            return
        k = np.unique(np.floor(pts / self.voxel).astype(np.int64), axis=0)
        new = [tuple(r) for r in k if tuple(r) not in self._keys]
        if new:
            self._keys.update(new)
            self._pts = np.vstack([self._pts, (np.array(new) + 0.5) * self.voxel])
            self._dirty = True

    def _ensure(self):
        if self._dirty or self._tree is None:
            self._tree = cKDTree(self._pts) if len(self._pts) else None
            self._dirty = False

    def clearance(self, q: np.ndarray) -> np.ndarray:
        """Distance (m) from query points to the nearest occupied cell centre."""
        self._ensure()
        q = np.atleast_2d(q)
        if self._tree is None:
            return np.full(len(q), np.inf)
        d, _ = self._tree.query(q, k=1, workers=-1)
        return d - self.voxel * 0.87

    def segment_clear(self, a: np.ndarray, b: np.ndarray, margin: float) -> bool:
        """True when every sample along the segment keeps ``margin`` from occupied cells."""
        n = max(2, int(np.linalg.norm(b - a) / 0.2) + 1)
        s = np.linspace(0, 1, n)[:, None]
        return bool(np.all(self.clearance(a + (b - a) * s) > margin))

    def column_clear(self, p: np.ndarray, z_top: float, margin: float) -> bool:
        """True when the vertical column above ``p`` up to ``z_top`` is clear (crane hoist path)."""
        return self.segment_clear(p, np.array([p[0], p[1], z_top]), margin)

    def points(self) -> np.ndarray:
        return self._pts


class FreeSpace:
    """Voxels proven empty because a measured range passed through them."""

    def __init__(self, bounds: np.ndarray, z_top: float, voxel: float = 0.25):
        self.h = voxel
        self.lo = np.array([bounds[0][0], bounds[0][1], 0.0])
        size = np.array([bounds[1][0], bounds[1][1], z_top]) - self.lo
        self.free = np.zeros(tuple(np.ceil(size / voxel).astype(int)), bool)
        self._dist = None            # 3D distance to the nearest unknown cell
        self._dist_floor = None      # the same in plan view, for the height band of a ground robot
        self._band = None

    def add_scan(self, T: np.ndarray, pts: np.ndarray, bin_deg: float = 0.25) -> None:
        """Mark the cells that the scanner at pose ``T`` looked through as free.

        ``pts`` are the returns in the scanner frame. They are reduced to a range image
        holding the nearest return per direction. A cell is free when its direction gave a
        return and every return within the angle the cell spans lies behind it. Directions
        without a return prove nothing.
        """
        b = np.radians(bin_deg)
        na, ne = int(round(2 * np.pi / b)), int(round(np.pi / b)) + 1
        r = np.linalg.norm(pts, axis=1)
        a = np.round((np.arctan2(pts[:, 1], pts[:, 0]) + np.pi) / b).astype(np.int64) % na
        e = np.round((np.arcsin(np.clip(pts[:, 2] / np.maximum(r, 1e-9), -1, 1)) + np.pi / 2) / b).astype(np.int64)
        img = np.full((na, ne), np.inf, np.float32)
        np.minimum.at(img, (a, e), r.astype(np.float32))
        seen = np.isfinite(img)

        cell = np.argwhere(~self.free)
        q = ((cell + 0.5) * self.h + self.lo - T[:3, 3]) @ T[:3, :3]
        d = np.linalg.norm(q, axis=1)
        a = np.round((np.arctan2(q[:, 1], q[:, 0]) + np.pi) / b).astype(np.int64) % na
        el = np.arcsin(np.clip(q[:, 2] / np.maximum(d, 1e-9), -1, 1))
        e = np.round((el + np.pi / 2) / b).astype(np.int64)
        half = np.degrees(0.5 * self.h / np.maximum(d, self.h)) / bin_deg      # half a cell, in bins
        ok = np.zeros(len(cell), bool)
        widths, lower = [0, 1, 2, 4, 8, 16, 32, 64, 128], -1.0
        for w in widths:
            m = (half > lower) & (half <= w) if w else half <= 0.5
            lower = max(w, 0.5)
            if m.any():
                near = minimum_filter(img, size=2 * w + 1, mode=("wrap", "nearest")) if w else img
                ok[m] = seen[a[m], e[m]] & (d[m] + 0.5 * self.h < near[a[m], e[m]])
        self.free[tuple(cell[ok].T)] = True
        self._dist = self._dist_floor = None

    def add_column(self, p: np.ndarray, radius: float, z0: float, z1: float) -> None:
        """Mark a vertical cylinder as free because a platform physically occupies it."""
        x = self.lo[0] + (np.arange(self.free.shape[0]) + 0.5) * self.h
        y = self.lo[1] + (np.arange(self.free.shape[1]) + 0.5) * self.h
        m = (x[:, None] - p[0]) ** 2 + (y[None] - p[1]) ** 2 <= radius ** 2
        a, b = max(0, int(z0 / self.h)), int(np.ceil(z1 / self.h))
        self.free[:, :, a:b][m] = True
        self._dist = self._dist_floor = None

    def floor_distance(self, xy: np.ndarray, z0: float, z1: float) -> np.ndarray:
        """Horizontal distance (m) from ``xy`` to the nearest column not proven free between ``z0`` and ``z1``."""
        if self._dist_floor is None or self._band != (z0, z1):
            a, b = int(z0 / self.h), int(np.ceil(z1 / self.h))
            self._dist_floor = distance_transform_edt(self.free[:, :, a:b].all(2)) * self.h
            self._band = (z0, z1)
        return self._look_up(self._dist_floor, np.atleast_2d(xy)[:, :2], self.lo[:2])

    def distance(self, pts: np.ndarray) -> np.ndarray:
        """Distance (m) from each point to the nearest cell that is not proven free."""
        if self._dist is None:
            self._dist = distance_transform_edt(self.free) * self.h
        return self._look_up(self._dist, np.atleast_2d(pts), self.lo)

    def _look_up(self, grid: np.ndarray, q: np.ndarray, lo: np.ndarray) -> np.ndarray:
        k = np.floor((q - lo) / self.h).astype(int)
        ok = np.all((k >= 0) & (k < np.array(grid.shape)), axis=1)
        out = np.zeros(len(q))
        out[ok] = grid[tuple(k[ok].T)]
        return out
