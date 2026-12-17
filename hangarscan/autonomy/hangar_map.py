"""The hangar map: the only prior geometry the autonomy stack is allowed to read.

It serves three purposes: (1) a registration target, so every scan can be
localised against the building to millimetre level; (2) a filter that removes
hangar returns from the object cloud; (3) clearance checks for robot motion.
"""

from __future__ import annotations

import numpy as np
import open3d as o3d
import trimesh
from scipy.spatial import cKDTree


class HangarMap:
    """Point-sampled hangar surface with normals and fast distance queries."""

    def __init__(self, hangar_stl: str, spacing: float = 0.10):
        mesh = trimesh.load(hangar_stl, force="mesh")
        parts = mesh.split(only_watertight=False)
        self.mesh = max(parts, key=lambda p: len(p.faces)) if len(parts) > 1 else mesh
        n = int(self.mesh.area / spacing ** 2)
        pts, fid = trimesh.sample.sample_surface_even(self.mesh, n, seed=1)
        nrm = self.mesh.face_normals[fid]
        # The STL is a hollow solid with 0.5 m walls. Keep only the inner skin (the
        # surfaces a sensor inside the hangar can see): a step off the surface along
        # its normal must land inside the building's convex hull.
        hull = self.mesh.convex_hull
        inner = hull.contains(pts + nrm * 0.3)
        self.pts = pts[inner]
        self.normals = nrm[inner]
        self.tree = cKDTree(self.pts)
        self.bounds = self.mesh.bounds
        self.floor_z = 0.0
        self.spacing = spacing
        self._pcd = None

    def target_cloud(self) -> o3d.geometry.PointCloud:
        """Hangar samples with true surface normals (point-to-plane ICP target)."""
        if self._pcd is None:
            pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(self.pts))
            pc.normals = o3d.utility.Vector3dVector(self.normals)
            self._pcd = pc
        return self._pcd

    def distance(self, pts: np.ndarray) -> np.ndarray:
        """Approximate distance to the hangar surface (point-to-plane on the nearest sample)."""
        d, i = self.tree.query(pts, k=1, workers=-1)
        plane = np.abs(np.einsum("ij,ij->i", pts - self.pts[i], self.normals[i]))
        return np.where(d < 3 * self.spacing, np.minimum(d, plane + 0.5 * self.spacing * (d > self.spacing)), d)

    def is_hangar_point(self, pts: np.ndarray, tol: float = 0.03) -> np.ndarray:
        """True for points explained by the hangar (floor, walls, roof, catwalks, crane)."""
        mask = pts[:, 2] < self.floor_z + tol
        rest = np.where(~mask)[0]
        if len(rest):
            # bounded query: far-away points (most of the object) return quickly as inf.
            # Eight nearest samples, so points at corners (floor meets wall) find their own plane.
            d, i = self.tree.query(pts[rest], k=8, workers=-1, distance_upper_bound=0.5)
            plane = np.full(len(rest), np.inf)
            for k in range(8):
                ok = np.isfinite(d[:, k])
                if ok.any():
                    pk = np.abs(np.einsum("ij,ij->i", pts[rest][ok] - self.pts[i[ok, k]], self.normals[i[ok, k]]))
                    plane[ok] = np.minimum(plane[ok], pk)
            d = d[:, 0]
            mask[rest] = (d < self.spacing * 1.5) & (plane < tol)
            # thin parts (guardrails, posts, beam flanges): confirm the rest exactly on the mesh
            unsure = rest[(~mask[rest]) & (d < 0.5) & (pts[rest, 2] > self.floor_z + 0.6)]
            if len(unsure):
                _, dist, _ = trimesh.proximity.closest_point(self.mesh, pts[unsure])
                mask[unsure] = dist < tol
        return mask

    def clearance(self, pts: np.ndarray, cap: float = 5.0) -> np.ndarray:
        d, _ = self.tree.query(np.atleast_2d(pts), k=1, workers=-1, distance_upper_bound=cap)
        return np.minimum(d, cap)

    def inside(self, p: np.ndarray, margin: float = 1.0) -> bool:
        lo, hi = self.bounds
        return bool(np.all(p[:2] > lo[:2] + 0.5 + margin) and np.all(p[:2] < hi[:2] - 0.5 - margin))
