"""Ground-truth scene owned by the simulator.

This module is the only place that loads the object STL. It is used for three
purposes that the challenge rules allow: to make simulated sensor returns
(ray casting), to detect collisions, and to score the result after the run.
The autonomy package never imports this module (see tests/test_boundary.py).
"""

from __future__ import annotations

import numpy as np
import open3d as o3d
import trimesh
from scipy.spatial import cKDTree


def _largest_shell(mesh: trimesh.Trimesh) -> trimesh.Trimesh:
    """Drop the 16-triangle bounding helper box that the published hangar STL contains."""
    parts = mesh.split(only_watertight=False)
    if len(parts) <= 1:
        return mesh
    return max(parts, key=lambda p: len(p.faces))


class TruthScene:
    """Hangar plus object, with ray casting, clearance queries and labels."""

    def __init__(self, hangar_path: str, object_path: str, object_transform: np.ndarray | None = None):
        self.hangar = _largest_shell(trimesh.load(hangar_path, force="mesh"))
        obj = trimesh.load(object_path, force="mesh")
        if object_transform is not None:
            obj.apply_transform(object_transform)
        self.object = obj
        self.n_hangar_faces = len(self.hangar.faces)
        combined = trimesh.util.concatenate([self.hangar, self.object])
        self._caster = o3d.t.geometry.RaycastingScene()      # Embree, multi-threaded, releases the GIL
        self._caster.add_triangles(o3d.core.Tensor(np.asarray(combined.vertices, np.float32)),
                                   o3d.core.Tensor(np.asarray(combined.faces, np.uint32)))
        self._normals = np.asarray(combined.face_normals)
        self._v0 = np.asarray(combined.vertices)[np.asarray(combined.faces)[:, 0]]
        # Surface samples for fast clearance queries (collision audit).
        obj_pts, _ = trimesh.sample.sample_surface_even(self.object, int(min(400_000, max(20_000, self.object.area / 0.0025))))
        self._obj_tree = cKDTree(obj_pts)
        hg_pts, _ = trimesh.sample.sample_surface_even(self.hangar, 600_000)
        self._hangar_tree = cKDTree(hg_pts)

    # ------------------------------------------------------------------ rays
    def raycast(self, origins: np.ndarray, dirs: np.ndarray):
        """Cast rays and return (hit_mask, distance, is_object, cos_incidence) per ray."""
        n = len(origins)
        dist = np.full(n, np.inf)
        is_obj = np.zeros(n, bool)
        cosi = np.zeros(n)
        if n == 0:
            return np.zeros(0, bool), dist, is_obj, cosi
        res = self._caster.cast_rays(o3d.core.Tensor(np.hstack([origins, dirs]).astype(np.float32)))
        ray = np.flatnonzero(np.isfinite(res["t_hit"].numpy()))
        if len(ray):
            tri = res["primitive_ids"].numpy()[ray].astype(np.int64)
            # exact distance along the ray from the triangle plane, in double precision
            nrm, d = self._normals[tri], dirs[ray]
            denom = np.einsum("ij,ij->i", d, nrm)
            safe = np.abs(denom) > 1e-12
            t = np.full(len(ray), np.inf)
            t[safe] = np.einsum("ij,ij->i", self._v0[tri[safe]] - origins[ray][safe], nrm[safe]) / denom[safe]
            dist[ray] = t
            is_obj[ray] = tri >= self.n_hangar_faces
            cosi[ray] = np.abs(denom)
        hit = np.isfinite(dist) & (dist > 0)
        return hit, dist, is_obj, cosi

    # ------------------------------------------------------------ clearance
    def clearance(self, pts: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Approximate distance (m) from each point to the object and to the hangar structure."""
        d_obj, _ = self._obj_tree.query(pts, k=1, distance_upper_bound=5.0)
        d_obj = np.minimum(d_obj, 5.0)
        d_hg, _ = self._hangar_tree.query(pts, k=1, distance_upper_bound=5.0)
        d_hg = np.minimum(d_hg, 5.0)
        return d_obj, d_hg

    def segment_blocked(self, a: np.ndarray, b: np.ndarray) -> bool:
        """True when the straight line from ``a`` to ``b`` hits any surface (line of sight test)."""
        d = b - a
        L = float(np.linalg.norm(d))
        if L < 1e-6:
            return False
        hit, dist, _, _ = self.raycast(a[None, :], (d / L)[None, :])
        return bool(hit[0] and dist[0] < L - 0.05)
