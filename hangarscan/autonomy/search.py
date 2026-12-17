"""Search phase: find the unknown object from the first scans.

Every return that the hangar map does not explain is a candidate object point.
DBSCAN clustering keeps the object and drops isolated noise. The result is a
coarse point model (with the station each point was seen from) that seeds the
station planner. No object geometry is read from any file.
"""

from __future__ import annotations

import numpy as np
import open3d as o3d

from .hangar_map import HangarMap


def find_object(world_scans: list[tuple[np.ndarray, np.ndarray]], hmap: HangarMap) -> dict:
    """``world_scans`` = [(station position, points in world frame)]."""
    P, V = [], []
    for pos, pts in world_scans:
        # two bands: close returns are precise enough to separate a thin plate from the floor
        r = np.linalg.norm(pts - pos, axis=1)
        keep = np.ones(len(pts), bool)
        near = r < 12.0
        if near.any():
            keep[near] = ~hmap.is_hangar_point(pts[near], tol=0.02)
        if (~near).any():
            keep[~near] = ~hmap.is_hangar_point(pts[~near], tol=0.06)
        P.append(pts[keep])
        V.append(np.broadcast_to(pos, (int(keep.sum()), 3)))
    pts = np.vstack(P)
    vps = np.vstack(V)
    if len(pts) < 30:
        return {"found": False}
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts))
    idx = np.asarray(pc.voxel_down_sample_and_trace(0.05, pc.get_min_bound(), pc.get_max_bound())[1]).max(1)
    sub, subv = pts[idx], vps[idx]
    labels = np.asarray(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(sub)).cluster_dbscan(eps=0.5, min_points=4))
    if labels.max() < 0:
        return {"found": False}
    counts = np.bincount(labels[labels >= 0])
    main = counts.argmax()
    cen = {k: sub[labels == k].mean(0) for k in range(len(counts))}
    keep_ids = [k for k in range(len(counts))
                if counts[k] >= max(20, 0.01 * counts[main]) or np.linalg.norm(cen[k] - cen[main]) < 4.0]
    m = np.isin(labels, keep_ids)
    obj, vp = sub[m], subv[m]
    return {"found": True, "points": obj, "viewpoints": vp, "bbox": (obj.min(0), obj.max(0)), "n": int(len(obj))}
