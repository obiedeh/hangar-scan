"""Candidate stations and feasibility checks for the crane and the Spots.

Works only from sensed points and the hangar map. The candidates are plain grids;
which ones are worth visiting is decided by :mod:`.viewplan`. A candidate is
feasible when the platform fits there according to the hangar map and the sensed
occupancy (Spot footprint and headroom, crane travel limits and hoist column), and
when every part of that space has been seen empty by a finished scan.
"""

from __future__ import annotations

import numpy as np
from scipy.spatial import cKDTree

from .hangar_map import HangarMap
from .occupancy import FreeSpace, Occupancy


class StationPlanner:
    """Generates candidate stations and checks that a platform can occupy them."""

    def __init__(self, system_cfg: dict, hmap: HangarMap, occ: Occupancy, free: FreeSpace):
        self.sys = system_cfg
        self.m = system_cfg["mission"]
        self.hmap = hmap
        self.occ = occ
        self.free = free
        self.crane = system_cfg["hangar"]["crane"]
        g = next(c for c in system_cfg["platforms"].values() if c["kind"] == "ground_tls")
        self.spot_r = g["body_radius_m"]
        self.spot_h = g["sensor_height_m"]

        # the crane's empty hook already occupies the level it is parked at, so only space below it can be unknown
        parks = [c["park"][2] for c in system_cfg["platforms"].values() if c["kind"] == "crane_tls"]
        self.hook_level = (min(parks) if parks else self.crane["hook_min_z"]) - 0.5

    # ------------------------------------------------------------ feasibility
    def floor_known(self, xy: np.ndarray) -> np.ndarray:
        """True where the whole Spot footprint, up to the scanner, lies in space a scan has seen empty."""
        return self.free.floor_distance(xy, 0.25, self.spot_h + 0.25) >= self.spot_r + 0.1

    def air_known(self, a: np.ndarray, b: np.ndarray, radius: float) -> bool:
        """True when a crane load of ``radius`` moving from ``a`` to ``b`` stays in space seen empty."""
        n = max(2, int(np.linalg.norm(b - a) / 0.2) + 1)
        q = a + (b - a) * np.linspace(0, 1, n)[:, None]
        q = q[q[:, 2] < self.hook_level]
        return len(q) == 0 or bool(np.all(self.free.distance(q) >= radius))

    def spot_ok(self, xy: np.ndarray) -> bool:
        """Can a Spot (with the scanner on its mast) stand here?

        Horizontal and vertical clearance are checked separately: the body needs its
        footprint radius plus margin at body height, but only 0.3 m of headroom above
        the scanner, so Spot can stand under a wing or a belly that is above 1.85 m.
        """
        p = np.array([xy[0], xy[1], 0.0])
        if not self.hmap.inside(p, 1.0):
            return False
        probes = np.array([[xy[0], xy[1], z] for z in (0.3, 0.7, 1.1, self.spot_h, self.spot_h + 0.3)])
        # hangar structure (stairs, walls): probe above the floor so the floor itself does not count
        if np.any(self.hmap.clearance(probes[probes[:, 2] >= 1.1]) < self.spot_r + 0.2):
            return False
        if not self.floor_known(np.asarray(xy)[None, :2])[0]:
            return False
        return not bool(self.spot_hits(np.asarray(xy, float)[None, :2], 0.25)[0])

    def spot_hits(self, xy: np.ndarray, margin: float) -> np.ndarray:
        """True where a Spot standing or walking at ``xy`` would come too close to a sensed surface.

        Stations and paths share this test (paths with a slightly smaller ``margin``), so
        a Spot can always leave a place it was allowed to enter, such as under a low wing.
        """
        top = self.spot_h + 0.3                                  # scanner top plus margin
        pts = self.occ.points()
        z = pts[:, 2]
        hit = np.zeros(len(xy), bool)
        # anything beside or under the body, then headroom above the scanner
        for part, radius in ((pts[z < top], self.spot_r + margin), (pts[(z >= top) & (z < top + 0.3)], 0.2 + margin)):
            if len(part):
                d, _ = cKDTree(part[:, :2]).query(xy, distance_upper_bound=radius)
                hit |= np.isfinite(d)
        return hit

    def crane_ok(self, p: np.ndarray) -> bool:
        c = self.crane
        if not (c["travel_x"][0] <= p[0] <= c["travel_x"][1] and c["travel_y"][0] <= p[1] <= c["travel_y"][1]):
            return False
        if p[2] > c["hook_min_z"] - 1.0 or p[2] < 1.0:
            return False
        if self.occ.clearance(p[None])[0] < 1.2:
            return False
        up = np.array([p[0], p[1], c["hook_min_z"]])
        return self.occ.column_clear(p, c["hook_min_z"], 0.6) and self.air_known(p, p, 0.6) and self.air_known(p, up, 0.3)

    # ------------------------------------------------------------ candidates
    def crane_candidates(self, crop: tuple[np.ndarray, np.ndarray]) -> list[np.ndarray]:
        """Grid of crane stations over the object, at a few working heights below the hook limit."""
        g = self.m["crane_candidate_grid_m"]
        lo, hi = np.asarray(crop[0]) + 1.0, np.asarray(crop[1]) - 1.0
        pts = self.occ.points()
        top = pts[:, 2].max() if len(pts) else 0.0
        z_hi = self.crane["hook_min_z"] - 1.2
        zs = sorted({round(float(min(max(top + dz, 3.0), z_hi)), 2) for dz in self.m["crane_candidate_heights_m"]})
        tx, ty = self.crane["travel_x"], self.crane["travel_y"]
        axis = lambda a, b, t: np.unique(np.clip(np.linspace(a, b, max(2, int(np.ceil((b - a) / g)) + 1)), *t))
        return [np.array([x, y, z]) for x in axis(lo[0], hi[0], tx) for y in axis(lo[1], hi[1], ty) for z in zs]

    def ground_candidates(self, pts: np.ndarray) -> list[np.ndarray]:
        """Floor grid around and under the sensed object, within the planning distance of some surface."""
        g, gap = self.m["ground_candidate_grid_m"], self.m["ground_max_gap_m"]
        lo, hi = pts[:, :2].min(0) - gap, pts[:, :2].max(0) + gap
        X, Y = np.meshgrid(np.arange(lo[0], hi[0] + g, g), np.arange(lo[1], hi[1] + g, g), indexing="ij")
        xy = np.c_[X.ravel(), Y.ravel()]
        d, _ = cKDTree(pts[:, :2]).query(xy, distance_upper_bound=gap)
        return [np.r_[p, self.spot_h] for p in xy[np.isfinite(d)] if self.hmap.inside(np.r_[p, 0.0], 1.0)]


def tour(points: list[np.ndarray], start: np.ndarray, weights=(1.0, 1.0, 1.0), chebyshev: bool = False) -> list[np.ndarray]:
    """Greedy nearest-neighbour ordering (chebyshev metric for independent crane axes)."""
    left = list(range(len(points)))
    cur = np.asarray(start, float)
    w = np.asarray(weights)
    seq = []
    P = np.array(points) if points else np.zeros((0, 3))
    while left:
        diff = np.abs(P[left] - cur) * w
        cost = diff.max(1) if chebyshev else np.linalg.norm(diff, axis=1)
        j = left[int(np.argmin(cost))]
        seq.append(P[j])
        cur = P[j]
        left.remove(j)
    return seq
