"""Next-best-view planning from sensed data only.

The planner keeps a voxel model of the surface that the scanners have measured
and asks, for every place a platform could scan from, how much *new* coverage a
scan there would add per second of mission time. Nothing here knows the object:
surface, normals, point density and occlusion all come from registered returns.

Model
    Each 0.25 m voxel stores point counts, the second moment of its points (for a
    surface normal) and the mean direction to the scanner, separately for views
    from above and from below, so the two skins of a wing do not merge.
Unseen surface
    Where only one side of a part has been seen, the opposite skin is assumed to
    exist until scans prove otherwise. This is what sends a robot under a wing.
Expected coverage
    A scan adds ``cos(incidence) / (range * step)^2`` points per square metre. For
    density D, the chance that a point lies within radius t of a surface location
    is ``1 - exp(-pi t^2 D)``. The utility is a weighted sum of a detail term (this
    chance at 3 mm) and a presence term. Presence counts *looks from different
    directions* instead of points, because small parts in front of a surface hide
    some of it from any single direction: ``1 - exp(-k V)`` for V independent looks.
Clutter
    Where the returns do not lie on one plane (landing gear, brackets, openings),
    parts hide each other and more surface is missing than the model can list. The
    presence term of such places is weighted up by the measured out-of-plane scatter.
Calibration
    The density each location really received is compared with the density the
    model expected from the scans already taken. Places that keep coming back
    emptier than predicted (hidden, or not there at all) lose weight.
"""

from __future__ import annotations

import numpy as np
import open3d as o3d

_OFF = 1 << 19


def _encode(k: np.ndarray) -> np.ndarray:
    """Pack integer voxel coordinates (N, 3) into one int64 key each."""
    k = k.astype(np.int64) + _OFF
    return (k[:, 0] << 40) | (k[:, 1] << 20) | k[:, 2]


def _decode(key: np.ndarray) -> np.ndarray:
    """Inverse of :func:`_encode`."""
    m = (1 << 20) - 1
    return np.c_[key >> 40, (key >> 20) & m, key & m] - _OFF


class SurfaceModel:
    """Voxel statistics of every registered object return."""

    #: columns: count, sum xyz (3), sum of outer products (6), sum of unit view directions (3)
    _NCOL = 13

    def __init__(self, voxel: float = 0.25):
        self.voxel = voxel
        self.key = [np.zeros(0, np.int64), np.zeros(0, np.int64)]            # [seen from below, seen from above]
        self.stat = [np.zeros((0, self._NCOL)), np.zeros((0, self._NCOL))]

    def add(self, pts: np.ndarray, viewpoint: np.ndarray) -> None:
        """Accumulate world-frame points measured from ``viewpoint``."""
        if len(pts) == 0:
            return
        above = viewpoint[2] > pts[:, 2]
        for side in (0, 1):
            p = pts[above == bool(side)]
            if len(p) == 0:
                continue
            uk, inv = np.unique(_encode(np.floor(p / self.voxel)), return_inverse=True)
            c = (_decode(uk) + 0.5) * self.voxel
            q = p - c[inv]                                   # local coordinates keep the moments well conditioned
            v = viewpoint - p
            v /= np.linalg.norm(v, axis=1, keepdims=True)
            cols = [np.ones(len(p)), q[:, 0], q[:, 1], q[:, 2], q[:, 0] ** 2, q[:, 0] * q[:, 1], q[:, 0] * q[:, 2],
                    q[:, 1] ** 2, q[:, 1] * q[:, 2], q[:, 2] ** 2, v[:, 0], v[:, 1], v[:, 2]]
            s = np.stack([np.bincount(inv, weights=w, minlength=len(uk)) for w in cols], 1)
            self._merge_side(side, uk, s)

    def merge(self, other: "SurfaceModel") -> None:
        """Add the statistics of another model with the same voxel size."""
        for side in (0, 1):
            self._merge_side(side, other.key[side], other.stat[side])

    def _merge_side(self, side: int, key: np.ndarray, stat: np.ndarray) -> None:
        uk, j = np.unique(np.r_[self.key[side], key], return_inverse=True)
        out = np.zeros((len(uk), self._NCOL))
        np.add.at(out, j, np.vstack([self.stat[side], stat]))
        self.key[side], self.stat[side] = uk, out

    def _normals(self, side: int) -> tuple[np.ndarray, np.ndarray]:
        """Unit normals (towards the viewer) and pooled point counts, using the 3 x 3 x 3 neighbourhood."""
        key, st, h = self.key[side], self.stat[side], self.voxel
        cell = _decode(key)
        n = np.zeros(len(key))
        mean = np.zeros((len(key), 3))
        mom = np.zeros((len(key), 6))
        for d in np.ndindex(3, 3, 3):
            off = np.array(d) - 1
            nk = _encode(cell + off)
            j = np.minimum(np.searchsorted(key, nk), len(key) - 1)
            ok = key[j] == nk
            s = st[j[ok]]
            # equal weight per voxel, so a dense neighbour does not decide the plane alone
            w = np.minimum(s[:, 0], 20.0) / s[:, 0]
            t = off * h
            c, m, q = s[:, 0] * w, s[:, 1:4] * w[:, None], s[:, 4:10] * w[:, None]
            n[ok] += c
            mean[ok] += m + c[:, None] * t
            ab = ((0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2))
            mom[ok] += np.stack([q[:, i] + m[:, a] * t[b] + m[:, b] * t[a] + c * t[a] * t[b] for i, (a, b) in enumerate(ab)], 1)
        mu = mean / n[:, None]
        C = np.empty((len(key), 3, 3))
        for i, (a, b) in enumerate(((0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2))):
            C[:, a, b] = C[:, b, a] = mom[:, i] / n - mu[:, a] * mu[:, b]
        val, vec = np.linalg.eigh(C)
        nrm = vec[:, :, 0]
        self._scatter = np.sqrt(np.maximum(val[:, 0], 0.0))      # out-of-plane scatter (m) of the last call
        flip = np.einsum("ij,ij->i", nrm, st[:, 10:13]) < 0
        nrm[flip] *= -1
        return nrm, n

    def targets(self) -> dict[str, np.ndarray]:
        """Surface elements to cover: position, normal, area (m^2) and measured density (points / m^2)."""
        h = self.voxel
        P, N, A, D, K, S = [], [], [], [], [], []
        for side in (0, 1):
            if len(self.key[side]) == 0:
                continue
            st = self.stat[side]
            nrm, pooled = self._normals(side)
            pos = (_decode(self.key[side]) + 0.5) * h + st[:, 1:4] / st[:, :1]
            area = h * h / np.abs(nrm).max(1)
            cnt = st[:, 0].copy()
            # steep surface is the same skin whether it was seen from above or from below
            steep = np.abs(nrm[:, 2]) < 0.35
            ok = pooled >= 4
            other = 1 - side
            if len(self.key[other]):
                j = np.minimum(np.searchsorted(self.key[other], self.key[side]), len(self.key[other]) - 1)
                both = self.key[other][j] == self.key[side]
                cnt[steep & both] += self.stat[other][j[steep & both], 0]
                if side == 0:
                    ok &= ~(steep & both)                    # counted once, with the view from above
            P.append(pos[ok]); N.append(nrm[ok]); A.append(area[ok]); D.append(cnt[ok] / area[ok])
            K.append(np.full(int(ok.sum()), side)); S.append(self._scatter[ok])
        if not P:
            return {"pos": np.zeros((0, 3)), "nrm": np.zeros((0, 3)), "area": np.zeros(0), "dens": np.zeros(0),
                    "scatter": np.zeros(0)}
        pos, nrm, area, dens, side = np.vstack(P), np.vstack(N), np.concatenate(A), np.concatenate(D), np.concatenate(K)
        hp, hn, ha = self._assumed(pos, nrm, side)
        return {"pos": np.vstack([pos, hp]), "nrm": np.vstack([nrm, hn]), "area": np.r_[area, ha],
                "dens": np.r_[dens, np.zeros(len(hp))], "scatter": np.r_[np.concatenate(S), np.zeros(len(hp))]}

    @staticmethod
    def _assumed(pos, nrm, side, cell: float = 0.5):
        """Opposite skins that must exist where only one side of a part has been seen."""
        lo = np.floor(pos[:, :2].min(0) / cell).astype(int) - 3
        ij = np.floor(pos[:, :2] / cell).astype(int) - lo
        shape = tuple(ij.max(0) + 4)
        seen, zmin, zmax = np.zeros((2,) + shape, bool), np.full(shape, np.inf), np.full(shape, -np.inf)
        np.minimum.at(zmin, (ij[:, 0], ij[:, 1]), pos[:, 2])
        np.maximum.at(zmax, (ij[:, 0], ij[:, 1]), pos[:, 2])
        flat = np.abs(nrm[:, 2]) > 0.35
        for s in (0, 1):
            m = flat & (side == s)
            seen[s][ij[m, 0], ij[m, 1]] = True
        zl, zh = zmin.copy(), zmax.copy()
        for dx in (-2, -1, 0, 1, 2):
            for dy in (-2, -1, 0, 1, 2):
                zl = np.minimum(zl, np.roll(zmin, (dx, dy), (0, 1)))
                zh = np.maximum(zh, np.roll(zmax, (dx, dy), (0, 1)))
        out_p, out_n = [], []
        for s, z, nz in ((0, zl - 0.15, -1.0), (1, zh + 0.15, 1.0)):
            i, j = np.nonzero(seen[1 - s] & ~seen[s] & (z > 0.25))
            out_p.append(np.c_[(i + lo[0] + 0.5) * cell, (j + lo[1] + 0.5) * cell, z[i, j]])
            out_n.append(np.tile([0.0, 0.0, nz], (len(i), 1)))
        p, n = np.vstack(out_p), np.vstack(out_n)
        return p, n, np.full(len(p), cell * cell)

    def occluder(self) -> o3d.t.geometry.RaycastingScene:
        """Ray-casting scene of the occupied voxels, for line-of-sight tests."""
        keys = np.unique(np.r_[self.key[0], self.key[1]])
        c = (_decode(keys) * self.voxel).astype(np.float32)
        corner = np.array([[x, y, z] for x in (0, 1) for y in (0, 1) for z in (0, 1)], np.float32) * self.voxel
        tri = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1],
                        [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]], np.uint32)
        V = (c[:, None] + corner[None]).reshape(-1, 3)
        F = (np.arange(len(c), dtype=np.uint32)[:, None, None] * 8 + tri[None]).reshape(-1, 3)
        sc = o3d.t.geometry.RaycastingScene()
        sc.add_triangles(o3d.core.Tensor(V), o3d.core.Tensor(F))
        return sc


class ViewPlanner:
    """Expected coverage gain of candidate stations, given everything sensed so far."""

    def __init__(self, mission_cfg: dict, spec: dict, model: SurfaceModel, max_targets: int = 14000):
        self.spec = spec
        self.model = model
        self.max_targets = max_targets
        self.w_detail = float(mission_cfg.get("detail_weight", 0.5))
        self.clutter = float(mission_cfg.get("clutter_weight", 4.0))
        self.k_look = float(mission_cfg.get("look_value", 1.2))   # one clear look finds 1 - exp(-1.2) = 70 % of the detail parts
        self.d_look = 100.0                                  # points / m^2 that make a full look
        self.k_detail = np.pi * 0.003 ** 2
        self.t: dict = {}

    def refresh(self, stations: list[tuple[np.ndarray, bool, float]], pending: list[tuple[np.ndarray, bool, float]]):
        """Rebuild targets from the model.

        ``stations`` are completed scans whose data is in the model and ``pending``
        are scans under way, each as (position, inverted, angular step in rad).
        """
        t = self.model.targets()
        n = len(t["pos"])
        self.total_area = float(t["area"].sum())
        if n > self.max_targets:
            pick = np.random.default_rng(0).choice(n, self.max_targets, replace=False)
            t = {k: v[pick] for k, v in t.items()}
            t["area"] = t["area"] * (n / self.max_targets)
        self.scene = self.model.occluder()
        self.t = t
        n = len(t["pos"])
        # 0.02 m is the curvature of a fuselage over the 0.75 m neighbourhood, 0.15 m is plain clutter
        self.hidden = 1.0 + self.clutter * np.clip((t["scatter"] - 0.04) / 0.11, 0.0, 1.0)
        expected, self.looks, self.seen_dir = np.zeros(n), np.zeros(n), np.zeros((n, 3))
        for p, inv, step in stations:
            d1, cosi, v = self._view(p, inv)
            # only clear, well-angled views count as evidence that a surface is not there:
            # a grazing view that returned nothing says little
            expected += np.where(cosi > 0.4, d1, 0.0) / step ** 2
            self._count_look(d1 / step ** 2, cosi, v)
        d0 = 300.0
        self.trust = np.clip((t["dens"] + d0) / (expected + d0), 0.05, 1.0)
        self.looks *= self.trust                             # looks that returned nothing did not count
        self.base = t["dens"].copy()
        for p, inv, step in pending:
            d1, cosi, v = self._view(p, inv)
            self.base += self.trust * d1 / step ** 2
            self._count_look(self.trust * d1 / step ** 2, cosi, v)
        self.u0 = self._utility(self.base, self.looks)

    def _count_look(self, d: np.ndarray, cosi: np.ndarray, v: np.ndarray) -> None:
        """Book a scan that puts density ``d`` on the targets from unit directions ``v``."""
        w = self._look(d, cosi, v)
        self.looks += w
        self.seen_dir += w[:, None] * v

    def _look(self, d, cosi, v, i=slice(None)) -> np.ndarray:
        """Worth of a view as an independent look (0 to 1): density, incidence and novelty of direction."""
        m = self.seen_dir[i]
        norm = np.linalg.norm(m, axis=1)
        same = np.einsum("ij,ij->i", m, v) / np.maximum(norm, 1e-9)
        novel = np.where(norm > 1e-6, np.clip((1.0 - same) / (1.0 - np.cos(np.radians(35.0))), 0.1, 1.0), 1.0)
        return np.minimum(1.0, d / self.d_look) * np.clip(cosi / 0.5, 0.0, 1.0) * novel

    def _utility(self, d: np.ndarray, looks: np.ndarray, i=slice(None)) -> np.ndarray:
        """Expected coverage per square metre for density ``d`` and ``looks`` independent views of targets ``i``."""
        return (1 - self.w_detail) * self.hidden[i] * (1 - np.exp(-self.k_look * looks)) + self.w_detail * (1 - np.exp(-self.k_detail * d))

    def _view(self, p: np.ndarray, inverted: bool, occlusion: bool = True):
        """One scan from ``p`` at unit angular step: (points / m^2 on every target, cos(incidence), unit direction to p)."""
        t = self.t
        v = p - t["pos"]
        r = np.linalg.norm(v, axis=1)
        v = v / np.maximum(r, 1e-6)[:, None]
        cosi = np.einsum("ij,ij->i", v, t["nrm"])
        ok = (cosi > np.cos(np.radians(self.spec["max_incidence_deg"]))) & (r > self.spec["range_min_m"]) & (r < self.spec["range_max_m"])
        s60 = np.sin(np.radians(60.0))                       # blind cone under the instrument (above it when inverted)
        ok &= (-v[:, 2] < s60) if inverted else (-v[:, 2] > -s60)
        out = np.zeros(len(r))
        i = np.flatnonzero(ok)
        if occlusion and len(i):
            rays = np.hstack([np.broadcast_to(p, (len(i), 3)), -v[i]]).astype(np.float32)
            hit = self.scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
            i = i[hit >= r[i] - 0.4 / np.maximum(cosi[i], 0.3)]
        out[i] = cosi[i] / r[i] ** 2
        return out, cosi, v

    def gain(self, p: np.ndarray, inverted: bool, steps: list[float], occlusion: bool = True) -> list[float]:
        """Expected coverage gain (m^2 of surface) of one scan from ``p`` for each angular step."""
        d1, cosi, v = self._view(p, inverted, occlusion)
        i = np.flatnonzero(d1)
        w = self.t["area"][i] * self.trust[i]                # chance that the surface is there and really visible
        d1, cosi, v = d1[i], cosi[i], v[i]
        return [float(np.sum(w * (self._utility(self.base[i] + d1 / s ** 2, self.looks[i] + self._look(d1 / s ** 2, cosi, v, i), i)
                                  - self.u0[i]))) for s in steps]

    def expected_coverage(self) -> float:
        """Share of known and assumed surface expected to be covered now (0 to 1, weighted utility)."""
        full = self._utility(np.inf, np.inf)
        return float(np.sum(self.t["area"] * self.u0) / np.sum(self.t["area"] * full))
