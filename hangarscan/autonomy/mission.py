"""The autonomous mission: search, plan, scan, localise, register and merge.

The mission receives only a simulator *bus* (sensor data, prior poses and motion
commands) and the path of the hangar map. It never receives or opens the object mesh.

1. Search. Every scanner runs a full-dome scan from where it is parked. Each scan
   is localised against the hangar map; returns the map does not explain are
   clustered into the object. The same scans are kept as the first survey data.
2. Next-best-view scanning. Whenever a platform is free, it takes the station (and
   the scanner resolution) with the highest expected new coverage per second of
   travel and scan time, predicted from the surface sensed so far
   (:mod:`.viewplan`). Crane and Spots work in parallel in simulated time, and a
   scan's data reaches the planner only once that scan has finished.
3. Stop. A platform stops when no station is worth its time any more. While
   another platform is still busy, the remaining ones keep adding detail for free.
4. Fusion. Accuracy-aware voxel merge, written as one PLY in the hangar frame.
"""

from __future__ import annotations

import heapq
import math
import time

import numpy as np
import open3d as o3d

from ..geometry import transform
from .fusion import SENSOR_NAMES, Fuser
from .hangar_map import HangarMap
from .localize import localize
from .occupancy import FreeSpace, Occupancy
from .search import find_object
from .stations import StationPlanner, tour
from .viewplan import SurfaceModel, ViewPlanner


def _astar(start, goal, blocked, lo, hi, res=0.5):
    """Grid A* for Spot paths; ``blocked`` maps an (N, 2) array to a bool mask."""
    nx, ny = int((hi[0] - lo[0]) / res) + 1, int((hi[1] - lo[1]) / res) + 1
    xs, ys = lo[0] + np.arange(nx) * res, lo[1] + np.arange(ny) * res
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    occ = blocked(np.c_[X.ravel(), Y.ravel()]).reshape(nx, ny)
    cell = lambda p: (int(np.clip(round((p[0] - lo[0]) / res), 0, nx - 1)), int(np.clip(round((p[1] - lo[1]) / res), 0, ny - 1)))
    s, g = cell(start), cell(goal)
    # the robot is physically at the start: free its own footprint so it can always step out
    near = (X - start[0]) ** 2 + (Y - start[1]) ** 2 < 0.8 ** 2
    occ[near] = False
    occ[g] = False
    q, came, cost = [(0.0, s)], {s: None}, {s: 0.0}
    while q:
        _, c = heapq.heappop(q)
        if c == g:
            break
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                n = (c[0] + dx, c[1] + dy)
                if (dx or dy) and 0 <= n[0] < nx and 0 <= n[1] < ny and not occ[n]:
                    nc = cost[c] + (1.414 if dx and dy else 1.0)
                    if nc < cost.get(n, 1e18):
                        cost[n], came[n] = nc, c
                        heapq.heappush(q, (nc + np.hypot(n[0] - g[0], n[1] - g[1]), n))
    if g not in came:
        return None
    path, c = [], g
    while c is not None:
        path.append(np.array([xs[c[0]], ys[c[1]]]))
        c = came[c]
    path = path[::-1]
    keep = [p for i, p in enumerate(path[1:-1], 1) if not np.allclose(path[i] - path[i - 1], path[i + 1] - path[i])]
    return keep


def _axis_time(d: float, v: float, a: float) -> float:
    """Travel time over distance ``d`` with a trapezoidal speed profile (max speed ``v``, acceleration ``a``)."""
    d = abs(d)
    return d / v + v / a if d > v * v / a else 2.0 * math.sqrt(d / a)


class Mission:
    """Runs one fully autonomous scan through a simulator bus."""

    def __init__(self, bus, system_cfg: dict, workdir: str, log=print):
        self.bus = bus
        self.sys = system_cfg
        self.log = log
        self.spec = bus.scanner_spec()
        self.hmap = HangarMap(bus.hangar_path_for_autonomy())
        self.occ = Occupancy(0.15)
        self.free = FreeSpace(self.hmap.bounds, system_cfg["hangar"]["crane"]["hook_min_z"])
        self.views_through: list = []    # (time, platform kind, pose, returns in the scanner frame) waiting for their scan to finish
        self.planner = StationPlanner(system_cfg, self.hmap, self.occ, self.free)
        self.fuser = Fuser(workdir, system_cfg["mission"]["output_voxel_m"])
        self.registered: dict[int, np.ndarray] = {}
        self.loc_stats: list = []
        self.model = SurfaceModel()
        self.views = ViewPlanner(system_cfg["mission"], self.spec, self.model)
        self.taken: list = []            # (position, inverted, angular step, data time) of every scan
        self.inbox: list = []            # registered points waiting for their scan to finish
        self.done_stations: list = []
        self.crop = None
        self.plats = {n: bus.platform_config(n) for n in bus.platform_names()}
        self.skips: dict = {}
        self.spot_goal: dict = {}
        self.max_rays = int(system_cfg["mission"].get("max_fine_rays", 50_000_000))
        self.preview: list = []          # (xyz, reveal time, tag) samples for the web playback

    # ---------------------------------------------------------------- helpers
    def _sigma(self, r: np.ndarray) -> np.ndarray:
        ang = np.radians(self.spec["angular_accuracy_arcsec"] / 3600.0)
        return np.sqrt(self.spec["range_systematic_m"] ** 2 + self.spec["range_noise_m_at_10m"] ** 2 + 2 * (r * ang) ** 2)

    def _window_dirs(self, pos: np.ndarray) -> np.ndarray:
        """Directions from ``pos`` that can contain the object (the crop box), for the scan window."""
        lo, hi = self.crop
        g = [np.linspace(lo[i], hi[i], 12) for i in range(3)]
        d = np.stack(np.meshgrid(*g, indexing="ij"), -1).reshape(-1, 3) - pos
        return d / np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-6)

    def _register(self, scan: dict) -> np.ndarray:
        """Localise one scan against the hangar map and return the scanner pose."""
        T, info = localize(scan["coarse"], scan["T_prior"], self.hmap)
        if not info.get("ok", True):
            self.skips["localisation_fallback_to_prior"] = self.skips.get("localisation_fallback_to_prior", 0) + 1
        self.registered[scan["scan_id"]] = T
        self.loc_stats.append(info)
        fine = scan["points"][::max(1, len(scan["points"]) // 2_000_000)]
        self.views_through.append((scan["t"], self.plats[scan["platform"]]["kind"], T, np.vstack([scan["coarse"], fine])))
        return T

    def _learn_free_space(self, now: float):
        """Add what every scan finished by simulated time ``now`` has proven to be empty."""
        ready = [v for v in self.views_through if v[0] <= now + 1e-6]
        self.views_through = [v for v in self.views_through if v[0] > now + 1e-6]
        for _, kind, T, pts in ready:
            self.free.add_scan(T, pts)
            pos = T[:3, 3]
            # the scanner cannot see its own footprint, but the platform is standing there
            if kind == "ground_tls":
                self.free.add_column(pos, 0.9, 0.0, pos[2] + 0.5)
            elif kind == "crane_tls":
                self.free.add_column(pos, 0.9, pos[2] - 0.7, self.sys["hangar"]["crane"]["hook_min_z"])

    def _integrate(self, name: str, scan: dict, T: np.ndarray):
        """Keep the object points of a registered scan: stream them to the merge and queue them for the planner."""
        pts_s = np.vstack([scan["coarse"], scan["points"]])
        lo, hi = self.crop
        keep = []
        for part in np.array_split(pts_s, max(1, len(pts_s) // 4_000_000)):
            w = transform(T, part)
            m = np.all((w > lo) & (w < hi), axis=1)
            w, r = w[m], np.linalg.norm(part[m], axis=1)
            m = ~self.hmap.is_hangar_point(w, tol=0.02)
            keep.append((w[m], r[m]))
        w, r = np.vstack([k[0] for k in keep]), np.concatenate([k[1] for k in keep])
        pos = T[:3, 3].copy()
        inverted = self.plats[name]["kind"] == "crane_tls"
        self.taken.append((pos, inverted, scan["step"], scan["t"]))
        if len(w) == 0:
            return
        tag = SENSOR_NAMES.index(name) if name in SENSOR_NAMES else 7
        self.fuser.add(w, self._sigma(r), tag)
        k = np.random.default_rng(scan["scan_id"]).choice(len(w), size=min(len(w), 12000), replace=False)
        self.preview.append((w[k].astype(np.float32), np.full(len(k), scan["t"], np.float32), np.full(len(k), tag, np.uint8)))
        delta = SurfaceModel(self.model.voxel)           # reduced now, merged when the scan has finished
        delta.add(w, pos)
        ds = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(w)).voxel_down_sample(0.05)
        self.inbox.append((scan["t"], delta, np.asarray(ds.points)))

    def _receive(self, now: float) -> bool:
        """Hand every scan that has finished by simulated time ``now`` to the planner."""
        self._learn_free_space(now)
        ready = [b for b in self.inbox if b[0] <= now + 1e-6]
        self.inbox = [b for b in self.inbox if b[0] > now + 1e-6]
        for _, delta, pts in ready:
            self.model.merge(delta)
            self.occ.add(pts)
        return bool(ready)

    # ------------------------------------------------------------------ run
    def run(self, out_ply: str) -> dict:
        t0 = time.time()
        fixed = [n for n, c in self.plats.items() if c["kind"] == "fixed_tls"]
        mobile = [n for n, c in self.plats.items() if c["kind"] in ("crane_tls", "ground_tls")]
        # Search: every scanner that can see the hangar from where it stands runs a full-dome scan.
        searchers = fixed if fixed else mobile
        world, scans = [], []
        for n in searchers:
            self._search_scan(n, world, scans)
        found = find_object(world, self.hmap)
        if not found["found"]:
            found = self._search_sweep(world, scans, mobile)
        t_found = max(self.bus.platform_clock(n) for n in searchers + mobile)
        if not found["found"]:
            self.fuser.finalize(out_ply)
            return {"found": False}
        lo, hi = found["bbox"]
        self.crop = (lo - 4.0, hi + 4.0)   # wide margin: parts the first scans missed (wing tips, gear)
        self.crop[0][2] = max(self.crop[0][2], 0.0)
        self.occ.add(found["points"])
        self.log(f"search: object found from {len(scans)} full-dome scans, bbox {np.round(lo, 2)} to {np.round(hi, 2)}")
        # The search domes were recorded at a real scanner setting, so they count as survey data.
        for n, sc in scans:
            self._integrate(n, sc, self.registered[sc["scan_id"]])
        scans.clear()
        for n in fixed:
            pos = np.array(self.plats[n]["pose"])  # surveyed mount position
            r = np.linalg.norm(found["points"] - pos, axis=1)
            step = float(self.sys["mission"]["fine_spacing_target_m"] / max(np.percentile(r, 10), 0.5))
            sc = self.bus.scan(n, self._window_dirs(pos), step, self.max_rays)
            self._integrate(n, sc, self._register(sc))
        self._explore(mobile, t_found)
        xyz, tags = self.fuser.finalize(out_ply)
        self.log(f"fusion: {self.fuser.total_in} raw points -> {len(xyz)} output points, wall {time.time() - t0:.0f} s")
        if self.preview:
            P = np.vstack([p[0] for p in self.preview]); Tm = np.concatenate([p[1] for p in self.preview])
            G = np.concatenate([p[2] for p in self.preview])
            with open(out_ply.replace("scan.ply", "preview.bin"), "wb") as f:
                np.array([len(P)], np.int32).tofile(f); P.tofile(f); Tm.tofile(f); G.tofile(f)
        self.log(f"skipped stations: {self.skips}")
        return {"found": True, "points": int(len(xyz)), "xyz": xyz, "registered": self.registered, "skips": self.skips,
                "localisation": {"scans": len(self.loc_stats),
                                 "mean_inlier_fraction": float(np.mean([s["inlier_fraction"] for s in self.loc_stats])),
                                 "mean_rmse_mm": float(np.nanmean([s["rmse_m"] for s in self.loc_stats]) * 1000)}}

    def _search_scan(self, n: str, world: list, scans: list):
        """One full-dome search scan: registered, offered to the object finder and kept for the survey."""
        sc = self.bus.scan(n, full_dome=True)
        T = self._register(sc)
        world.append((T[:3, 3], transform(T, sc["coarse"])))
        scans.append((n, sc))

    def _search_sweep(self, world: list, scans: list, mobile: list) -> dict:
        """Fallback search when the parked scans find nothing (a small or flat part far away):
        the Spots walk a coarse grid of the floor and the crane moves along the hangar, scanning
        at each stop, until the object appears."""
        lo, hi = self.hmap.bounds[0, :2] + 8.0, self.hmap.bounds[1, :2] - 8.0
        grid = [np.array([x, y]) for x in np.linspace(lo[0], hi[0], 4) for y in np.linspace(lo[1], hi[1], 3)]
        spots = [n for n in mobile if self.plats[n]["kind"] == "ground_tls"]
        cranes = [n for n in mobile if self.plats[n]["kind"] == "crane_tls"]
        pools = {n: [] for n in spots}
        if spots:
            # each Spot sweeps its own half of the floor (split along x at the midpoint of their start positions)
            home = {n: self.bus.pose_prior(n)[:2, 3] for n in spots}
            for p in sorted(grid, key=lambda q: (q[0], q[1])):
                pools[min(spots, key=lambda n: abs(p[0] - home[n][0]))].append(p)
            for n in spots:
                pools[n] = tour([np.r_[q, 0.0] for q in pools[n]], np.r_[home[n], 0.0])
                pools[n] = [q[:2] for q in pools[n]]
        crane_stops = [np.array([x, 0.0, self.sys["hangar"]["crane"]["hook_min_z"] - 1.5]) for x in np.linspace(-28, 28, 4)]
        for k in range(max([len(v) for v in pools.values()] + [len(crane_stops)])):
            for n in spots:
                if k < len(pools[n]):
                    cur = self.bus.pose_prior(n)[:2, 3]
                    self._learn_free_space(self.bus.platform_clock(n))
                    wps = self._spot_path(cur, pools[n][k], avoid=self._other_spots(n, spots))
                    if wps is None or not self.planner.spot_ok(pools[n][k]):
                        continue              # no route through space seen empty: leave this stop out
                    self.spot_goal[n] = pools[n][k].copy()
                    self.bus.move(n, np.r_[pools[n][k], 0.0], waypoints=[np.r_[w, 0.0] for w in wps])
                    self._search_scan(n, world, scans)
            for n in cranes:
                self._learn_free_space(self.bus.platform_clock(n))
                if k < len(crane_stops) and self.planner.air_known(self.bus.pose_prior(n)[:3, 3], crane_stops[k], 0.6):
                    self.bus.move(n, crane_stops[k])
                    self._search_scan(n, world, scans)
            found = find_object(world, self.hmap)
            if found["found"]:
                self.log(f"search sweep: object found after {k + 1} sweep stops")
                return found
        return {"found": False}

    # ------------------------------------------------------------- execution
    def _travel_time(self, n: str, path: list) -> float:
        """Planner's estimate of the time to drive ``path`` and be ready to scan, from the platform data sheet."""
        c = self.plats[n]
        seg = list(zip(path[:-1], path[1:]))
        if c["kind"] == "crane_tls":
            v = c["speeds"]
            return c["settle_s"] + sum(max(_axis_time(b[i] - a[i], v[k], c["accel"])
                                           for i, k in enumerate(("bridge", "trolley", "hoist"))) for a, b in seg)
        return c["sit_stand_s"] + _axis_time(sum(float(np.linalg.norm((b - a)[:2])) for a, b in seg), c["speed"], c["accel"])

    def _min_gain_rate(self) -> float:
        """Smallest gain (share of the sensed surface per second) that still justifies mission time.

        A station costs about the same time on any object, but on a small one it adds a
        large share of very little surface. The required rate therefore rises smoothly as
        the sensed area shrinks below ``reference_area_m2``, by the same formula for every
        object, up to ``small_object_max_factor``.
        """
        m = self.sys["mission"]
        ratio = m["reference_area_m2"] / max(self.views.total_area, 1e-6)
        return m["min_gain_rate"] * float(np.clip(ratio ** m["small_object_exponent"], 1.0, m["small_object_max_factor"]))

    def _pick(self, n: str, pos: np.ndarray, spots: list, now: float, t_busy: float):
        """Best next station for platform ``n``: (gain per second, gain, finish time, target, waypoints, step).

        Candidates are ranked by an optimistic bound (no occlusion, straight-line
        travel) and evaluated in that order until no remaining bound can win.
        """
        crane = self.plats[n]["kind"] == "crane_tls"
        m = self.sys["mission"]
        cands = self.planner.crane_candidates(self.crop) if crane else self.planner.ground_candidates(self.occ.points())
        steps = list(self.steps)
        dome = [self.spec["setup_overhead_s"] + self.steps[s] for s in steps]
        avoid = [] if crane else self._other_spots(n, spots)
        # a repeat from the same place adds density but no new line of sight
        prev = np.array([p for p, inv, _, _ in self.taken if inv == crane]).reshape(-1, 3)
        if len(prev) and len(cands):
            near = np.linalg.norm(np.array(cands)[:, None] - prev[None], axis=2).min(1) < m["min_station_spacing_m"]
            cands = [p for p, x in zip(cands, near) if not x]
        bound = []
        for p in cands:
            t = self._travel_time(n, [pos, p])
            g = self.views.gain(p, crane, steps, occlusion=False)
            bound.append(max(gi / (t + di) for gi, di in zip(g, dome)))
        min_rate = self._min_gain_rate()
        price = min_rate * self.views.total_area     # what a second of mission time must earn (m^2)
        best = None
        for j in np.argsort(-np.array(bound)) if len(cands) else []:
            if best is not None and bound[j] <= best[0]:
                break
            p = cands[j]
            if not (self.planner.crane_ok(p) if crane else self.planner.spot_ok(p[:2])):
                continue
            g = self.views.gain(p, crane, steps)
            # the setting is chosen on net value, so a station is scanned once at the right
            # resolution instead of quickly first and then again in detail
            k = int(np.argmax([gi - price * di for gi, di in zip(g, dome)]))
            if best is not None and g[k] / (self._travel_time(n, [pos, p]) + dome[k]) <= best[0]:
                continue
            if crane:
                wps = self._crane_path(pos, p)
                if wps is None:
                    continue
            else:
                wps = self._spot_path(pos[:2], p[:2], avoid=avoid)
                if wps is None:
                    continue
                wps = [np.r_[w, p[2]] for w in wps]
            t = self._travel_time(n, [pos] + wps + [p]) + dome[k]
            if best is None or g[k] / t > best[0]:
                best = (g[k] / t, g[k], now + t, p, wps, steps[k])
        if best is None:
            return None
        worth = best[0] / self.views.total_area >= min_rate
        free = best[2] <= t_busy and best[1] / self.views.total_area >= m["min_free_gain"]
        return best if worth or free else None

    def _explore(self, mobile: list, t_found: float):
        """Next-best-view loop over the crane and the Spots.

        The platform with the earliest clock acts next. A platform without a worthwhile
        station goes idle and is asked again whenever new data arrives; waiting only
        costs mission time if it then moves.
        """
        spots = [n for n in mobile if self.plats[n]["kind"] == "ground_tls"]
        self.steps = {s["step_mrad"] * 1e-3: s["full_dome_s"] for s in self.spec["settings"]
                      if s["step_mrad"] in self.sys["mission"]["station_settings_mrad"]}
        clock = {n: t_found for n in mobile}
        done = 0
        self._receive(t_found)
        idle: set = set()
        while clock or self.inbox:
            now = min(list(clock.values()) + [b[0] for b in self.inbox])
            if self._receive(now):
                clock.update({n: max(now, self.bus.platform_clock(n)) for n in idle})
                idle.clear()
            if not clock or min(clock.values()) > now + 1e-6:
                continue
            n = min(clock, key=clock.get)
            view = [(p, i, s) for p, i, s, t in self.taken if t <= now + 1e-6]
            pend = [(p, i, s) for p, i, s, t in self.taken if t > now + 1e-6]
            self.views.refresh(view, pend)
            pos = self.bus.pose_prior(n)[:3, 3]
            t_busy = max(self.bus.platform_clock(o) for o in mobile)
            pick = self._pick(n, pos, spots, now, t_busy)
            if pick is None:
                del clock[n]
                idle.add(n)
                continue
            _, g, _, target, wps, step = pick
            self.bus.wait_until(n, now)
            if n in spots:
                self.spot_goal[n] = target[:2].copy()
            self.bus.move(n, target, waypoints=wps)
            sc = self.bus.scan(n, self._window_dirs(target), step, self.max_rays)
            self._integrate(n, sc, self._register(sc))
            clock[n] = self.bus.platform_clock(n)
            done += 1
            self.log(f"  {done:3d} {n:7s} {now:6.0f} s -> {clock[n]:6.0f} s  {np.round(target, 1)}  {step * 1e3:.1f} mrad  "
                     f"expected +{100 * g / self.views.total_area:.2f} % on {100 * self.views.expected_coverage():.1f} % of {self.views.total_area:.0f} m2")

    def _other_spots(self, me: str, spots: list) -> list:
        """Positions the other Spots hold or are heading to (shared over the fleet network)."""
        out = []
        for sp in spots:
            if sp != me:
                out.append(self.bus.pose_prior(sp)[:2, 3])
                if sp in self.spot_goal:
                    out.append(self.spot_goal[sp])
        return out

    def _spot_path(self, a: np.ndarray, b: np.ndarray, avoid: list | None = None):
        avoid = [np.asarray(v, float) for v in (avoid or [])]
        if any(np.linalg.norm(b - v) < 2.0 for v in avoid):
            return None                   # another Spot is (or will be) standing there
        def blocked(xy):
            m = self.planner.spot_hits(xy, 0.2)
            m |= ~self.planner.floor_known(xy)                      # never drive into space no scan has looked through
            for v in avoid:               # keep 2 m from the other Spot's position and goal
                m |= np.linalg.norm(xy - v, axis=1) < 2.0
            return m
        n = max(2, int(np.linalg.norm(b - a) / 0.3))
        line = a + (b - a) * np.linspace(0, 1, n)[:, None]
        if not blocked(line[1:]).any():
            return []
        bl = self.hmap.bounds
        return _astar(a, b, blocked, bl[0, :2] + 1.0, bl[1, :2] - 1.0)

    def _crane_path(self, a: np.ndarray, b: np.ndarray) -> list | None:
        """Way points for the crane: straight if that is proven clear, else up, across and down; None if neither is."""
        if self.occ.segment_clear(a, b, 1.2) and self.planner.air_known(a, b, 0.6):
            return []
        top = self.occ.points()[:, 2].max() if len(self.occ.points()) else 0.0
        safe = min(max(top + 1.5, a[2], b[2]), self.sys["hangar"]["crane"]["hook_min_z"] - 1.0)
        wps = [np.array([a[0], a[1], safe]), np.array([b[0], b[1], safe])]
        legs = zip([a] + wps, wps + [b])
        return wps if all(self.planner.air_known(p, q, 0.6) for p, q in legs) else None
