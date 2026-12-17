"""The simulator side of the system: platforms, scanners, clocks, batteries and the collision audit.

:class:`SimBus` is the only object the autonomy stack talks to. It takes motion
and scan commands and returns sensor data with *estimated* poses. It never hands
out the object mesh, true poses or labels. Everything it does is recorded in a
run log that the web viewer plays back.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field

import numpy as np

from ..geometry import perturb_pose, pose_error
from .scene import TruthScene
from .sensors import TerrestrialScannerSim

INVERTED = np.diag([1.0, -1.0, -1.0])  # 180 deg about x: scanner hangs upside down


def _axis_time(d: float, v: float, a: float) -> float:
    """Trapezoidal-profile travel time for distance d at max speed v and acceleration a."""
    d = abs(d)
    if d < 1e-9:
        return 0.0
    if d > v * v / a:
        return d / v + v / a
    return 2.0 * math.sqrt(d / a)


@dataclass
class PlatformState:
    """True state of one platform, private to the simulator."""

    name: str
    cfg: dict
    T: np.ndarray                 # true scanner pose
    clock: float = 0.0
    since_charge: float = 0.0
    spare_ready: float = 0.0      # time at which a charged spare battery is available
    distance: float = 0.0
    scans: int = 0
    trajectory: list = field(default_factory=list)


class SimBus:
    """Simulator interface used by the autonomy mission."""

    def __init__(self, scene: TruthScene, system_cfg: dict, sensor_cfg: dict, seed: int = 7):
        self.scene = scene
        self.sys = system_cfg
        self.spec = sensor_cfg["perception_sensors"]["terrestrial_scanner"]
        self.pose_src = sensor_cfg["pose_sources"]
        self.rng = np.random.default_rng(seed)
        self.tls = TerrestrialScannerSim(self.spec)
        self.platforms: dict[str, PlatformState] = {}
        for name, cfg in system_cfg["platforms"].items():
            T = np.eye(4)
            if cfg["kind"] == "fixed_tls":
                T[:3, 3] = cfg["pose"]
            elif cfg["kind"] == "crane_tls":
                T[:3, :3] = INVERTED
                T[:3, 3] = cfg["park"]
            else:
                T[:3, 3] = np.r_[cfg["park"][:2], cfg["sensor_height_m"]]
            st = PlatformState(name, cfg, T)
            st.trajectory.append(self._traj_point(st))
            self.platforms[name] = st
        self.events: list[dict] = []
        self.collisions: list[dict] = []
        self.pose_truth: dict[int, np.ndarray] = {}
        self.pose_est: dict[int, np.ndarray] = {}
        self._scan_id = 0

    # ------------------------------------------------------------ public info
    def hangar_path_for_autonomy(self) -> str:
        """The hangar STL is the only geometry the autonomy stack may read."""
        return self.sys["_hangar_path"]

    def platform_names(self) -> list[str]:
        return list(self.platforms)

    def platform_config(self, name: str) -> dict:
        return dict(self.platforms[name].cfg)

    def platform_clock(self, name: str) -> float:
        return self.platforms[name].clock

    def scanner_spec(self) -> dict:
        return dict(self.spec)

    def pose_prior(self, name: str) -> np.ndarray:
        """The platform's own estimate of its scanner pose (survey, crane encoders or Spot odometry)."""
        st = self.platforms[name]
        key = {"fixed_tls": "survey", "crane_tls": "crane_encoders_imu", "ground_tls": "spot_odometry"}[st.cfg["kind"]]
        src = self.pose_src[key]
        return perturb_pose(st.T, src["position_sigma_m"], np.radians(src["rotation_sigma_deg"]), self.rng)

    def wait_until(self, name: str, t: float):
        """Idle a platform until simulated time ``t`` (used to synchronise phases)."""
        st = self.platforms[name]
        st.clock = max(st.clock, t)

    # ------------------------------------------------------------- motion
    def move(self, name: str, target: np.ndarray, waypoints: list | None = None) -> dict:
        """Move a crane or ground platform so that its scanner centre is at ``target``."""
        st = self.platforms[name]
        cfg = st.cfg
        if cfg["kind"] == "fixed_tls":
            return {"time": 0.0, "collisions": []}
        start = st.T[:3, 3].copy()
        goal = np.asarray(target, float).copy()
        if cfg["kind"] == "ground_tls":
            goal[2] = cfg["sensor_height_m"]
        path = [start] + [np.asarray(w, float) for w in (waypoints or [])] + [goal]
        if cfg["kind"] == "crane_tls":
            t = sum(max(_axis_time(b[0] - a[0], cfg["speeds"]["bridge"], cfg["accel"]),
                        _axis_time(b[1] - a[1], cfg["speeds"]["trolley"], cfg["accel"]),
                        _axis_time(b[2] - a[2], cfg["speeds"]["hoist"], cfg["accel"]))
                    for a, b in zip(path[:-1], path[1:]))
            t += cfg["settle_s"]
            act = np.eye(4)
            act[:3, :3] = INVERTED
            act[:3, 3] = goal + self.rng.normal(0, [0.01, 0.01, 0.005])    # residual sway / positioning
        else:
            L = sum(float(np.linalg.norm((b - a)[:2])) for a, b in zip(path[:-1], path[1:]))
            t = _axis_time(L, cfg["speed"], cfg["accel"]) + cfg["sit_stand_s"]
            yaw = self.rng.uniform(-np.pi, np.pi)  # Spot ends at an arbitrary heading
            act = np.eye(4)
            c, s = np.cos(yaw), np.sin(yaw)
            act[:3, :3] = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            act[:3, 3] = goal + np.r_[self.rng.normal(0, 0.03, 2), 0.0]
        hits = self._audit(st, path, act)
        st.distance += sum(float(np.linalg.norm(b - a)) for a, b in zip(path[:-1], path[1:]))
        st.clock += t
        self._battery(st, 0.0, t)
        st.T = act
        st.trajectory.append(self._traj_point(st, path))
        return {"time": t, "collisions": hits}

    def _traj_point(self, st: PlatformState, path=None) -> dict:
        d = {"t": round(st.clock, 2), "pos": np.round(st.T[:3, 3], 3).tolist(),
             "R": np.round(st.T[:3, :3], 4).tolist()}
        if path is not None:
            d["path"] = [np.round(p, 2).tolist() for p in path]
        return d

    def _battery(self, st: PlatformState, scan_t: float, move_t: float):
        """Account for battery use. An empty Spot walks home and gets its spare pack while the other one charges.

        If the mission is long enough to empty the spare too, the robot waits until a pack is charged.
        """
        bat = st.cfg.get("battery")
        if not bat:
            return
        st.since_charge += scan_t + move_t
        if st.since_charge > bat["runtime_h"] * 3600:
            t0 = st.clock
            home = np.array(st.cfg["park"][:2], float)
            travel = float(np.linalg.norm(st.T[:2, 3] - home)) / st.cfg.get("speed", 1.0)
            st.clock = max(st.clock + travel, st.spare_ready) + bat["swap_min"] * 60
            st.spare_ready = st.clock + bat["charge_h"] * 3600       # the pack taken out goes on the charger
            st.clock += travel
            st.since_charge = 0.0
            self.events.append({"t": round(st.clock, 1), "type": "charge", "platform": st.name,
                                "duration_s": round(st.clock - t0, 1)})

    def _audit(self, st: PlatformState, path: list, T_goal: np.ndarray) -> list:
        """Truth-side collision audit of the swept path and the final pose (object, hangar, other robots)."""
        cfg = st.cfg
        pts, radii, parts = [], [], []
        for a, b in zip(path[:-1], path[1:]):
            n = max(2, int(np.linalg.norm(b - a) / 0.25))
            for s in np.linspace(0, 1, n):
                p = a + (b - a) * s
                if cfg["kind"] == "crane_tls":
                    pts.append(p); radii.append(cfg["frame_radius_m"]); parts.append("scanner frame")
                else:
                    for h in (0.45, 0.9):
                        pts.append(np.r_[p[:2], h]); radii.append(cfg["body_radius_m"]); parts.append("Spot body")
                    pts.append(np.r_[p[:2], cfg["sensor_height_m"]]); radii.append(0.2); parts.append("RTC360")
        g = T_goal[:3, 3]
        if cfg["kind"] == "crane_tls":
            for z in np.arange(g[2] + 0.7, self.sys["hangar"]["crane"]["hook_min_z"], 0.5):
                pts.append(np.array([g[0], g[1], z])); radii.append(0.15); parts.append("hoist ropes")
        pts = np.array(pts)
        radii = np.array(radii)
        d_obj, d_hg = self.scene.clearance(pts)
        hits = []
        for i in np.where(d_obj < radii)[0]:
            hits.append({"with": "object", "part": parts[i], "pos": np.round(pts[i], 2).tolist()})
        for i in np.where((d_hg < radii * 0.8) & (pts[:, 2] > 0.6))[0]:
            hits.append({"with": "hangar", "part": parts[i], "pos": np.round(pts[i], 2).tolist()})
        for other in self.platforms.values():
            if other is st or other.cfg["kind"] == "fixed_tls":
                continue
            if np.min(np.linalg.norm(pts - other.T[:3, 3], axis=1)) < 1.2:
                hits.append({"with": other.name, "part": "platform", "pos": np.round(other.T[:3, 3], 2).tolist()})
        uniq, seen = [], set()
        for h in hits:
            k = (h["with"], h["part"])
            if k not in seen:
                seen.add(k)
                h.update({"t": round(st.clock, 1), "platform": st.name})
                uniq.append(h)
        self.collisions.extend(uniq)
        return uniq

    # ------------------------------------------------------------- scanning
    def scan(self, name: str, window_world_dirs: np.ndarray | None = None, step_needed: float | None = None,
             max_fine_points: int = 50_000_000, full_dome: bool = False) -> dict:
        """Run one full-dome station scan.

        ``step_needed`` (rad) selects the coarsest real resolution setting that is
        at least that fine; ``None`` means the fastest setting (search). The
        simulator casts fine rays only toward ``window_world_dirs`` (where the
        object can be). ``full_dome`` casts them over the whole dome, for a search scan
        where nobody knows yet where the object is. Returns points in the scanner frame and the platform's
        *prior* pose estimate.
        """
        st = self.platforms[name]
        T = st.T
        window = None
        if window_world_dirs is not None and len(window_world_dirs):
            d = np.asarray(window_world_dirs) @ T[:3, :3]          # into scanner frame
            az = np.arctan2(d[:, 1], d[:, 0])
            el = np.arcsin(np.clip(d[:, 2], -1, 1))
            # unwrap the azimuth span around its circular mean
            c = np.arctan2(np.sin(az).mean(), np.cos(az).mean())
            rel = np.angle(np.exp(1j * (az - c)))
            pad = np.radians(2.0)
            window = (c + rel.min() - pad, c + rel.max() + pad, el.min() - pad, el.max() + pad)
        if full_dome:
            window = (-np.pi, np.pi, -np.pi / 2, np.pi / 2)
        step, dome_s = self.tls.setting_for(step_needed if step_needed is not None else 1.0)
        coarse, pts, n_fine, thin = self.tls.scan(self.scene, T, self.rng, window, step if window is not None else None,
                                                  max_fine_points)
        dur = self.tls.duration(dome_s)
        st.clock += dur
        self._battery(st, dur, 0.0)
        st.scans += 1
        sid = self._scan_id
        self._scan_id += 1
        prior = self.pose_prior(name)
        self.pose_truth[sid] = T.copy()
        self.pose_est[sid] = prior.copy()
        self.events.append({"t": round(st.clock, 2), "type": "scan", "platform": name, "scan_id": sid,
                            "pos": np.round(T[:3, 3], 3).tolist(), "duration_s": round(dur, 1),
                            "window_deg": None if window is None else np.round(np.degrees(window), 1).tolist(),
                            "fine_points": int(n_fine), "setting_mrad": round(step * 1000, 2),
                            "sim_thinning": round(float(thin), 2)})
        return {"scan_id": sid, "coarse": coarse, "points": pts, "T_prior": prior, "t": st.clock, "platform": name, "step": step}

    # ------------------------------------------------------------- summary
    def pose_rms(self, refined: dict[int, np.ndarray]) -> dict:
        """Audit: RMS scanner position and heading error against truth, before and after registration."""
        def stats(est):
            e = [pose_error(est[i], self.pose_truth[i]) for i in self.pose_truth if i in est]
            if not e:
                return None
            e = np.array(e)
            return {"pos_rms_mm": float(np.sqrt(np.mean(e[:, 0] ** 2)) * 1000), "rot_rms_deg": float(np.sqrt(np.mean(e[:, 1] ** 2)))}
        return {"prior": stats(self.pose_est), "registered": stats(refined)}

    def run_log(self) -> dict:
        return {
            "platforms": {n: {"kind": s.cfg["kind"], "description": s.cfg.get("description", ""),
                              "trajectory": s.trajectory, "scans": s.scans,
                              "distance_m": round(s.distance, 1), "end_time_s": round(s.clock, 1)}
                          for n, s in self.platforms.items()},
            "events": self.events,
            "collisions": self.collisions,
            "total_time_s": round(max(s.clock for s in self.platforms.values()), 1),
        }

    def save_log(self, path: str):
        with open(path, "w") as f:
            json.dump(self.run_log(), f)
