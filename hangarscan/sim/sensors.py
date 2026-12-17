"""Simulated sensors with the real product specifications from config/sensor_config.yaml.

Each sensor casts rays into the :class:`TruthScene` and returns only what the
real device returns: range points in its own frame, with noise, range limits
and drop-outs. No labels, normals or ground-truth geometry leave this module.
"""

from __future__ import annotations

import os
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from .scene import TruthScene


class TerrestrialScannerSim:
    """Leica RTC360 terrestrial laser scanner (360 x 300 deg, time of flight with WFD).

    A station scan has two parts, as the real scanner allows: a full-dome scan at
    a coarse setting (used for localisation against the hangar map and to see
    new surface), and an area scan limited to a horizontal and vertical window at
    a fine setting, aimed at the object.
    """

    def __init__(self, spec: dict):
        self.spec = spec
        self.ang_sigma = np.radians(spec["angular_accuracy_arcsec"] / 3600.0)

    def _dirs(self, az0, az1, el0, el1, step):
        az = np.arange(az0, az1, step)
        el = np.arange(el0, el1, step)
        A, E = np.meshgrid(az, el)
        return np.stack([np.cos(E) * np.cos(A), np.cos(E) * np.sin(A), np.sin(E)], -1).reshape(-1, 3)

    def _measure(self, scene: TruthScene, T: np.ndarray, dirs_local: np.ndarray, rng, bias: float) -> np.ndarray:
        s = self.spec
        jitter = rng.normal(0, self.ang_sigma, dirs_local.shape)
        d_true = dirs_local + jitter
        d_true /= np.linalg.norm(d_true, axis=1, keepdims=True)
        dw = d_true @ T[:3, :3].T
        o = np.broadcast_to(T[:3, 3], dw.shape).copy()
        hit, dist, _, cosi = scene.raycast(o, dw)
        ok = hit & (dist >= s["range_min_m"]) & (dist <= s["range_max_m"]) & (cosi > np.cos(np.radians(s["max_incidence_deg"])))
        r = dist[ok]
        noise = s["range_noise_m_at_10m"] * np.maximum(1.0, r / 10.0) ** 0.5 / np.maximum(cosi[ok], 0.25) ** 0.5
        r_meas = r + bias * (1 + s["range_ppm"] * 1e-6 * r / s["range_systematic_m"]) + rng.normal(0, 1, r.size) * noise
        # the instrument reports along its *nominal* direction: angular error becomes point error
        return dirs_local[ok] * r_meas[:, None]

    def setting_for(self, step_needed: float) -> tuple[float, float]:
        """Pick the coarsest real resolution setting whose angular step is <= ``step_needed``.

        Returns (angular step in rad, full-dome scan time in s). The RTC360 has
        three settings (3 / 6 / 12 mm at 10 m) and always scans the full dome.
        """
        settings = sorted(self.spec["settings"], key=lambda x: -x["step_mrad"])
        for st in settings:
            if st["step_mrad"] * 1e-3 <= step_needed * 1.05:
                return st["step_mrad"] * 1e-3, st["full_dome_s"]
        st = settings[-1]
        return st["step_mrad"] * 1e-3, st["full_dome_s"]

    def scan(self, scene: TruthScene, T: np.ndarray, rng: np.random.Generator, window=None,
             step: float | None = None, max_fine_rays: int = 50_000_000):
        """Simulate one full-dome station scan.

        The instrument always sweeps the full dome. To keep the simulation
        affordable, rays are cast at the real angular step only inside ``window``
        (the directions where the object can be), and at a coarse step elsewhere
        (for localisation against the hangar). Returns
        (coarse points, fine points, number of fine rays, simulation thinning factor).
        """
        s = self.spec
        bias = rng.normal(0, s["range_systematic_m"])
        coarse = self._dirs(-np.pi, np.pi, np.radians(-60), np.radians(90), np.radians(s["coarse_step_deg"]))
        coarse_pts = self._measure(scene, T, coarse, rng, bias)
        pts = [np.zeros((0, 3))]
        n_fine, thin = 0, 1.0
        if window is not None and step is not None:
            az0, az1, el0, el1 = window
            el0, el1 = max(el0, np.radians(-60)), min(el1, np.radians(90))
            sim_step = step
            n_est = (az1 - az0) * (el1 - el0) / step ** 2
            if n_est > max_fine_rays:            # simulation budget only; reported in the run log
                sim_step = step * np.sqrt(n_est / max_fine_rays)
                thin = (sim_step / step) ** 2
            fine = self._dirs(az0, az1, el0, el1, sim_step)
            n_fine = len(fine)
            # one random stream per chunk: the result does not depend on the number of threads
            chunks = np.array_split(fine, max(1, n_fine // 1_000_000))
            with ThreadPoolExecutor(min(8, os.cpu_count() or 1)) as ex:
                pts += ex.map(lambda a: self._measure(scene, T, a[0], a[1], bias), zip(chunks, rng.spawn(len(chunks))))
        return coarse_pts, np.vstack(pts), n_fine, thin

    def duration(self, full_dome_s: float) -> float:
        """Station time (s): set-up overhead plus the full-dome scan at the chosen setting."""
        return self.spec["setup_overhead_s"] + full_dome_s
