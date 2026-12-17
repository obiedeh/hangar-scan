"""End-to-end run: build the simulated scene, run the autonomous mission, write PLY, log and report.

The object STL path is handed to the simulator (scene construction, ray casting,
collision audit and post-run scoring) and never to the autonomy mission.
"""

from __future__ import annotations

import json
import os
import time

import numpy as np
import yaml

from .autonomy.mission import Mission
from .sim.bus import SimBus
from .sim.scene import TruthScene
from .sim.scoring import score

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def load_configs(system_path: str | None = None, sensor_path: str | None = None) -> tuple[dict, dict]:
    with open(system_path or os.path.join(ROOT, "config", "system.yaml")) as f:
        system = yaml.safe_load(f)
    with open(sensor_path or os.path.join(ROOT, "config", "sensor_config.yaml")) as f:
        sensors = yaml.safe_load(f)
    return system, sensors


def run(hangar_stl: str, object_stl: str, outdir: str, seed: int = 7, object_transform=None,
        do_score: bool = True, log=print, system_path: str | None = None) -> dict:
    """Run one full simulation and return the report dict."""
    os.makedirs(outdir, exist_ok=True)
    t0 = time.time()
    system, sensors = load_configs(system_path)
    system["_hangar_path"] = hangar_stl
    log("building scene")
    scene = TruthScene(hangar_stl, object_stl, object_transform)
    bus = SimBus(scene, system, sensors, seed=seed)
    mission = Mission(bus, system, outdir, log=log)
    ply = os.path.join(outdir, "scan.ply")
    res = mission.run(ply)
    report = {"object_found": res.get("found", False), "wall_time_s": None}
    if res.get("found"):
        report.update({
            "points": res["points"],
            "localisation": res["localisation"],
            "skipped_stations": res.get("skips", {}),
            "pose_error": bus.pose_rms(res["registered"]),
        })
    log_dict = bus.run_log()
    report["time_to_scan_s"] = log_dict["total_time_s"]
    report["collisions"] = len(log_dict["collisions"])
    report["collisions_with_object"] = sum(1 for c in log_dict["collisions"] if c["with"] == "object")
    report["scans"] = {n: p["scans"] for n, p in log_dict["platforms"].items()}
    with open(os.path.join(outdir, "run_log.json"), "w") as f:     # saved before scoring, in case it is slow
        json.dump({**log_dict, "report": report}, f)
    if do_score and res.get("found"):
        log("scoring against ground truth (simulator side)")
        report["score"] = score(scene.object, res["xyz"])
    report["wall_time_s"] = round(time.time() - t0, 1)
    log_dict["report"] = report
    with open(os.path.join(outdir, "run_log.json"), "w") as f:
        json.dump(log_dict, f)
    with open(os.path.join(outdir, "report.json"), "w") as f:
        json.dump(report, f, indent=2)
    log(json.dumps(report, indent=2))
    return report
