"""Command-line entry point.

Example:
    python run_sim.py --hangar data/Hangar_model.stl --object data/b787_10.stl --out runs/787
"""

import argparse

import numpy as np

from hangarscan.geometry import rot_from_rpy
from hangarscan.runner import run


def main():
    ap = argparse.ArgumentParser(description="Hangar Scan: autonomous scan simulation")
    ap.add_argument("--hangar", required=True, help="hangar STL (the map)")
    ap.add_argument("--object", required=True, help="object STL (simulator only; the autonomy never reads it)")
    ap.add_argument("--out", default="runs/latest")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--yaw", type=float, default=None, help="test helper: rotate the object about z (deg)")
    ap.add_argument("--shift", type=float, nargs=3, default=None, help="test helper: translate the object (m)")
    ap.add_argument("--no-score", action="store_true")
    ap.add_argument("--system", default=None, help="alternative platform configuration (default config/system.yaml)")
    a = ap.parse_args()
    T = None
    if a.yaw is not None or a.shift is not None:
        T = np.eye(4)
        if a.yaw is not None:
            T[:3, :3] = rot_from_rpy(0, 0, np.radians(a.yaw))
        if a.shift is not None:
            T[:3, 3] = a.shift
    run(a.hangar, a.object, a.out, seed=a.seed, object_transform=T, do_score=not a.no_score, system_path=a.system)


if __name__ == "__main__":
    main()
