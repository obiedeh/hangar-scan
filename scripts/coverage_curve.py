"""Rescore a finished run's PLY and print coverage at 1 to 100 mm thresholds.

Usage: python3 scripts/coverage_curve.py runs/b787 data/b787_10.stl
Used for the coverage-versus-threshold chart in the write-up.
"""
import json
import sys

import numpy as np
import trimesh

sys.path.insert(0, ".")
from hangarscan.sim.scoring import score  # noqa: E402


def read_ply_xyz(path: str) -> np.ndarray:
    """Read x, y, z from the binary PLY written by the fuser (float xyz + uchar sensor)."""
    with open(path, "rb") as f:
        n = 0
        while True:
            line = f.readline().decode().strip()
            if line.startswith("element vertex"):
                n = int(line.split()[-1])
            if line == "end_header":
                break
        rec = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("s", "u1")])
        a = np.fromfile(f, dtype=rec, count=n)
    return np.c_[a["x"], a["y"], a["z"]]


if __name__ == "__main__":
    run, obj = sys.argv[1], sys.argv[2]
    s = score(trimesh.load(obj, force="mesh"), read_ply_xyz(run + "/scan.ply"))
    print(json.dumps(s["coverage_curve"]))
    with open(run + "/coverage_curve.json", "w") as f:
        json.dump(s, f, indent=1)
