"""Print one scorecard row per finished run (time, coverage, error, collisions, scans).

Usage: python3 scripts/scorecard.py runs/<folder> [runs/<folder> ...]
Every folder is searched for report.json files.
"""
import glob
import json
import os
import sys


def rows(root: str) -> list[str]:
    """Format every report below ``root`` as one line."""
    out = []
    for p in sorted(glob.glob(os.path.join(root, "**", "report.json"), recursive=True)):
        with open(p) as f:
            r = json.load(f)
        s = r.get("score", {})
        n = os.path.relpath(os.path.dirname(p), ".")
        if not s:
            out.append(f"{n:42s} object found: {r.get('object_found')}")
            continue
        out.append(f"{n:42s} {r['time_to_scan_s'] / 60:5.1f} min  100mm {100 * s['coverage_100mm']:6.2f} %  3mm {100 * s['coverage_3mm']:5.1f} %  "
                   f"RMS {s['rms_mm']:.2f} mm  collisions {r['collisions']}  scans {'/'.join(str(v) for v in r['scans'].values())}  "
                   f"points {s['points'] / 1e6:.1f} M  wall {r['wall_time_s'] / 60:.0f} min")
    return out


if __name__ == "__main__":
    for d in sys.argv[1:]:
        print("\n".join(rows(d)))
