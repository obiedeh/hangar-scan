"""Build the static GitHub Pages showcase in docs/ from a finished run.

Usage:  python scripts/build_pages.py runs/b787 [--space-url https://<user>-hangar-scan.hf.space]

Copies the playback viewer, product models and three.js into docs/, rewrites the
asset paths to relative ones, and adds the run's playback data (run log,
preview points, report) as docs/sample/. The full-resolution PLY stays out of
the repository (GitHub's 100 MB file limit); a 3 cm decimated copy is added and
the live simulation link regenerates the full one.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DOCS = os.path.join(ROOT, "docs")


def decimate_ply(src: str, dst: str, voxel: float = 0.02):
    """Write a voxel-decimated copy of a binary PLY (x y z float, sensor uchar)."""
    with open(src, "rb") as f:
        header = b""
        while not header.endswith(b"end_header\n"):
            header += f.readline()
        n = int([l for l in header.split(b"\n") if l.startswith(b"element vertex")][0].split()[-1])
        off = f.tell()
    rec = np.memmap(src, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("sensor", "u1")], mode="r", offset=off, shape=(n,))
    # one packed int64 key per voxel (memory-light for 100 M+ points)
    key = np.zeros(n, np.int64)
    for i, c in enumerate(("x", "y", "z")):
        key |= (np.floor(rec[c] / voxel).astype(np.int64) + (1 << 20)) << (21 * i)
    _, idx = np.unique(key, return_index=True)
    del key
    out = np.asarray(rec[np.sort(idx)])
    head = header.decode().replace(f"element vertex {n}", f"element vertex {len(out)}")
    head = head.replace("end_header", f"comment decimated to {voxel * 1000:.0f} mm for the repository\nend_header")
    with open(dst, "wb") as f:
        f.write(head.encode())
        out.tofile(f)
    return len(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--space-url", default="")
    a = ap.parse_args()
    os.makedirs(DOCS, exist_ok=True)
    static = os.path.join(ROOT, "web", "static")
    for d in ("models", "vendor"):
        shutil.rmtree(os.path.join(DOCS, d), ignore_errors=True)
        shutil.copytree(os.path.join(static, d), os.path.join(DOCS, d))
    html = open(os.path.join(static, "viewer.html")).read()
    html = html.replace("/static/", "./")
    html = html.replace("const base = `/jobs/${job}/`;", "const base = 'sample/';")
    # the object STL is not part of the static site, so its layer switch is hidden there
    html = html.replace('<label class="l"><input type="checkbox" id="lyObject">', '<label class="l" style="display:none"><input type="checkbox" id="lyObject">')
    open(os.path.join(DOCS, "viewer.html"), "w").write(html)
    sample = os.path.join(DOCS, "sample")
    shutil.rmtree(sample, ignore_errors=True)
    os.makedirs(sample)
    for fn in ("run_log.json", "report.json", "preview.bin"):
        shutil.copy(os.path.join(a.run, fn), sample)
    n = decimate_ply(os.path.join(a.run, "scan.ply"), os.path.join(sample, "scan.ply"), 0.03)
    rep = json.load(open(os.path.join(a.run, "report.json")))
    page = open(os.path.join(ROOT, "web", "pages_index.html")).read()
    sc = rep["score"]
    page = (page.replace("{{TIME}}", f"{rep['time_to_scan_s'] / 60:.1f}")
                .replace("{{C100}}", f"{100 * sc['coverage_100mm']:.1f}")
                .replace("{{C3}}", f"{100 * sc['coverage_3mm']:.1f}")
                .replace("{{RMS}}", f"{sc['rms_mm']:.2f}")
                .replace("{{POSE}}", f"{rep['pose_error']['registered']['pos_rms_mm']:.2f}")
                .replace("{{COLL}}", str(rep["collisions_with_object"]))
                .replace("{{NPTS}}", f"{n:,}")
                .replace("{{SPACE}}", a.space_url or "#"))
    open(os.path.join(DOCS, "index.html"), "w").write(page)
    open(os.path.join(DOCS, ".nojekyll"), "w").close()
    print("docs/ built:", n, "decimated points")


if __name__ == "__main__":
    main()
