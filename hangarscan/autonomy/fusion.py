"""Merge registered scans into one point cloud and write it as binary PLY.

Points stream into spatial tile shards on disk, so memory stays bounded for a
large object. Each point carries its expected error (from range and incidence)
and a sensor tag. At the end, every tile is reduced on a voxel grid:

1. In each 5 cm neighbourhood, points much less accurate than the best station
   that saw that patch are dropped (a far catwalk scan does not dilute a close
   Spot scan).
2. The remaining points in each output voxel are averaged with inverse-variance
   weights, which also averages the noise of overlapping scans.
"""

from __future__ import annotations

import os
import shutil
from collections import defaultdict

import numpy as np

TILE = 4.0


class Fuser:
    """Tiled, disk-backed point accumulator with accuracy-aware merging."""

    def __init__(self, workdir: str, voxel: float):
        self.dir = os.path.join(workdir, "shards")
        shutil.rmtree(self.dir, ignore_errors=True)
        os.makedirs(self.dir)
        self.voxel = voxel
        self.buf: dict = defaultdict(list)
        self.buf_n = 0
        self.total_in = 0

    def add(self, pts: np.ndarray, sigma: np.ndarray, sensor: int):
        """Queue world-frame points with their expected 1-sigma error (m) and a sensor tag."""
        if len(pts) == 0:
            return
        key = np.floor(pts[:, :2] / TILE).astype(np.int64)
        data = np.hstack([pts.astype(np.float32), sigma.astype(np.float32)[:, None],
                          np.full((len(pts), 1), sensor, np.float32)])
        order = np.lexsort((key[:, 1], key[:, 0]))
        key, data = key[order], data[order]
        brk = np.flatnonzero(np.any(np.diff(key, axis=0) != 0, axis=1)) + 1
        for seg_k, seg in zip(np.split(key, brk), np.split(data, brk)):
            self.buf[(int(seg_k[0, 0]), int(seg_k[0, 1]))].append(seg)
        self.buf_n += len(pts)
        self.total_in += len(pts)
        if self.buf_n > 6_000_000:
            self.flush()

    def flush(self):
        for k, segs in self.buf.items():
            with open(os.path.join(self.dir, f"{k[0]}_{k[1]}.bin"), "ab") as f:
                np.vstack(segs).tofile(f)
        self.buf.clear()
        self.buf_n = 0

    def finalize(self, out_ply: str, keep_ratio: float = 2.0) -> tuple[np.ndarray, np.ndarray]:
        """Reduce every tile and write the PLY. Returns (xyz, sensor tags)."""
        self.flush()
        xyz_l, tag_l = [], []
        for fn in sorted(os.listdir(self.dir)):
            d = np.fromfile(os.path.join(self.dir, fn), np.float32).reshape(-1, 5)
            p = d[:, :3].astype(np.float64)
            sig = np.maximum(d[:, 3].astype(np.float64), 2e-4)
            # 1) drop points far worse than the best local station
            ck = np.floor(p / 0.05).astype(np.int64)
            _, cinv = np.unique(ck, axis=0, return_inverse=True)
            cinv = cinv.ravel()
            best = np.full(cinv.max() + 1, np.inf)
            np.minimum.at(best, cinv, sig)
            keep = sig <= np.maximum(best[cinv] * keep_ratio, 0.0015)
            p, sig, tag = p[keep], sig[keep], d[keep, 4]
            # 2) inverse-variance voxel mean
            vk = np.floor(p / self.voxel).astype(np.int64)
            _, inv = np.unique(vk, axis=0, return_inverse=True)
            inv = inv.ravel()
            w = 1.0 / sig ** 2
            m = inv.max() + 1
            acc = np.zeros((m, 3))
            ws = np.zeros(m)
            np.add.at(acc, inv, p * w[:, None])
            np.add.at(ws, inv, w)
            t = np.zeros(m, np.uint8)
            t[inv] = tag.astype(np.uint8)
            xyz_l.append((acc / ws[:, None]).astype(np.float32))
            tag_l.append(t)
        xyz = np.vstack(xyz_l) if xyz_l else np.zeros((0, 3), np.float32)
        tags = np.concatenate(tag_l) if tag_l else np.zeros(0, np.uint8)
        write_ply(out_ply, xyz, tags)
        shutil.rmtree(self.dir, ignore_errors=True)
        return xyz, tags


SENSOR_NAMES = ["fixed_1", "fixed_2", "fixed_3", "fixed_4", "crane", "spot_1", "spot_2"]


def write_ply(path: str, xyz: np.ndarray, sensor: np.ndarray):
    """Binary little-endian PLY with x, y, z (float) and a sensor tag (uchar), like the sample output."""
    rec = np.empty(len(xyz), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("sensor", "u1")])
    rec["x"], rec["y"], rec["z"], rec["sensor"] = xyz[:, 0], xyz[:, 1], xyz[:, 2], sensor
    tags = ", ".join(f"{i} {n}" for i, n in enumerate(SENSOR_NAMES))
    header = (
        "ply\nformat binary_little_endian 1.0\n"
        "comment Hangar Scan stitched point cloud. World frame = hangar STL frame, metres.\n"
        f"comment sensor tag: {tags}\n"
        f"element vertex {len(xyz)}\nproperty float x\nproperty float y\nproperty float z\n"
        "property uchar sensor\nend_header\n"
    )
    with open(path, "wb") as f:
        f.write(header.encode("ascii"))
        rec.tofile(f)
