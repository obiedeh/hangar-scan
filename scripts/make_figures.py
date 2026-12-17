"""Draw the two figures of the write-up from finished runs.

Usage:  python scripts/make_figures.py runs/<787 run> [--first runs/<787 run of the first version>]

* ``bom/fig_cost_time.png``: system cost against time to full scan, beside the entries of the
  challenge's Results page that publish both numbers (figures copied on 16 December 2026).
* ``bom/fig_coverage.png``: coverage of the 787 against the distance threshold.

Cost comes from bom/bom.yaml (lean system), time and coverage from the run's report.json.
Both files are also copied to docs/ when that folder exists.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "bom"))
from make_bom import lean_total  # noqa: E402

INK, MUTED, GRID, BLUE, GREY = "#191919", "#666666", "#e4e4e4", "#257de0", "#8c8c8c"
#: Results page of the challenge, 16 December 2026: name, minutes, cost in $1000
PUBLISHED = [("S-07", 11.3, 337), ("S-05", 17.5, 511), ("Mean of all entries", 48.0, 575)]


def _axes(title: str, xlabel: str, ylabel: str):
    fig, ax = plt.subplots(figsize=(7.6, 3.7), dpi=200)
    ax.set_title(title, loc="left", fontsize=11, color=INK, fontweight="bold", pad=10)
    ax.set_xlabel(xlabel, color=MUTED, fontsize=9)
    ax.set_ylabel(ylabel, color=MUTED, fontsize=9)
    ax.grid(color=GRID, lw=0.7)
    ax.set_axisbelow(True)
    ax.tick_params(colors=MUTED, labelsize=8, length=0)
    for s in ("top", "right", "left"):
        ax.spines[s].set_visible(False)
    ax.spines["bottom"].set_color(GRID)
    return fig, ax


def _save(fig, name: str):
    path = os.path.join(ROOT, "bom", name)
    fig.tight_layout()
    fig.savefig(path, facecolor="white")
    plt.close(fig)
    if os.path.isdir(os.path.join(ROOT, "docs")):
        shutil.copy(path, os.path.join(ROOT, "docs", name))


def cost_time(report: dict):
    """Cost against mission time for this system and the published entries."""
    fig, ax = _axes("Cost and time to full scan, Boeing 787-10", "Time to full scan (minutes, simulated)", "System cost (thousand US dollars)")
    t, c = report["time_to_scan_s"] / 60, lean_total() / 1000
    for name, x, y in PUBLISHED:
        ax.scatter(x, y, s=70, color=GREY, zorder=3)
        ax.annotate(f"{name}: {x:.1f} min, ${y:.0f}k", (x, y), (-8, -4) if name == "S-05" else (0, -17), textcoords="offset points", fontsize=8.5, color=MUTED,
                    ha="right" if name == "S-05" else "center")
    ax.scatter(t, c, s=110, color=BLUE, zorder=4)
    ax.annotate(f"This system: {t:.1f} min, ${c:.0f}k (used scanners)", (t, c), (10, -4), textcoords="offset points",
                fontsize=9.5, color=INK, fontweight="bold")
    n = lean_total(new=True) / 1000
    ax.plot([t, t], [c, n], color=BLUE, lw=1.2, ls=(0, (3, 3)), zorder=2)
    ax.scatter(t, n, s=80, facecolor="white", edgecolor=BLUE, lw=2, zorder=4)
    ax.annotate(f"This system, all new: ${n:.0f}k", (t, n), (10, 8), textcoords="offset points", fontsize=9, color=INK)
    ax.set_xlim(0, 60)
    ax.set_ylim(0, 800)
    _save(fig, "fig_cost_time.png")


def coverage(report: dict, first: dict | None):
    """Coverage against distance threshold, optionally with the first version of the planner."""
    fig, ax = _axes("Surface covered within a given distance, Boeing 787-10", "Distance threshold (mm, logarithmic)", "Covered surface (%)")
    for rep, colour, label, dy in ((first, GREY, "First version", -15), (report, BLUE, "This system", 9)):
        if rep is None:
            continue
        curve = rep["score"]["coverage_curve"]
        x = [float(k[:-2]) for k in curve]
        y = [100 * v for v in curve.values()]
        ax.plot(x, y, color=colour, lw=2, marker="o", ms=5, zorder=3, label=label)
        c3 = 100 * curve["3mm"]
        ax.annotate(f"{label}: {c3:.0f} % at 3 mm", (3, c3), (9, dy) if dy < 0 else (-8, dy),
                    textcoords="offset points", fontsize=9, color=INK, ha="left" if dy < 0 else "right")
    ax.axvline(3, color=INK, lw=0.9, ls=(0, (3, 3)), zorder=2)
    ax.set_xscale("log")
    ax.set_xticks([1, 2, 3, 5, 10, 25, 50, 100], ["1", "2", "3", "5", "10", "25", "50", "100"])
    ax.minorticks_off()
    ax.set_ylim(0, 104)
    if first is not None:
        ax.legend(loc="lower right", frameon=False, fontsize=8.5, labelcolor=MUTED)
    _save(fig, "fig_coverage.png")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--first", default=None)
    a = ap.parse_args()
    load = lambda d: json.load(open(os.path.join(d, "report.json")))
    rep = load(a.run)
    cost_time(rep)
    coverage(rep, load(a.first) if a.first else None)
