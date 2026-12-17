"""Unknown space must never count as free (planner-side safety rule)."""

import numpy as np

from hangarscan.autonomy.occupancy import FreeSpace, Occupancy
from hangarscan.autonomy.stations import StationPlanner


def _wall_scan(origin):
    """Returns from a 4 m high wall at x = 10 m, seen from ``origin``."""
    y, z = np.meshgrid(np.arange(-5, 5, 0.02), np.arange(0.0, 4.0, 0.02))
    return np.c_[np.full(y.size, 10.0), y.ravel(), z.ravel()]


def test_space_behind_a_surface_stays_unknown():
    origin = np.array([1.0, 0.0, 1.25])
    free = FreeSpace(np.array([[0.0, -6.0, 0.0], [20.0, 6.0, 5.0]]), 5.0)
    assert free.floor_distance(np.array([[5.0, 0.0]]), 0.25, 1.5)[0] == 0.0      # nothing seen yet
    T = np.eye(4)
    T[:3, 3] = origin
    free.add_scan(T, _wall_scan(origin) - origin)
    front, behind = free.floor_distance(np.array([[8.0, 0.0], [12.0, 0.0]]), 0.25, 1.5)
    assert front > 0.75
    assert behind == 0.0
    assert free.distance(np.array([[12.0, 0.0, 1.0]]))[0] == 0.0


def test_occupied_column_is_free():
    free = FreeSpace(np.array([[0.0, 0.0, 0.0], [10.0, 10.0, 5.0]]), 5.0)
    free.add_column(np.array([5.0, 5.0, 1.25]), 0.9, 0.0, 1.75)
    assert free.floor_distance(np.array([[5.0, 5.0]]), 0.25, 1.5)[0] >= 0.75


def test_spot_can_leave_every_place_it_may_enter():
    cfg = {"mission": {}, "hangar": {"crane": {"hook_min_z": 19.5}},
           "platforms": {"spot": {"kind": "ground_tls", "body_radius_m": 0.65, "sensor_height_m": 1.25}}}
    occ = Occupancy(0.15)
    x, y = np.meshgrid(np.arange(0, 10, 0.1), np.arange(0, 10, 0.1))
    occ.add(np.c_[x.ravel(), y.ravel(), 1.6 + 0.1 * x.ravel()])        # a sloping wing, low on one side
    planner = StationPlanner(cfg, None, occ, None)
    q = np.random.default_rng(0).uniform(0, 10, (500, 2))
    station, path = planner.spot_hits(q, 0.25), planner.spot_hits(q, 0.2)
    assert station.any() and not station.all()
    assert not np.any(path & ~station)
