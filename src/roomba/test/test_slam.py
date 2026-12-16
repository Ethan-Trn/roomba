"""SLAM tests. No ROS, no hardware. Needs numpy + scipy. Run: python3 -m pytest test/test_slam.py"""
import math

import numpy as np
import pytest

pytest.importorskip('scipy')

from roomba.slam import geometry as g  # noqa: E402
from roomba.slam import pipeline, simulator as sim, slam as S, world as W  # noqa: E402


def test_se2_roundtrip():
    p = (1.2, -0.7, 2.0)
    assert np.allclose(g.compose(p, g.inverse(p)), (0, 0, 0), atol=1e-12)
    xi = (0.3, -0.1, 0.8)
    assert np.allclose(g.log_se2(g.exp_se2(xi)), xi, atol=1e-9)
    assert np.allclose(g.exp_se2((0.5, 0.2, 0.0)), (0.5, 0.2, 0.0))


def test_deskew_vectorised_matches_loop():
    rng = np.random.default_rng(0)
    pts = rng.uniform(-3, 3, (50, 2))
    s = rng.uniform(0, 1, 50)
    delta = (0.04, 0.005, 0.12)
    assert np.allclose(S.deskew(pts, s, delta), S.deskew_fast(pts, s, delta), atol=1e-9)
    # last point of the scan (s=1) is already in the end frame: unchanged
    assert np.allclose(S.deskew_fast(pts[:3], np.ones(3), delta), pts[:3], atol=1e-9)


def test_raycast_hits_wall_and_circle():
    w = W.make_apartment()
    r = w.raycast(np.array([[1.0, 1.0]]), np.array([math.pi]), 12)   # toward x=0 wall
    assert abs(r[0] - 1.0) < 1e-9
    r = w.raycast(np.array([[3.0, 2.0]]), np.array([math.pi]), 12)   # toward the table at (2,2) r=.4
    assert abs(r[0] - 0.6) < 1e-9


def test_grid_marks_wall_occupied_and_free_space_free():
    grid = S.OccupancyGrid()
    pts = np.array([[2.0, 0.0]])
    for _ in range(3):
        grid.update((0, 0, 0), pts)
    assert grid.occupied()[int((2.0 - grid.origin[0]) / grid.res), int((0 - grid.origin[1]) / grid.res)]
    assert grid.l[int((1.0 - grid.origin[0]) / grid.res), int((0 - grid.origin[1]) / grid.res)] < 0


def test_end_to_end_bytes_to_slam_beats_odometry():
    world = W.make_apartment()
    res = sim.run(world, W.START_POSE, W.ROUTE, sim.SimConfig(max_time=25, seed=1))
    scans, stats = pipeline.bytes_to_scans(res)
    assert stats['packets_bad_crc'] >= 0.8 * stats['packets_corrupted_injected']   # CRC catches corruption
    assert len(scans) > 200
    slam = S.Slam()
    e_slam, e_odom = [], []
    for d in scans:
        o = g.between(scans[0]['odom'], d['odom'])
        tru = g.between(scans[0]['true'], d['true'])
        p = slam.update(d['scan'].ranges, d['scan'].angle_min, d['scan'].angle_increment, o)
        e_slam.append(math.hypot(p[0] - tru[0], p[1] - tru[1]))
        e_odom.append(math.hypot(o[0] - tru[0], o[1] - tru[1]))
    assert max(e_slam) < 0.20
    assert e_odom[-1] > 3 * e_slam[-1]
