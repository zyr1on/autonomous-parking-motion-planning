import numpy as np
import pytest

from autopark.geometry import dubins
from autopark.geometry import reeds_shepp as rs
from autopark.geometry.angles import wrap_to_pi

R = 4.0
rng = np.random.default_rng(7)
PAIRS = [(rng.uniform([-10, -10, -np.pi], [10, 10, np.pi]), rng.uniform([-10, -10, -np.pi], [10, 10, np.pi]))
         for _ in range(300)]


def _close(a, b, tol=1e-5):
    return np.hypot(a[0] - b[0], a[1] - b[1]) < tol and abs(wrap_to_pi(a[2] - b[2])) < tol


def test_rs_always_found_and_reaches_goal():
    for a, b in PAIRS:
        p = rs.shortest_path(a, b, R)
        assert p is not None
        smp = p.sample(a, 0.05)
        assert _close(smp.poses[-1], b)
        assert smp.max_abs_curvature() <= 1 / R + 1e-9


def test_rs_metric_properties():
    for a, b in PAIRS[:100]:
        dab, dba = rs.distance(a, b, R), rs.distance(b, a, R)
        assert abs(dab - dba) < 1e-9                     # symmetry
        assert dab >= np.hypot(*(b[:2] - a[:2])) - 1e-9  # >= Euclidean
    for (a, b), (c, _) in zip(PAIRS[:100], PAIRS[100:200]):
        assert rs.distance(a, b, R) <= rs.distance(a, c, R) + rs.distance(c, b, R) + 1e-9


def test_rs_closed_cases():
    assert rs.distance([0, 0, 0], [5, 0, 0], R) == pytest.approx(5.0)
    assert rs.distance([0, 0, 0], [-5, 0, 0], R) == pytest.approx(5.0)        # straight reverse
    assert rs.distance([0, 0, 0], [R, R, np.pi / 2], R) == pytest.approx(R * np.pi / 2)
    assert rs.distance([0, 0, 0], [0, 0, 0], R) == pytest.approx(0.0, abs=1e-9)


def test_rs_not_longer_than_dubins_and_dubins_forward_only():
    for a, b in PAIRS:
        d = dubins.shortest_path(a, b, R)
        assert d is not None
        assert all(l > 0 for _, l in d.segments)
        assert _close(d.sample(a).poses[-1], b)
        assert rs.distance(a, b, R) <= d.length + 1e-9


def test_parallel_shift_needs_reverse():
    """A short lateral shift (parallel parking) is much shorter with reversing."""
    a, b = np.array([0, 0, 0.0]), np.array([0.0, -2.0, 0.0])
    p = rs.shortest_path(a, b, R)
    assert p.n_cusps >= 1
    assert dubins.shortest_path(a, b, R).length > 2 * p.length
