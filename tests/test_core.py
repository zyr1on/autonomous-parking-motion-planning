import numpy as np
import pytest
from shapely.geometry import Polygon

from autopark.collision.checker import CollisionChecker
from autopark.collision.footprint import footprint_polygon
from autopark.sim.scenario import list_scenarios, load_scenario
from autopark.vehicle.kinematic import KinematicBicycle
from autopark.vehicle.params import get_profile

V = get_profile("sedan")


def test_min_turn_radius_matches_circle_motion():
    m = KinematicBicycle(V)
    s = np.zeros(3)
    pts = [s]
    for _ in range(400):
        s = m.step(s, 1.0, V.max_steer, 0.02)
        pts.append(s)
    pts = np.array(pts)
    # centre of the circle for a left turn starting at origin heading +x
    c = np.array([0.0, V.min_turn_radius])
    r = np.hypot(pts[:, 0] - c[0], pts[:, 1] - c[1])
    assert np.allclose(r, V.min_turn_radius, atol=1e-9)


def test_nonholonomic_constraint_lateral_velocity_zero():
    m = KinematicBicycle(V)
    rng = np.random.default_rng(0)
    for _ in range(100):
        st = rng.uniform([-5, -5, -np.pi], [5, 5, np.pi])
        d = m.derivatives(st, rng.uniform(-2, 2), rng.uniform(-V.max_steer, V.max_steer))
        assert abs(m.lateral_velocity(d, st[2])) < 1e-12


def test_step_clips_steering():
    m = KinematicBicycle(V)
    a = m.step(np.zeros(3), 1.0, 5.0, 0.1)
    b = m.step(np.zeros(3), 1.0, V.max_steer, 0.1)
    assert np.allclose(a, b)


def _random_world(rng):
    obs = []
    for _ in range(6):
        c = rng.uniform([2, 2], [18, 18])
        k = rng.integers(3, 7)
        ang = np.sort(rng.uniform(0, 2 * np.pi, k))
        rad = rng.uniform(0.5, 2.0)
        poly = np.column_stack([c[0] + rad * np.cos(ang), c[1] + rad * np.sin(ang)])
        obs.append(np.asarray(Polygon(poly).convex_hull.exterior.coords)[:-1])
    return obs


def test_sat_matches_shapely():
    rng = np.random.default_rng(42)
    obs = _random_world(rng)
    cc = CollisionChecker(obs, (0, 0, 20, 20), V)
    poses = rng.uniform([0, 0, -np.pi], [20, 20, np.pi], size=(3000, 3))
    fast = cc.in_collision(poses)
    union = cc._union
    for p, f in zip(poses, fast):
        fp = footprint_polygon(p, V)
        inside_bounds = (fp.bounds[0] >= 0 and fp.bounds[1] >= 0 and fp.bounds[2] <= 20 and fp.bounds[3] <= 20)
        exact = fp.intersects(union) or not inside_bounds
        assert f == exact


def test_margin_is_conservative():
    rng = np.random.default_rng(1)
    cc = CollisionChecker(_random_world(rng), (0, 0, 20, 20), V)
    poses = rng.uniform([0, 0, -np.pi], [20, 20, np.pi], size=(2000, 3))
    a = cc.in_collision(poses, margin=0.0)
    b = cc.in_collision(poses, margin=0.2)
    assert np.all(b[a])          # anything colliding without margin collides with margin
    free = ~b
    assert np.all(cc.clearances(poses[free][:200]) >= 0.2 - 1e-6)


@pytest.mark.parametrize("name", list_scenarios())
def test_scenarios_load_and_start_is_free(name):
    sc = load_scenario(name)
    cc = CollisionChecker(sc.obstacles, sc.bounds, sc.vehicle)
    assert not cc.in_collision(sc.start)[0], "start pose must be collision-free"
    if sc.expect.get("plan_success", True):
        assert not cc.in_collision(sc.goal)[0], "goal pose must be collision-free"
