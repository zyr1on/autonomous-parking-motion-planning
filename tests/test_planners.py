import numpy as np
import pytest

from autopark.collision.checker import CollisionChecker
from autopark.geometry.angles import wrap_to_pi
from autopark.planners import PLANNERS, Failure, PlanningProblem, make_planner
from autopark.sim.scenario import load_scenario


def _problem(name, margin=0.1, t=40.0):
    sc = load_scenario(name)
    cc = CollisionChecker(sc.obstacles, sc.bounds, sc.vehicle)
    return sc, cc, PlanningProblem(cc, sc.vehicle, sc.start, sc.goal, margin=margin, time_limit=t, seed=1)


@pytest.mark.slow
@pytest.mark.parametrize("planner", list(PLANNERS))
def test_planner_solves_easy_parallel(planner):
    sc, cc, pb = _problem("S01")
    r = make_planner(planner).plan(pb)
    assert r.success, r.detail
    p = r.path
    assert np.hypot(p.x[0] - sc.start[0], p.y[0] - sc.start[1]) < 1e-6
    assert np.hypot(p.x[-1] - sc.goal[0], p.y[-1] - sc.goal[1]) < 1e-6
    assert abs(wrap_to_pi(p.yaw[-1] - sc.goal[2])) < 1e-6
    assert not cc.in_collision(p.poses, 0.0).any()              # exact, no margin
    assert p.max_abs_curvature() <= sc.vehicle.max_curvature + 1e-9
    assert np.max(np.hypot(np.diff(p.x), np.diff(p.y))) < 0.2   # dense path


@pytest.mark.parametrize("planner", list(PLANNERS))
def test_impossible_gap_is_reported(planner):
    _, _, pb = _problem("S06")
    r = make_planner(planner).plan(pb)
    assert not r.success and r.reason == Failure.GOAL_IN_COLLISION.value


def test_planners_do_not_use_plant():
    import pathlib
    root = pathlib.Path(__file__).resolve().parents[1] / "src" / "autopark" / "planners"
    for f in root.glob("*.py"):
        txt = f.read_text(encoding="utf-8")
        imports = [l for l in txt.splitlines() if l.lstrip().startswith(("import ", "from "))]
        assert not any("plant" in l for l in imports), f.name


def test_reverse_search_inverts_correctly():
    from autopark.planners.hybrid_astar import HybridAStarConfig, HybridAStar
    sc, cc, pb = _problem("S01")
    r = HybridAStar(HybridAStarConfig(direction="reverse")).plan(pb)
    assert r.success
    assert np.hypot(r.path.x[0] - sc.start[0], r.path.y[0] - sc.start[1]) < 1e-6
    # gear matches the actual direction of motion of the rear axle
    d = np.column_stack([np.diff(r.path.x), np.diff(r.path.y)])
    heading = np.column_stack([np.cos(r.path.yaw[:-1]), np.sin(r.path.yaw[:-1])])
    proj = np.sum(d * heading, 1)
    moving = np.abs(proj) > 1e-4
    assert np.all(np.sign(proj[moving]) == r.path.gear[1:][moving])
