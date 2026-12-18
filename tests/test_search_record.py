"""Search recording for the 2D/3D planning display: it must not change the plan, and it
must produce a tree that starts at the search root (start or goal, depending on direction)."""
import numpy as np
import pytest

from autopark.sim.pipeline import plan_case
from autopark.sim.scenario import load_scenario


@pytest.mark.parametrize("planner, scenario", [("hybrid_astar", "S01"), ("state_lattice", "S04_"),
                                               ("rrt_star", "S01"), ("trajopt", "S03_")])
def test_recording_does_not_change_the_plan(planner, scenario):
    sc = load_scenario(scenario)
    a = plan_case(sc, planner, seed=sc.seed)
    b = plan_case(sc, planner, seed=sc.seed, record_search=True)
    assert a.success == b.success
    if a.success:
        for k in ("x", "y", "yaw", "gear"):
            assert np.array_equal(getattr(a.path, k), getattr(b.path, k))
    assert "search" not in a.meta
    s = b.meta["search"]
    e = np.asarray(s["edges"])
    assert e.ndim == 2 and e.shape[1] == 5 and len(e) > 0
    if planner in ("hybrid_astar", "rrt_star"):
        # the first recorded edge leaves the search root: the start, or the goal for a reverse search
        root = sc.goal if a.meta.get("direction") == "reverse" else sc.start
        assert np.hypot(e[0, 0] - root[0], e[0, 1] - root[1]) < 1e-6
    if planner == "trajopt":
        assert len(s["iterates"]) >= 2 and s["warm"] is not None
        last_x, last_y = s["iterates"][-1]
        assert abs(last_x[0] - sc.start[0]) < 1e-3 and abs(last_y[-1] - sc.goal[1]) < 1e-3
