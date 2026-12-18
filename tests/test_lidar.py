import numpy as np

from autopark.collision.checker import CollisionChecker
from autopark.sensors.lidar import Lidar2D, LidarConfig, ObstacleMapper
from autopark.sim.executor import ExecConfig
from autopark.sim.pipeline import run_case
from autopark.sim.scenario import load_scenario, rect
from autopark.vehicle.params import get_profile

V = get_profile("sedan")


def test_lidar_range_to_wall_is_exact():
    lid = Lidar2D(V, LidarConfig(n_beams=4, range_std=0.0, max_range=50))
    pose = np.array([0.0, 0.0, 0.0])
    o = lid.origin(pose)
    r, pts = lid.scan(pose, [], (-10, -10, 10, 10))
    # beams at -pi, -pi/2, 0, pi/2 hit the square border
    assert np.allclose(r, [10 + o[0], 10, 10 - o[0], 10], atol=1e-9)


def test_lidar_respects_max_range_and_occlusion():
    lid = Lidar2D(V, LidarConfig(n_beams=360, range_std=0.0, max_range=3.0))
    pose = np.array([0.0, 0.0, 0.0])
    near = rect(lid.origin(pose)[0] + 2.0, 0.0, 0.5, 0.5)
    far = rect(lid.origin(pose)[0] + 2.6, 0.0, 0.5, 2.0)        # behind the near box
    r, pts = lid.scan(pose, [near, far], (-20, -20, 20, 20))
    assert np.all(r[np.isfinite(r)] <= 3.0)
    front = np.argmin(np.abs(lid.angles))
    assert abs(r[front] - 1.75) < 1e-9                           # hits the near face first


def test_mapper_creates_obstacle_only_for_unknown_objects():
    known = CollisionChecker([rect(5, 5, 1, 1)], (0, 0, 20, 20), V)
    lid = Lidar2D(V, LidarConfig(range_std=0.0))
    cone = rect(10, 3, 0.5, 0.5)
    _, pts = lid.scan(np.array([4.0, 3.0, 0.0]), [rect(5, 5, 1, 1), cone], (0, 0, 20, 20))
    polys = ObstacleMapper().polygons(pts, known)
    assert len(polys) == 1
    c = polys[0].mean(0)
    assert np.hypot(c[0] - 10, c[1] - 3) < 0.6


def test_lidar_detection_triggers_replanning():
    sc = load_scenario("S07", events=[{"type": "obstacle_on_path", "time": 2.0, "path_fraction": 0.5,
                                        "size": 0.5, "lateral": 0.0}])
    c = run_case(sc, "hybrid_astar", "lqr", "kinematic", seed=0, exec_cfg=ExecConfig(perception="lidar"))
    types = [e["type"] for e in c.execution.events]
    assert "obstacle_detected" in types and "PLAN_INVALIDATED" in types and "replan" in types
    assert types.index("obstacle_detected") < types.index("replan")
