"""Moving obstacles (stop - wait - go), sloped ground and degraded sensors."""
import numpy as np
import pytest
from shapely.geometry import Polygon

from autopark.collision.footprint import footprint_polygon
from autopark.controllers.trackers import make_tracker
from autopark.sensors.lidar import Lidar2D, LidarConfig
from autopark.sim.executor import ExecConfig, _place_crossing, _remaining_poses, execute
from autopark.sim.pipeline import plan_case
from autopark.sim.scenario import load_scenario
from autopark.vehicle.params import get_profile
from autopark.vehicle.plant import G, DynamicPlant, PlantConfig

PED = {"type": "moving_obstacle", "time": 10.0, "ahead": 4.0, "cross": 3.0, "speed": 1.0, "size": 0.5}


@pytest.fixture(scope="module")
def s13_plan():
    sc = load_scenario("S13", events=[PED])
    return sc, plan_case(sc, "hybrid_astar", seed=sc.seed)


def _run(sc, plan, **cfg):
    return execute(sc, plan.path, make_tracker("lqr", sc.vehicle), ExecConfig(plant="kinematic", **cfg),
                   seed=sc.seed)


def test_vehicle_stops_waits_and_goes_on_for_a_pedestrian(s13_plan):
    sc, plan = s13_plan
    assert plan.success
    ex = _run(sc, plan)
    types = [e["type"] for e in ex.events]
    assert ex.success, ex.metrics["outcome"]
    assert "mover_appeared" in types and "yield_stop" in types and "yield_resume" in types
    assert ex.metrics["yield_stops"] >= 1 and ex.metrics["yield_wait_s"] > 0.5
    assert ex.metrics["replans"] == 0                     # same plan after waiting
    ph = np.array(ex.log["phase"])
    v = np.abs(np.array(ex.log["v"]))
    assert v[ph == "yield"].min() < 0.01                  # it really stands still
    # the pedestrian never touches the vehicle
    for k in range(0, len(ex.mover_log), 5):
        car = footprint_polygon([ex.log["x"][k], ex.log["y"][k], ex.log["yaw"][k]], sc.vehicle)
        assert all(not car.intersects(Polygon(q)) for q in ex.mover_log[k])


def test_pedestrian_does_not_change_the_run_before_it_appears(s13_plan):
    sc, plan = s13_plan
    with_ped = _run(sc, plan)
    sc0 = load_scenario("S13", events=[])
    without = _run(sc0, plan)
    n = int(np.searchsorted(without.log["t"], PED["time"]))
    for k in ("x", "y", "yaw", "v"):
        assert np.allclose(with_ped.log[k][:n], without.log[k][:n])


def test_crossing_is_placed_across_the_plan_ahead_of_the_vehicle(s13_plan):
    sc, plan = s13_plan
    from autopark.sim.executor import SegmentRef
    segs = [SegmentRef(s) for s in plan.path.segments()]
    m = dict(PED)
    _place_crossing(m, segs, 0, plan.path.poses[0], sc.vehicle, sc.bounds)
    a, b = np.array(m["from"]), np.array(m["to"])
    x0, y0, x1, y1 = sc.bounds
    assert all(x0 <= p[0] <= x1 and y0 <= p[1] <= y1 for p in (a, b))
    mid = (a + b) / 2
    rem = _remaining_poses(segs, 0)
    k = int(np.argmin(np.hypot(rem[:, 0] - mid[0], rem[:, 1] - mid[1])))
    assert np.hypot(*(rem[k, :2] - mid)) < 0.3            # the crossing passes through the plan
    d = (b - a) / np.linalg.norm(b - a)
    assert abs(d @ np.array([np.cos(rem[k, 2]), np.sin(rem[k, 2])])) < 0.1   # perpendicular to it
    car = footprint_polygon(plan.path.poses[0], sc.vehicle)
    assert car.distance(Polygon([(mid[0] - .25, mid[1] - .25), (mid[0] + .25, mid[1] - .25),
                                 (mid[0] + .25, mid[1] + .25), (mid[0] - .25, mid[1] + .25)])) >= 1.4


# ------------------------------------------------------------------ slope
def _drive(cfg: PlantConfig, v_cmd: float, T: float, yaw: float = np.pi / 2):
    p = DynamicPlant(get_profile("sedan"), np.array([0.0, 0.0, yaw]), cfg)
    for _ in range(int(T / 0.05)):
        p.step(v_cmd, 0.0, 0.05)
    return p


def test_flat_ground_is_unchanged_by_the_slope_options():
    a = _drive(PlantConfig(), 0.8, 6.0)
    b = _drive(PlantConfig(slope_deg=0.0, slope_comp=False), 0.8, 6.0)
    assert np.array_equal(a.s, b.s)


@pytest.mark.parametrize("comp", [True, False])
def test_brakes_hold_the_vehicle_on_a_slope(comp):
    p = _drive(PlantConfig(slope_deg=10.0, slope_dir_deg=90.0, slope_comp=comp), 0.0, 5.0)
    assert abs(p.v) < 1e-9 and np.hypot(*p.rear_pose[:2]) < 1e-9


def test_uphill_speed_error_without_compensation():
    cfg = PlantConfig(slope_deg=3.0, slope_dir_deg=90.0)
    a_g = G * np.sin(np.deg2rad(3.0))
    with_ff = _drive(cfg, 0.8, 8.0)                       # heading uphill (yaw = 90 deg)
    cfg.slope_comp = False
    without = _drive(cfg, 0.8, 8.0)
    assert abs(with_ff.v - 0.8) < 0.02
    assert abs(without.v - (0.8 - a_g / cfg.speed_gain)) < 0.03   # steady error of the P speed loop
    down = _drive(cfg, 0.8, 8.0, yaw=-np.pi / 2)          # downhill: too fast
    assert abs(down.v - (0.8 + a_g / cfg.speed_gain)) < 0.03


def test_too_steep_to_climb_without_compensation():
    """The drive command is limited to max_accel: where g sin(slope) exceeds it the
    uncompensated vehicle cannot climb; with feed-forward it can."""
    v = get_profile("sedan")
    slope = np.rad2deg(np.arcsin(v.max_accel / G)) + 2.0
    cfg = PlantConfig(slope_deg=slope, slope_dir_deg=90.0, slope_comp=False)
    assert _drive(cfg, 0.8, 10.0).v < 0.05
    cfg.slope_comp = True
    assert abs(_drive(cfg, 0.8, 10.0).v - 0.8) < 0.02


# ------------------------------------------------------------------ sensors
def test_lidar_beam_dropout():
    sc = load_scenario("S07")
    rng = np.random.default_rng(0)
    full = Lidar2D(sc.vehicle, LidarConfig()).scan(sc.start, sc.obstacles, sc.bounds, rng)[1]
    half = Lidar2D(sc.vehicle, LidarConfig(dropout=0.5)).scan(sc.start, sc.obstacles, sc.bounds, rng)[1]
    assert 0.35 * len(full) < len(half) < 0.65 * len(full)


def test_scenario_sensor_settings_reach_the_executor():
    sc = load_scenario("S15")
    assert sc.perception == "lidar" and sc.lidar["dropout"] == 0.3
    assert sc.noise["delay_s"] == 0.15 and sc.noise["dropout"] == 0.3
    plan = plan_case(load_scenario("S07"), "hybrid_astar", seed=sc.seed)
    sc.events = []                       # no obstacle: only the degraded measurements matter
    ex = execute(sc, plan.path, make_tracker("lqr", sc.vehicle), ExecConfig(plant="kinematic"), seed=sc.seed)
    clean = load_scenario("S07", events=[])
    ex0 = execute(clean, plan.path, make_tracker("lqr", clean.vehicle), ExecConfig(plant="kinematic"),
                  seed=sc.seed)
    assert ex.metrics["cte_mean"] > ex0.metrics["cte_mean"]
    n_pts = [len(s["points"]) for s in ex.scans]
    n_pts0 = [len(s["points"]) for s in ex0.scans]
    assert np.mean(n_pts) < 0.85 * np.mean(n_pts0)
