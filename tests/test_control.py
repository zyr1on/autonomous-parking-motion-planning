import numpy as np
import pytest

from autopark.collision.checker import CollisionChecker
from autopark.controllers.reference import SegmentRef, SpeedProfile
from autopark.controllers.trackers import TRACKERS, make_tracker
from autopark.planners import PlanningProblem, make_planner
from autopark.planners.base import arcs_to_path
from autopark.sim.executor import ExecConfig, execute
from autopark.sim.scenario import load_scenario
from autopark.vehicle.params import get_profile
from autopark.vehicle.plant import DynamicPlant, KinematicPlant, PlantConfig

V = get_profile("sedan")


def test_dynamic_plant_converges_to_kinematic_when_ideal():
    """With negligible actuator dynamics and high friction the physical plant
    reproduces the kinematic bicycle at parking speed."""
    cfg = PlantConfig(steer_delay=0, steer_tau=0.005, accel_tau=0.01, speed_gain=50, max_steer_rate=50, mu=5.0)
    for vel in (0.4, -0.8):
        dp, kp = DynamicPlant(V, [0, 0, 0], cfg), KinematicPlant(V, [0, 0, 0])
        for k in range(300):
            d = 0.4 * np.sin(k * 0.02)
            dp.step(vel, d, 0.05)
            kp.step(dp.v, dp.delta, 0.05)
        assert np.hypot(*(dp.rear_pose[:2] - kp.rear_pose[:2])) < 0.05


def test_steering_rate_limit_is_enforced():
    dp = DynamicPlant(V, [0, 0, 0], PlantConfig(steer_delay=0.0))
    ds = []
    for _ in range(40):
        prev = dp.delta
        dp.step(0.5, V.max_steer, 0.05)
        ds.append((dp.delta - prev) / 0.05)
    assert max(ds) <= V.max_steer_rate + 1e-6
    assert dp.delta <= V.max_steer + 1e-12


def test_low_friction_reduces_yaw_rate():
    rates = []
    for mu in (0.9, 0.15):
        dp = DynamicPlant(V, [0, 0, 0], PlantConfig(mu=mu))
        for _ in range(200):
            dp.step(3.0, 0.5, 0.05)
        rates.append(dp.s[5])
    assert rates[1] < rates[0]


@pytest.mark.parametrize("ctl", list(TRACKERS))
@pytest.mark.parametrize("kappa,length", [(0.0, 15.0), (0.0, -15.0), (1 / 6, 12.0), (1 / 6, -12.0)])
def test_trackers_converge_on_simple_paths(ctl, kappa, length):
    path = arcs_to_path([0, 0, 0], [(kappa, length)])
    ref = SegmentRef(path)
    pl = KinematicPlant(V, path.poses[0] + np.array([0, 0.3, 0]))
    tr = make_tracker(ctl, V)
    cte = []
    for _ in range(600):
        pr = ref.project(pl.rear_pose)
        if pr.remaining < 0.05:
            break
        d = tr.steer(pl.rear_pose, pl.v, pl.delta, ref, pr, ref.gear * 0.8, 0.05)
        pl.step(ref.gear * 0.8, d, 0.05)
        cte.append(abs(pr.cte))
    assert cte[-1] < 0.05


def test_speed_profile_stops_at_end():
    sp = SpeedProfile()
    assert sp.speed(5.0, 5.0) == 0.0
    assert sp.speed(0.0, 5.0) >= sp.creep
    assert sp.speed(2.5, 5.0) <= sp.cruise


@pytest.mark.slow
def test_execution_kinematic_succeeds_and_dynamic_is_logged():
    sc = load_scenario("S04_")
    cc = CollisionChecker(sc.obstacles, sc.bounds, sc.vehicle)
    r = make_planner("hybrid_astar").plan(PlanningProblem(cc, sc.vehicle, sc.start, sc.goal, margin=0.1))
    ex = execute(sc, r.path, make_tracker("lqr", sc.vehicle), ExecConfig(plant="kinematic"))
    assert ex.success, ex.reason
    assert ex.metrics["pos_err"] < 0.25
    ex2 = execute(sc, r.path, make_tracker("lqr", sc.vehicle), ExecConfig(plant="dynamic"))
    assert ex2.metrics["outcome"] in ("SUCCESS", "COLLISION_DURING_EXECUTION", "GOAL_TOLERANCE_NOT_MET",
                                      "TRACKING_DIVERGED")
    assert len(ex2.log["t"]) > 10


def test_plant_braking_is_symmetric_in_both_gears():
    """Stopping from the same speed takes the same distance forward and in reverse
    (braking is limited by max_brake in both gears, not by max_accel)."""
    from autopark.vehicle.params import VehicleParams
    from autopark.vehicle.plant import DynamicPlant, PlantConfig
    dist = {}
    for sign in (1, -1):
        p = DynamicPlant(VehicleParams(), [0, 0, 0], PlantConfig())
        for _ in range(100):
            p.step(sign * 1.0, 0.0, 0.05)
        x0 = p.rear_pose[0]
        for _ in range(100):
            p.step(0.0, 0.0, 0.05)
        assert abs(p.v) < 0.02
        dist[sign] = abs(p.rear_pose[0] - x0)
    assert abs(dist[1] - dist[-1]) < 0.02


def test_mpc_uses_full_steering_rate_on_trackable_plan():
    """Regression: MPC's rate constraint must act on its previous command, not on the
    lagging measured angle; otherwise it cannot follow a TrajOpt plan (S03, dynamic)."""
    from autopark.controllers.trackers import make_tracker
    from autopark.sim.executor import ExecConfig, execute
    from autopark.sim.pipeline import plan_case
    from autopark.sim.scenario import load_scenario
    sc = load_scenario("S03_")
    plan = plan_case(sc, "trajopt", seed=sc.seed)
    assert plan.success
    ex = execute(sc, plan.path, make_tracker("mpc", sc.vehicle), ExecConfig(plant="dynamic"), seed=sc.seed)
    assert ex.success, ex.metrics["outcome"]
    assert ex.metrics["steer_rate_sat_ratio"] > 0.02
