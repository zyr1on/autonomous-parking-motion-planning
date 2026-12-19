"""Experiment definitions (D1-D11). Each function returns a list of tasks."""
from __future__ import annotations

import numpy as np

CONTROLLERS = ["pure_pursuit", "stanley", "lqr", "mpc"]
PLANTS = ["kinematic", "dynamic"]
NOMINAL = ["S01", "S02", "S03_", "S03b", "S04_", "S04b", "S05", "S09_", "S09b", "S12", "S06_", "S06b"]
RRT_SEEDS = [0, 1, 2, 3, 4]


def _execs(controllers=CONTROLLERS, plants=PLANTS, **kw):
    return [dict(controller=c, plant=p, **kw) for c in controllers for p in plants]


def _planner_tasks(exp, scenario, executions, overrides=None, rrt_seeds=RRT_SEEDS, planners=None,
                   extra=None, time_limit=30.0, margin=None, keep_trace=False, planner_opts=None):
    planners = planners or ["hybrid_astar", "state_lattice", "trajopt", "rrt_star"]
    out = []
    for pl in planners:
        seeds = rrt_seeds if pl == "rrt_star" else [0]
        for s in seeds:
            t = dict(exp=exp, scenario=scenario, planner=pl, seed=s, executions=executions,
                     overrides=overrides or {}, extra=extra or {}, time_limit=time_limit,
                     keep_trace=keep_trace, planner_opts=(planner_opts or {}).get(pl, {}))
            if margin is not None:
                t["margin"] = margin
            out.append(t)
    return out


def d1_main_matrix(quick=False):
    """Planner x controller x plant on the nominal catalogue (also D2, D3, D8)."""
    tasks = []
    scen = NOMINAL[:3] if quick else NOMINAL
    for sc in scen:
        tasks += _planner_tasks("D1", sc, _execs(), rrt_seeds=[0] if quick else RRT_SEEDS,
                                keep_trace=sc in ("S01", "S02", "S03_"))
    return tasks


def d3_trackability(quick=False):
    tasks = []
    # (a) holonomic shortcut vs. car paths
    for sc in ["S01", "S09b"]:
        tasks.append(dict(exp="D3", scenario=sc, planner="holonomic_shortcut", seed=0,
                          executions=_execs(["pure_pursuit", "lqr"], ["kinematic"]), extra={"part": "holonomic"},
                          keep_trace=True))
    # (b) forward-only car (no reversing)
    for sc in (["S01", "S04_"] if quick else ["S01", "S02", "S03_", "S03b", "S04_", "S05"]):
        tasks.append(dict(exp="D3", scenario=sc, planner="hybrid_astar_fwd_only", seed=0, time_limit=30.0,
                          executions=_execs(["lqr"], ["kinematic"]), extra={"part": "forward_only"}))
    # (c) actuator sweeps on the same geometric plans
    rates = [0.2, 0.35, 0.5, 0.8, 1.2]
    delays = [0.0, 0.1, 0.2, 0.3, 0.4]
    for sc in (["S11"] if quick else ["S11", "S02", "S01"]):
        ex = [dict(controller=c, plant="dynamic", plant_over={"max_steer_rate": r}, tag="rate")
              for c in CONTROLLERS for r in rates]
        ex += [dict(controller=c, plant="dynamic", plant_over={"steer_delay": d}, tag="delay")
               for c in CONTROLLERS for d in delays]
        ex += _execs(CONTROLLERS, ["kinematic"], tag="ideal")
        tasks += _planner_tasks("D3", sc, ex, planners=["hybrid_astar", "trajopt"], extra={"part": "actuator"},
                                keep_trace=(sc == "S11"))
    return tasks


def d4_geometry(quick=False):
    tasks = []
    gaps = np.round(np.arange(4.9, 8.31, 0.3 if not quick else 1.2), 2)
    for g in gaps:
        tasks += _planner_tasks("D4", "S01", _execs(["lqr", "mpc"], PLANTS), rrt_seeds=[0, 1, 2],
                                overrides={"layout": {"gap_length": float(g)}},
                                extra={"sweep": "parallel_gap", "value": float(g)})
    aisles = np.round(np.arange(3.5, 8.01, 0.5 if not quick else 2.0), 2)
    for a in aisles:
        tasks += _planner_tasks("D4", "S03_", _execs(["lqr", "mpc"], PLANTS), rrt_seeds=[0, 1, 2],
                                overrides={"layout": {"aisle_width": float(a)}},
                                extra={"sweep": "perpendicular_aisle", "value": float(a)})
    return tasks


def d5_uncertainty(quick=False):
    tasks = []
    mus = [0.9, 0.5, 0.3, 0.2, 0.1]
    noises = [0.0, 0.02, 0.05, 0.1]
    delays = [0.0, 0.1, 0.2, 0.3, 0.4]
    lerr = [-0.1, -0.05, 0.0, 0.05, 0.1]
    seeds = range(5 if not quick else 2)
    for sc in (["S01"] if quick else ["S01", "S03_", "S04_"]):
        ex = []
        for c in CONTROLLERS:
            ex += [dict(controller=c, plant="dynamic", plant_over={"mu": m, "speed_scale": 2.0}, tag="mu")
                   for m in mus]
            ex += [dict(controller=c, plant="dynamic", noise_over={"pos_std": n, "yaw_std_deg": n * 20},
                        seed=s, tag="noise") for n in noises for s in seeds]
            ex += [dict(controller=c, plant="dynamic", plant_over={"steer_delay": d}, tag="delay") for d in delays]
            ex += [dict(controller=c, plant="dynamic", plant_over={"wheelbase_error": e}, tag="wheelbase")
                   for e in lerr]
        tasks += _planner_tasks("D5", sc, ex, planners=["hybrid_astar", "trajopt"])
    # S10 (combined adverse conditions) as defined in the catalogue
    tasks += _planner_tasks("D5", "S10", _execs(CONTROLLERS, PLANTS, tag="S10"), planners=["hybrid_astar", "trajopt"])
    return tasks


def d6_cost_direction(quick=False):
    tasks = []
    scen = ["S01", "S02"] if quick else ["S01", "S02", "S03_", "S03b", "S05", "S09_", "S06b"]
    for sc in scen:
        for d in ["forward", "reverse", "auto"]:
            for pl in ["hybrid_astar", "state_lattice", "rrt_star"]:
                for s in ([0] if pl != "rrt_star" else [0, 1, 2]):
                    tasks.append(dict(exp="D6", scenario=sc, planner=pl, seed=s, executions=[],
                                      planner_opts={"direction": d}, extra={"direction": d}, time_limit=30.0))
    return tasks


def d7_replanning(quick=False):
    """Unexpected obstacle (S07): oracle knowledge vs. detection by the 2D lidar
    (several ranges), with and without replanning."""
    tasks = []
    fracs = [0.3, 0.5, 0.7] if not quick else [0.5]
    for f in fracs:
        ev = [{"type": "obstacle_on_path", "time": 2.0, "path_fraction": f, "size": 0.5, "lateral": 0.0}]
        ex = []
        for perc in ("oracle", "lidar"):
            ex += [dict(controller=c, plant=p, exec_over={"perception": perc}, tag=perc)
                   for c in ("lqr", "mpc") for p in PLANTS]
        ex += [dict(controller="lqr", plant=p, exec_over={"perception": "lidar", "lidar_range": r},
                    tag=f"lidar_{r:g}m") for r in (1.5, 2.5, 4.0, 8.0) for p in PLANTS]
        ex += [dict(controller="lqr", plant="kinematic", exec_over={"replan": False, "perception": "lidar"},
                    tag="no_replan")]
        tasks += _planner_tasks("D7", "S07", ex, overrides={"events": ev}, rrt_seeds=[0, 1, 2],
                                extra={"event_fraction": f}, keep_trace=(f == 0.5))
    return tasks


def d9_margin(quick=False):
    tasks = []
    for m in [0.05, 0.1, 0.2, 0.3]:
        for sc in (["S01"] if quick else ["S01", "S03_", "S04_", "S05"]):
            tasks += _planner_tasks("D9", sc, _execs(CONTROLLERS, ["dynamic"]), planners=["hybrid_astar", "trajopt"],
                                    margin=m, extra={"margin_sweep": m})
    return tasks


def d10_random_starts(quick=False):
    tasks = []
    for s in range(20 if not quick else 3):
        for pl in ["hybrid_astar", "state_lattice", "trajopt", "rrt_star"]:
            tasks.append(dict(exp="D10", scenario="S08", planner=pl, seed=s, jitter=True,
                              executions=_execs(["lqr", "mpc"], PLANTS), time_limit=30.0))
    return tasks


def d11_dynamic_conditions(quick=False):
    """Conditions beyond the static flat-ground world: a pedestrian crossing the
    plan (S13, stop - wait - go, compared with a vehicle that does not yield),
    a slope with and without gravity compensation in the speed loop (S14) and
    degraded sensors (S15, each degradation alone and all together)."""
    tasks = []
    # (a) pedestrian crossing the remaining plan 5 m ahead, appearing at several moments
    for t_ped in ([3.0] if quick else [3.0, 8.0, 13.0]):
        ev = [{"type": "moving_obstacle", "time": t_ped, "ahead": 5.0, "cross": 3.0, "speed": 1.0, "size": 0.5}]
        ex = _execs(CONTROLLERS, PLANTS, tag="yield")
        ex += [dict(controller="lqr", plant=p, exec_over={"yield_to_movers": False}, tag="no_yield") for p in PLANTS]
        tasks += _planner_tasks("D11", "S13", ex, overrides={"events": ev}, rrt_seeds=[0, 1, 2],
                                extra={"part": "pedestrian", "ped_time": t_ped})
    # (b) slope (rising towards the aisle) with / without gravity feed-forward
    slopes = [0.0, 6.0] if quick else [0.0, 3.0, 6.0, 9.0, 12.0]
    # TrajOpt plans only: raw Hybrid A* paths are not trackable on the dynamic plant even on flat
    # ground (13.2). One task per slope so that the slow runs (vehicle stalls -> timeout) run in parallel.
    for sl in slopes:
        ex = [dict(controller=c, plant="dynamic", plant_over={"slope_deg": sl, "slope_comp": comp},
                   tag="comp" if comp else "no_comp") for c in CONTROLLERS for comp in (True, False)]
        tasks += _planner_tasks("D11", "S14", ex, planners=["trajopt"], extra={"part": "slope"})
    # (c) sensor degradation: none, each kind alone, all together (= S15 as defined)
    clean_pose = {"pos_std": 0.0, "yaw_std_deg": 0.0, "delay_s": 0.0, "dropout": 0.0}
    clean_lidar = {"range_std": 0.02, "dropout": 0.0}
    levels = {
        "clean": (clean_pose, clean_lidar),
        "pose_noise": ({**clean_pose, "pos_std": 0.05, "yaw_std_deg": 1.0}, clean_lidar),
        "pose_delay_loss": ({**clean_pose, "delay_s": 0.15, "dropout": 0.3}, clean_lidar),
        "lidar": (clean_pose, None),
        "all": (None, None),
    }
    seeds = [0] if quick else [0, 1, 2]
    ex = [dict(controller=c, plant=p, noise_over=n, lidar_over=li, seed=s, tag=tag)
          for tag, (n, li) in levels.items() for c in ("lqr", "mpc") for p in PLANTS for s in seeds]
    tasks += _planner_tasks("D11", "S15", ex, rrt_seeds=[0, 1, 2], extra={"part": "sensor"})
    return tasks


EXPERIMENTS = {
    "D1": d1_main_matrix, "D3": d3_trackability, "D4": d4_geometry, "D5": d5_uncertainty,
    "D6": d6_cost_direction, "D7": d7_replanning, "D9": d9_margin, "D10": d10_random_starts,
    "D11": d11_dynamic_conditions,
}
