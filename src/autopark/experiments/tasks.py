"""Experiment tasks. A task = one planning problem (scenario variant, planner,
seed) followed by any number of executions (controller x plant x plant
overrides). Tasks are plain dicts so they can be sent to worker processes."""
from __future__ import annotations

import time
import traceback

import numpy as np

from ..collision.checker import CollisionChecker
from ..controllers.trackers import make_tracker
from ..geometry.path import Path
from ..planners import PlanningProblem
from ..planners.hybrid_astar import HybridAStar, HybridAStarConfig
from ..planners.rrt_star import RRTStar, RRTStarConfig
from ..planners.state_lattice import StateLattice, StateLatticeConfig
from ..planners.trajopt import TrajOpt
from ..sim.executor import ExecConfig, execute
from ..sim.pipeline import DEFAULT_MARGIN
from ..sim.scenario import jitter_start, load_scenario


def make_planner_variant(name: str, opts: dict):
    if name in ("hybrid_astar", "hybrid_astar_fwd_only"):
        cfg = HybridAStarConfig(**opts)
        if name == "hybrid_astar_fwd_only":
            cfg.allow_reverse = False
        return HybridAStar(cfg)
    if name == "state_lattice":
        return StateLattice(StateLatticeConfig(**opts))
    if name == "rrt_star":
        return RRTStar(RRTStarConfig(**opts))
    if name == "trajopt":
        return TrajOpt(warm_start_planner=HybridAStar(HybridAStarConfig(**opts)) if opts else None)
    raise ValueError(name)


def holonomic_path(sc) -> Path:
    """Geometric 'holonomic shortcut' for a parallel layout: drive straight to
    the slot's x position, then translate sideways into it (heading fixed).
    Collision-free for a holonomic robot but violates the nonholonomic
    constraint (pure lateral motion)."""
    s, g = sc.start, sc.goal
    n1 = max(int(abs(g[0] - s[0]) / 0.05), 2)
    x1 = np.linspace(s[0], g[0], n1)
    n2 = max(int(abs(g[1] - s[1]) / 0.05), 2)
    y2 = np.linspace(s[1], g[1], n2)
    gear1 = 1 if g[0] > s[0] else -1
    x = np.concatenate([x1, np.full(n2 - 1, g[0])])
    y = np.concatenate([np.full(n1, s[1]), y2[1:]])
    yaw = np.full(len(x), s[2])
    gear = np.concatenate([np.full(n1, gear1), np.full(n2 - 1, -gear1)])
    return Path(x, y, yaw, gear, np.zeros(len(x)))


def nonholonomic_violation(path: Path) -> float:
    """max |lateral displacement| / |displacement| between samples (0 for car paths)."""
    dx, dy = np.diff(path.x), np.diff(path.y)
    ds = np.hypot(dx, dy)
    ok = ds > 1e-6
    lat = np.abs(-dx * np.sin(path.yaw[:-1]) + dy * np.cos(path.yaw[:-1]))
    return float(np.max(lat[ok] / ds[ok])) if ok.any() else 0.0


def run_task(task: dict) -> list[dict]:
    """task keys: exp, scenario, overrides, planner, planner_opts, seed, margin,
    time_limit, jitter (bool), executions [ {controller, plant, plant_over, noise_over, lidar_over, exec_over, tag} ],
    keep_trace (bool), extra (dict)"""
    rows = []
    try:
        sc = load_scenario(task["scenario"], **task.get("overrides", {}))
        seed = int(task.get("seed", 0))
        rng = np.random.default_rng(seed)
        start = sc.start
        if task.get("jitter") and sc.start_jitter:
            start = jitter_start(sc, rng, **sc.start_jitter)
        margin = task.get("margin", sc.planner.get("margin", DEFAULT_MARGIN))
        cc = CollisionChecker(sc.obstacles, sc.bounds, sc.vehicle)
        base = {"exp": task["exp"], "scenario": sc.name, "seed": seed, "margin": margin,
                "vehicle": sc.vehicle.name, **task.get("extra", {})}
        if cc.in_collision(start, 0.0)[0]:
            return [dict(base, planner=task["planner"], outcome="START_INVALID", success=0, plan_success=0)]
        pb = PlanningProblem(cc, sc.vehicle, start, sc.goal, margin=margin,
                             time_limit=task.get("time_limit", 30.0), seed=seed)
        name = task["planner"]
        t0 = time.perf_counter()
        if name == "holonomic_shortcut":
            from ..planners.base import PlanResult
            p = holonomic_path(sc)
            plan = PlanResult(name, True, p, plan_time=0.0)
            plan.meta["geometric_collision"] = bool(cc.in_collision(p.poses, 0.0).any())
        else:
            planner = make_planner_variant(name, task.get("planner_opts", {}))
            plan = planner.plan(pb)
        wall = time.perf_counter() - t0
        prow = dict(base, planner=name, plan_success=int(plan.success), plan_reason=plan.reason or "",
                    plan_detail=plan.detail[:200], plan_time_s=round(plan.plan_time, 4),
                    plan_wall_s=round(wall, 3), nodes_expanded=plan.nodes_expanded,
                    search_direction=plan.meta.get("direction", ""))
        if name == "trajopt":
            prow["warm_start_time_s"] = round(plan.meta.get("warm_start_time", 0.0), 4)
            prow["plan_time_total_s"] = round(plan.plan_time + plan.meta.get("warm_start_time", 0.0), 4)
            prow["trajopt_attempts"] = len(plan.meta.get("attempts", []))
        else:
            prow["plan_time_total_s"] = prow["plan_time_s"]
        if name == "state_lattice" and plan.success:
            prow["snap_goal_length"] = round(plan.meta.get("snap_goal_length", 0.0), 3)
        if plan.success:
            p = plan.path
            dk = np.abs(np.diff(p.curvature))
            prow.update(path_length=round(p.length, 3), n_cusps=p.n_cusps,
                        max_curvature=round(p.max_abs_curvature(), 4),
                        plan_max_curvature_jump=round(float(dk.max()) if len(dk) else 0.0, 4),
                        plan_min_clearance=round(float(cc.clearances(p.poses[::4]).min()), 4),
                        plan_nonholonomic_violation=round(nonholonomic_violation(p), 4),
                        plan_geometric_collision=int(cc.in_collision(p.poses, 0.0).any()))
        execs = task.get("executions", [])
        if not plan.success:
            rows.append(dict(prow, controller="", plant="", outcome=f"PLAN_FAIL:{plan.reason}", success=0))
            return rows
        if not execs:
            rows.append(dict(prow, controller="", plant="", outcome="PLAN_ONLY", success=0))
        for e in execs:
            sc_e = load_scenario(task["scenario"], **task.get("overrides", {}))
            if e.get("plant_over"):
                sc_e.plant = {**sc_e.plant, **e["plant_over"]}
            if e.get("noise_over") is not None:
                sc_e.noise = {**sc_e.noise, **e["noise_over"]}
            if e.get("lidar_over") is not None:
                sc_e.lidar = {**sc_e.lidar, **e["lidar_over"]}
            if e.get("no_events"):
                sc_e.events = []
            cfg = ExecConfig(plant=e["plant"], **e.get("exec_over", {}))
            from ..planners import make_planner as mk
            re_pl = mk("hybrid_astar") if name == "holonomic_shortcut" else \
                make_planner_variant(name, task.get("planner_opts", {}))
            ex = execute(sc_e, plan.path, make_tracker(e["controller"], sc_e.vehicle), cfg,
                         seed=int(e.get("seed", seed)), planner=re_pl, margin=margin)
            r = dict(prow, controller=e["controller"], plant=e["plant"], tag=e.get("tag", ""),
                     **{f"param_{k}": v for k, v in e.get("plant_over", {}).items()},
                     **{f"noise_{k}": v for k, v in (e.get("noise_over") or {}).items()},
                     success=int(ex.success), **ex.metrics)
            r["events"] = ";".join(f"{ev['t']}:{ev['type']}" for ev in ex.events if ev["type"] != "cusp")
            replans = [ev for ev in ex.events if ev["type"] == "replan"]
            r["replan_time_s"] = round(sum(ev["plan_time_s"] for ev in replans), 3) if replans else 0.0
            if task.get("keep_trace"):
                L = ex.log
                r["_trace"] = {"plan": plan.path.to_dict(),
                               "exec": {k: np.asarray(L[k])[::2].round(4).tolist()
                                        for k in ("t", "x", "y", "yaw", "delta", "delta_cmd", "v", "cte", "gear")}}
            rows.append(r)
    except Exception as exc:  # keep the batch alive, record the error
        rows.append({"exp": task.get("exp"), "scenario": task.get("scenario"), "planner": task.get("planner"),
                     "outcome": "ERROR", "error": f"{type(exc).__name__}: {exc}",
                     "traceback": traceback.format_exc()[-800:], "success": 0})
    return rows
