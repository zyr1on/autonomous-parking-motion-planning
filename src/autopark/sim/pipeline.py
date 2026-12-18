"""Plan -> execute pipeline used by the GUI, the CLI and the experiments."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ..collision.checker import CollisionChecker
from ..controllers.trackers import make_tracker
from ..planners import PlanningProblem, PlanResult, make_planner
from ..planners.base import SearchLog
from .executor import ExecConfig, ExecResult, execute
from .scenario import Scenario

DEFAULT_MARGIN = 0.1


@dataclass
class CaseResult:
    scenario: Scenario
    planner: str
    controller: str
    plant: str
    seed: int
    margin: float
    start: np.ndarray
    plan: PlanResult
    execution: ExecResult | None = None
    extra: dict = field(default_factory=dict)

    def row(self) -> dict:
        d = {"scenario": self.scenario.name, "planner": self.planner, "controller": self.controller,
             "plant": self.plant, "seed": self.seed, "margin": self.margin, "vehicle": self.scenario.vehicle.name}
        d.update(self.plan.summary())
        d["plan_reason"] = self.plan.reason or ""
        d["search_direction"] = self.plan.meta.get("direction", "")
        if self.plan.path is not None and self.plan.success:
            p = self.plan.path
            cc = CollisionChecker(self.scenario.obstacles, self.scenario.bounds, self.scenario.vehicle)
            d["plan_min_clearance"] = round(float(cc.clearances(p.poses[::4]).min()), 4)
            dk = np.abs(np.diff(p.curvature))
            d["plan_max_curvature_jump"] = round(float(dk.max()) if len(dk) else 0.0, 4)
        if self.execution is not None:
            d.update(self.execution.metrics)
            d["success"] = int(self.execution.success)
        else:
            d["outcome"] = f"PLAN_FAIL:{self.plan.reason}"
            d["success"] = 0
        d.update(self.extra)
        return d


def plan_case(sc: Scenario, planner: str, seed: int = 0, margin: float | None = None,
              start=None, time_limit: float = 30.0, checker: CollisionChecker | None = None,
              warm: PlanResult | None = None, record_search: bool = False) -> PlanResult:
    """Plan one case. ``record_search`` stores the search tree (and TrajOpt iterates) in
    ``result.meta['search']`` for the 2D/3D displays; it does not change the plan."""
    m = sc.planner.get("margin", DEFAULT_MARGIN) if margin is None else margin
    cc = checker or CollisionChecker(sc.obstacles, sc.bounds, sc.vehicle)
    pb = PlanningProblem(cc, sc.vehicle, sc.start if start is None else np.asarray(start, float), sc.goal,
                         margin=m, time_limit=time_limit, seed=seed)
    pl = make_planner(planner)
    log = SearchLog() if record_search else None
    pl.search_log = log
    res = pl.plan(pb, warm=warm) if (planner == "trajopt" and warm is not None) else pl.plan(pb)
    if log is not None:
        res.meta["search"] = log.export()
    return res


def run_case(sc: Scenario, planner: str = "hybrid_astar", controller: str = "lqr", plant: str = "dynamic",
             seed: int = 0, margin: float | None = None, start=None, time_limit: float = 30.0,
             plan: PlanResult | None = None, exec_cfg: ExecConfig | None = None,
             replan: bool = True) -> CaseResult:
    m = sc.planner.get("margin", DEFAULT_MARGIN) if margin is None else margin
    st = sc.start if start is None else np.asarray(start, float)
    if plan is None:
        plan = plan_case(sc, planner, seed, m, st, time_limit)
    res = CaseResult(sc, planner, controller, plant, seed, m, st, plan)
    if plan.success:
        cfg = exec_cfg or ExecConfig(plant=plant, replan=replan)
        cfg.plant = plant
        re_planner = make_planner(planner)    # replans use the same planner (TrajOpt too: trackable new path)
        res.execution = execute(sc, plan.path, make_tracker(controller, sc.vehicle), cfg, seed=seed,
                                planner=re_planner, margin=m)
    return res
