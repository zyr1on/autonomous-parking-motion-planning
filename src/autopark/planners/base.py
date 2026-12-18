"""Common planner types: results, failure taxonomy and heuristics."""
from __future__ import annotations

import heapq
import time
from dataclasses import dataclass, field
from enum import Enum

import numpy as np

from ..collision.checker import CollisionChecker
from ..geometry import reeds_shepp as rs
from ..geometry.path import Path, integrate_arc
from ..vehicle.params import VehicleParams


class Failure(str, Enum):
    START_IN_COLLISION = "START_IN_COLLISION"
    GOAL_IN_COLLISION = "GOAL_IN_COLLISION"
    SEARCH_EXHAUSTED = "SEARCH_EXHAUSTED"
    TIMEOUT = "TIMEOUT"
    OPT_INFEASIBLE = "OPT_INFEASIBLE"
    OPT_NO_WARMSTART = "OPT_NO_WARMSTART"
    OPT_COLLISION = "OPT_COLLISION"
    PLAN_INVALIDATED = "PLAN_INVALIDATED"
    COLLISION_DURING_EXECUTION = "COLLISION_DURING_EXECUTION"
    TRACKING_DIVERGED = "TRACKING_DIVERGED"
    GOAL_TOLERANCE_NOT_MET = "GOAL_TOLERANCE_NOT_MET"
    EXECUTION_TIMEOUT = "EXECUTION_TIMEOUT"


@dataclass
class PlanResult:
    planner: str
    success: bool
    path: Path | None = None
    reason: str | None = None
    plan_time: float = 0.0
    nodes_expanded: int = 0
    meta: dict = field(default_factory=dict)
    detail: str = ""

    def summary(self) -> dict:
        d = {"planner": self.planner, "plan_success": int(self.success), "plan_reason": self.reason or "",
             "plan_time_s": round(self.plan_time, 4), "nodes_expanded": self.nodes_expanded}
        if self.path is not None:
            d.update(path_length=round(self.path.length, 3), n_cusps=self.path.n_cusps,
                     max_curvature=round(self.path.max_abs_curvature(), 4))
        return d


@dataclass
class PlanningProblem:
    checker: CollisionChecker
    vehicle: VehicleParams
    start: np.ndarray
    goal: np.ndarray
    margin: float = 0.15
    time_limit: float = 20.0
    seed: int = 0

    @property
    def bounds(self):
        return self.checker.bounds


def precheck(problem: PlanningProblem, name: str) -> PlanResult | None:
    cc = problem.checker
    if cc.in_collision(problem.start, margin=0.0)[0]:
        return PlanResult(name, False, reason=Failure.START_IN_COLLISION.value,
                          detail="start footprint intersects an obstacle")
    if cc.in_collision(problem.goal, margin=0.0)[0]:
        return PlanResult(name, False, reason=Failure.GOAL_IN_COLLISION.value,
                          detail="goal footprint intersects an obstacle: the slot is too small for the vehicle")
    return None


def rs_distance_fast(a, b, radius: float) -> float:
    """Reeds-Shepp length without endpoint verification (heuristic use only)."""
    x, y, phi = rs._to_local(a, b)
    c = rs._candidates(x / radius, y / radius, phi)
    return min(sum(abs(l) for _, l in cc) for cc in c) * radius if c else float("inf")


class HolonomicHeuristic:
    """8-connected Dijkstra distance (m) from the goal for the rear-axle point.

    Cells closer to an obstacle than the largest disc contained in the vehicle
    body around the rear axle (minus the grid diagonal) are blocked, which keeps
    the heuristic a lower bound of the true path length."""

    def __init__(self, checker: CollisionChecker, vehicle: VehicleParams, goal, res: float = 0.3):
        self.res = res
        x0, y0, x1, y1 = checker.bounds
        self.x0, self.y0 = x0, y0
        nx, ny = int(np.ceil((x1 - x0) / res)) + 1, int(np.ceil((y1 - y0) / res)) + 1
        xs, ys = x0 + np.arange(nx) * res, y0 + np.arange(ny) * res
        X, Y = np.meshgrid(xs, ys, indexing="ij")
        dist = checker.distance_at(np.column_stack([X.ravel(), Y.ravel()])).reshape(nx, ny)
        r_body = min(vehicle.width / 2, vehicle.rear_overhang)
        blocked = dist < max(r_body - res * 0.75, 0.0)
        cost = np.full((nx, ny), np.inf)
        gi = self._idx(goal[0], goal[1], nx, ny)
        cost[gi] = 0.0
        blocked[gi] = False
        pq = [(0.0, gi)]
        moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, 2 ** .5), (1, -1, 2 ** .5), (-1, 1, 2 ** .5), (-1, -1, 2 ** .5)]
        while pq:
            c, (i, j) = heapq.heappop(pq)
            if c > cost[i, j]:
                continue
            for di, dj, w in moves:
                a, b = i + di, j + dj
                if 0 <= a < nx and 0 <= b < ny and not blocked[a, b]:
                    nc = c + w * res
                    if nc < cost[a, b]:
                        cost[a, b] = nc
                        heapq.heappush(pq, (nc, (a, b)))
        self.cost = cost
        self.nx, self.ny = nx, ny

    def _idx(self, x, y, nx, ny):
        return (int(np.clip(round((x - self.x0) / self.res), 0, nx - 1)),
                int(np.clip(round((y - self.y0) / self.res), 0, ny - 1)))

    def __call__(self, x: float, y: float) -> float:
        # subtract one cell diagonal to stay a lower bound after snapping
        return max(self.cost[self._idx(x, y, self.nx, self.ny)] - self.res * 1.5, 0.0)


def arcs_to_path(start, arcs: list[tuple[float, float]], step: float = 0.05) -> Path:
    """Integrate a list of (curvature, signed_length) arcs into a dense Path."""
    x, y, th = start
    parts = []
    for k, l in arcs:
        if abs(l) < 1e-9:
            continue
        xs, ys, ths = integrate_arc(x, y, th, k, l, step)
        g = 1 if l > 0 else -1
        parts.append(Path(xs, ys, ths, np.full(len(xs), g), np.full(len(xs), k)))
        x, y, th = xs[-1], ys[-1], ths[-1]
    if not parts:
        return Path([start[0]], [start[1]], [start[2]], [1], [0.0])
    p = Path.concatenate(parts)
    p.yaw = np.unwrap(p.yaw)
    p.yaw = (p.yaw + np.pi) % (2 * np.pi) - np.pi
    return p


def rs_arcs(p: rs.RSPath) -> list[tuple[float, float]]:
    return [({"L": 1.0, "R": -1.0, "S": 0.0}[c] / p.radius, l) for c, l in p.segments]


class Timer:
    def __init__(self, limit: float):
        self.t0 = time.perf_counter()
        self.limit = limit

    @property
    def elapsed(self) -> float:
        return time.perf_counter() - self.t0

    def expired(self) -> bool:
        return self.elapsed > self.limit
