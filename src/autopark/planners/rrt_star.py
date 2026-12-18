"""RRT* (Karaman & Frazzoli, 2011) with Reeds-Shepp steering.

Edges are exact Reeds-Shepp paths, so every edge is kinematically feasible for
the car. The metric is Reeds-Shepp length plus a cusp penalty. The planner is
anytime: after a first solution it keeps refining until ``refine_iters``
additional iterations or the time limit.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..geometry import reeds_shepp as rs
from .base import Failure, PlanningProblem, PlanResult, Timer, arcs_to_path, precheck, rs_arcs


@dataclass
class RRTStarConfig:
    goal_bias: float = 0.1
    max_extend: float = 4.0          # truncate RS edges [m]
    k_nearest: int = 15
    gamma: float = 25.0              # RRT* neighbour radius constant (m)
    eta: float = 6.0                 # max neighbour radius
    cusp_cost: float = 4.0
    max_iters: int = 6000
    refine_iters: int = 400
    direction: str = "auto"          # forward | reverse | auto
    edge_step: float = 0.1


def _edge_cost(p: rs.RSPath, cusp_cost: float) -> float:
    return p.length + cusp_cost * p.n_cusps


def _truncate(p: rs.RSPath, max_len: float) -> rs.RSPath:
    if p.length <= max_len:
        return p
    out, acc = [], 0.0
    for c, l in p.segments:
        if acc + abs(l) >= max_len:
            out.append((c, np.sign(l) * (max_len - acc)))
            break
        out.append((c, l))
        acc += abs(l)
    return rs.RSPath(out, p.radius)


class RRTStar:
    name = "rrt_star"

    def __init__(self, cfg: RRTStarConfig | None = None):
        self.cfg = cfg or RRTStarConfig()

    def plan(self, pb: PlanningProblem) -> PlanResult:
        pre = precheck(pb, self.name)
        if pre:
            return pre
        d = self.cfg.direction
        if d == "forward":
            return self._search(pb, pb.start, pb.goal, pb.time_limit, "forward")
        if d == "reverse":
            return self._search(pb, pb.goal, pb.start, pb.time_limit, "reverse")
        t = Timer(pb.time_limit)
        r = self._search(pb, pb.goal, pb.start, pb.time_limit * 0.5, "reverse")
        if r.success:
            return r
        r2 = self._search(pb, pb.start, pb.goal, max(pb.time_limit - t.elapsed, 0.1), "forward")
        r2.plan_time = t.elapsed
        r2.nodes_expanded += r.nodes_expanded
        if not r2.success:
            r2.detail = f"reverse search: {r.reason}; forward search: {r2.reason}"
        return r2

    def _free(self, pb, a, p: rs.RSPath) -> bool:
        smp = p.sample(a, self.cfg.edge_step)
        return not pb.checker.in_collision(smp.poses, pb.margin).any()

    def _search(self, pb, s0, s1, time_limit, direction) -> PlanResult:
        c = self.cfg
        timer = Timer(time_limit)
        rng = np.random.default_rng(pb.seed)
        R = pb.vehicle.min_turn_radius
        x0, y0, x1, y1 = pb.bounds
        goal = np.asarray(s1, float)
        P = [np.asarray(s0, float)]
        cost = [0.0]
        parent = [-1]
        edge: list[rs.RSPath | None] = [None]
        best = (np.inf, -1, None)       # (cost, node, final edge)
        first_iter = None
        it = 0
        log = getattr(self, "search_log", None)
        if log is not None:
            log.set_direction(direction)
        for it in range(1, c.max_iters + 1):
            if timer.expired():
                break
            if first_iter is not None and it - first_iter > c.refine_iters:
                break
            q = goal.copy() if rng.random() < c.goal_bias else \
                np.array([rng.uniform(x0, x1), rng.uniform(y0, y1), rng.uniform(-np.pi, np.pi)])
            if pb.checker.in_collision(q, pb.margin)[0]:
                continue
            A = np.array(P)
            de = np.hypot(A[:, 0] - q[0], A[:, 1] - q[1])
            cand = np.argsort(de)[: c.k_nearest]
            dists = []
            for k in cand:
                p = rs.shortest_path(A[k], q, R)
                dists.append((p.length if p else np.inf, k, p))
            dists.sort(key=lambda t: t[0])
            if not np.isfinite(dists[0][0]):
                continue
            _, kn, pn = dists[0]
            pn = _truncate(pn, c.max_extend)
            qn = pn.end_pose(A[kn])
            if not self._free(pb, A[kn], pn):
                continue
            n = len(P)
            radius = min(c.gamma * (np.log(n + 1) / (n + 1)) ** (1 / 3), c.eta)
            near = np.flatnonzero(np.hypot(A[:, 0] - qn[0], A[:, 1] - qn[1]) <= radius)
            bp, bc, be = kn, cost[kn] + _edge_cost(pn, c.cusp_cost), pn
            near_edges = {}
            for k in near:
                p = rs.shortest_path(A[k], qn, R)
                if p is None:
                    continue
                cc = cost[k] + _edge_cost(p, c.cusp_cost)
                near_edges[k] = p
                if cc < bc - 1e-9 and self._free(pb, A[k], p):
                    bp, bc, be = k, cc, p
            P.append(qn); cost.append(bc); parent.append(bp); edge.append(be)
            if log is not None:
                log.edge(P[bp], qn, -1 if be.segments and be.segments[0][1] < 0 else 1)
            new = len(P) - 1
            # rewire
            for k in near:
                if k == bp:
                    continue
                p = rs.shortest_path(qn, A[k], R)
                if p is None:
                    continue
                nc = bc + _edge_cost(p, c.cusp_cost)
                if nc < cost[k] - 1e-9 and self._free(pb, qn, p):
                    delta = cost[k] - nc
                    parent[k], edge[k], cost[k] = new, p, nc
                    self._propagate(k, delta, parent, cost)
            # goal connection
            pg = rs.shortest_path(qn, goal, R)
            if pg is not None:
                gc = bc + _edge_cost(pg, c.cusp_cost)
                if gc < best[0] and self._free(pb, qn, pg):
                    best = (gc, new, pg)
                    if first_iter is None:
                        first_iter = it
        if best[1] < 0:
            reason = Failure.TIMEOUT.value if timer.expired() else Failure.SEARCH_EXHAUSTED.value
            return PlanResult(self.name, False, reason=reason, plan_time=timer.elapsed, nodes_expanded=len(P),
                              detail=f"no connection to the goal after {it} iterations / {timer.elapsed:.1f} s "
                                     f"({len(P)} tree nodes)", meta={"direction": direction})
        # re-evaluate the best goal connection after rewiring
        arcs = []
        k = best[1]
        while k > 0:
            arcs = rs_arcs(edge[k]) + arcs
            k = parent[k]
        arcs = arcs + rs_arcs(best[2])
        if direction == "reverse":
            arcs = [(kk, -l) for kk, l in reversed(arcs)]
        path = arcs_to_path(pb.start, arcs)
        return PlanResult(self.name, True, path, plan_time=timer.elapsed, nodes_expanded=len(P),
                          meta={"direction": direction, "iterations": it, "first_solution_iter": first_iter,
                                "tree_size": len(P)})

    @staticmethod
    def _propagate(k, delta, parent, cost):
        stack = [k]
        children = {}
        for i, p in enumerate(parent):
            children.setdefault(p, []).append(i)
        while stack:
            u = stack.pop()
            for ch in children.get(u, []):
                cost[ch] -= delta
                stack.append(ch)
