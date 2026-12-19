"""Hybrid A* (Dolgov et al.) with Reeds-Shepp analytic expansion.

Search over continuous poses with a discretised (x, y, yaw) closed set. Each
expansion applies constant-steering arcs forwards and backwards. Heuristic:
max(obstacle-free Reeds-Shepp length, holonomic-with-obstacles distance).
"""
from __future__ import annotations

import heapq
from dataclasses import dataclass

import numpy as np

from ..geometry import dubins
from ..geometry import reeds_shepp as rs
from ..geometry.path import integrate_arc
from .base import (Failure, HolonomicHeuristic, PlanningProblem, PlanResult, Timer, arcs_to_path,
                   precheck, rs_arcs, rs_distance_fast)


@dataclass
class HybridAStarConfig:
    xy_res: float = 0.1
    yaw_res_deg: float = 2.0
    step: float = 0.6               # arc length per expansion [m]
    short_step: float = 0.15        # extra short primitives for tight spaces (0 = off)
    n_steer: int = 5
    reverse_cost: float = 1.5
    switch_cost: float = 4.0
    steer_cost: float = 0.3
    steer_change_cost: float = 0.3
    analytic_every: int = 1
    analytic_tries: int = 6
    max_nodes: int = 60000
    heuristic_weight: float = 1.0   # 1 = standard A* (>1: weighted A*, faster, bounded suboptimality)
    # "forward": start->goal, "reverse": goal->start (escape from the slot, then
    # time-reverse the path), "auto": reverse first, forward with the remaining budget
    direction: str = "auto"
    allow_reverse: bool = True      # False: forward-only car (Dubins analytic expansion)


@dataclass
class _Node:
    pose: tuple
    g: float
    gear: int
    kappa: float
    parent: int
    arc: tuple       # (kappa, signed_length) leading to this node


class HybridAStar:
    name = "hybrid_astar"

    def __init__(self, cfg: HybridAStarConfig | None = None):
        self.cfg = cfg or HybridAStarConfig()

    def plan(self, pb: PlanningProblem) -> PlanResult:
        pre = precheck(pb, self.name)
        if pre:
            return pre
        d = self.cfg.direction if self.cfg.allow_reverse else "forward"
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

    def _search(self, pb: PlanningProblem, s0, s1, time_limit: float, direction: str) -> PlanResult:
        c = self.cfg
        timer = Timer(time_limit)
        v = pb.vehicle
        radius = v.min_turn_radius
        kmax = v.max_curvature
        steers = np.linspace(-v.max_steer, v.max_steer, c.n_steer)
        kappas = np.tan(steers) / v.wheelbase
        yaw_res = np.deg2rad(c.yaw_res_deg)
        hol = HolonomicHeuristic(pb.checker, v, s1)
        goal = np.asarray(s1, float)
        n_samp = max(int(np.ceil(c.step / 0.1)), 2)
        prims, prim_local = [], []
        steps = [c.step] + ([c.short_step] if c.short_step else [])
        for step in steps:
            for gear in ((1, -1) if c.allow_reverse else (1,)):
                for kap, st in zip(kappas, steers):
                    xs, ys, ths = integrate_arc(0.0, 0.0, 0.0, kap, gear * step, step / n_samp)
                    prims.append((gear, kap, st, step))
                    prim_local.append(np.column_stack([xs[1:], ys[1:], ths[1:]]))
        prim_local = np.array(prim_local)          # (P, n, 3) in the node frame
        h_cache: dict = {}

        n_yaw = int(round(2 * np.pi / yaw_res))

        def key(p):
            return (int(round(p[0] / c.xy_res)), int(round(p[1] / c.xy_res)),
                    int(round(p[2] / yaw_res)) % n_yaw)

        curve = rs if c.allow_reverse else dubins

        def h(p):
            if not c.allow_reverse:
                dp = dubins.shortest_path(p, goal, radius)
                return max(dp.length if dp else np.inf, hol(p[0], p[1]))
            return max(rs_distance_fast(p, goal, radius), hol(p[0], p[1]))

        start = tuple(float(a) for a in s0)
        nodes = [_Node(start, 0.0, 0, 0.0, -1, (0.0, 0.0))]
        log = getattr(self, "search_log", None)
        if log is not None:
            log.set_direction(direction)
        open_ = [(h(start), 0)]
        closed: dict = {}
        best_g: dict = {key(start): 0.0}
        expanded = 0
        while open_:
            if timer.expired():
                return PlanResult(self.name, False, reason=Failure.TIMEOUT.value, plan_time=timer.elapsed,
                                  nodes_expanded=expanded, detail=f"no path within {time_limit:.1f} s",
                                  meta={"direction": direction})
            if expanded >= c.max_nodes:
                return PlanResult(self.name, False, reason=Failure.SEARCH_EXHAUSTED.value,
                                  plan_time=timer.elapsed, nodes_expanded=expanded,
                                  detail=f"node budget ({c.max_nodes}) exhausted", meta={"direction": direction})
            f, ni = heapq.heappop(open_)
            node = nodes[ni]
            k = key(node.pose)
            if k in closed:
                continue
            closed[k] = ni
            expanded += 1
            # analytic expansion
            if expanded % c.analytic_every == 0 or expanded == 1:
                for cand in curve.all_paths(node.pose, goal, radius)[: c.analytic_tries]:
                    smp = cand.sample(node.pose, 0.1)
                    if log is not None:              # analytic expansion attempt (Reeds-Shepp shot)
                        log.polyline(smp.x[::4], smp.y[::4], smp.gear[::4])
                    if not pb.checker.in_collision(smp.poses, pb.margin).any():
                        arcs = self._backtrack(nodes, ni) + rs_arcs(cand)
                        if direction == "reverse":
                            arcs = [(k, -l) for k, l in reversed(arcs)]
                        path = arcs_to_path(pb.start, arcs)
                        return PlanResult(self.name, True, path, plan_time=timer.elapsed,
                                          nodes_expanded=expanded,
                                          meta={"rs_tail_length": cand.length, "arcs": arcs,
                                                "direction": direction})
            # expand: all primitives transformed and collision-checked in one batch
            x, y, th = node.pose
            cth, sth = np.cos(th), np.sin(th)
            wx = x + cth * prim_local[..., 0] - sth * prim_local[..., 1]
            wy = y + sth * prim_local[..., 0] + cth * prim_local[..., 1]
            wt = th + prim_local[..., 2]
            P = np.stack([wx, wy, wt], -1)
            coll = pb.checker.in_collision(P.reshape(-1, 3), pb.margin).reshape(P.shape[:2]).any(1)
            for pi_, (gear, kap, st, step) in enumerate(prims):
                if coll[pi_]:
                    continue
                t_ = float(wt[pi_, -1])
                new = (float(wx[pi_, -1]), float(wy[pi_, -1]), (t_ + np.pi) % (2 * np.pi) - np.pi)
                nk = key(new)
                if nk in closed:
                    continue
                g = node.g + step * (1.0 if gear > 0 else c.reverse_cost)
                g += c.steer_cost * abs(st) / v.max_steer * step
                if node.gear != 0 and gear != node.gear:
                    g += c.switch_cost
                g += c.steer_change_cost * abs(kap - node.kappa) / kmax
                if g >= best_g.get(nk, np.inf):
                    continue
                hv = h_cache.get(nk)
                if hv is None:
                    hv = h(new)
                    h_cache[nk] = hv
                if not np.isfinite(hv):
                    continue
                best_g[nk] = g
                nodes.append(_Node(new, g, gear, kap, ni, (kap, gear * step)))
                if log is not None:
                    log.edge(node.pose, new, gear)
                heapq.heappush(open_, (g + c.heuristic_weight * hv, len(nodes) - 1))
        return PlanResult(self.name, False, reason=Failure.SEARCH_EXHAUSTED.value, plan_time=timer.elapsed,
                          nodes_expanded=expanded, detail="open list empty: no collision-free maneuver exists "
                          "at this resolution", meta={"direction": direction})

    @staticmethod
    def _backtrack(nodes, ni) -> list[tuple[float, float]]:
        arcs = []
        while ni > 0:
            arcs.append(nodes[ni].arc)
            ni = nodes[ni].parent
        return arcs[::-1]
