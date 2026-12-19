"""State-lattice planner: A* over a regular lattice of (x, y, heading) states
connected by precomputed, kinematically feasible motion primitives.

The exact start and goal poses are generally not lattice states. They are
connected to nearby lattice states with short collision-free Reeds-Shepp
segments; the size of this connection is reported (``snap_*``) because it is
the price of the discretisation (e.g. a 60 deg slot has no lattice heading).
"""
from __future__ import annotations

import heapq
from dataclasses import dataclass

import numpy as np

from ..geometry import reeds_shepp as rs
from ..geometry.path import Path
from .base import (Failure, HolonomicHeuristic, PlanningProblem, PlanResult, Timer, precheck,
                   rs_distance_fast)
from .lattice_primitives import HEADINGS, N_H, load_or_generate


@dataclass
class StateLatticeConfig:
    res: float = 0.25
    reverse_cost: float = 1.5
    switch_cost: float = 4.0
    curvature_cost: float = 0.3
    heuristic_weight: float = 1.0   # 1 = standard A*
    snap_radius: float = 0.6         # search radius for lattice states near start/goal [m]
    snap_max_candidates: int = 12
    max_nodes: int = 80000
    direction: str = "auto"          # forward | reverse | auto (see HybridAStar)


class StateLattice:
    name = "state_lattice"

    def __init__(self, cfg: StateLatticeConfig | None = None):
        self.cfg = cfg or StateLatticeConfig()
        self._prims_cache = {}

    def _prims(self, kmax):
        key = round(kmax, 6)
        if key not in self._prims_cache:
            prims = load_or_generate(self.cfg.res, kmax)
            by_h = [[] for _ in range(N_H)]
            for p in prims:
                by_h[p.h0].append(p)
            self._prims_cache[key] = by_h
        return self._prims_cache[key]

    def plan(self, pb: PlanningProblem) -> PlanResult:
        pre = precheck(pb, self.name)
        if pre:
            return pre
        self._prims(pb.vehicle.max_curvature)      # offline step: load/generate, not timed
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
            r2.detail = f"reverse search: {r.reason} ({r.detail}); forward search: {r2.reason} ({r2.detail})"
        return r2

    # ------------------------------------------------------------------
    def _snap(self, pb, pose, to_lattice: bool):
        """Lattice states near ``pose`` reachable by a collision-free RS segment.
        Returns list of ((i, j, h), rs_path, cost) sorted by cost."""
        c = self.cfg
        R = pb.vehicle.min_turn_radius
        r = c.res
        ci, cj = int(round(pose[0] / r)), int(round(pose[1] / r))
        n = int(np.ceil(c.snap_radius / r))
        hd = np.abs(np.angle(np.exp(1j * (HEADINGS - pose[2]))))
        hs = np.argsort(hd)[:2]
        cands = []
        for i in range(ci - n, ci + n + 1):
            for j in range(cj - n, cj + n + 1):
                d = np.hypot(i * r - pose[0], j * r - pose[1])
                if d > c.snap_radius:
                    continue
                for h in hs:
                    lat = np.array([i * r, j * r, HEADINGS[h]])
                    cands.append((d + hd[h] * R, (i, j, int(h)), lat))
        cands.sort(key=lambda t: t[0])
        out = []
        for _, st, lat in cands:
            a, b = (pose, lat) if to_lattice else (lat, pose)
            p = rs.shortest_path(a, b, R)
            if p is None:
                continue
            smp = p.sample(a, 0.05)
            if pb.checker.in_collision(smp.poses, pb.margin).any():
                continue
            out.append((st, p, p.length))
            if len(out) >= c.snap_max_candidates:
                break
        return out

    def _search(self, pb, s0, s1, time_limit, direction) -> PlanResult:
        c = self.cfg
        timer = Timer(time_limit)
        v = pb.vehicle
        R = v.min_turn_radius
        by_h = self._prims(v.max_curvature)
        starts = self._snap(pb, s0, to_lattice=True)
        goals = {st: (p, cost) for st, p, cost in self._snap(pb, s1, to_lattice=False)}
        if not starts or not goals:
            which = "start" if not starts else "goal"
            return PlanResult(self.name, False, reason=Failure.SEARCH_EXHAUSTED.value,
                              plan_time=timer.elapsed,
                              detail=f"no collision-free connection between the {which} pose and the lattice",
                              meta={"direction": direction})
        goal = np.asarray(s1, float)
        hol = HolonomicHeuristic(pb.checker, v, goal)
        res = c.res

        def h(st):
            x, y = st[0] * res, st[1] * res
            return max(rs_distance_fast((x, y, HEADINGS[st[2]]), goal, R), hol(x, y))

        # pre-stack primitive samples per heading for batched collision checks
        stacks = []
        for hh in range(N_H):
            ps = by_h[hh]
            n = max(len(p.samples) for p in ps)
            arr = np.zeros((len(ps), n, 3))
            for k, p in enumerate(ps):
                smp = p.samples[:, :3]
                arr[k, :len(smp)] = smp
                arr[k, len(smp):] = smp[-1]
            stacks.append(arr)

        g_best, parent, open_ = {}, {}, []
        for st, p, cost in starts:
            if cost < g_best.get(st, np.inf):
                g_best[st] = cost
                parent[st] = (None, ("rs", p), 0)
                heapq.heappush(open_, (cost + c.heuristic_weight * h(st), cost, st))
        closed = set()
        expanded = 0
        log = getattr(self, "search_log", None)
        if log is not None:
            log.set_direction(direction)
        while open_:
            if timer.expired():
                return PlanResult(self.name, False, reason=Failure.TIMEOUT.value, plan_time=timer.elapsed,
                                  nodes_expanded=expanded, detail=f"no path within {time_limit:.1f} s",
                                  meta={"direction": direction})
            if expanded >= c.max_nodes:
                return PlanResult(self.name, False, reason=Failure.SEARCH_EXHAUSTED.value,
                                  plan_time=timer.elapsed, nodes_expanded=expanded,
                                  detail="node budget exhausted", meta={"direction": direction})
            f, g, st = heapq.heappop(open_)
            if st in closed:
                continue
            closed.add(st)
            expanded += 1
            if st in goals:
                return self._finish(pb, st, goals[st][0], parent, s0, s1, direction, timer, expanded)
            i, j, hh = st
            arr = stacks[hh]
            P = arr.copy()
            P[..., 0] += i * res
            P[..., 1] += j * res
            coll = pb.checker.in_collision(P.reshape(-1, 3), pb.margin).reshape(P.shape[:2]).any(1)
            last_gear = parent[st][2]
            for k, p in enumerate(by_h[hh]):
                if coll[k]:
                    continue
                nst = (i + p.di, j + p.dj, p.h1)
                if nst in closed:
                    continue
                ng = g + p.length * (1.0 if p.gear > 0 else c.reverse_cost)
                ng += c.curvature_cost * float(np.abs(p.samples[:, 3]).mean()) / v.max_curvature * p.length
                if last_gear != 0 and p.gear != last_gear:
                    ng += c.switch_cost
                if ng >= g_best.get(nst, np.inf):
                    continue
                hv = h(nst)
                if not np.isfinite(hv):
                    continue
                g_best[nst] = ng
                parent[nst] = (st, ("prim", p), p.gear)
                if log is not None:
                    log.edge((i * res, j * res), (nst[0] * res, nst[1] * res), p.gear)
                heapq.heappush(open_, (ng + c.heuristic_weight * hv, ng, nst))
        return PlanResult(self.name, False, reason=Failure.SEARCH_EXHAUSTED.value, plan_time=timer.elapsed,
                          nodes_expanded=expanded, detail="open list empty: lattice cannot connect start and goal",
                          meta={"direction": direction})

    def _finish(self, pb, st, goal_rs, parent, s0, s1, direction, timer, expanded) -> PlanResult:
        res = self.cfg.res
        chain = []
        cur = st
        while cur is not None:
            prev, edge, _ = parent[cur]
            chain.append((cur, edge))
            cur = prev
        chain.reverse()
        parts = []
        first_rs = chain[0][1][1]
        parts.append(first_rs.sample(s0, 0.05))
        for node, (kind, p) in chain[1:]:
            smp = p.samples
            i0, j0 = node[0] - p.di, node[1] - p.dj
            parts.append(Path(smp[:, 0] + i0 * res, smp[:, 1] + j0 * res, smp[:, 2],
                              np.full(len(smp), p.gear), smp[:, 3]))
        lat = np.array([st[0] * res, st[1] * res, HEADINGS[st[2]]])
        parts.append(goal_rs.sample(lat, 0.05))
        path = Path.concatenate(parts)
        path.yaw = (path.yaw + np.pi) % (2 * np.pi) - np.pi
        snap_start, snap_goal = first_rs.length, goal_rs.length
        if direction == "reverse":
            path = Path(path.x[::-1], path.y[::-1], path.yaw[::-1], -path.gear[::-1], path.curvature[::-1])
            snap_start, snap_goal = snap_goal, snap_start
        return PlanResult(self.name, True, path, plan_time=timer.elapsed, nodes_expanded=expanded,
                          meta={"direction": direction, "snap_start_length": snap_start,
                                "snap_goal_length": snap_goal})
