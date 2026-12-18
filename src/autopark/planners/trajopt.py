"""Trajectory optimisation (optimal-control) stage.

Takes a kinematically feasible warm start (by default from Hybrid A*), keeps
its gear sequence, and solves a free-time optimal control problem with CasADi
+ IPOPT:

    state  z = [x, y, theta, v, delta],  control u = [a, omega]   (omega = d delta/dt)
    dynamics: kinematic bicycle + integrators for v and delta (trapezoidal collocation)
    bounds: |delta| <= delta_max, |omega| <= omega_max, |a| <= a_max, gear * v >= 0
    collision: for every knot and every nearby convex obstacle, a separating line
               (cos phi, sin phi) . p = b with the four vehicle corners on one side
               at distance >= margin and the obstacle vertices on the other side
               (exact for convex shapes; related to the OBCA formulation).
    cost: total time + control effort + steering magnitude + small warm-start deviation

Because delta is a state with bounded rate, the optimised path has continuous
curvature and respects the steering-rate limit, unlike Reeds-Shepp/Hybrid A*
paths whose curvature jumps between -kmax and +kmax.
"""
from __future__ import annotations

from dataclasses import dataclass

import casadi as ca
import numpy as np

from ..collision.footprint import local_rectangle
from ..geometry.path import Path
from .base import Failure, PlanningProblem, PlanResult, Timer, precheck
from .hybrid_astar import HybridAStar


@dataclass
class TrajOptConfig:
    knot_spacing: float = 0.25       # [m] along the warm start
    min_knots_per_segment: int = 6
    obstacle_radius: float = 7.0     # obstacles considered per knot (distance from rear axle) [m]
    steer_limit_frac: float = 0.95   # keep some steering authority for feedback
    rate_limit_frac: float = 0.9
    w_time: float = 1.0
    w_accel: float = 0.5
    w_omega: float = 2.0
    w_delta: float = 0.2
    w_ref: float = 0.05
    max_iter: int = 1500
    validation_step: float = 0.05


class TrajOpt:
    name = "trajopt"

    def __init__(self, cfg: TrajOptConfig | None = None, warm_start_planner=None):
        self.cfg = cfg or TrajOptConfig()
        self.warm = warm_start_planner or HybridAStar()

    def plan(self, pb: PlanningProblem, warm: PlanResult | None = None) -> PlanResult:
        pre = precheck(pb, self.name)
        if pre:
            return pre
        timer = Timer(pb.time_limit)
        log = getattr(self, "search_log", None)
        if warm is None:
            self.warm.search_log = log            # the warm-start search is part of the display
            warm = self.warm.plan(pb)
            self.warm.search_log = None
        if log is not None and warm.success:
            log.warm = (np.round(warm.path.x[::2], 3), np.round(warm.path.y[::2], 3))
        warm_time = warm.plan_time
        if not warm.success:
            return PlanResult(self.name, False, reason=Failure.OPT_NO_WARMSTART.value, plan_time=timer.elapsed,
                              nodes_expanded=warm.nodes_expanded,
                              detail=f"warm start failed: {warm.reason}", meta={"warm_start_time": warm_time})
        # constraints are imposed at knots only; if the dense path violates the
        # margin between knots, refine the knot spacing and solve again
        attempts = []
        spacing = self.cfg.knot_spacing
        for attempt in range(3):
            budget = pb.time_limit - timer.elapsed       # IPOPT gets the remaining time budget
            if attempt > 0 and budget < 1.0:
                break
            path, info = self._solve(pb, warm.path, spacing, max(budget, 1.0))
            clr = pb.checker.clearances(path.poses[::2]).min() if info["solver_success"] else float("nan")
            attempts.append({"knot_spacing": spacing, "status": info["solver_status"],
                             "dense_min_clearance": float(clr)})
            if not info["solver_success"] or clr >= 0.5 * pb.margin:
                break
            spacing *= 0.5
        info["attempts"] = attempts
        info["warm_start_time"] = warm_time
        info["warm_start_planner"] = warm.planner
        info["warm_path"] = warm.path.to_dict()
        if not info["solver_success"]:
            return PlanResult(self.name, False, reason=Failure.OPT_INFEASIBLE.value, plan_time=timer.elapsed,
                              nodes_expanded=warm.nodes_expanded, meta=info,
                              detail=f"IPOPT: {info['solver_status']}")
        if pb.checker.in_collision(path.poses, 0.0).any():
            return PlanResult(self.name, False, path=path, reason=Failure.OPT_COLLISION.value,
                              plan_time=timer.elapsed, nodes_expanded=warm.nodes_expanded, meta=info,
                              detail="optimised path collides between knots")
        return PlanResult(self.name, True, path, plan_time=timer.elapsed, nodes_expanded=warm.nodes_expanded,
                          meta=info)

    # ------------------------------------------------------------------
    def _knots(self, warm: Path, spacing: float):
        """Resample each constant-gear segment of the warm start."""
        segs = warm.segments()
        ks, gears = [], []
        for seg in segs:
            s = seg.s
            n = max(self.cfg.min_knots_per_segment, int(np.ceil(s[-1] / spacing)))
            q = np.linspace(0, s[-1], n + 1)
            yaw = np.unwrap(seg.yaw)
            pts = np.column_stack([np.interp(q, s, seg.x), np.interp(q, s, seg.y), np.interp(q, s, yaw),
                                   np.interp(q, s, seg.curvature)])
            ks.append(pts)
            gears.append(int(seg.gear[0]))
        return ks, gears

    def _solve(self, pb: PlanningProblem, warm: Path, spacing: float, budget: float = 1e9):
        c = self.cfg
        v = pb.vehicle
        L = v.wheelbase
        dmax = v.max_steer * c.steer_limit_frac
        wmax = v.max_steer_rate * c.rate_limit_frac
        segs, gears = self._knots(warm, spacing)
        # stitch knots: shared boundary knots between segments
        ref = [segs[0]]
        for s in segs[1:]:
            ref.append(s[1:])
        ref = np.vstack(ref)
        ref[:, 2] = np.unwrap(ref[:, 2])
        seg_of_interval = np.concatenate([np.full(len(s) - 1, i) for i, s in enumerate(segs)])
        N = len(seg_of_interval)
        nseg = len(segs)
        seg_len = np.array([max(np.sum(np.hypot(np.diff(s[:, 0]), np.diff(s[:, 1]))), 1e-3) for s in segs])
        boundary_idx = np.concatenate([[0], np.cumsum([len(s) - 1 for s in segs])])

        opti = ca.Opti()
        X = opti.variable(5, N + 1)
        U = opti.variable(2, N)
        T = opti.variable(nseg)
        vel, de = X[3, :], X[4, :]

        def f(z, u):
            return ca.vertcat(z[3] * ca.cos(z[2]), z[3] * ca.sin(z[2]), z[3] / L * ca.tan(z[4]), u[0], u[1])

        J = 0
        for k in range(N):
            si = int(seg_of_interval[k])
            n_si = boundary_idx[si + 1] - boundary_idx[si]
            dt = T[si] / n_si
            zk, zk1 = X[:, k], X[:, k + 1]
            opti.subject_to(zk1 == zk + dt / 2 * (f(zk, U[:, k]) + f(zk1, U[:, k])))
            J += dt * (c.w_accel * U[0, k] ** 2 + c.w_omega * U[1, k] ** 2 + c.w_delta * X[4, k] ** 2)
            g = gears[si]
            opti.subject_to(g * X[3, k + 1] >= 0)
            opti.subject_to(g * X[3, k] >= 0)
        J += c.w_time * ca.sum1(T)
        J += c.w_ref * ca.sumsqr(X[0:2, :] - ref[:, 0:2].T)
        opti.subject_to(opti.bounded(-dmax, de, dmax))
        opti.subject_to(opti.bounded(-v.max_speed, vel, v.max_speed))
        opti.subject_to(opti.bounded(-v.max_accel, U[0, :], v.max_accel))
        opti.subject_to(opti.bounded(-wmax, U[1, :], wmax))
        opti.subject_to(opti.bounded(0.3, T, 120.0))
        # boundary conditions
        s0, s1 = pb.start, pb.goal
        th1 = ref[-1, 2] + np.angle(np.exp(1j * (s1[2] - ref[-1, 2])))
        th0 = ref[0, 2] + np.angle(np.exp(1j * (s0[2] - ref[0, 2])))
        opti.subject_to(X[0:3, 0] == ca.DM([s0[0], s0[1], th0]))
        opti.subject_to(X[0:3, N] == ca.DM([s1[0], s1[1], th1]))
        opti.subject_to(X[3, 0] == 0)
        opti.subject_to(X[3, N] == 0)
        for b in boundary_idx[1:-1]:
            opti.subject_to(X[3, int(b)] == 0)         # stop at every cusp
        # collision: separating lines vehicle <-> obstacle (exact for convex sets)
        loc = local_rectangle(v, 0.0)
        obs = [np.asarray(p.exterior.coords)[:-1] for p in pb.checker.polygons]
        n_sep = 0
        for k in range(N + 1):
            pk = ref[k]
            for o in obs:
                if np.min(np.hypot(o[:, 0] - pk[0], o[:, 1] - pk[1])) > c.obstacle_radius:
                    continue
                phi = opti.variable()
                bb = opti.variable()
                nvec = ca.vertcat(ca.cos(phi), ca.sin(phi))
                cth, sth = ca.cos(X[2, k]), ca.sin(X[2, k])
                for lx, ly in loc:
                    cx = X[0, k] + cth * lx - sth * ly
                    cy = X[1, k] + sth * lx + cth * ly
                    opti.subject_to(nvec[0] * cx + nvec[1] * cy >= bb + pb.margin)
                for ox, oy in o:
                    opti.subject_to(nvec[0] * ox + nvec[1] * oy <= bb)
                p_init, b0 = _separating_line(pk, loc, o, pb.margin)
                opti.set_initial(phi, p_init)
                opti.set_initial(bb, b0)
                n_sep += 1
        # map bounds (vehicle corners inside)
        x0b, y0b, x1b, y1b = pb.bounds
        for k in range(N + 1):
            cth, sth = ca.cos(X[2, k]), ca.sin(X[2, k])
            for lx, ly in loc:
                opti.subject_to(opti.bounded(x0b + pb.margin, X[0, k] + cth * lx - sth * ly, x1b - pb.margin))
                opti.subject_to(opti.bounded(y0b + pb.margin, X[1, k] + sth * lx + cth * ly, y1b - pb.margin))
        # warm start
        vref = 0.6
        T0 = np.maximum(seg_len / vref, 1.0)
        opti.set_initial(T, T0)
        opti.set_initial(X[0:3, :], ref[:, 0:3].T)
        dinit = np.clip(np.arctan(ref[:, 3] * L), -dmax, dmax)
        opti.set_initial(X[4, :], dinit)
        vinit = np.zeros(N + 1)
        for k in range(N):
            vinit[k] = gears[int(seg_of_interval[k])] * vref
        for b in boundary_idx:
            vinit[int(b)] = 0.0
        opti.set_initial(X[3, :], vinit)
        opti.minimize(J)
        log = getattr(self, "search_log", None)
        if log is not None:
            log.iterates.clear()
            opti.callback(lambda i: log.iterates.append((np.round(np.array(opti.debug.value(X[0, :])).ravel(), 3),
                                                         np.round(np.array(opti.debug.value(X[1, :])).ravel(), 3))))
        opti.solver("ipopt", {"print_time": False, "ipopt.print_level": 0, "ipopt.sb": "yes"},
                    {"max_iter": c.max_iter, "tol": 1e-6, "acceptable_tol": 1e-4,
                     "max_cpu_time": float(min(budget, 1e6))})
        try:
            sol = opti.solve()
            ok, status = True, sol.stats()["return_status"]
            Xs, Ts, Us = sol.value(X), np.atleast_1d(sol.value(T)), sol.value(U)
        except RuntimeError as exc:
            ok = False
            try:
                status = opti.stats().get("return_status", "failed")
                Xs, Ts, Us = opti.debug.value(X), np.atleast_1d(opti.debug.value(T)), opti.debug.value(U)
            except RuntimeError:          # solver could not even be initialised (e.g. out of memory)
                status = f"solver_exception: {str(exc).splitlines()[-1][:120]}"
                Xs = np.vstack([ref[:, 0:3].T, np.zeros((2, N + 1))])
                Ts, Us = np.atleast_1d(T0), np.zeros((2, N))
        # dense path from knots: piecewise-linear in pose, curvature from delta
        gear_knot = np.empty(N + 1, int)
        for k in range(N):
            gear_knot[k + 1] = gears[int(seg_of_interval[k])]
        gear_knot[0] = gears[0]
        path = _densify(Xs, gear_knot, L, boundary_idx, self.cfg.validation_step)
        t_knots = np.concatenate([[0.0], np.cumsum([Ts[int(seg_of_interval[k])] /
                                                    (boundary_idx[int(seg_of_interval[k]) + 1] -
                                                     boundary_idx[int(seg_of_interval[k])]) for k in range(N)])])
        info = {"solver_success": ok, "solver_status": status, "n_knots": N + 1, "n_separating_lines": n_sep,
                "duration_s": float(np.sum(Ts)), "max_abs_delta": float(np.max(np.abs(Xs[4]))),
                "max_abs_omega": float(np.max(np.abs(Us[1]))) if N > 0 else 0.0,
                "trajectory": {"t": t_knots.tolist(), "x": Xs[0].tolist(), "y": Xs[1].tolist(),
                               "yaw": Xs[2].tolist(), "v": Xs[3].tolist(), "delta": Xs[4].tolist()}}
        return path, info


def _separating_line(pose, loc, obs, margin):
    """Best separating direction among the edge normals of both shapes (SAT)."""
    c, s = np.cos(pose[2]), np.sin(pose[2])
    car = loc @ np.array([[c, s], [-s, c]]) + pose[:2]
    best = (-np.inf, 0.0, 0.0)
    for poly in (car, obs):
        e = np.roll(poly, -1, 0) - poly
        for ex, ey in e:
            for sign in (1, -1):
                n = sign * np.array([ey, -ex]) / np.hypot(ex, ey)
                gap = (car @ n).min() - (obs @ n).max()
                if gap > best[0]:
                    best = (gap, np.arctan2(n[1], n[0]), (obs @ n).max() + max(gap, 0) / 2 - 0.0)
    gap, phi, b = best
    return phi, b


def _densify(Xs, gear_knot, L, boundary_idx, step):
    xs, ys, yaws, gs, ks, vs = [], [], [], [], [], []
    N = Xs.shape[1] - 1
    for k in range(N):
        p0, p1 = Xs[:, k], Xs[:, k + 1]
        d = np.hypot(p1[0] - p0[0], p1[1] - p0[1])
        n = max(int(np.ceil(d / step)), 1)
        t = np.linspace(0, 1, n, endpoint=False)
        xs.append(p0[0] + t * (p1[0] - p0[0]))
        ys.append(p0[1] + t * (p1[1] - p0[1]))
        yaws.append(p0[2] + t * (p1[2] - p0[2]))
        dl = p0[4] + t * (p1[4] - p0[4])
        ks.append(np.tan(dl) / L)
        vs.append(np.abs(p0[3] + t * (p1[3] - p0[3])))      # planned speed (unsigned)
        gs.append(np.full(n, gear_knot[k + 1]))
    xs.append([Xs[0, N]]); ys.append([Xs[1, N]]); yaws.append([Xs[2, N]])
    ks.append([np.tan(Xs[4, N]) / L]); gs.append([gear_knot[N]]); vs.append([abs(Xs[3, N])])
    yaw = np.concatenate(yaws)
    return Path(np.concatenate(xs), np.concatenate(ys), (yaw + np.pi) % (2 * np.pi) - np.pi,
                np.concatenate(gs), np.concatenate(ks), speed=np.concatenate(vs))
