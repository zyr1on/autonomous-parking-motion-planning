"""Path-tracking controllers: Pure Pursuit, Stanley, LQR and linear MPC.

All operate on a constant-gear segment (``SegmentRef``) of a rear-axle path and
return a steering command. Reverse motion is handled explicitly:
* Pure Pursuit / Stanley work in the "motion frame" (heading + pi when
  reversing); because a front-steered car moving backwards turns the other
  way, the steering sign is flipped.
* LQR / MPC use the error dynamics e_y' = v e_psi, e_psi' = v/L (tan d - tan d_ref),
  which hold for v < 0, so the same design covers both gears.
"""
from __future__ import annotations

from dataclasses import dataclass

import casadi as ca
import numpy as np
from scipy.linalg import solve_discrete_are

from ..geometry.angles import wrap_to_pi
from ..vehicle.params import VehicleParams
from .reference import Projection, SegmentRef


class Tracker:
    name = "base"

    def __init__(self, params: VehicleParams):
        self.p = params

    def reset(self, ref: SegmentRef) -> None:
        pass

    def steer(self, pose, v: float, delta: float, ref: SegmentRef, pr: Projection, v_ref: float, dt: float) -> float:
        raise NotImplementedError

    def _clip(self, d):
        return float(np.clip(d, -self.p.max_steer, self.p.max_steer))


@dataclass
class PurePursuitConfig:
    k_v: float = 0.2      # tuned in T0 on the separate tuning set (grid 0.2/0.5/1.0)
    l0: float = 1.0       # tuned in T0 on the separate tuning set (grid 1.0/1.6/2.2)
    l_min: float = 1.2
    l_max: float = 4.0


class PurePursuit(Tracker):
    name = "pure_pursuit"

    def __init__(self, params, cfg: PurePursuitConfig | None = None):
        super().__init__(params)
        self.c = cfg or PurePursuitConfig()

    def steer(self, pose, v, delta, ref, pr, v_ref, dt):
        c = self.c
        Ld = float(np.clip(c.k_v * abs(v) + c.l0, c.l_min, c.l_max))
        tgt = ref.point_at(pr.s + Ld)
        dx, dy = tgt[0] - pose[0], tgt[1] - pose[1]
        ct, st = np.cos(pose[2]), np.sin(pose[2])
        bx, by = ct * dx + st * dy, -st * dx + ct * dy
        if ref.gear < 0:
            bx, by = -bx, -by
        alpha = np.arctan2(by, bx)
        dist = max(np.hypot(bx, by), 1e-3)
        kappa_m = 2.0 * np.sin(alpha) / dist
        d = np.arctan(self.p.wheelbase * kappa_m)
        return self._clip(d if ref.gear > 0 else -d)


@dataclass
class StanleyConfig:
    k: float = 2.5        # tuned in T0 on the separate tuning set (grid 0.6/1.2/2.5)
    k_soft: float = 0.5
    k_reverse: float = 1.2  # tuned in T0 on the separate tuning set (grid 0.3/0.6/1.2)


class Stanley(Tracker):
    """Stanley (Hoffmann et al. 2007).

    Forward: cross-track error of the front axle w.r.t. the front-axle path
    (rear path shifted by L along its heading) and heading error w.r.t. the
    tangent of that front-axle path.
    Reverse: the rear axle leads and is unsteered, so the classic law has no
    steady-state steering; we use the rear-axle error in the motion frame and
    add a curvature feed-forward atan(L kappa) (a common extension).
    """
    name = "stanley"

    def __init__(self, params, cfg: StanleyConfig | None = None):
        super().__init__(params)
        self.c = cfg or StanleyConfig()
        self._front = None

    def reset(self, ref):
        self._front = None

    def _front_path(self, ref):
        if self._front is None or self._front[0] is not ref:
            L = self.p.wheelbase
            fx = ref.x + L * np.cos(ref.yaw)
            fy = ref.y + L * np.sin(ref.yaw)
            fyaw = np.unwrap(np.arctan2(np.gradient(fy), np.gradient(fx)))
            if ref.gear < 0:
                fyaw = fyaw + np.pi      # gradient follows the direction of travel
            self._front = (ref, fx, fy, fyaw)
        return self._front[1:]

    def steer(self, pose, v, delta, ref, pr, v_ref, dt):
        c, L = self.c, self.p.wheelbase
        if ref.gear > 0:
            rx, ry, ryaw = self._front_path(ref)
            fx, fy = pose[0] + L * np.cos(pose[2]), pose[1] + L * np.sin(pose[2])
            lo, hi = max(pr.idx - 30, 0), min(pr.idx + 80, len(rx))
            i = lo + int(np.argmin(np.hypot(rx[lo:hi] - fx, ry[lo:hi] - fy)))
            tyaw = ryaw[i]
            e = -((fx - rx[i]) * -np.sin(tyaw) + (fy - ry[i]) * np.cos(tyaw))
            psi = wrap_to_pi(tyaw - pose[2])
            return self._clip(psi + np.arctan2(c.k * e, c.k_soft + abs(v)))
        # reverse: rear axle leads; errors in the motion frame (+ curvature feed-forward)
        psi = wrap_to_pi(ref.yaw[pr.idx] - pose[2])
        gamma = psi + np.arctan2(c.k_reverse * pr.cte, c.k_soft + abs(v))
        d_ff = np.arctan(L * ref.kappa_at(pr.s))
        return self._clip(d_ff - gamma)


def _error_model(v, L, kappa, dt):
    d_ff = np.arctan(L * kappa)
    c2 = np.cos(d_ff) ** 2
    A = np.array([[1.0, v * dt], [0.0, 1.0]])
    B = np.array([[v * v * dt * dt / (2 * L * c2)], [v * dt / (L * c2)]])
    return A, B, d_ff


@dataclass
class LQRConfig:
    q_e: float = 1.0
    q_psi: float = 4.0    # tuned in T0 on the separate tuning set (grid 0.5/1.5/4.0)
    r: float = 0.5        # tuned in T0 on the separate tuning set (grid 0.5/2.0/6.0)
    v_min: float = 0.3


class LQR(Tracker):
    name = "lqr"

    def __init__(self, params, cfg: LQRConfig | None = None):
        super().__init__(params)
        self.c = cfg or LQRConfig()

    def steer(self, pose, v, delta, ref, pr, v_ref, dt):
        c, L = self.c, self.p.wheelbase
        vv = ref.gear * max(abs(v), abs(v_ref) * 0.5, c.v_min)
        A, B, d_ff = _error_model(vv, L, ref.kappa_at(pr.s), dt)
        Q, R = np.diag([c.q_e, c.q_psi]), np.array([[c.r]])
        P = solve_discrete_are(A, B, Q, R)
        K = np.linalg.solve(R + B.T @ P @ B, B.T @ P @ A)
        e = np.array([pr.cte, pr.yaw_err])
        return self._clip(d_ff - float((K @ e).item()))


@dataclass
class MPCConfig:
    horizon: int = 15
    dt: float = 0.1
    q_e: float = 2.0
    q_psi: float = 2.0    # tuned in T0 on the separate tuning set (grid 1/2/6)
    r: float = 1.0
    r_d: float = 5.0      # tuned in T0 on the separate tuning set (grid 0.2/1/5)
    v_min: float = 0.3


class MPC(Tracker):
    """Linear time-varying MPC on the lateral error model with steering angle
    and steering-rate constraints (QP solved with OSQP through CasADi).

    The rate constraint acts on the *command* sequence: the previous input is the
    last command, not the measured steering angle. (With the measured angle, which
    lags the command through the actuator delay and lag, the command could never
    lead the wheels by more than one rate step and the usable steering rate fell to
    ~0.38 rad/s, below the 0.45 rad/s TrajOpt plans use.)"""
    name = "mpc"

    def __init__(self, params, cfg: MPCConfig | None = None):
        super().__init__(params)
        self.c = cfg or MPCConfig()
        self._last_cmd: float | None = None
        self._build()

    def reset(self, ref):
        self._last_cmd = None          # new segment (after a cusp): start from the measured angle

    def _build(self):
        c, p = self.c, self.p
        N = c.horizon
        opti = ca.Opti("conic")
        E = opti.variable(2, N + 1)
        D = opti.variable(1, N)
        Ad = [opti.parameter(2, 2) for _ in range(N)]
        Bd = [opti.parameter(2, 1) for _ in range(N)]
        Dff = opti.parameter(1, N)
        e0 = opti.parameter(2)
        d_prev = opti.parameter()
        opti.subject_to(E[:, 0] == e0)
        J = 0
        rate = p.max_steer_rate * c.dt
        for k in range(N):
            opti.subject_to(E[:, k + 1] == Ad[k] @ E[:, k] + Bd[k] @ (D[0, k] - Dff[0, k]))
            J += c.q_e * E[0, k + 1] ** 2 + c.q_psi * E[1, k + 1] ** 2 + c.r * (D[0, k] - Dff[0, k]) ** 2
            prev = d_prev if k == 0 else D[0, k - 1]
            J += c.r_d * (D[0, k] - prev) ** 2
            opti.subject_to(opti.bounded(-rate, D[0, k] - prev, rate))
        opti.subject_to(opti.bounded(-p.max_steer, D, p.max_steer))
        opti.minimize(J)
        opti.solver("osqp", {"error_on_fail": False, "osqp": {"verbose": False, "eps_abs": 1e-6, "eps_rel": 1e-6}})
        self._fn = opti.to_function("mpc", [*Ad, *Bd, Dff, e0, d_prev], [D[0, 0]])
        self._N = N

    def steer(self, pose, v, delta, ref, pr, v_ref, dt):
        c, L = self.c, self.p.wheelbase
        vmag = max(abs(v), abs(v_ref), c.v_min)
        vv = ref.gear * vmag
        As, Bs, Ds = [], [], []
        for k in range(self._N):
            s_k = pr.s + vmag * c.dt * k
            A, B, dff = _error_model(vv, L, ref.kappa_at(s_k), c.dt)
            As.append(A); Bs.append(B); Ds.append(dff)
        e0 = np.array([pr.cte, pr.yaw_err])
        prev = delta if self._last_cmd is None else self._last_cmd
        out = self._fn(*As, *Bs, np.array(Ds)[None, :], e0, prev)
        d = float(out)
        if not np.isfinite(d):
            d = Ds[0]
        d = self._clip(d)
        self._last_cmd = d
        return d


TRACKERS = {"pure_pursuit": PurePursuit, "stanley": Stanley, "lqr": LQR, "mpc": MPC}
TRACKER_LABELS = {"pure_pursuit": "Pure Pursuit", "stanley": "Stanley", "lqr": "LQR", "mpc": "MPC"}


def make_tracker(name: str, params: VehicleParams) -> Tracker:
    try:
        return TRACKERS[name](params)
    except KeyError as exc:
        raise ValueError(f"unknown controller '{name}', choose from {list(TRACKERS)}") from exc
