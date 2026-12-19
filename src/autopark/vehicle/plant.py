"""Execution plants. The planners never see these models.

``DynamicPlant`` is the "physical" vehicle used to execute plans:
* steering actuator: transport delay, first-order lag, rate limit |d delta/dt| <= rate_max,
  angle limit, optional inability to steer at standstill;
* longitudinal: speed loop with first-order acceleration lag; acceleration that
  opposes the current motion is limited by ``max_brake``, acceleration away from
  standstill by ``max_accel`` (symmetric for forward and reverse gear);
* chassis: blended kinematic / dynamic single-track (bicycle) model. Below
  ``v_blend_low`` the no-slip kinematic constraint holds (the dynamic model is
  singular as v -> 0); above ``v_blend_high`` lateral dynamics with saturating
  tyre forces F = -mu Fz tanh(C alpha / (mu Fz)) are used; in between the state
  derivatives are blended linearly. Body-frame Newton-Euler equations and the
  slip-angle definition with |v_long| make the model valid in reverse too.
* optional parameter mismatch (true wheelbase differs from the planner's);
* optional ground slope: a plane rising by ``slope_deg`` towards the world
  direction ``slope_dir_deg``. Gravity adds -g sin(slope) cos(psi - dir) to the
  longitudinal acceleration (the lateral component is neglected). With
  ``slope_comp`` the speed loop feeds this term forward while driving (as a
  controller with an inclination sensor would); without it the proportional
  speed loop keeps a steady speed error of g sin(slope) / speed_gain (slower
  uphill, faster downhill), and since its drive command is limited to
  ``max_accel`` the vehicle cannot climb at all where g sin(slope) > max_accel. When asked to stop, the brakes - a friction element
  that needs no slope sensor - also take up gravity, up to ``max_brake``, and
  hold the vehicle at standstill. On restart without compensation the vehicle
  may roll back until the speed loop has built up enough drive force.

``KinematicPlant`` applies (v_cmd, delta_cmd) instantaneously to the kinematic
bicycle: the "ideal execution" used to separate geometric feasibility from
trackability.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass

import numpy as np

from .kinematic import KinematicBicycle
from .params import VehicleParams

G = 9.81


@dataclass
class PlantConfig:
    mu: float = 0.9
    steer_delay: float = 0.05        # transport delay [s]
    steer_tau: float = 0.08          # steering first-order lag [s]
    max_steer_rate: float | None = None   # None -> vehicle value
    accel_tau: float = 0.25          # longitudinal lag [s]
    speed_gain: float = 3.0          # low-level speed loop gain [1/s]
    max_brake: float = 3.0           # [m/s^2]
    standstill_steering: bool = True
    wheelbase_error: float = 0.0     # relative error of the true wheelbase
    v_blend_low: float = 0.5
    v_blend_high: float = 1.0
    slope_deg: float = 0.0           # ground slope (0 = flat ground)
    slope_dir_deg: float = 0.0       # world direction in which the ground rises
    slope_comp: bool = True          # speed loop compensates gravity (feed-forward)
    dt: float = 0.005

    @staticmethod
    def from_dict(d: dict | None) -> "PlantConfig":
        d = dict(d or {})
        d.pop("speed_scale", None)    # executor-level option
        return PlantConfig(**d)


class KinematicPlant:
    """Ideal execution: commands are applied exactly and instantly."""

    def __init__(self, params: VehicleParams, pose):
        self.p = params
        self.model = KinematicBicycle(params)
        self.pose = np.asarray(pose, float).copy()
        self.v = 0.0
        self.delta = 0.0

    def step(self, v_cmd: float, delta_cmd: float, dt: float) -> None:
        self.v = float(v_cmd)
        self.delta = float(np.clip(delta_cmd, -self.p.max_steer, self.p.max_steer))
        self.pose = self.model.step(self.pose, self.v, self.delta, dt)

    @property
    def rear_pose(self) -> np.ndarray:
        return self.pose.copy()

    @property
    def lateral_slip(self) -> float:
        return 0.0


class DynamicPlant:
    def __init__(self, params: VehicleParams, pose, cfg: PlantConfig | None = None):
        self.cfg = cfg or PlantConfig()
        c = self.cfg
        scale = 1.0 + c.wheelbase_error
        self.p = params
        self.L = params.wheelbase * scale
        self.lf = params.lf * scale
        self.lr = self.L - self.lf
        self.m = params.mass
        self.Iz = params.yaw_inertia
        self.Cf, self.Cr = params.cornering_front, params.cornering_rear
        self.rate_max = c.max_steer_rate if c.max_steer_rate is not None else params.max_steer_rate
        x, y, th = pose
        # state: X, Y (CoG), psi, vx, vy, r, delta, a
        self.s = np.array([x + self.lr * np.cos(th), y + self.lr * np.sin(th), th, 0, 0, 0, 0, 0], float)
        n_delay = max(int(round(c.steer_delay / c.dt)), 0)
        self._buf = deque([0.0] * n_delay, maxlen=n_delay) if n_delay else None
        self.blend = 0.0

    # ------------------------------------------------------------------
    def _tire(self, alpha, Fz, C):
        mf = self.cfg.mu * Fz
        return -mf * np.tanh(C * alpha / max(mf, 1e-6))

    def _a_grav(self, psi) -> float:
        """Longitudinal acceleration caused by gravity on the slope [m/s^2]."""
        c = self.cfg
        if not c.slope_deg:
            return 0.0
        return -G * np.sin(np.deg2rad(c.slope_deg)) * np.cos(psi - np.deg2rad(c.slope_dir_deg))

    def _deriv(self, s, delta_target, v_cmd):
        c = self.cfg
        X, Y, psi, vx, vy, r, de, a = s
        # actuators
        ddelta = np.clip((delta_target - de) / c.steer_tau, -self.rate_max, self.rate_max)
        if not c.standstill_steering and abs(vx) < 0.05:
            ddelta = 0.0
        if (de >= self.p.max_steer and ddelta > 0) or (de <= -self.p.max_steer and ddelta < 0):
            ddelta = 0.0
        a_grav = self._a_grav(psi)
        a_tgt = c.speed_gain * (v_cmd - vx)
        # braking (acceleration opposing the current motion) is limited by max_brake,
        # speeding up by max_accel - in both gears
        a_lim = c.max_brake if a_tgt * vx < 0 else self.p.max_accel
        a_tgt = float(np.clip(a_tgt, -a_lim, a_lim))
        if v_cmd == 0.0:              # stopping: the brakes also take up gravity
            a_tgt = float(np.clip(a_tgt - a_grav, -c.max_brake, c.max_brake))
        elif c.slope_comp:
            a_tgt -= a_grav           # gravity feed-forward on top of the comfort limits
        da = (a_tgt - a) / c.accel_tau
        # kinematic part (no-slip constraint enforced by fast relaxation)
        tan_d = np.tan(de)
        r_kin = vx * tan_d / self.L
        vy_kin = self.lr * r_kin
        tau_k = 0.02
        k_vx = a + a_grav
        k_vy = (vy_kin - vy) / tau_k
        k_r = (r_kin - r) / tau_k
        # dynamic part
        lam = np.clip((abs(vx) - c.v_blend_low) / (c.v_blend_high - c.v_blend_low), 0.0, 1.0)
        if lam > 0:
            cd, sd = np.cos(de), np.sin(de)
            vfy = vy + self.lf * r
            v_long_f = vx * cd + vfy * sd
            v_lat_f = -vx * sd + vfy * cd
            alpha_f = np.arctan2(v_lat_f, abs(v_long_f))
            alpha_r = np.arctan2(vy - self.lr * r, abs(vx))
            Fzf = self.m * G * self.lr / self.L
            Fzr = self.m * G * self.lf / self.L
            Fyf = self._tire(alpha_f, Fzf, self.Cf)
            Fyr = self._tire(alpha_r, Fzr, self.Cr)
            d_vx = a + a_grav + vy * r - Fyf * sd / self.m
            d_vy = (Fyr + Fyf * cd) / self.m - vx * r
            d_r = (self.lf * Fyf * cd - self.lr * Fyr) / self.Iz
        else:
            d_vx, d_vy, d_r = k_vx, k_vy, k_r
        dvx = (1 - lam) * k_vx + lam * d_vx
        dvy = (1 - lam) * k_vy + lam * d_vy
        dr = (1 - lam) * k_r + lam * d_r
        cp, sp = np.cos(psi), np.sin(psi)
        return np.array([vx * cp - vy * sp, vx * sp + vy * cp, r, dvx, dvy, dr, ddelta, da]), lam

    def step(self, v_cmd: float, delta_cmd: float, dt: float) -> None:
        c = self.cfg
        n = max(int(round(dt / c.dt)), 1)
        h = dt / n
        delta_cmd = float(np.clip(delta_cmd, -self.p.max_steer, self.p.max_steer))
        for _ in range(n):
            if self._buf is not None:
                target = self._buf[0]
                self._buf.append(delta_cmd)
            else:
                target = delta_cmd
            s = self.s
            # hold at standstill when asked to stop (brakes / static friction); on a slope the
            # brakes hold against gravity as long as they can (|g sin(slope)| <= max_brake)
            a_grav = self._a_grav(s[2])
            brakes_hold = a_grav != 0.0 and abs(a_grav) <= c.max_brake     # on a slope: from standstill on
            if v_cmd == 0.0 and abs(s[3]) < 0.02 and (abs(s[7] + a_grav) < 0.3 or brakes_hold):
                s[3] = s[4] = s[5] = 0.0
                s[7] = -a_grav
                d, lam = self._deriv(s, target, v_cmd)
                s[6] = np.clip(s[6] + h * d[6], -self.p.max_steer, self.p.max_steer)
                self.blend = 0.0
                continue
            k1, lam = self._deriv(s, target, v_cmd)
            k2, _ = self._deriv(s + h / 2 * k1, target, v_cmd)
            k3, _ = self._deriv(s + h / 2 * k2, target, v_cmd)
            k4, _ = self._deriv(s + h * k3, target, v_cmd)
            self.s = s + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            self.s[6] = np.clip(self.s[6], -self.p.max_steer, self.p.max_steer)
            self.blend = lam

    @property
    def v(self) -> float:
        return float(self.s[3])

    @property
    def delta(self) -> float:
        return float(self.s[6])

    @property
    def rear_pose(self) -> np.ndarray:
        X, Y, psi = self.s[:3]
        return np.array([X - self.lr * np.cos(psi), Y - self.lr * np.sin(psi), psi])

    @property
    def lateral_slip(self) -> float:
        """Lateral velocity of the rear axle [m/s] (zero for a non-slipping kinematic car)."""
        return float(self.s[4] - self.lr * self.s[5])
