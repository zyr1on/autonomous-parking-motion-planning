"""Segment reference, projection and speed profile shared by all trackers."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..geometry.angles import wrap_to_pi
from ..geometry.path import Path


@dataclass
class Projection:
    idx: int
    s: float
    cte: float          # lateral error of the rear axle, + = vehicle left of the path
    yaw_err: float      # theta - theta_ref
    remaining: float    # arc length to the segment end (negative if overshot)


class SegmentRef:
    """Constant-gear piece of a path, resampled uniformly."""

    def __init__(self, seg: Path, step: float = 0.05):
        s = seg.s
        L = s[-1]
        n = max(int(np.ceil(L / step)), 1)
        q = np.linspace(0, L, n + 1)
        yaw = np.unwrap(seg.yaw)
        self.s = q
        self.x = np.interp(q, s, seg.x)
        self.y = np.interp(q, s, seg.y)
        self.yaw = np.interp(q, s, yaw)
        self.kappa = np.interp(q, s, seg.curvature)
        self.vplan = None if seg.speed is None else np.interp(q, s, seg.speed)
        self.gear = int(seg.gear[-1])
        self.length = float(L)
        self._last = 0

    def project(self, pose) -> Projection:
        lo = max(self._last - 20, 0)
        hi = min(self._last + 60, len(self.s))
        d = np.hypot(self.x[lo:hi] - pose[0], self.y[lo:hi] - pose[1])
        i = lo + int(np.argmin(d))
        self._last = i
        tx, ty = np.cos(self.yaw[i]), np.sin(self.yaw[i])
        dx, dy = pose[0] - self.x[i], pose[1] - self.y[i]
        along = dx * tx + dy * ty
        cte = -dx * ty + dy * tx
        s = self.s[i] + along
        return Projection(i, s, cte, float(wrap_to_pi(pose[2] - self.yaw[i])), self.length - s)

    def point_at(self, s: float) -> np.ndarray:
        """Pose at arc length s; extrapolates straight beyond the end/start."""
        if s >= self.length:
            e = s - self.length
            return np.array([self.x[-1] + e * np.cos(self.yaw[-1]) * self.gear,
                             self.y[-1] + e * np.sin(self.yaw[-1]) * self.gear, self.yaw[-1]])
        s = max(s, 0.0)
        return np.array([np.interp(s, self.s, self.x), np.interp(s, self.s, self.y),
                         np.interp(s, self.s, self.yaw)])

    def vplan_at(self, s: float) -> float | None:
        """Planned speed (if the planner provided one) at arc length s."""
        if self.vplan is None:
            return None
        return float(np.interp(np.clip(s, 0, self.length), self.s, self.vplan))

    def kappa_at(self, s: float) -> float:
        return float(np.interp(np.clip(s, 0, self.length), self.s, self.kappa))


@dataclass
class SpeedProfile:
    """Unsigned speed reference along a constant-gear segment.

    v = min(cruise, sqrt(2 a s) + creep, sqrt(2 b rem), k_stop rem), with a creep
    floor far from the end. The proportional term k_stop * rem makes the speed
    command vanish smoothly at the cusp, which limits the overshoot of a vehicle
    whose longitudinal response lags the command.
    """
    cruise: float = 1.0
    accel: float = 0.6
    decel: float = 0.5
    creep: float = 0.15
    k_stop: float = 0.8
    creep_until: float = 0.3

    def speed(self, s: float, length: float) -> float:
        rem = max(length - s, 0.0)
        v = min(self.cruise, np.sqrt(2 * self.accel * max(s, 0.0)) + self.creep,
                np.sqrt(2 * self.decel * rem), self.k_stop * rem)
        if rem > self.creep_until:
            v = max(v, self.creep)
        return float(v)
