"""Path representation shared by all planners and trackers.

A path is a dense sequence of rear-axle poses with a driving direction (gear)
per sample: +1 forward, -1 reverse. Curvature is signed in the vehicle frame
(positive = turning left when driving forward). A planner that also plans the
timing (TrajOpt) can attach an unsigned planned ``speed`` per sample; the
executor then uses it as an upper bound of its speed profile.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .angles import wrap_to_pi


@dataclass
class Path:
    x: np.ndarray
    y: np.ndarray
    yaw: np.ndarray
    gear: np.ndarray          # +1 / -1 per sample
    curvature: np.ndarray     # 1/m, signed
    meta: dict = field(default_factory=dict)
    speed: np.ndarray | None = None   # planned |v| per sample [m/s] (optional)

    def __post_init__(self):
        self.x = np.asarray(self.x, float)
        self.y = np.asarray(self.y, float)
        self.yaw = np.asarray(self.yaw, float)
        self.gear = np.asarray(self.gear, int)
        self.curvature = np.asarray(self.curvature, float)
        if self.speed is not None:
            self.speed = np.asarray(self.speed, float)

    def __len__(self) -> int:
        return len(self.x)

    @property
    def poses(self) -> np.ndarray:
        return np.column_stack([self.x, self.y, self.yaw])

    @property
    def ds(self) -> np.ndarray:
        return np.hypot(np.diff(self.x), np.diff(self.y))

    @property
    def length(self) -> float:
        return float(self.ds.sum())

    @property
    def s(self) -> np.ndarray:
        return np.concatenate([[0.0], np.cumsum(self.ds)])

    @property
    def n_cusps(self) -> int:
        return int(np.count_nonzero(np.diff(self.gear) != 0))

    def segments(self) -> list["Path"]:
        """Split into constant-gear segments. Cusp poses are shared by both sides."""
        idx = np.flatnonzero(np.diff(self.gear) != 0)
        bounds = [0, *(idx + 1).tolist(), len(self)]
        segs = []
        for a, b in zip(bounds[:-1], bounds[1:]):
            lo = max(a - 1, 0) if a > 0 else 0
            sl = slice(lo, b)
            g = self.gear[a]
            segs.append(Path(self.x[sl], self.y[sl], self.yaw[sl],
                             np.full(b - lo, g), self.curvature[sl],
                             speed=None if self.speed is None else self.speed[sl]))
        return segs

    def slice(self, i0: int, i1: int | None = None) -> "Path":
        sl = slice(i0, i1)
        return Path(self.x[sl], self.y[sl], self.yaw[sl], self.gear[sl], self.curvature[sl], dict(self.meta),
                    None if self.speed is None else self.speed[sl])

    @staticmethod
    def concatenate(paths: list["Path"]) -> "Path":
        """Join paths; drops duplicated junction samples."""
        xs, ys, yaws, gs, ks = [], [], [], [], []
        for k, p in enumerate(paths):
            if len(p) == 0:
                continue
            start = 0
            if xs and np.hypot(p.x[0] - xs[-1][-1], p.y[0] - ys[-1][-1]) < 1e-9 \
                    and abs(wrap_to_pi(p.yaw[0] - yaws[-1][-1])) < 1e-9:
                start = 1
            xs.append(p.x[start:]); ys.append(p.y[start:]); yaws.append(p.yaw[start:])
            gs.append(p.gear[start:]); ks.append(p.curvature[start:])
        return Path(np.concatenate(xs), np.concatenate(ys), np.concatenate(yaws),
                    np.concatenate(gs), np.concatenate(ks))

    def max_abs_curvature(self) -> float:
        return float(np.max(np.abs(self.curvature))) if len(self) else 0.0

    def to_dict(self) -> dict:
        return {"x": self.x.tolist(), "y": self.y.tolist(), "yaw": self.yaw.tolist(),
                "gear": self.gear.tolist(), "curvature": self.curvature.tolist()}

    @staticmethod
    def from_dict(d: dict) -> "Path":
        return Path(d["x"], d["y"], d["yaw"], d["gear"], d["curvature"])


def integrate_arc(x0: float, y0: float, yaw0: float, kappa: float, length: float,
                  step: float = 0.05) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Exact rear-axle samples along a constant-curvature arc.

    ``length`` is signed: negative means driving in reverse. Returns arrays that
    include the start pose and the end pose.
    """
    n = max(int(np.ceil(abs(length) / step)), 1)
    s = np.linspace(0.0, length, n + 1)
    if abs(kappa) < 1e-12:
        x = x0 + s * np.cos(yaw0)
        y = y0 + s * np.sin(yaw0)
        yaw = np.full_like(s, yaw0)
    else:
        yaw = yaw0 + kappa * s
        x = x0 + (np.sin(yaw) - np.sin(yaw0)) / kappa
        y = y0 - (np.cos(yaw) - np.cos(yaw0)) / kappa
    return x, y, yaw
