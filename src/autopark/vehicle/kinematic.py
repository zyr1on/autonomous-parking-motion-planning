"""Kinematic bicycle model (rear-axle reference). Used by planners and the
ideal (kinematic) executor. The physical execution model lives in plant.py.

    x' = v cos(theta),  y' = v sin(theta),  theta' = v/L tan(delta)
"""
from __future__ import annotations

import numpy as np

from .params import VehicleParams


class KinematicBicycle:
    def __init__(self, params: VehicleParams):
        self.p = params

    def derivatives(self, state: np.ndarray, v: float, delta: float) -> np.ndarray:
        x, y, th = state
        return np.array([v * np.cos(th), v * np.sin(th), v / self.p.wheelbase * np.tan(delta)])

    def step(self, state: np.ndarray, v: float, delta: float, dt: float) -> np.ndarray:
        """Exact integration for constant (v, delta) over dt (arc motion)."""
        delta = float(np.clip(delta, -self.p.max_steer, self.p.max_steer))
        x, y, th = state
        kappa = np.tan(delta) / self.p.wheelbase
        ds = v * dt
        if abs(kappa) < 1e-12:
            return np.array([x + ds * np.cos(th), y + ds * np.sin(th), th])
        th2 = th + kappa * ds
        return np.array([x + (np.sin(th2) - np.sin(th)) / kappa,
                         y - (np.cos(th2) - np.cos(th)) / kappa, th2])

    @staticmethod
    def lateral_velocity(state_dot: np.ndarray, theta: float) -> float:
        """Velocity component along the rear axle; zero by the nonholonomic constraint."""
        return float(-state_dot[0] * np.sin(theta) + state_dot[1] * np.cos(theta))
