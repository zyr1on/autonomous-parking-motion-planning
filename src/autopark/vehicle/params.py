"""Vehicle parameter sets.

All numeric values are modelling assumptions chosen to be representative of
passenger cars; they are not taken from a specific manufacturer datasheet.
"""
from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np


@dataclass(frozen=True)
class VehicleParams:
    name: str = "sedan"
    wheelbase: float = 2.7          # L [m]
    length: float = 4.6             # body length [m]
    width: float = 1.85             # body width [m]
    rear_overhang: float = 0.95     # rear bumper to rear axle [m]
    max_steer: float = 0.60         # delta_max [rad] (~34.4 deg)
    max_steer_rate: float = 0.50    # [rad/s] road-wheel steering rate limit
    max_speed: float = 1.5          # parking speed limit [m/s]
    max_accel: float = 1.0          # [m/s^2]
    # Dynamic-plant parameters (assumed values)
    mass: float = 1500.0            # [kg]
    yaw_inertia: float = 2250.0     # [kg m^2]
    lf: float = 1.2                 # CoG to front axle [m]
    cornering_front: float = 80000.0  # [N/rad]
    cornering_rear: float = 80000.0   # [N/rad]

    @property
    def front_overhang(self) -> float:
        return self.length - self.wheelbase - self.rear_overhang

    @property
    def lr(self) -> float:
        return self.wheelbase - self.lf

    @property
    def min_turn_radius(self) -> float:
        """rho_min = L / tan(delta_max) (rear-axle radius)."""
        return self.wheelbase / np.tan(self.max_steer)

    @property
    def max_curvature(self) -> float:
        return 1.0 / self.min_turn_radius

    def with_(self, **kw) -> "VehicleParams":
        return replace(self, **kw)


PROFILES: dict[str, VehicleParams] = {
    "compact": VehicleParams(name="compact", wheelbase=2.45, length=3.9, width=1.70,
                             rear_overhang=0.65, max_steer=0.65, mass=1100.0,
                             yaw_inertia=1500.0, lf=1.05, cornering_front=60000.0,
                             cornering_rear=60000.0),
    "sedan": VehicleParams(),
    "van": VehicleParams(name="van", wheelbase=3.3, length=5.4, width=2.0,
                         rear_overhang=1.0, max_steer=0.55, mass=2300.0,
                         yaw_inertia=4200.0, lf=1.6, cornering_front=100000.0,
                         cornering_rear=100000.0),
}


def get_profile(name: str) -> VehicleParams:
    try:
        return PROFILES[name]
    except KeyError as exc:
        raise ValueError(f"unknown vehicle profile '{name}', choose from {list(PROFILES)}") from exc
