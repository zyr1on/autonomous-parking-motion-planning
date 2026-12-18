"""Vehicle footprint (oriented rectangle) helpers."""
from __future__ import annotations

import numpy as np
from shapely.geometry import Polygon

from ..vehicle.params import VehicleParams


def local_rectangle(p: VehicleParams, margin: float = 0.0) -> np.ndarray:
    """Rectangle corners in the rear-axle frame (CCW), inflated by margin."""
    xr = -p.rear_overhang - margin
    xf = p.wheelbase + p.front_overhang + margin
    hw = p.width / 2.0 + margin
    return np.array([[xr, -hw], [xf, -hw], [xf, hw], [xr, hw]])


def footprint_corners(poses: np.ndarray, p: VehicleParams, margin: float = 0.0) -> np.ndarray:
    """World-frame corners for a batch of poses. poses (N,3) -> (N,4,2)."""
    poses = np.atleast_2d(poses)
    loc = local_rectangle(p, margin)
    c, s = np.cos(poses[:, 2]), np.sin(poses[:, 2])
    R = np.stack([np.stack([c, -s], -1), np.stack([s, c], -1)], -2)   # (N,2,2)
    return np.einsum("nij,kj->nki", R, loc) + poses[:, None, :2]


def footprint_polygon(pose, p: VehicleParams, margin: float = 0.0) -> Polygon:
    return Polygon(footprint_corners(np.asarray(pose)[None], p, margin)[0])
