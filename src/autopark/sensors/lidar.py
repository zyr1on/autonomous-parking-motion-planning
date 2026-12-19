"""Planar 2D lidar and a minimal obstacle mapper.

The lidar casts ``n_beams`` rays from the vehicle centre against the edges of
the TRUE world (obstacles + map border) and returns noisy ranges. The mapper
compares hit points with the vehicle's KNOWN map: points farther than
``unexplained_tol`` from every known obstacle/border are clustered, and each
cluster (>= ``min_points``) becomes a new convex obstacle (convex hull of the
points, buffered by ``inflate``). Only the visible surface of an object is
observed, so the inferred shape is approximate; the buffer covers part of the
unseen depth. This is a deliberately simple perception model - localisation
and object tracking are out of scope.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import shapely
from shapely.geometry import MultiPoint

from ..vehicle.params import VehicleParams


@dataclass
class LidarConfig:
    n_beams: int = 180
    max_range: float = 12.0          # [m]
    range_std: float = 0.02          # [m] Gaussian range noise
    dropout: float = 0.0             # probability that a beam returns nothing (sensor degradation)
    rate_hz: float = 10.0
    unexplained_tol: float = 0.12    # [m]
    cluster_dist: float = 0.6        # [m]
    min_points: int = 3
    inflate: float = 0.15            # [m]


def _segments(polys, bounds):
    segs = []
    for p in polys:
        p = np.asarray(p.exterior.coords)[:-1] if hasattr(p, "exterior") else np.asarray(p)
        segs.append(np.stack([p, np.roll(p, -1, axis=0)], 1))
    x0, y0, x1, y1 = bounds
    b = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
    segs.append(np.stack([b, np.roll(b, -1, axis=0)], 1))
    return np.concatenate(segs, 0)          # (m, 2, 2)


class Lidar2D:
    def __init__(self, vehicle: VehicleParams, cfg: LidarConfig | None = None):
        self.cfg = cfg or LidarConfig()
        self.v = vehicle
        self.angles = np.linspace(-np.pi, np.pi, self.cfg.n_beams, endpoint=False)

    def origin(self, pose) -> np.ndarray:
        d = self.v.length / 2 - self.v.rear_overhang          # geometric centre (roof mount)
        return np.array([pose[0] + d * np.cos(pose[2]), pose[1] + d * np.sin(pose[2])])

    def scan(self, pose, polygons, bounds, rng: np.random.Generator | None = None):
        """Return (ranges[n], hit_points[k,2]) - hit points only for beams that hit something."""
        o = self.origin(pose)
        th = self.angles + pose[2]
        dvec = np.column_stack([np.cos(th), np.sin(th)])            # (n,2)
        S = _segments(polygons, bounds)
        p, q = S[:, 0], S[:, 1]
        e = q - p                                                    # (m,2)
        # solve o + t d = p + u e  ->  t, u
        denom = dvec[:, None, 0] * e[None, :, 1] - dvec[:, None, 1] * e[None, :, 0]   # (n,m)
        w = p[None, :, :] - o[None, None, :]
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (w[..., 0] * e[None, :, 1] - w[..., 1] * e[None, :, 0]) / denom
            u = (w[..., 0] * dvec[:, None, 1] - w[..., 1] * dvec[:, None, 0]) / denom
        valid = (np.abs(denom) > 1e-12) & (t > 1e-6) & (u >= 0) & (u <= 1)
        t = np.where(valid, t, np.inf).min(1)
        hit = t <= self.cfg.max_range
        if rng is not None and self.cfg.dropout > 0:
            hit &= rng.random(hit.shape) >= self.cfg.dropout     # lost returns
        if rng is not None and self.cfg.range_std > 0:
            t = t + rng.normal(0, self.cfg.range_std, t.shape)
        r = np.where(hit, t, np.inf)
        pts = o + dvec[hit] * r[hit, None]
        return r, pts


class ObstacleMapper:
    """Turns unexplained lidar returns into new convex obstacles of the known map."""

    def __init__(self, cfg: LidarConfig | None = None):
        self.cfg = cfg or LidarConfig()

    def unexplained(self, pts: np.ndarray, known) -> np.ndarray:
        if len(pts) == 0:
            return pts
        x0, y0, x1, y1 = known.bounds
        d_border = np.minimum.reduce([pts[:, 0] - x0, x1 - pts[:, 0], pts[:, 1] - y0, y1 - pts[:, 1]])
        if known._union is not None:
            d_obs = shapely.distance(known._union, shapely.points(pts))
        else:
            d_obs = np.full(len(pts), np.inf)
        return pts[(np.minimum(d_obs, np.abs(d_border)) > self.cfg.unexplained_tol)]

    def clusters(self, pts: np.ndarray) -> list[np.ndarray]:
        out, left = [], list(range(len(pts)))
        while left:
            seed = [left.pop(0)]
            k = 0
            while k < len(seed):
                i = seed[k]
                near = [j for j in left if np.hypot(*(pts[i] - pts[j])) <= self.cfg.cluster_dist]
                for j in near:
                    left.remove(j)
                seed += near
                k += 1
            if len(seed) >= self.cfg.min_points:
                out.append(pts[seed])
        return out

    def polygons(self, pts: np.ndarray, known) -> list[np.ndarray]:
        polys = []
        for c in self.clusters(self.unexplained(pts, known)):
            hull = MultiPoint([tuple(p) for p in c]).convex_hull.buffer(self.cfg.inflate, quad_segs=2).convex_hull
            v = np.asarray(hull.exterior.coords)[:-1]
            polys.append(v)
        return polys
