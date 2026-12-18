"""Collision checking.

Two layers:
* ``in_collision`` — exact oriented-rectangle vs convex-polygon test using the
  separating axis theorem, vectorised over many poses (used inside planners).
* ``clearance`` — exact minimum distance with shapely (used for metrics and the
  final validation of every plan / executed trajectory).
A distance field (EDT) over an occupancy grid is provided for heuristics and
optimisation corridors.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy import ndimage
from shapely.geometry import Polygon, box
from shapely.ops import unary_union

from ..vehicle.params import VehicleParams
from .footprint import footprint_corners, footprint_polygon


def _edge_normals(poly: np.ndarray) -> np.ndarray:
    e = np.roll(poly, -1, axis=0) - poly
    n = np.column_stack([-e[:, 1], e[:, 0]])
    return n / np.linalg.norm(n, axis=1, keepdims=True)


@dataclass
class _Obstacle:
    verts: np.ndarray       # (k,2) convex, CCW
    normals: np.ndarray     # (k,2)
    proj_min: np.ndarray    # obstacle projection on its own normals
    proj_max: np.ndarray
    aabb: tuple[float, float, float, float]


class CollisionChecker:
    def __init__(self, obstacles: list[np.ndarray], bounds: tuple[float, float, float, float],
                 vehicle: VehicleParams, margin: float = 0.0, grid_res: float = 0.1):
        self.vehicle = vehicle
        self.margin = margin
        self.bounds = bounds
        self.grid_res = grid_res
        self._obs: list[_Obstacle] = []
        self.polygons: list[Polygon] = []
        self._union = None
        for o in obstacles:
            self.add_obstacle(o, rebuild=False)
        self._build_grid()

    # ------------------------------------------------------------------ setup
    def add_obstacle(self, verts: np.ndarray, rebuild: bool = True) -> None:
        poly = Polygon(verts)
        if not poly.is_valid or poly.area <= 0:
            raise ValueError("obstacle polygon is invalid")
        if abs(poly.convex_hull.area - poly.area) > 1e-9:
            raise ValueError("obstacles must be convex")
        v = np.asarray(poly.exterior.coords)[:-1]
        if not poly.exterior.is_ccw:
            v = v[::-1].copy()
        nrm = _edge_normals(v)
        proj = v @ nrm.T
        self._obs.append(_Obstacle(v, nrm, proj.min(0), proj.max(0),
                                   (v[:, 0].min(), v[:, 1].min(), v[:, 0].max(), v[:, 1].max())))
        self.polygons.append(Polygon(v))
        self._union = unary_union(self.polygons) if self.polygons else None
        if rebuild:
            self._build_grid()

    def _build_grid(self) -> None:
        xmin, ymin, xmax, ymax = self.bounds
        r = self.grid_res
        nx = int(np.ceil((xmax - xmin) / r)) + 1
        ny = int(np.ceil((ymax - ymin) / r)) + 1
        xs = xmin + np.arange(nx) * r
        ys = ymin + np.arange(ny) * r
        X, Y = np.meshgrid(xs, ys, indexing="ij")
        occ = np.zeros((nx, ny), bool)
        pts = np.column_stack([X.ravel(), Y.ravel()])
        for o in self._obs:
            inside = np.all((pts @ o.normals.T) <= o.proj_max + 1e-12, axis=1)
            occ |= inside.reshape(nx, ny)
        self.occupancy = occ
        self.grid_x, self.grid_y = xs, ys
        # distance (m) from each free cell centre to the nearest occupied cell or map border
        free = ~occ
        free_padded = np.pad(free, 1, constant_values=False)
        self.distance = ndimage.distance_transform_edt(free_padded)[1:-1, 1:-1] * r

    # ---------------------------------------------------------------- queries
    def in_collision(self, poses: np.ndarray, margin: float | None = None) -> np.ndarray:
        """Exact test for a batch of rear-axle poses (N,3). Returns bool (N,)."""
        m = self.margin if margin is None else margin
        poses = np.atleast_2d(np.asarray(poses, float))
        corners = footprint_corners(poses, self.vehicle, m)        # (N,4,2)
        hit = np.zeros(len(poses), bool)
        xmin, ymin, xmax, ymax = self.bounds
        hit |= (corners[..., 0].min(1) < xmin) | (corners[..., 0].max(1) > xmax)
        hit |= (corners[..., 1].min(1) < ymin) | (corners[..., 1].max(1) > ymax)
        cmin = corners.min(1)
        cmax = corners.max(1)
        c, s = np.cos(poses[:, 2]), np.sin(poses[:, 2])
        car_axes = np.stack([np.stack([c, s], -1), np.stack([-s, c], -1)], 1)  # (N,2,2)
        car_proj = np.einsum("nkd,nad->nka", corners, car_axes)              # (N,4,2)
        car_pmin, car_pmax = car_proj.min(1), car_proj.max(1)
        for o in self._obs:
            cand = (~hit) & (cmax[:, 0] >= o.aabb[0]) & (cmin[:, 0] <= o.aabb[2]) \
                & (cmax[:, 1] >= o.aabb[1]) & (cmin[:, 1] <= o.aabb[3])
            if not cand.any():
                continue
            idx = np.flatnonzero(cand)
            # axes of the obstacle
            pc = np.einsum("nkd,ad->nka", corners[idx], o.normals)          # (n,4,k)
            sep = (pc.max(1) < o.proj_min - 1e-12) | (pc.min(1) > o.proj_max + 1e-12)
            separated = sep.any(1)
            # axes of the car
            po = np.einsum("kd,nad->nka", o.verts, car_axes[idx])          # (n,k,2)
            sep2 = (po.max(1) < car_pmin[idx] - 1e-12) | (po.min(1) > car_pmax[idx] + 1e-12)
            separated |= sep2.any(1)
            hit[idx[~separated]] = True
        return hit

    def path_in_collision(self, poses: np.ndarray, margin: float | None = None) -> tuple[bool, int]:
        hit = self.in_collision(poses, margin)
        if hit.any():
            return True, int(np.argmax(hit))
        return False, -1

    def clearance(self, pose) -> float:
        """Exact distance (m) from the (un-inflated) footprint to obstacles and map border.
        Negative values are reported as 0 for overlaps."""
        fp = footprint_polygon(pose, self.vehicle, 0.0)
        xmin, ymin, xmax, ymax = self.bounds
        d_border = min(fp.bounds[0] - xmin, fp.bounds[1] - ymin, xmax - fp.bounds[2], ymax - fp.bounds[3])
        d_obs = fp.distance(self._union) if self._union is not None else np.inf
        return float(max(min(d_obs, d_border), 0.0))

    def clearances(self, poses: np.ndarray) -> np.ndarray:
        return np.array([self.clearance(p) for p in np.atleast_2d(poses)])

    def distance_at(self, xy: np.ndarray) -> np.ndarray:
        """Bilinear-free nearest-cell lookup of the obstacle distance field."""
        xy = np.atleast_2d(xy)
        i = np.clip(np.round((xy[:, 0] - self.bounds[0]) / self.grid_res).astype(int), 0, len(self.grid_x) - 1)
        j = np.clip(np.round((xy[:, 1] - self.bounds[1]) / self.grid_res).astype(int), 0, len(self.grid_y) - 1)
        return self.distance[i, j]

    def free_space_polygon(self):
        xmin, ymin, xmax, ymax = self.bounds
        return box(xmin, ymin, xmax, ymax).difference(self._union) if self._union else box(xmin, ymin, xmax, ymax)
