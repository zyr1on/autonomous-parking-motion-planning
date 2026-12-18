"""Matplotlib drawing helpers shared by the live GUI, the GIF renderer and
the report figures."""
from __future__ import annotations

import matplotlib.patches as mpatches
import numpy as np
from matplotlib.collections import LineCollection

from ..collision.footprint import footprint_corners
from ..vehicle.params import VehicleParams

FWD_COLOR = "#1f77b4"      # forward segments
REV_COLOR = "#d62728"      # reverse segments
EXEC_COLOR = "#111111"
OBST_COLOR = "#8c8c8c"
EVENT_COLOR = "#ff7f0e"

# User-facing (Turkish) names of the execution outcomes
TR_OUTCOME = {
    "SUCCESS": "BAŞARILI",
    "COLLISION_DURING_EXECUTION": "ÇARPIŞMA",
    "GOAL_TOLERANCE_NOT_MET": "HEDEF TOLERANSI AŞILDI",
    "TRACKING_DIVERGED": "İZLEME IRAKSADI",
    "PLAN_INVALIDATED": "PLAN GEÇERSİZ (yeniden planlama başarısız)",
    "EXECUTION_TIMEOUT": "YÜRÜTME ZAMAN AŞIMI",
}


def intro_durations(n_edges: int, n_iterates: int) -> tuple[float, float, float]:
    """Wall-clock durations [s] of the planning display shown before execution in
    the 2D GUI and the live 3D view: search tree growth, optimiser iterates (TrajOpt)
    and drawing of the final path. The search itself takes milliseconds to seconds;
    its recorded steps are replayed at a speed a viewer can follow."""
    t_search = min(4.0, 1.5 + n_edges / 2000.0) if n_edges else 0.0
    t_iter = min(3.0, 0.2 * n_iterates)
    return t_search, t_iter, 1.5


def gear_segments(x, y, gear):
    pts = np.column_stack([x, y])
    segs = np.stack([pts[:-1], pts[1:]], axis=1)
    cols = [FWD_COLOR if g > 0 else REV_COLOR for g in gear[1:]]
    return segs, cols


def draw_world(ax, sc, show_goal=True):
    x0, y0, x1, y1 = sc.bounds
    ax.add_patch(mpatches.Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, lw=1.5, ec="k"))
    for lab in sc.labels:
        p = np.asarray(lab["poly"])
        ax.plot(*np.vstack([p, p[:1]]).T, color="#d4b106", lw=1.0, ls="--", zorder=1)
    for o in sc.obstacles:
        ax.add_patch(mpatches.Polygon(o, closed=True, fc=OBST_COLOR, ec="k", lw=0.8, zorder=2))
    if show_goal:
        g = footprint_corners(sc.goal, sc.vehicle)[0]
        ax.add_patch(mpatches.Polygon(g, closed=True, fill=False, ec="#2ca02c", lw=1.5, ls="--", zorder=3))
        ax.annotate("", xy=(sc.goal[0] + np.cos(sc.goal[2]), sc.goal[1] + np.sin(sc.goal[2])),
                    xytext=(sc.goal[0], sc.goal[1]), arrowprops=dict(arrowstyle="->", color="#2ca02c"))
    ax.set_aspect("equal")
    ax.set_xlim(x0 - 0.5, x1 + 0.5)
    ax.set_ylim(y0 - 0.5, y1 + 0.5)


def draw_path(ax, path, lw=2.0, alpha=0.9, zorder=4, cusps=True):
    segs, cols = gear_segments(path.x, path.y, path.gear)
    lc = LineCollection(segs, colors=cols, linewidths=lw, alpha=alpha, zorder=zorder)
    ax.add_collection(lc)
    if cusps:
        idx = np.flatnonzero(np.diff(path.gear) != 0)
        ax.scatter(path.x[idx], path.y[idx], marker="o", s=22, fc="white", ec="k", zorder=zorder + 1)
    return lc


def car_polygons(v: VehicleParams, pose, delta=0.0, margin=0.0) -> list[np.ndarray]:
    """Vertex arrays of the body, the optional margin outline, the four wheels
    (rear left/right, front left/right) and the heading arrow at the front of the
    body, in the order used by ``car_patches``."""
    polys = [footprint_corners(pose, v)[0]]
    if margin > 0:
        polys.append(footprint_corners(pose, v, margin)[0])
    x, y, th = pose
    wl, ww = 0.7, 0.25
    loc = np.array([[-wl / 2, -ww / 2], [wl / 2, -ww / 2], [wl / 2, ww / 2], [-wl / 2, ww / 2]])
    for ax_x, steer in ((0.0, 0.0), (v.wheelbase, delta)):
        a = th + steer
        R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        for side in (-1, 1):
            cx = x + ax_x * np.cos(th) - side * (v.width / 2 - 0.2) * np.sin(th)
            cy = y + ax_x * np.sin(th) + side * (v.width / 2 - 0.2) * np.cos(th)
            polys.append(loc @ R.T + [cx, cy])
    # heading arrow: marks the FRONT of the vehicle (tip just behind the front bumper)
    xf = v.length - v.rear_overhang
    tri = np.array([[xf - 0.15, 0.0], [xf - 1.05, 0.5], [xf - 0.85, 0.0], [xf - 1.05, -0.5]])
    Rb = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    polys.append(tri @ Rb.T + [x, y])
    return polys


def car_patches(v: VehicleParams, pose, delta=0.0, color="#2ca02c", margin=0.0):
    """Body polygon, wheels and optional margin outline for one pose."""
    polys = car_polygons(v, pose, delta, margin)
    patches = [mpatches.Polygon(polys[0], closed=True, fc=color, ec="k", alpha=0.55, zorder=6)]
    k = 1
    if margin > 0:
        patches.append(mpatches.Polygon(polys[1], closed=True, fill=False, ec=color, ls=":", lw=1.0, zorder=6))
        k = 2
    patches += [mpatches.Polygon(p, closed=True, fc="k", zorder=7) for p in polys[k:-1]]
    patches.append(mpatches.Polygon(polys[-1], closed=True, fc="#ffd400", ec="k", lw=0.8, zorder=8))
    return patches


def ghost_footprints(ax, v, poses, every=20, color="#2ca02c"):
    for p in poses[::every]:
        c = footprint_corners(p, v)[0]
        ax.plot(*np.vstack([c, c[:1]]).T, color=color, lw=0.4, alpha=0.5, zorder=3)
