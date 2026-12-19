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
PED_COLOR = "#e377c2"       # moving obstacle (pedestrian)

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
    (rear left/right, front left/right) and the body details (cabin, windows,
    head and tail lights), in the order used by ``car_patches``."""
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
    # body details in the vehicle frame (x forward from the rear axle, y left):
    # they make the FRONT unmistakable also while reversing
    Rb = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    xr, Lb, hw = -v.rear_overhang, v.length, v.width / 2
    xf = xr + Lb

    def box(x0, x1, y0, y1):
        return np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])

    details = [
        box(xr + 0.27 * Lb, xr + 0.77 * Lb, -hw + 0.12, hw - 0.12),                    # cabin (roof)
        np.array([[xr + 0.66 * Lb, -hw + 0.17], [xr + 0.77 * Lb, -hw + 0.27],          # windscreen (front)
                  [xr + 0.77 * Lb, hw - 0.27], [xr + 0.66 * Lb, hw - 0.17]]),
        box(xr + 0.27 * Lb, xr + 0.33 * Lb, -hw + 0.24, hw - 0.24),                    # rear window
        box(xf - 0.13, xf, hw - 0.48, hw - 0.08),                                       # headlight left
        box(xf - 0.13, xf, -hw + 0.08, -hw + 0.48),                                     # headlight right
        box(xr, xr + 0.11, hw - 0.46, hw - 0.08),                                       # tail light left
        box(xr, xr + 0.11, -hw + 0.08, -hw + 0.46),                                     # tail light right
    ]
    polys += [d @ Rb.T + [x, y] for d in details]
    return polys


# face colours of the body details, in the order of car_polygons (after the wheels)
CAR_DETAIL_STYLE = [
    dict(fc="#e8f2e8", ec="k", lw=0.5, alpha=0.9),    # cabin
    dict(fc="#2b4a6f", ec="k", lw=0.5),               # windscreen
    dict(fc="#2b4a6f", ec="k", lw=0.5, alpha=0.7),    # rear window
    dict(fc="#ffe14d", ec="k", lw=0.6),               # headlights
    dict(fc="#ffe14d", ec="k", lw=0.6),
    dict(fc="#d62728", ec="k", lw=0.6),               # tail lights
    dict(fc="#d62728", ec="k", lw=0.6),
]


def car_patches(v: VehicleParams, pose, delta=0.0, color="#2ca02c", margin=0.0):
    """Body, optional margin outline, wheels and body details (cabin, windscreen,
    head/tail lights) for one pose, matching ``car_polygons``."""
    polys = car_polygons(v, pose, delta, margin)
    patches = [mpatches.Polygon(polys[0], closed=True, fc=color, ec="k", alpha=0.75, zorder=6)]
    k = 1
    if margin > 0:
        patches.append(mpatches.Polygon(polys[1], closed=True, fill=False, ec=color, ls=":", lw=1.0, zorder=6))
        k = 2
    nd = len(CAR_DETAIL_STYLE)
    patches += [mpatches.Polygon(p, closed=True, fc="k", zorder=7) for p in polys[k:-nd]]
    patches += [mpatches.Polygon(p, closed=True, zorder=8, **st) for p, st in zip(polys[-nd:], CAR_DETAIL_STYLE)]
    return patches


def ghost_footprints(ax, v, poses, every=20, color="#2ca02c"):
    for p in poses[::every]:
        c = footprint_corners(p, v)[0]
        ax.plot(*np.vstack([c, c[:1]]).T, color=color, lw=0.4, alpha=0.5, zorder=3)
