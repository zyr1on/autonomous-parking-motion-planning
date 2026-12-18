"""Dubins shortest paths (forward motion only; Dubins, 1957).

Closed forms follow the standard (alpha, beta, d) parametrisation of the six
words LSL, RSR, LSR, RSL, RLR, LRL. As for Reeds-Shepp, each candidate is
verified by forward integration.
"""
from __future__ import annotations

from math import acos, atan2, cos, hypot, pi, sin, sqrt

import numpy as np

from .angles import mod2pi, wrap_to_pi
from .reeds_shepp import RSPath


def _words(alpha, beta, d):
    sa, sb, ca, cb = sin(alpha), sin(beta), cos(alpha), cos(beta)
    cab = cos(alpha - beta)
    res = {}
    p2 = 2 + d * d - 2 * cab + 2 * d * (sa - sb)
    if p2 >= 0:
        tmp = atan2(cb - ca, d + sa - sb)
        res["LSL"] = (mod2pi(-alpha + tmp), sqrt(p2), mod2pi(beta - tmp))
    p2 = 2 + d * d - 2 * cab + 2 * d * (sb - sa)
    if p2 >= 0:
        tmp = atan2(ca - cb, d - sa + sb)
        res["RSR"] = (mod2pi(alpha - tmp), sqrt(p2), mod2pi(-beta + tmp))
    p2 = -2 + d * d + 2 * cab + 2 * d * (sa + sb)
    if p2 >= 0:
        p = sqrt(p2)
        tmp = atan2(-ca - cb, d + sa + sb) - atan2(-2.0, p)
        res["LSR"] = (mod2pi(-alpha + tmp), p, mod2pi(-mod2pi(beta) + tmp))
    p2 = -2 + d * d + 2 * cab - 2 * d * (sa + sb)
    if p2 >= 0:
        p = sqrt(p2)
        tmp = atan2(ca + cb, d - sa - sb) - atan2(2.0, p)
        res["RSL"] = (mod2pi(alpha - tmp), p, mod2pi(beta - tmp))
    tmp = (6.0 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8.0
    if abs(tmp) <= 1:
        p = mod2pi(2 * pi - acos(tmp))
        t = mod2pi(alpha - atan2(ca - cb, d - sa + sb) + p / 2.0)
        res["RLR"] = (t, p, mod2pi(alpha - beta - t + p))
    tmp = (6.0 - d * d + 2 * cab + 2 * d * (sb - sa)) / 8.0
    if abs(tmp) <= 1:
        p = mod2pi(2 * pi - acos(tmp))
        t = mod2pi(-alpha - atan2(ca - cb, d + sa - sb) + p / 2.0)
        res["LRL"] = (t, p, mod2pi(mod2pi(beta) - alpha - t + p))
    return res


def all_paths(start, goal, radius: float, tol: float = 1e-6) -> list[RSPath]:
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    D = hypot(dx, dy) / radius
    th = atan2(dy, dx) if D > 1e-12 else 0.0
    alpha = mod2pi(start[2] - th)
    beta = mod2pi(goal[2] - th)
    out = []
    for w, (t, p, q) in _words(alpha, beta, D).items():
        lens = [t * radius, p * radius, q * radius]
        segs = [(c, l) for c, l in zip(w, lens) if l > 1e-10]
        path = RSPath(segs, radius)
        e = path.end_pose(start)
        if hypot(e[0] - goal[0], e[1] - goal[1]) < tol * max(1.0, radius) and \
                abs(wrap_to_pi(e[2] - goal[2])) < tol:
            out.append(path)
    out.sort(key=lambda p: p.length)
    return out


def shortest_path(start, goal, radius: float) -> RSPath | None:
    ps = all_paths(start, goal, radius)
    return ps[0] if ps else None
