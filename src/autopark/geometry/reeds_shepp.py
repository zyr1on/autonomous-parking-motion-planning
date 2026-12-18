"""Reeds-Shepp shortest paths for a car that drives forwards and backwards
with bounded curvature (Reeds & Shepp, 1990).

The query is normalised to the start frame and scaled by the minimum turning
radius. Candidate words are generated from the five base families (CSC, CCC,
CCCC, CCSC, CCSCC) using the time-flip, reflection and backwards symmetries,
following the formulation used in Reeds & Shepp (1990) and the closed forms
popularised by the OMPL implementation. Every candidate is verified by forward
integration and discarded if it does not reach the goal, so an incorrect
closed form can only cost optimality, never correctness.

A path is a list of (letter, length) with letter in {L, S, R}; lengths are in
metres and signed (negative = reverse).
"""
from __future__ import annotations

from dataclasses import dataclass
from math import acos, asin, atan2, cos, hypot, pi, sin, sqrt

import numpy as np

from .angles import wrap_to_pi
from .path import Path, integrate_arc

_EPS = 1e-10
_HALF_PI = pi / 2


_TWO_PI = 2.0 * pi


def _m(a: float) -> float:
    """Wrap to [-pi, pi) (scalar, fast)."""
    return (a + pi) % _TWO_PI - pi


def _polar(x: float, y: float) -> tuple[float, float]:
    return hypot(x, y), atan2(y, x)


def _tau_omega(u, v, xi, eta, phi):
    delta = _m(u - v)
    A = sin(u) - sin(delta)
    B = cos(u) - cos(delta) - 1.0
    t1 = atan2(eta * A - xi * B, xi * A + eta * B)
    t2 = 2.0 * (cos(delta) - cos(v) - cos(u)) + 3.0
    tau = _m(t1 + pi) if t2 < 0 else _m(t1)
    omega = _m(tau - u + v - phi)
    return tau, omega


# --------------------------------------------------------------- base forms
def _LpSpLp(x, y, phi):
    u, t = _polar(x - sin(phi), y - 1.0 + cos(phi))
    if t >= -_EPS:
        v = _m(phi - t)
        if v >= -_EPS:
            return t, u, v
    return None


def _LpSpRp(x, y, phi):
    u1, t1 = _polar(x + sin(phi), y - 1.0 - cos(phi))
    u1 = u1 * u1
    if u1 >= 4.0:
        u = sqrt(u1 - 4.0)
        theta = atan2(2.0, u)
        t = _m(t1 + theta)
        v = _m(t - phi)
        if t >= -_EPS and v >= -_EPS:
            return t, u, v
    return None


def _LpRmL(x, y, phi):
    xi, eta = x - sin(phi), y - 1.0 + cos(phi)
    u1, theta = _polar(xi, eta)
    if u1 <= 4.0:
        u = -2.0 * asin(0.25 * u1)
        t = _m(theta + 0.5 * u + pi)
        v = _m(phi - t + u)
        if t >= -_EPS and u <= _EPS:
            return t, u, v
    return None


def _LpRupLumRm(x, y, phi):
    xi, eta = x + sin(phi), y - 1.0 - cos(phi)
    rho = 0.25 * (2.0 + sqrt(xi * xi + eta * eta))
    if rho <= 1.0:
        u = acos(rho)
        t, v = _tau_omega(u, -u, xi, eta, phi)
        if t >= -_EPS and v <= _EPS:
            return t, u, v
    return None


def _LpRumLumRp(x, y, phi):
    xi, eta = x + sin(phi), y - 1.0 - cos(phi)
    rho = (20.0 - xi * xi - eta * eta) / 16.0
    if 0.0 <= rho <= 1.0:
        u = -acos(rho)
        if u >= -_HALF_PI:
            t, v = _tau_omega(u, u, xi, eta, phi)
            if t >= -_EPS and v >= -_EPS:
                return t, u, v
    return None


def _LpRmSmLm(x, y, phi):
    xi, eta = x - sin(phi), y - 1.0 + cos(phi)
    rho, theta = _polar(xi, eta)
    if rho >= 2.0:
        r = sqrt(rho * rho - 4.0)
        u = 2.0 - r
        t = _m(theta + atan2(r, -2.0))
        v = _m(phi - _HALF_PI - t)
        if t >= -_EPS and u <= _EPS and v <= _EPS:
            return t, u, v
    return None


def _LpRmSmRm(x, y, phi):
    xi, eta = x + sin(phi), y - 1.0 - cos(phi)
    rho, theta = _polar(-eta, xi)
    if rho >= 2.0:
        t = theta
        u = 2.0 - rho
        v = _m(t + _HALF_PI - phi)
        if t >= -_EPS and u <= _EPS and v <= _EPS:
            return t, u, v
    return None


def _LpRmSLmRp(x, y, phi):
    xi, eta = x + sin(phi), y - 1.0 - cos(phi)
    rho, _ = _polar(xi, eta)
    if rho >= 2.0:
        u = 4.0 - sqrt(rho * rho - 4.0)
        if u <= _EPS:
            t = _m(atan2((4.0 - u) * xi - 2.0 * eta, -2.0 * xi + (u - 4.0) * eta))
            v = _m(t - phi)
            if t >= -_EPS and v >= -_EPS:
                return t, u, v
    return None


def _swap(word: str) -> str:
    return word.translate(str.maketrans("LR", "RL"))


def _candidates(x: float, y: float, phi: float) -> list[list[tuple[str, float]]]:
    """All candidate words (normalised lengths) for goal (x, y, phi) in unit-radius units."""
    out: list[list[tuple[str, float]]] = []
    xb = x * cos(phi) + y * sin(phi)
    yb = x * sin(phi) - y * cos(phi)

    def add(word, lens):
        out.append(list(zip(word, lens)))

    def sym4(fn, word, mk, backwards=False):
        """Apply time-flip / reflection (and optional backwards) symmetries."""
        bx, by = (xb, yb) if backwards else (x, y)
        variants = [((bx, by, phi), word, 1.0), ((-bx, by, -phi), word, -1.0),
                    ((bx, -by, -phi), _swap(word), 1.0), ((-bx, -by, phi), _swap(word), -1.0)]
        for args, w, sgn in variants:
            r = fn(*args)
            if r is not None:
                lens = [sgn * l for l in mk(*r)]
                if backwards:
                    w, lens = w[::-1], lens[::-1]
                add(w, lens)

    # CSC
    sym4(_LpSpLp, "LSL", lambda t, u, v: (t, u, v))
    sym4(_LpSpRp, "LSR", lambda t, u, v: (t, u, v))
    # CCC
    sym4(_LpRmL, "LRL", lambda t, u, v: (t, u, v))
    sym4(_LpRmL, "LRL", lambda t, u, v: (t, u, v), backwards=True)
    # CCCC
    sym4(_LpRupLumRm, "LRLR", lambda t, u, v: (t, u, -u, v))
    sym4(_LpRumLumRp, "LRLR", lambda t, u, v: (t, u, u, v))
    # CCSC
    sym4(_LpRmSmLm, "LRSL", lambda t, u, v: (t, -_HALF_PI, u, v))
    sym4(_LpRmSmRm, "LRSR", lambda t, u, v: (t, -_HALF_PI, u, v))
    sym4(_LpRmSmLm, "LRSL", lambda t, u, v: (t, -_HALF_PI, u, v), backwards=True)
    sym4(_LpRmSmRm, "LRSR", lambda t, u, v: (t, -_HALF_PI, u, v), backwards=True)
    # CCSCC
    sym4(_LpRmSLmRp, "LRSLR", lambda t, u, v: (t, -_HALF_PI, u, -_HALF_PI, v))
    return out


@dataclass
class RSPath:
    segments: list[tuple[str, float]]     # metres, signed
    radius: float

    @property
    def length(self) -> float:
        return float(sum(abs(l) for _, l in self.segments))

    @property
    def n_cusps(self) -> int:
        signs = [np.sign(l) for _, l in self.segments if abs(l) > 1e-9]
        return int(sum(1 for a, b in zip(signs, signs[1:]) if a != b))

    def end_pose(self, start) -> np.ndarray:
        x, y, th = (float(a) for a in start)
        for letter, l in self.segments:
            if letter == "S":
                x += l * cos(th)
                y += l * sin(th)
            else:
                k = (1.0 if letter == "L" else -1.0) / self.radius
                th2 = th + k * l
                x += (sin(th2) - sin(th)) / k
                y -= (cos(th2) - cos(th)) / k
                th = th2
        return np.array([x, y, _m(th)])

    def sample(self, start, step: float = 0.05) -> Path:
        x, y, th = start
        parts = []
        for letter, l in self.segments:
            if abs(l) < 1e-9:
                continue
            k = {"L": 1.0, "R": -1.0, "S": 0.0}[letter] / self.radius
            xs, ys, ths = integrate_arc(x, y, th, k, l, step)
            g = 1 if l > 0 else -1
            parts.append(Path(xs, ys, ths, np.full(len(xs), g), np.full(len(xs), k)))
            x, y, th = xs[-1], ys[-1], ths[-1]
        if not parts:
            return Path([start[0]], [start[1]], [start[2]], [1], [0.0])
        p = Path.concatenate(parts)
        p.yaw = wrap_to_pi(p.yaw)
        return p


def _to_local(start, goal):
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    c, s = cos(start[2]), sin(start[2])
    return c * dx + s * dy, -s * dx + c * dy, _m(goal[2] - start[2])


def all_paths(start, goal, radius: float, tol: float = 1e-6) -> list[RSPath]:
    """All verified candidate paths, sorted by length (duplicates removed)."""
    x, y, phi = _to_local(start, goal)
    cands = _candidates(x / radius, y / radius, phi)
    seen, out = set(), []
    goal = np.asarray(goal, float)
    for c in cands:
        segs = [(w, l * radius) for w, l in c if abs(l) > 1e-10]
        key = tuple((w, round(l, 6)) for w, l in segs)
        if key in seen:
            continue
        seen.add(key)
        p = RSPath(segs, radius)
        e = p.end_pose(start)
        if hypot(e[0] - goal[0], e[1] - goal[1]) < tol * max(1.0, radius) and abs(_m(e[2] - goal[2])) < tol:
            out.append(p)
    out.sort(key=lambda p: p.length)
    return out


def shortest_path(start, goal, radius: float) -> RSPath | None:
    ps = all_paths(start, goal, radius)
    return ps[0] if ps else None


def distance(start, goal, radius: float) -> float:
    p = shortest_path(start, goal, radius)
    return p.length if p is not None else float("inf")
