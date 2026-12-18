"""Motion-primitive generation for a state lattice (Pivtoraiko & Kelly style).

Lattice states are (i, j, h): grid indices at resolution ``res`` and one of 16
headings aligned with grid directions (0, atan(1/2), 45 deg, atan(2), 90 deg, ...),
so straight primitives end exactly on lattice points.

Turning primitives are cubic polynomial curvature spirals
kappa(s) = cubic through (0, 0), (sf/3, k1), (2sf/3, k2), (sf, 0)
whose parameters (k1, k2, sf) are found with a boundary-value solve so that the
spiral ends exactly on a lattice state (Kelly & Nagy-style parametrisation).
Curvature is zero at both ends, so consecutive primitives join with continuous
curvature. Reverse primitives are the time reversal of forward primitives.
"""
from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass
from pathlib import Path as FsPath

import numpy as np
from scipy.optimize import least_squares

DIRS = [(1, 0), (2, 1), (1, 1), (1, 2), (0, 1), (-1, 2), (-1, 1), (-2, 1),
        (-1, 0), (-2, -1), (-1, -1), (-1, -2), (0, -1), (1, -2), (1, -1), (2, -1)]
HEADINGS = np.array([np.arctan2(dy, dx) for dx, dy in DIRS])
N_H = len(DIRS)
DATA_DIR = FsPath(__file__).resolve().parent / "data"


def heading_index(yaw: float) -> int:
    d = np.abs(np.angle(np.exp(1j * (HEADINGS - yaw))))
    return int(np.argmin(d))


def _spiral(params, th0, n=61):
    k1, k2, sf = params
    s = np.linspace(0.0, sf, n)
    # cubic through 4 equally spaced knots (Lagrange form)
    S = np.array([0.0, sf / 3, 2 * sf / 3, sf])
    K = np.array([0.0, k1, k2, 0.0])
    coef = np.polyfit(S, K, 3)
    kap = np.polyval(coef, s)
    icoef = np.polyint(coef)
    th = th0 + np.polyval(icoef, s)
    ds = s[1] - s[0]
    c, si = np.cos(th), np.sin(th)
    # cumulative trapezoid integration
    x = np.concatenate([[0.0], np.cumsum((c[1:] + c[:-1]) * ds / 2)])
    y = np.concatenate([[0.0], np.cumsum((si[1:] + si[:-1]) * ds / 2)])
    return x, y, th, kap


def solve_spiral(th0, goal_xy, th1, kmax):
    dth = np.angle(np.exp(1j * (th1 - th0)))
    chord = float(np.hypot(*goal_xy))

    def res(p):
        x, y, th, _ = _spiral(p, th0)
        return [x[-1] - goal_xy[0], y[-1] - goal_xy[1], np.angle(np.exp(1j * (th[-1] - th1)))]

    best = None
    for kscale in (1.0, 1.5, 0.7):
        p0 = [kscale * 1.5 * dth / chord, kscale * 1.5 * dth / chord, chord * 1.05]
        try:
            sol = least_squares(res, p0, bounds=([-5, -5, 0.05], [5, 5, 4 * chord]), xtol=1e-12, ftol=1e-12)
        except ValueError:
            continue
        if np.max(np.abs(sol.fun)) < 1e-6:
            x, y, th, kap = _spiral(sol.x, th0, n=121)
            if np.max(np.abs(kap)) <= kmax:
                if best is None or sol.x[2] < best[0][2]:
                    best = (sol.x, x, y, th, kap)
    return best


@dataclass
class Primitive:
    h0: int
    h1: int
    di: int
    dj: int
    gear: int
    length: float
    samples: np.ndarray       # (n, 4): dx, dy, yaw, kappa (relative position, absolute yaw)

    def to_dict(self):
        return {"h0": self.h0, "h1": self.h1, "di": self.di, "dj": self.dj, "gear": self.gear,
                "length": self.length, "samples": np.round(self.samples, 6).tolist()}


def _resample(x, y, th, kap, step=0.1):
    s = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))])
    n = max(int(np.ceil(s[-1] / step)), 1)
    q = np.linspace(0, s[-1], n + 1)
    return np.column_stack([np.interp(q, s, x), np.interp(q, s, y), np.interp(q, s, th), np.interp(q, s, kap)])


def generate(res: float, kmax: float, max_dist: float = 7.0, per_heading_pair: int = 2) -> list[Primitive]:
    """Primitives for headings 0..3 are solved; the rest follow by exact 90 deg rotations."""
    base: list[Primitive] = []
    k_lim = kmax * 0.98
    fwd = base
    for h0 in range(4):
        th0 = HEADINGS[h0]
        u = np.array([np.cos(th0), np.sin(th0)])
        dx, dy = DIRS[h0]
        step_len = res * np.hypot(dx, dy)
        for m in sorted({1, max(1, int(round(0.5 / step_len))), max(1, int(round(1.5 / step_len)))}):
            L = m * step_len
            s = np.linspace(0, L, max(int(np.ceil(L / 0.1)), 1) + 1)
            smp = np.column_stack([s * u[0], s * u[1], np.full_like(s, th0), np.zeros_like(s)])
            fwd.append(Primitive(h0, h0, m * dx, m * dy, 1, float(L), smp))
        rng = int(np.ceil(max_dist / res))
        for dh in (-2, -1, 1, 2):
            h1 = (h0 + dh) % N_H
            th1 = th0 + np.angle(np.exp(1j * (HEADINGS[h1] - th0)))
            min_arc = abs(th1 - th0) / k_lim
            cands = []
            for i in range(-rng, rng + 1):
                for j in range(-rng, rng + 1):
                    p = np.array([i * res, j * res])
                    d = np.hypot(*p)
                    if d < 0.8 * min_arc or d > max_dist or p @ u <= 0.3:
                        continue
                    # lateral offset must have the turning sign
                    lat = -p[0] * u[1] + p[1] * u[0]
                    if np.sign(lat) != np.sign(dh) or abs(lat) < 1e-9:
                        continue
                    cands.append((d, i, j))
            cands.sort()
            found = 0
            for d, i, j in cands:
                sol = solve_spiral(th0, (i * res, j * res), th1, k_lim)
                if sol is None:
                    continue
                params, x, y, th, kap = sol
                smp = _resample(x, y, th, kap)
                fwd.append(Primitive(h0, h1, i, j, 1, float(params[2]), smp))
                found += 1
                if found >= per_heading_pair:
                    break
    fwd = []
    for q in range(4):                      # rotate by q * 90 deg: (x, y) -> (-y, x)
        c, s_ = np.cos(q * np.pi / 2), np.sin(q * np.pi / 2)
        for p in base:
            di, dj = p.di, p.dj
            for _ in range(q):
                di, dj = -dj, di
            smp = p.samples.copy()
            smp[:, 0] = c * p.samples[:, 0] - s_ * p.samples[:, 1]
            smp[:, 1] = s_ * p.samples[:, 0] + c * p.samples[:, 1]
            smp[:, 2] = p.samples[:, 2] + q * np.pi / 2
            fwd.append(Primitive((p.h0 + 4 * q) % N_H, (p.h1 + 4 * q) % N_H, di, dj, 1, p.length, smp))
    rev = []
    for p in fwd:
        smp = p.samples[::-1].copy()
        smp[:, 0] -= p.samples[-1, 0]
        smp[:, 1] -= p.samples[-1, 1]
        rev.append(Primitive(p.h1, p.h0, -p.di, -p.dj, -1, p.length, smp))
    return fwd + rev


def load_or_generate(res: float, kmax: float) -> list[Primitive]:
    tag = hashlib.sha1(f"{res:.4f}_{kmax:.6f}_v2".encode()).hexdigest()[:10]
    f = DATA_DIR / f"lattice_{tag}.json"
    if f.exists():
        raw = json.loads(f.read_text())
        return [Primitive(d["h0"], d["h1"], d["di"], d["dj"], d["gear"], d["length"], np.array(d["samples"]))
                for d in raw["primitives"]]
    prims = generate(res, kmax)
    DATA_DIR.mkdir(parents=True, exist_ok=True)
    f.write_text(json.dumps({"res": res, "kmax": kmax, "primitives": [p.to_dict() for p in prims]}))
    return prims
