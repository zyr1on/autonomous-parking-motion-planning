"""Angle helpers."""
from __future__ import annotations

import numpy as np

TWO_PI = 2.0 * np.pi


def wrap_to_pi(a):
    """Wrap angle(s) to (-pi, pi]."""
    w = (np.asarray(a) + np.pi) % TWO_PI - np.pi
    w = np.where(w == -np.pi, np.pi, w)
    return float(w) if np.ndim(w) == 0 else w


def mod2pi(a: float) -> float:
    """Map angle to [0, 2*pi)."""
    return float(a % TWO_PI)
