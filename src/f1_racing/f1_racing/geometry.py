"""
geometry.py — Shared geometry helpers for path curvature and arc-length.

Used by both racing_line.py and velocity_profiler.py to avoid duplicating
the Menger curvature formula.
"""

from __future__ import annotations

import numpy as np


def menger_curvature(a: np.ndarray, b: np.ndarray, c: np.ndarray) -> float:
    """
    Menger curvature at point *b* given consecutive points a, b, c.

    κ = 4 · Area(triangle) / (|AB| · |BC| · |CA|)
    """
    ab = np.linalg.norm(b - a)
    bc = np.linalg.norm(c - b)
    ca = np.linalg.norm(a - c)
    denom = ab * bc * ca
    if denom < 1e-10:
        return 0.0
    cross = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])
    area = 0.5 * abs(cross)
    return 4.0 * area / denom


def menger_curvatures(points: np.ndarray) -> np.ndarray:
    """
    Menger curvature at every waypoint of a path.

    Interior points use three consecutive neighbours. Endpoint curvatures
    are copied from their nearest interior neighbour.
    """
    n = len(points)
    kappa = np.zeros(n)
    for i in range(1, n - 1):
        kappa[i] = menger_curvature(points[i - 1], points[i], points[i + 1])
    kappa[0] = kappa[1]
    kappa[-1] = kappa[-2]
    return kappa


def arc_lengths(points: np.ndarray) -> np.ndarray:
    """Cumulative arc length along the path (metres). Shape: (N,)."""
    diffs = np.diff(points, axis=0)
    seg_len = np.linalg.norm(diffs, axis=1)
    return np.concatenate([[0.0], np.cumsum(seg_len)])


def segment_lengths(points: np.ndarray) -> np.ndarray:
    """Length of each segment ds[i] = |p[i+1] - p[i]|. Shape: (N-1,)."""
    return np.linalg.norm(np.diff(points, axis=0), axis=1)
