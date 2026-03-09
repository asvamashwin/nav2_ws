"""
velocity_profiler.py — F1-style 3-pass velocity profile generator.

Algorithm overview (identical to what real motorsport engineering uses)
-----------------------------------------------------------------------
Given a path (sequence of (x, y) waypoints):

Pass 1 – Lateral-g limit per waypoint
    The car is on the edge of losing grip when:
        centripetal acceleration  =  v² * κ  =  a_lat_max
    therefore the maximum speed at corner curvature κ is:
        v_corner = sqrt(a_lat_max / κ)
    On straights (κ ≈ 0) the cap is v_max.

Pass 2 – Forward acceleration sweep  (left → right)
    A car can only accelerate so hard; if the previous waypoint is slower
    than the current cap, the car may not have reached full speed yet:
        v[i] = min(v_cap[i],  sqrt(v[i-1]² + 2 * a_accel * ds))

Pass 3 – Backward braking sweep  (right → left)
    The car must be slow enough at every corner to brake in time:
        v[i] = min(v[i],  sqrt(v[i+1]² + 2 * a_brake * ds))

After the three passes, v[i] is the fastest the car can go at waypoint i
while satisfying lateral grip, acceleration, and braking limits simultaneously.
This is the core idea behind every F1 car's speed profile computation.
"""

from __future__ import annotations

import numpy as np


# ─────────────────────────────────────────────────────────────────────────────
# Low-level geometry helpers
# ─────────────────────────────────────────────────────────────────────────────

def _arc_lengths(points: np.ndarray) -> np.ndarray:
    """Cumulative arc length along the path (metres).  Shape: (N,)."""
    diffs = np.diff(points, axis=0)               # (N-1, 2)
    seg_len = np.linalg.norm(diffs, axis=1)       # (N-1,)
    return np.concatenate([[0.0], np.cumsum(seg_len)])


def _segment_lengths(points: np.ndarray) -> np.ndarray:
    """Length of each segment ds[i] = |p[i+1] - p[i]|.  Shape: (N-1,)."""
    return np.linalg.norm(np.diff(points, axis=0), axis=1)


def _menger_curvatures(points: np.ndarray) -> np.ndarray:
    """
    Menger curvature at every interior waypoint.
    κ(B) = 4 * triangle_area(A, B, C) / (|AB| * |BC| * |CA|)

    Endpoints are given the same curvature as their nearest interior neighbour
    so the profile is well-defined for the whole path.
    """
    n = len(points)
    kappa = np.zeros(n)

    for i in range(1, n - 1):
        a = points[i - 1]
        b = points[i]
        c = points[i + 1]

        ab = np.linalg.norm(b - a)
        bc = np.linalg.norm(c - b)
        ca = np.linalg.norm(a - c)

        denom = ab * bc * ca
        if denom < 1e-10:
            kappa[i] = 0.0
            continue

        # Signed area of the triangle (half the cross-product magnitude)
        cross = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])
        area = 0.5 * abs(cross)
        kappa[i] = 4.0 * area / denom

    # Extend curvature to endpoints
    kappa[0] = kappa[1]
    kappa[-1] = kappa[-2]
    return kappa


# ─────────────────────────────────────────────────────────────────────────────
# Public API
# ─────────────────────────────────────────────────────────────────────────────

def compute_velocity_profile(
    points: np.ndarray,
    v_max: float,
    a_lat_max: float,
    a_accel: float,
    a_brake: float,
    v_start: float | None = None,
    v_end: float | None = None,
) -> np.ndarray:
    """
    Compute the optimal (maximum-speed) velocity profile for a given path.

    Parameters
    ----------
    points    : (N, 2) array of (x, y) waypoints in metres.
    v_max     : Absolute maximum vehicle speed (m/s).
    a_lat_max : Maximum lateral acceleration before grip loss (m/s²).
                Typical value: 0.5 * g = 4.9 m/s².
    a_accel   : Maximum longitudinal acceleration (m/s²).
    a_brake   : Maximum braking deceleration (m/s², positive value).
    v_start   : Speed at the first waypoint (defaults to 0).
    v_end     : Speed at the last  waypoint (defaults to 0).

    Returns
    -------
    velocities : (N,) array, target speed at each waypoint (m/s).
    """
    points = np.asarray(points, dtype=float)
    n = len(points)

    if n < 2:
        return np.full(n, 0.0)

    # ── Pass 1: lateral-g corner speed limit ──────────────────────────────
    kappa = _menger_curvatures(points)
    v_cap = np.where(
        kappa < 1e-6,
        v_max,
        np.minimum(v_max, np.sqrt(a_lat_max / np.maximum(kappa, 1e-10))),
    )

    # ── Boundary conditions ────────────────────────────────────────────────
    if v_start is not None:
        v_cap[0] = min(v_cap[0], v_start)
    if v_end is not None:
        v_cap[-1] = min(v_cap[-1], v_end)

    seg_len = _segment_lengths(points)          # shape (N-1,)

    # ── Pass 2: forward acceleration sweep ────────────────────────────────
    v = v_cap.copy()
    for i in range(1, n):
        ds = seg_len[i - 1]
        v_reachable = np.sqrt(v[i - 1] ** 2 + 2.0 * a_accel * ds)
        v[i] = min(v[i], v_reachable)

    # ── Pass 3: backward braking sweep ────────────────────────────────────
    for i in range(n - 2, -1, -1):
        ds = seg_len[i]
        v_brakeable = np.sqrt(v[i + 1] ** 2 + 2.0 * a_brake * ds)
        v[i] = min(v[i], v_brakeable)

    return v


def curvature_at_index(points: np.ndarray, idx: int) -> float:
    """Return Menger curvature at a single index (for real-time use)."""
    n = len(points)
    i = max(1, min(idx, n - 2))   # clamp to interior
    a, b, c = points[i - 1], points[i], points[i + 1]

    ab = np.linalg.norm(b - a)
    bc = np.linalg.norm(c - b)
    ca = np.linalg.norm(a - c)
    denom = ab * bc * ca
    if denom < 1e-10:
        return 0.0

    cross = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])
    return 4.0 * 0.5 * abs(cross) / denom


def arc_lengths(points: np.ndarray) -> np.ndarray:
    """Expose cumulative arc-length for external callers."""
    return _arc_lengths(np.asarray(points, dtype=float))
