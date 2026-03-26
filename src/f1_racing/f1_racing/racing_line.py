"""
racing_line.py — Minimum-curvature racing line optimiser.

Background
----------
In motor racing the "racing line" is not the geometric centre of the track —
it is the path that minimises the maximum curvature experienced anywhere on
the lap.  Lower maximum curvature means a higher speed can be maintained
at every corner (v_corner = sqrt(a_lat_max / κ)).

Algorithm: iterative minimum-curvature (Braghin et al.)
--------------------------------------------------------
Each interior waypoint B_i sits between the left and right track boundaries
L_i and R_i.  We parameterise its position as:

    B_i(α_i) = L_i + α_i * (R_i - L_i),   α_i ∈ [0, 1]

Starting from the centre-line (α = 0.5 everywhere), we iteratively shift
each waypoint in the direction that reduces the Menger curvature at that
point, subject to staying within the track corridor.

This is a well-studied heuristic used in academic autonomous racing
(F1TENTH competition, TUM racing stack, etc.) that closely approximates
the true minimum-curvature solution without requiring a full QP solver.

Usage without track boundaries
-------------------------------
If only a centre-line is available (e.g., from SLAM), the optimiser is run
in "fixed-width corridor" mode where the track half-width is a constant
parameter.  The result is a smoother, wider-radius version of the given path.
"""

from __future__ import annotations

import numpy as np
from scipy.ndimage import uniform_filter1d

from f1_racing.geometry import menger_curvature as _menger_curvature


# ─────────────────────────────────────────────────────────────────────────────
# Geometry helpers
# ─────────────────────────────────────────────────────────────────────────────

def _unit_normal(p_prev: np.ndarray, p_next: np.ndarray) -> np.ndarray:
    """Left-pointing unit normal to the chord from p_prev to p_next."""
    chord = p_next - p_prev
    n = np.array([-chord[1], chord[0]], dtype=float)
    norm = np.linalg.norm(n)
    return n / norm if norm > 1e-10 else np.zeros(2)


def smooth_path(
    points: np.ndarray,
    iterations: int = 5,
    smooth_weight: float = 0.15,
    closed: bool = True,
) -> np.ndarray:
    """
    Simple Laplacian path smoother used as a post-process step.
    Moves each point towards the average of its neighbours.
    When *closed* is True the path wraps around (first/last are neighbours).
    """
    pts = points.copy()
    n = len(pts)
    for _ in range(iterations):
        start = 0 if closed else 1
        end = n if closed else n - 1
        old = pts.copy()
        for i in range(start, end):
            prev_i = (i - 1) % n
            next_i = (i + 1) % n
            pts[i] = old[i] + smooth_weight * (
                0.5 * (old[prev_i] + old[next_i]) - old[i]
            )
    return pts


# ─────────────────────────────────────────────────────────────────────────────
# Racing line optimisation
# ─────────────────────────────────────────────────────────────────────────────

def optimise_racing_line(
    centre_line: np.ndarray,
    half_width: float = 1.0,
    iterations: int = 200,
    step_size: float = 0.02,
    min_alpha: float = 0.05,
    max_alpha: float = 0.95,
) -> np.ndarray:
    """
    Iterative minimum-curvature racing line from a centre-line.

    The track corridor is modelled as a constant-width band around the
    centre-line.  Each interior point can move laterally within [min_alpha,
    max_alpha] * half_width away from centre.

    Parameters
    ----------
    centre_line : (N, 2) ndarray — path centreline waypoints.
    half_width  : Metres from centreline to each track edge.
    iterations  : Gradient-descent iterations (more = closer to optimum).
    step_size   : Fraction of gradient step applied per iteration.
    min_alpha   : Minimum lateral offset fraction (stay away from wall).
    max_alpha   : Maximum lateral offset fraction.

    Returns
    -------
    racing_line : (N, 2) ndarray — optimised path.
    """
    pts = np.asarray(centre_line, dtype=float)
    n = len(pts)

    if n < 3:
        return pts.copy()

    # α = 0.5 → start on the centreline
    alpha = np.full(n, 0.5)

    # Pre-compute left boundary vectors: left_i = unit_normal * half_width
    # We compute the normal at each point from its neighbours.
    def _build_points(alpha_arr: np.ndarray) -> np.ndarray:
        """Reconstruct world-coordinates from alpha values."""
        out = np.empty_like(pts)
        for i in range(n):
            prev_i = (i - 1) % n
            next_i = (i + 1) % n
            normal = _unit_normal(pts[prev_i], pts[next_i])
            left_pt  = pts[i] + normal * half_width
            right_pt = pts[i] - normal * half_width
            out[i] = left_pt + alpha_arr[i] * (right_pt - left_pt)
        return out

    current = _build_points(alpha)

    for _iter in range(iterations):
        kappa = np.zeros(n)
        for i in range(n):
            a = current[(i - 1) % n]
            b = current[i]
            c = current[(i + 1) % n]
            kappa[i] = _menger_curvature(a, b, c)

        # Gradient: move each point in the direction that reduces curvature
        # at itself and its neighbours (finite-difference approximation).
        # All points are optimised (closed-loop path wraps around).
        grad_alpha = np.zeros(n)
        delta = step_size * half_width * 0.1   # small perturbation for FD

        for i in range(n):
            alpha_plus = alpha.copy()
            alpha_plus[i] += delta / half_width

            pts_plus = _build_points(alpha_plus)
            neighbours = [(i - 1) % n, i, (i + 1) % n]
            k_plus = sum(
                _menger_curvature(
                    pts_plus[(j - 1) % n], pts_plus[j], pts_plus[(j + 1) % n]
                )
                for j in neighbours
            )
            k_curr = sum(kappa[j] for j in neighbours)

            grad_alpha[i] = (k_plus - k_curr) / (delta / half_width)

        # Gradient step (move opposite to gradient to minimise curvature)
        alpha -= step_size * grad_alpha
        alpha = np.clip(alpha, min_alpha, max_alpha)

        current = _build_points(alpha)

    return current


def resample_path(points: np.ndarray, num_points: int) -> np.ndarray:
    """
    Resample a path to a uniform arc-length spacing with `num_points` points.
    Useful to ensure the velocity profiler has evenly-spaced samples.
    """
    pts = np.asarray(points, dtype=float)
    diffs = np.diff(pts, axis=0)
    seg_len = np.linalg.norm(diffs, axis=1)
    arc = np.concatenate([[0.0], np.cumsum(seg_len)])
    total_length = arc[-1]

    new_arc = np.linspace(0.0, total_length, num_points)
    new_x = np.interp(new_arc, arc, pts[:, 0])
    new_y = np.interp(new_arc, arc, pts[:, 1])
    return np.column_stack([new_x, new_y])


def path_from_nav_msg(ros_path) -> np.ndarray:
    """Convert a nav_msgs/Path message to an (N, 2) numpy array."""
    return np.array(
        [[p.pose.position.x, p.pose.position.y] for p in ros_path.poses],
        dtype=float,
    )
