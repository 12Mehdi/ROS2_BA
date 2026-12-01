"""Adjust each time interval until the motion just meets the speed and
acceleration limits.

This finds a good STARTING timing. It is not guaranteed to be the fastest one.
Torque, position and collisions are not used here: check them afterwards.
"""

import numpy as np

from my_code.b_splines.bspline_traj import build_trajectory, knot_times, sample


def interval_factors(s, knots, limits):
    """One factor per interval: > 1 means too fast, < 1 means room to speed up."""
    k = np.empty(len(knots) - 1)
    for i in range(len(k)):
        inside = (s["t"] >= knots[i]) & (s["t"] <= knots[i + 1])
        v = (np.abs(s["qd"][inside]) / limits["qd_max"]).max()
        a = (np.abs(s["qdd"][inside]) / limits["qdd_max"]).max()
        k[i] = max(v, np.sqrt(a))
    return k


def adjust_timings(waypoints, dts, limits, degree=5, iterations=100, step=0.5):
    """Return new dts that keep the speed and acceleration limits.

    Each round changes all intervals a bit and rebuilds the spline. After every
    round, the timing is also stretched uniformly so that it is within the
    limits; the shortest such timing is returned.
    """
    dts = np.array(dts, dtype=float)
    best = None
    for _ in range(iterations + 1):
        knots = knot_times(dts)
        s = sample(build_trajectory(waypoints, dts, degree), knots[-1])
        k = interval_factors(s, knots, limits)
        safe = dts * k.max() * 1.001  # 0.1 % margin
        if best is None or safe.sum() < best.sum():
            best = safe
        dts = dts * k**step  # step < 1: move carefully, neighbours change too
    return best
