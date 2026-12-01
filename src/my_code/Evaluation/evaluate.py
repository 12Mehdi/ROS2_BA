"""Evaluate one candidate: segment durations -> 3 objectives + 24 constraints.

    F = [f1 time [s], f2 energy [J], f3 integrated squared jerk [rad^2/s^5]]
    G = 24 limit values, g <= 0 -> kept (order: constraints.NAMES)

Collisions are NOT checked here.
"""

from my_code.b_splines.bspline_traj import build_trajectory, sample
from my_code.Objective_Functions.f1_time import time_cost
from my_code.Objective_Functions.f2_energy import energy_cost
from my_code.Objective_Functions.f3_jerk import jerk_cost
from my_code.Constraints.constraints import constraint_values


class Evaluator:
    """Create once per path, then call it for every candidate."""

    def __init__(
        self, robot, limits, waypoints, degree=5, kind="bus", mu=0.85, dt=0.002
    ):
        self.robot = robot
        self.limits = limits
        self.waypoints = waypoints
        self.degree = degree
        self.kind = kind  # "bus", "positive" or "abs"
        self.mu = mu
        self.dt = dt  # sampling step [s]
        self.n_var = len(waypoints) - 1  # number of time intervals

    def __call__(self, dts):
        """Return (F, G): a list of 3 objectives and an array of 24 constraints."""
        total = time_cost(dts)
        traj = build_trajectory(self.waypoints, dts, self.degree)
        s = sample(traj, total, self.dt)
        F = [
            total,
            energy_cost(self.robot, s, self.mu, self.kind),
            jerk_cost(s),
        ]
        G = constraint_values(self.robot, s, self.limits)
        return F, G
