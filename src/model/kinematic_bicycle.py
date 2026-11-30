"""Kinematic bicycle -- planning model of arm D.

    x = (X, Y, psi, v) [m, rad, m/s]     u = (a, delta) [m/s^2, rad]
    psi_dot = (v / L) * tan(delta)

Rear-axle frame. Valid only while |a_lat| <= 0.5*mu*g (Polack et al., IEEE IV
2017), which src/planner/envelope.py enforces.
"""
from __future__ import annotations

import casadi as ca

from .base import VehicleModel


class KinematicBicycle(VehicleModel):
    name = "kinematic_bicycle"
    state_names = ("X", "Y", "psi", "v")
    input_names = ("a", "delta")

    def _dynamics(self, x: ca.MX, u: ca.MX) -> ca.MX:
        psi, v = x[2], x[3]
        a, delta = u[0], u[1]
        L = self.p.L
        return ca.vertcat(
            v * ca.cos(psi),
            v * ca.sin(psi),
            v / L * ca.tan(delta),
            a,
        )

    def lateral_acceleration(self, x: ca.MX, u: ca.MX) -> ca.MX:
        """a_lat = v^2 * kappa = v^2 * tan(delta) / L."""
        return x[3] ** 2 * ca.tan(u[1]) / self.p.L


class KinematicBicycleRates(VehicleModel):
    """The same kinematic bicycle, with acceleration and steering as states.

        x = (X, Y, psi, v, a, delta)     u = (jerk, delta_rate)

    Arm D's NLP plans in this form (src/planner/nlp.py). With jerk and steering
    rate as the inputs, the two things the shared envelope limits on a
    trajectory -- the steering rate, and the jerk the cost penalises -- are
    decision variables rather than finite differences of a piecewise-constant
    input. The first four rates are KinematicBicycle's own expression, called,
    not copied: two implementations of one model are two models.
    """

    name = "kinematic_bicycle_rates"
    state_names = ("X", "Y", "psi", "v", "a", "delta")
    input_names = ("jerk", "delta_rate")

    def _dynamics(self, x: ca.MX, u: ca.MX) -> ca.MX:
        return ca.vertcat(KinematicBicycle._dynamics(self, x[:4], x[4:6]), u[0], u[1])
