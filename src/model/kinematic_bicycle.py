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
