"""Kinematic bicycle -- the baseline planning model (design doc v2.0 Section 1.2b).

    x = (X, Y, psi, v)       u = (a, delta)
    psi_dot = (v / L) * tan(delta)

Rear-axle reference frame. The tan(delta) term is the only nonlinearity, and it
is what turns the baseline into an SQP problem rather than a QP (Section 2.3).

Validity (Polack et al., IEEE IV 2017): this model is consistent only while
|a_lat| <= 0.5 * mu * g. That bound is not a safety margin we invented -- it is
the validity envelope of the model, and it is exactly the constraint the funnel
imposes on the point-mass planner (Section 0.2).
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
