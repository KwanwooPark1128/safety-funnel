"""Point mass -- the planning model (design doc v2.0 Section 1.2a).

    x = (px, py, vx, vy)     u = (ax, ay)

A double integrator. No nonlinearity anywhere, which is the real source of the
speed advantage: the dynamics constraint matrix is *constant* across SCP
iterations, so factorisation and warm starts stay cheap (Section 2.3).

What it cannot represent, and what the safety funnel has to put back:
  - the vehicle cannot slide sideways (nonholonomic constraint)
  - the vehicle cannot turn tighter than its steering stop
  - braking and cornering share one friction budget
"""
from __future__ import annotations

import casadi as ca
import numpy as np

from .base import VehicleModel


class PointMass(VehicleModel):
    name = "point_mass"
    state_names = ("px", "py", "vx", "vy")
    input_names = ("ax", "ay")

    def _dynamics(self, x: ca.MX, u: ca.MX) -> ca.MX:
        return ca.vertcat(x[2], x[3], u[0], u[1])

    # -- the model is linear, so A and B are constant; expose them directly -- #
    def linear_matrices(self):
        """Continuous-time (A, B) as numpy arrays. Independent of (x, u)."""
        A = np.array(self.A(np.zeros(self.nx), np.zeros(self.nu)))
        B = np.array(self.B(np.zeros(self.nx), np.zeros(self.nu)))
        return A, B

    def discrete_matrices(self, h: float, scheme: str = "rk4"):
        """Exact discrete (Ad, Bd) for the double integrator at step h.

        For a linear system every scheme in INTEGRATOR_ORDERS is exact up to its
        order; RK4 reproduces the exact matrices to machine precision here
        because the dynamics are nilpotent. Derived numerically from the shared
        discretiser so it stays tied to the one graph.
        """
        F = self.discretiser(scheme)
        Ad = np.zeros((self.nx, self.nx))
        for i in range(self.nx):
            e = np.zeros(self.nx)
            e[i] = 1.0
            Ad[:, i] = np.array(F(e, np.zeros(self.nu), h)).ravel()
        Bd = np.zeros((self.nx, self.nu))
        for j in range(self.nu):
            e = np.zeros(self.nu)
            e[j] = 1.0
            Bd[:, j] = np.array(F(np.zeros(self.nx), e, h)).ravel()
        return Ad, Bd
