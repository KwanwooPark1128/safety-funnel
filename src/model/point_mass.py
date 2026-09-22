"""Point mass -- planning model of arms A, B and C.

    x = (px, py, vx, vy) [m, m/s]        u = (ax, ay) [m/s^2]

A double integrator, linear everywhere. The physics it lacks is restored by
src/planner/envelope.py as constraints and by src/funnel/ as a margin.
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
        """Exact discrete (Ad, Bd) at step h, read column-wise out of the shared discretiser."""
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
