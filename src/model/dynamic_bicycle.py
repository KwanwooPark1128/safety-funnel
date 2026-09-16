"""Dynamic bicycle -- the plant (design doc v2.0 Section 1.2d, Section 2.2).

    x = (X, Y, psi, vx, vy, r)      u = (a, delta)

Six states with lateral tyre forces. This is "reality" for the experiment, and
it is deliberately one rung above the most detailed *planner* model so that both
the point-mass planner and the kinematic-bicycle baseline face model error. A
baseline whose planning model equals the plant sits an exam it wrote itself.

Two plant-only effects live here behind flags, and are off by default so the
model stays clean for eigenvalue and Jacobian tests:
  - `saturate`: smooth tyre saturation at the friction limit
  - the 80 ms steering lag is *not* here; it is an augmentation applied in
    src/sim/, because it belongs to the actuator, not the vehicle.

Low-speed note: the slip-angle terms carry 1/vx. As vx -> 0 they blow up -- this
is the "low speed is the stiff case" point from Lecture 2, and the reason
`v_eps` exists. The guard is smooth so the Jacobians stay exact.
"""
from __future__ import annotations

import casadi as ca

from .base import VehicleModel


class DynamicBicycle(VehicleModel):
    name = "dynamic_bicycle"
    state_names = ("X", "Y", "psi", "vx", "vy", "r")
    input_names = ("a", "delta")

    def __init__(self, params, saturate: bool = False):
        self.saturate = saturate
        super().__init__(params)

    def _dynamics(self, x: ca.MX, u: ca.MX) -> ca.MX:
        p = self.p
        psi, vx, vy, r = x[2], x[3], x[4], x[5]
        a, delta = u[0], u[1]

        # Smooth speed guard. sqrt(vx^2 + eps^2) >= eps and is C-infinity, so the
        # analytic Jacobian stays exact everywhere (a bare fmax would not be).
        vx_s = ca.sqrt(vx**2 + p.v_eps**2)

        alpha_f = delta - ca.arctan((vy + p.lf * r) / vx_s)
        alpha_r = -ca.arctan((vy - p.lr * r) / vx_s)

        Fyf = p.Cf * alpha_f
        Fyr = p.Cr * alpha_r

        if self.saturate:
            # Static axle loads; tanh gives a smooth, monotone, differentiable
            # approach to the friction limit instead of a kink at saturation.
            Fzf = p.m * p.g * p.lr / p.L
            Fzr = p.m * p.g * p.lf / p.L
            Fyf_max = p.mu * Fzf
            Fyr_max = p.mu * Fzr
            Fyf = Fyf_max * ca.tanh(Fyf / Fyf_max)
            Fyr = Fyr_max * ca.tanh(Fyr / Fyr_max)

        vx_dot = a - (Fyf * ca.sin(delta)) / p.m + vy * r
        vy_dot = (Fyf * ca.cos(delta) + Fyr) / p.m - vx * r
        r_dot = (p.lf * Fyf * ca.cos(delta) - p.lr * Fyr) / p.Iz

        return ca.vertcat(
            vx * ca.cos(psi) - vy * ca.sin(psi),
            vx * ca.sin(psi) + vy * ca.cos(psi),
            r,
            vx_dot,
            vy_dot,
            r_dot,
        )
