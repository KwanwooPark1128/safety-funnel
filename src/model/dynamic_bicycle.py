"""Dynamic bicycle -- the plant.

    x = (X, Y, psi, vx, vy, r) [m, rad, m/s, rad/s]    u = (a, delta)

One rung above the most detailed planning model, so every arm faces model error.
`saturate` adds smooth tyre saturation, off by default. The steering lag is
an actuator effect and lives in src/sim/. The 1/vx guard is smooth so the
analytic Jacobians stay exact.
"""
from __future__ import annotations

import casadi as ca

from .base import VehicleModel

# Lateral capacity never drops below this fraction of mu*Fz, so the tanh stays
# well defined when a braking command is at the friction limit. The plant clips
# |a| below mu*g before it gets here (src/sim/plant.py), so this is a numerical
# guard, not a modelling choice.
COMBINED_SLIP_FLOOR = 0.05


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

        # Cf and Cr are PER TYRE; a single-track axle carries two of them, so the
        # axle force is 2*C*alpha. lateral.py uses the same 2*C convention, and
        # tests/test_plant_linearisation.py holds the two together.
        Fyf = 2.0 * p.Cf * alpha_f
        Fyr = 2.0 * p.Cr * alpha_r

        if self.saturate:
            # Static AXLE loads, matching the axle forces above -- both sides of
            # the tanh are per axle. tanh gives a smooth, monotone, differentiable
            # approach to the friction limit instead of a kink at saturation.
            #
            # Combined slip, friction-circle form: braking or driving uses up
            # grip the tyre then cannot spend sideways. The longitudinal force
            # m*a is split between the axles in proportion to their static
            # loads (our assumption; the slides do not model drive layout), so
            # both axles lose the same fraction of lateral capacity,
            # sqrt(1 - (a / mu g)^2). Without this the plant would corner at full
            # grip while braking hard, and the planner's friction check would
            # guard against something the "real" car never punishes.
            Fzf = p.m * p.g * p.lr / p.L
            Fzr = p.m * p.g * p.lf / p.L
            used = (a / (p.mu * p.g)) ** 2
            share = ca.sqrt(ca.fmax(1.0 - used, COMBINED_SLIP_FLOOR**2))
            Fyf_max = p.mu * Fzf * share
            Fyr_max = p.mu * Fzr * share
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
