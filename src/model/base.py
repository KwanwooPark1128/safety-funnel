"""One model, one expression graph.

Lecture 2/3: "Write the model once and let MPC, Jacobians and simulation share it.
Two implementations of the same model are two models."

Every concrete model builds its continuous-time dynamics as a single CasADi
expression. Everything else in the repo -- the analytic Jacobians used by the
RTI-SQP baseline, the discretisers used by the planners, the integrator used by
the 200 Hz plant -- is *derived* from that one expression. There is no second
hand-written copy anywhere.
"""
from __future__ import annotations

from typing import Callable

import casadi as ca

# Discretiser name -> expected global order of accuracy.
# Reproducing this table is unit test #1 (tests/test_integrator_order.py).
INTEGRATOR_ORDERS: dict[str, int] = {
    "euler": 1,
    "heun": 2,
    "rk2": 2,
    "rk4": 4,
}


class VehicleModel:
    """Base class. Subclasses define state/input names and `_dynamics`."""

    name: str = "base"
    state_names: tuple[str, ...] = ()
    input_names: tuple[str, ...] = ()

    def __init__(self, params):
        self.p = params

        self.nx = len(self.state_names)
        self.nu = len(self.input_names)
        if self.nx == 0 or self.nu == 0:
            raise ValueError(f"{type(self).__name__} must declare state/input names")

        # --- THE graph. Built exactly once, here. ---
        x = ca.MX.sym("x", self.nx)
        u = ca.MX.sym("u", self.nu)
        xdot = self._dynamics(x, u)

        if xdot.shape != (self.nx, 1):
            raise ValueError(
                f"{self.name}: _dynamics returned {xdot.shape}, expected ({self.nx}, 1)"
            )

        self.x_sym, self.u_sym, self.xdot_expr = x, u, xdot

        self.f = ca.Function(
            f"f_{self.name}", [x, u], [xdot], ["x", "u"], ["xdot"]
        )

        # Analytic Jacobians, differentiated straight off the same graph.
        # Unit test #4 checks these against finite differences.
        self.A = ca.Function(
            f"A_{self.name}", [x, u], [ca.jacobian(xdot, x)], ["x", "u"], ["A"]
        )
        self.B = ca.Function(
            f"B_{self.name}", [x, u], [ca.jacobian(xdot, u)], ["x", "u"], ["B"]
        )

        self._disc_cache: dict[str, ca.Function] = {}

    # ------------------------------------------------------------------ #
    def _dynamics(self, x: ca.MX, u: ca.MX) -> ca.MX:
        raise NotImplementedError

    # ------------------------------------------------------------------ #
    def discretiser(self, scheme: str = "rk4") -> ca.Function:
        """Return x_{k+1} = F(x_k, u_k, h) for the requested scheme.

        Built from `self.f`, so it cannot drift away from the continuous model.
        """
        scheme = scheme.lower()
        if scheme in self._disc_cache:
            return self._disc_cache[scheme]
        if scheme not in INTEGRATOR_ORDERS:
            raise KeyError(f"unknown scheme {scheme!r}; have {sorted(INTEGRATOR_ORDERS)}")

        x = ca.MX.sym("x", self.nx)
        u = ca.MX.sym("u", self.nu)
        h = ca.MX.sym("h")
        f = self.f

        if scheme == "euler":
            x_next = x + h * f(x, u)

        elif scheme == "heun":  # explicit trapezoid
            k1 = f(x, u)
            k2 = f(x + h * k1, u)
            x_next = x + h / 2.0 * (k1 + k2)

        elif scheme == "rk2":  # explicit midpoint
            k1 = f(x, u)
            k2 = f(x + h / 2.0 * k1, u)
            x_next = x + h * k2

        else:  # rk4
            k1 = f(x, u)
            k2 = f(x + h / 2.0 * k1, u)
            k3 = f(x + h / 2.0 * k2, u)
            k4 = f(x + h * k3, u)
            x_next = x + h / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)

        F = ca.Function(
            f"{scheme}_{self.name}", [x, u, h], [x_next], ["x", "u", "h"], ["x_next"]
        )
        self._disc_cache[scheme] = F
        return F

    # ------------------------------------------------------------------ #
    def rollout(self, x0, u, h: float, n_steps: int, scheme: str = "rk4"):
        """Integrate n_steps with a constant input. Returns the final state (DM)."""
        F = self.discretiser(scheme)
        x = ca.DM(x0)
        for _ in range(n_steps):
            x = F(x, ca.DM(u), h)
        return x

    def idx(self, name: str) -> int:
        return self.state_names.index(name)

    def __repr__(self) -> str:  # pragma: no cover - debugging aid
        return f"<{type(self).__name__} nx={self.nx} nu={self.nu}>"
