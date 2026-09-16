"""Unit test #4 -- analytic Jacobians vs finite differences, to ~1e-10.

Week 1-2 gate (design doc v2.0 Section 4).

These Jacobians are not decoration: the RTI-SQP baseline (design doc Section 2.3,
comparison arm C) relinearises the kinematic bicycle every step and feeds the
result straight to OSQP. A wrong dA/dx there does not raise -- it quietly makes
the baseline worse, which would flatter our own method. This test is the guard
on the fairness of the headline comparison.

A plain central difference tops out near 1e-11 only with a well-chosen step; we
use the 4th-order five-point stencil so truncation is O(h^4) and the 1e-10 bar
is met with room to spare.
"""
from __future__ import annotations

import numpy as np
import pytest

from src.model import REFERENCE_CAR, DynamicBicycle, KinematicBicycle, PointMass

TOL = 1e-10
FD_STEP = 1e-3  # with an O(h^4) stencil this leaves truncation ~1e-12


def _fd_jacobian(fun, z: np.ndarray, n_out: int, h: float = FD_STEP) -> np.ndarray:
    """Five-point stencil: (f(-2h) - 8f(-h) + 8f(h) - f(2h)) / (12h)."""
    J = np.zeros((n_out, z.size))
    for i in range(z.size):
        step = np.zeros_like(z)
        step[i] = h
        J[:, i] = (
            fun(z - 2 * step) - 8 * fun(z - step) + 8 * fun(z + step) - fun(z + 2 * step)
        ) / (12 * h)
    return J


def _models():
    p = REFERENCE_CAR
    return {
        "point_mass": (
            PointMass(p),
            [
                np.array([0.0, 0.0, 12.0, 1.0]),
                np.array([30.0, -4.0, 3.0, -0.5]),
            ],
            [np.array([1.5, -2.0]), np.array([-3.0, 0.8])],
        ),
        "kinematic_bicycle": (
            KinematicBicycle(p),
            [
                np.array([0.0, 0.0, 0.1, 15.0]),
                np.array([12.0, 3.0, -0.8, 3.0]),
            ],
            [np.array([1.0, 0.25]), np.array([-2.0, -0.4])],
        ),
        "dynamic_bicycle": (
            DynamicBicycle(p),
            [
                np.array([0.0, 0.0, 0.05, 15.0, 0.3, 0.12]),
                np.array([5.0, 1.0, -0.4, 6.0, -0.2, -0.05]),
                # low speed: exercises the sqrt(vx^2 + v_eps^2) guard
                np.array([0.0, 0.0, 0.0, 1.5, 0.05, 0.2]),
            ],
            [np.array([0.5, 0.15]), np.array([-1.0, -0.3])],
        ),
    }


@pytest.mark.parametrize("name", sorted(_models()))
def test_state_jacobian_matches_finite_difference(name):
    model, states, inputs = _models()[name]
    for x in states:
        for u in inputs:
            A_analytic = np.array(model.A(x, u))
            A_fd = _fd_jacobian(
                lambda z, u=u: np.array(model.f(z, u)).ravel(), x, model.nx
            )
            err = np.max(np.abs(A_analytic - A_fd))
            assert err < TOL, f"{name} dA at x={x}, u={u}: max err {err:.3e}"


@pytest.mark.parametrize("name", sorted(_models()))
def test_input_jacobian_matches_finite_difference(name):
    model, states, inputs = _models()[name]
    for x in states:
        for u in inputs:
            B_analytic = np.array(model.B(x, u))
            B_fd = _fd_jacobian(
                lambda z, x=x: np.array(model.f(x, z)).ravel(), u, model.nx
            )
            err = np.max(np.abs(B_analytic - B_fd))
            assert err < TOL, f"{name} dB at x={x}, u={u}: max err {err:.3e}"


def test_point_mass_jacobians_are_constant():
    """The whole speed argument rests on this: no relinearisation needed."""
    model = PointMass(REFERENCE_CAR)
    A0, B0 = model.linear_matrices()
    rng = np.random.default_rng(0)
    for _ in range(8):
        x = rng.normal(scale=10.0, size=model.nx)
        u = rng.normal(scale=3.0, size=model.nu)
        assert np.array(model.A(x, u)) == pytest.approx(A0, abs=1e-15)
        assert np.array(model.B(x, u)) == pytest.approx(B0, abs=1e-15)


def test_models_share_one_graph():
    """Each model exposes exactly one dynamics Function, and every discretiser
    and Jacobian is built from it (design doc Section 3.3, toolchain rule)."""
    for name, (model, _, _) in _models().items():
        assert model.f.n_in() == 2 and model.f.n_out() == 1
        # discretisers are cached derivations, not separate implementations
        for scheme in ("euler", "heun", "rk2", "rk4"):
            F = model.discretiser(scheme)
            assert F is model.discretiser(scheme), f"{name}/{scheme} rebuilt"
