"""Unit test #1 -- integrator convergence orders 1 / 2 / 2 / 4.

Week 1-2 gate (design doc v6.0; DESIGN_NOTES.md).

The reference solution is analytic, not a fine-grid numerical one: a kinematic
bicycle held at constant speed and constant steer IS an SE(2) constant twist
with omega = v tan(delta) / L, so `se2_exact` gives the truth to machine
precision. That keeps the measured order free of reference error.
"""
from __future__ import annotations

import numpy as np
import pytest

from src.model import REFERENCE_CAR, KinematicBicycle
from src.model.base import INTEGRATOR_ORDERS
from src.model.se2 import se2_exact

V0 = 10.0       # [m/s]
DELTA = 0.2     # [rad]
T_END = 2.0     # [s]
STEPS = [0.2, 0.1, 0.05, 0.025]


@pytest.fixture(scope="module")
def model():
    return KinematicBicycle(REFERENCE_CAR)


def _exact_state():
    omega = V0 * np.tan(DELTA) / REFERENCE_CAR.L
    p, theta = se2_exact([0.0, 0.0], 0.0, V0, omega, T_END)
    return np.array([p[0], p[1], theta, V0])


@pytest.mark.parametrize("scheme,expected_order", sorted(INTEGRATOR_ORDERS.items()))
def test_global_convergence_order(model, scheme, expected_order):
    x0 = np.array([0.0, 0.0, 0.0, V0])
    u = np.array([0.0, DELTA])
    x_ref = _exact_state()

    errors = []
    for h in STEPS:
        n = int(round(T_END / h))
        xf = np.array(model.rollout(x0, u, h, n, scheme)).ravel()
        errors.append(np.linalg.norm(xf[:2] - x_ref[:2]))

    errors = np.asarray(errors)
    assert np.all(errors > 1e-14), f"{scheme}: error hit the floor, order fit invalid"
    assert np.all(np.diff(errors) < 0), f"{scheme}: error did not shrink with h"

    slope = np.polyfit(np.log(STEPS), np.log(errors), 1)[0]
    assert slope == pytest.approx(expected_order, abs=0.15), (
        f"{scheme}: measured order {slope:.3f}, expected {expected_order}"
    )


def test_all_four_orders_reproduced(model):
    """The gate as a single statement: 1 / 2 / 2 / 4, in the lecture's order."""
    x0 = np.array([0.0, 0.0, 0.0, V0])
    u = np.array([0.0, DELTA])
    ref = _exact_state()[:2]

    measured = {}
    for scheme in ("euler", "heun", "rk2", "rk4"):
        errs = []
        for h in STEPS:
            xf = np.array(model.rollout(x0, u, h, int(round(T_END / h)), scheme)).ravel()
            errs.append(np.linalg.norm(xf[:2] - ref))
        measured[scheme] = np.polyfit(np.log(STEPS), np.log(errs), 1)[0]

    rounded = [round(measured[s]) for s in ("euler", "heun", "rk2", "rk4")]
    assert rounded == [1, 2, 2, 4], f"orders were {measured}"


def test_rk4_beats_euler_by_orders_of_magnitude(model):
    """Sanity: at a realistic planner step the schemes are not interchangeable."""
    h = 0.1
    x0 = np.array([0.0, 0.0, 0.0, V0])
    u = np.array([0.0, DELTA])
    ref = _exact_state()[:2]
    n = int(round(T_END / h))

    e_euler = np.linalg.norm(
        np.array(model.rollout(x0, u, h, n, "euler")).ravel()[:2] - ref
    )
    e_rk4 = np.linalg.norm(
        np.array(model.rollout(x0, u, h, n, "rk4")).ravel()[:2] - ref
    )
    assert e_rk4 < e_euler / 1e4
