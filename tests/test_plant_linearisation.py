"""The plant and the linear lateral model must be the same vehicle.

Regression guard for a unit bug that lived through 118 passing tests: the plant
built its tyre forces from the PER-TYRE stiffness (`Cf*alpha`) while lateral.py
used the AXLE stiffness (`2*Cf*alpha`). Each module was self-consistent, so no
test that looked at one module alone could see it -- the analytic-vs-finite-
difference check in test_jacobian.py compares the same wrong model with itself.
The plant ran at half its cornering stiffness, which is a different car: the
(vy, r) poles sat at -4.36 +/- 3.20i instead of the lecture's -8.73 +/- 4.29i.

That matters more here than it would elsewhere, because the contribution of this
project is a margin MEASURED off the plant. A plant with the wrong stiffness
produces a margin fitted to a vehicle that does not exist.

So this file pins the contract in the only place it can be checked: linearise
the six-state plant, pull out the (vy, r) block, and require it to equal the 2x2
model lateral.py builds from the same parameters.
"""
from __future__ import annotations

import sys
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.model import REFERENCE_CAR, DynamicBicycle  # noqa: E402
from src.model.lateral import A_sideslip_yaw, B_lateral  # noqa: E402

# Speeds inside the scenario's operating range, plus one below it.
SPEEDS = [5.0, 8.0, 15.0, 22.0, 24.0]

# v_eps softens 1/vx, so the exact comparison needs it switched off. The guard's
# effect is checked separately in test_smooth_guard_effect_is_exactly_predicted.
SHARP = replace(REFERENCE_CAR, v_eps=0.0)


def _vy_r_block(model, vx: float) -> np.ndarray:
    """The (vy, r) rows and columns of the plant's Jacobian at straight running."""
    x = np.array([0.0, 0.0, 0.0, vx, 0.0, 0.0])
    u = np.array([0.0, 0.0])
    A = np.array(model.A(x, u))
    return A[np.ix_([4, 5], [4, 5])]


def _delta_column(model, vx: float) -> np.ndarray:
    """The (vy_dot, r_dot) response to steering at straight running."""
    x = np.array([0.0, 0.0, 0.0, vx, 0.0, 0.0])
    u = np.array([0.0, 0.0])
    B = np.array(model.B(x, u))
    return B[[4, 5], 1]


# --------------------------------------------------------------------------- #
# 1. A matches
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("vx", SPEEDS)
def test_plant_sideslip_yaw_block_matches_the_linear_model(vx):
    """A(vy, r) of the plant equals A_sideslip_yaw at the same speed.

    This is the test the stiffness bug would have failed: every entry that
    carries C was off by exactly the factor of 2 between per-tyre and per-axle.
    """
    got = _vy_r_block(DynamicBicycle(SHARP, saturate=False), vx)
    want = A_sideslip_yaw(SHARP, vx)
    assert got == pytest.approx(want, abs=1e-9)


def test_the_factor_of_two_is_what_this_test_catches():
    """Halving the axle force must break the match -- otherwise the test is vacuous.

    A regression test that passes against the bug it was written for is worse
    than no test, so the failure mode is asserted directly.
    """
    vx = 15.0
    want = A_sideslip_yaw(SHARP, vx)
    half = want.copy()
    for i, j in [(0, 0), (1, 0), (1, 1)]:      # the stiffness entries
        half[i, j] *= 0.5
    half[0, 1] = (want[0, 1] + vx) * 0.5 - vx  # kinematic -vx term is not stiffness

    assert half != pytest.approx(want, abs=1e-9)


# --------------------------------------------------------------------------- #
# 2. B matches -- A alone would not catch a wrong steering gain
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("vx", SPEEDS)
def test_plant_steering_column_matches_the_linear_model(vx):
    """B for delta equals [2*Cf/m, 2*Cf*lf/Iz], the rows B_lateral carries.

    A can be right while the input gain is wrong, which would leave the plant
    stable but steering by the wrong amount -- invisible to an eigenvalue test.
    """
    got = _delta_column(DynamicBicycle(SHARP, saturate=False), vx)
    want = B_lateral(SHARP)[[1, 3], 0]
    assert got == pytest.approx(want, abs=1e-9)


def test_steering_column_is_speed_independent():
    """B does not depend on V, so every speed must give the same column."""
    model = DynamicBicycle(SHARP, saturate=False)
    columns = [_delta_column(model, vx) for vx in SPEEDS]
    for col in columns[1:]:
        assert col == pytest.approx(columns[0], abs=1e-12)


# --------------------------------------------------------------------------- #
# 3. The smooth guard, at the default v_eps
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("vx", SPEEDS)
def test_smooth_guard_effect_is_exactly_predicted(vx):
    """At the default v_eps the plant differs from A_sideslip_yaw by a known factor.

    The plant divides by sqrt(vx^2 + v_eps^2) rather than vx, so every stiffness
    entry scales by vx / sqrt(vx^2 + v_eps^2). The kinematic -vx term in [0, 1]
    is not a stiffness term and does not scale. Asserting the exact relation is
    stronger than asserting the difference is "small", and it documents what the
    guard does rather than tolerating it.
    """
    p = REFERENCE_CAR                       # v_eps = 0.5
    got = _vy_r_block(DynamicBicycle(p, saturate=False), vx)

    sharp = A_sideslip_yaw(SHARP, vx)
    scale = vx / np.sqrt(vx**2 + p.v_eps**2)
    want = np.array([
        [sharp[0, 0] * scale, (sharp[0, 1] + vx) * scale - vx],
        [sharp[1, 0] * scale, sharp[1, 1] * scale],
    ])
    assert got == pytest.approx(want, abs=1e-9)


def test_the_guard_is_negligible_across_the_operating_range():
    """Above 8 m/s the guard moves the stiffness terms by well under 0.5%.

    The scenario runs at 8-24 m/s, so the exact-match tests above and the plant
    the experiment actually uses are the same vehicle to within this.
    """
    p = REFERENCE_CAR
    for vx in [v for v in SPEEDS if v >= 8.0]:
        scale = vx / np.sqrt(vx**2 + p.v_eps**2)
        assert 1.0 - scale < 0.005


# --------------------------------------------------------------------------- #
# 4. The poles the lecture reports
# --------------------------------------------------------------------------- #
def test_plant_poles_match_the_lecture_at_15_ms():
    """The (vy, r) poles at V = 15 are the lecture's, not half of them.

    tools/calibrate_lecture.py recovered Cf and Cr by fitting this table through
    lateral.py. The plant is only the same car as that fit if it carries the
    same axle stiffness.
    """
    got = np.linalg.eigvals(_vy_r_block(DynamicBicycle(SHARP, saturate=False), 15.0))
    want = np.linalg.eigvals(A_sideslip_yaw(SHARP, 15.0))
    assert sorted(got, key=np.imag) == pytest.approx(sorted(want, key=np.imag), abs=1e-9)
    assert np.max(np.real(got)) < 0.0        # and the car is stable there
