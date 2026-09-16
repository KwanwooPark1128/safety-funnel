"""Unit test #3 -- A(V) eigenvalues and the Euler/RK4 speed threshold.

Week 1-2 gate (design doc v2.0 Section 4).

The substantive claim this test defends is Section 1.2e of the revised design
doc: the v1.0 tracker-rate justification used the closed-loop eigenvalues at
V = 15 m/s only, but every 1/V term in A(V) diverges as V -> 0, so the *required*
rate rises at low speed -- precisely in the regime Section 2.4 calls the project's
most valuable result. `test_required_rate_rises_at_low_speed` is that argument,
in executable form.

The lecture's own reported closed-loop poles (-9.92 +/- 5.07i, -4.09 +/- 5.63i)
depend on its Q, R and cornering stiffnesses. Those are not recoverable by
guessing -- different weights give different poles -- so that check SKIPS until
config/lecture_targets.yaml is filled in.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
import yaml

from src.model import REFERENCE_CAR
from src.model.lateral import (
    A_lateral,
    B_lateral,
    closed_loop_eigs,
    euler_stability_limit,
    open_loop_tau_fast,
    required_rate_hz,
    rk4_stability_limit,
    tau_slow,
    tau_slow_sweep,
)

# Rates the project commits to (design doc v2.0 Section 1.2e).
TRACKER_HZ = 50.0
PLANT_HZ = 200.0
ENVELOPE = np.array([2.0, 3.0, 5.0, 8.0, 10.0, 15.0, 20.0, 25.0])

TARGETS = Path(__file__).resolve().parents[1] / "config" / "lecture_targets.yaml"

# Our own weights, declared here so the sweep is reproducible. These are a
# project choice and must be reported as such -- they are not the lecture's.
Q_OURS = np.diag([1.0, 0.1, 1.0, 0.1])
R_OURS = np.array([[1.0]])


@pytest.fixture(scope="module")
def targets():
    return yaml.safe_load(TARGETS.read_text(encoding="utf-8"))


# --------------------------------------------------------------------------- #
# Structure of A(V)
# --------------------------------------------------------------------------- #
def test_A_has_the_expected_structure():
    A = A_lateral(REFERENCE_CAR, 15.0)
    assert A.shape == (4, 4)
    assert A[0, 1] == 1.0 and A[2, 3] == 1.0
    assert np.all(A[:, 0] == 0.0), "lateral offset must not feed back directly"


def test_damping_terms_scale_as_one_over_V():
    """The 1/V entries halve when V doubles; the stiffness entries do not move."""
    A1 = A_lateral(REFERENCE_CAR, 10.0)
    A2 = A_lateral(REFERENCE_CAR, 20.0)
    for i, j in [(1, 1), (1, 3), (3, 1), (3, 3)]:
        assert A2[i, j] == pytest.approx(A1[i, j] / 2.0, rel=1e-12)
    for i, j in [(1, 2), (3, 2)]:
        assert A2[i, j] == pytest.approx(A1[i, j], rel=1e-12)


def test_B_is_speed_independent():
    B = B_lateral(REFERENCE_CAR)
    assert B.shape == (4, 1)
    assert B[0, 0] == 0.0 and B[2, 0] == 0.0


def test_model_is_undefined_at_rest():
    with pytest.raises(ValueError):
        A_lateral(REFERENCE_CAR, 0.0)


# --------------------------------------------------------------------------- #
# The revised tracker-rate argument (design doc Section 1.2e)
# --------------------------------------------------------------------------- #
def test_closed_loop_is_stable_across_the_envelope():
    for V in (2.0, 5.0, 10.0, 15.0, 25.0):
        eigs = closed_loop_eigs(REFERENCE_CAR, V, Q_OURS, R_OURS)
        assert np.all(np.real(eigs) < 0), f"unstable closed loop at V={V}"


def test_worst_case_rate_is_not_at_the_quoted_speed():
    """Why the single-point justification had to go.

    v1.0 quoted V = 15 m/s and stopped. Sweeping the envelope puts the binding
    speed elsewhere, so 15 m/s understates the requirement -- which is the whole
    argument for producing a curve instead of a number.
    """
    speeds, _, rates = tau_slow_sweep(REFERENCE_CAR, ENVELOPE, Q_OURS, R_OURS)
    assert np.all(np.isfinite(rates))

    worst_i = int(np.argmax(rates))
    at_15 = float(rates[np.argmin(np.abs(speeds - 15.0))])

    assert speeds[worst_i] != 15.0, "binding speed happened to be the quoted one"
    assert rates[worst_i] > at_15, (
        f"worst {rates[worst_i]:.1f} Hz at V={speeds[worst_i]:.0f} "
        f"vs {at_15:.1f} Hz at V=15"
    )


def test_tau_slow_is_a_design_choice_not_a_physical_constant():
    """The honesty check behind Section 1.2e.

    tau_slow of the CLOSED loop moves by a factor of ~3 with the LQR weights, so
    deriving a tracker rate from it and presenting the result as a property of
    the vehicle is not defensible. The weights have to be declared alongside.
    """
    weightings = [
        (np.diag([1.0, 0.1, 1.0, 0.1]), np.array([[1.0]])),
        (np.eye(4), np.array([[1.0]])),
        (np.diag([10.0, 1.0, 10.0, 1.0]), np.array([[1.0]])),
    ]
    peak_rates = [
        float(np.max(tau_slow_sweep(REFERENCE_CAR, ENVELOPE, Q, R)[2]))
        for Q, R in weightings
    ]
    assert max(peak_rates) / min(peak_rates) > 2.0, (
        f"expected the weights to move the answer; got {np.round(peak_rates, 1)}"
    )


def test_plant_stiffness_rises_at_low_speed():
    """Where the 1/V terms actually bite -- and it is weighting-independent.

    This is Lecture 2's "low speed is the stiff case", correctly located in the
    OPEN-loop fastest mode rather than in the closed-loop dominant one.
    """
    taus = np.array([open_loop_tau_fast(REFERENCE_CAR, float(V)) for V in ENVELOPE])
    assert np.all(np.diff(taus) > 0), f"expected monotone in V; got {taus}"
    assert taus[-1] / taus[0] > 10.0, (
        f"stiffness ratio across the envelope only {taus[-1] / taus[0]:.1f}x"
    )


def test_chosen_rates_have_margin_across_the_envelope():
    """50 Hz tracker and 200 Hz plant, checked against what each must cover."""
    _, _, rates = tau_slow_sweep(REFERENCE_CAR, ENVELOPE, Q_OURS, R_OURS)
    assert TRACKER_HZ > float(np.max(rates)), (
        f"tracker {TRACKER_HZ} Hz below the worst-case demand {np.max(rates):.1f} Hz"
    )

    # The plant integrator must stay stable at the stiffest (slowest) speed.
    worst_eigs = np.linalg.eigvals(A_lateral(REFERENCE_CAR, float(ENVELOPE.min())))
    h_limit = rk4_stability_limit(worst_eigs)
    h_plant = 1.0 / PLANT_HZ
    assert h_plant < h_limit / 2.0, (
        f"plant step {h_plant * 1e3:.1f} ms vs RK4 limit {h_limit * 1e3:.1f} ms "
        "at the stiffest speed -- less than 2x margin"
    )


def test_tau_slow_picks_the_slowest_mode():
    eigs = np.array([-10.0 + 1j, -10.0 - 1j, -2.0 + 0j, -50.0 + 0j])
    assert tau_slow(eigs) == pytest.approx(0.5)
    assert required_rate_hz(0.5, factor=10.0) == pytest.approx(20.0)


# --------------------------------------------------------------------------- #
# Explicit-integrator stability threshold
# --------------------------------------------------------------------------- #
def test_euler_stability_limit_matches_the_analytic_bound():
    """For a real negative eigenvalue the bound is exactly h <= 2/|lambda|."""
    for lam in (-2.0, -13.7, -100.0):
        h = euler_stability_limit(np.array([lam + 0j]))
        assert h == pytest.approx(2.0 / abs(lam), rel=1e-6)


def test_rk4_stability_limit_matches_the_analytic_bound():
    """RK4 reaches z = -2.785 on the negative real axis."""
    for lam in (-2.0, -13.7, -100.0):
        h = rk4_stability_limit(np.array([lam + 0j]))
        assert h == pytest.approx(2.7853 / abs(lam), rel=1e-3)


def test_stiffness_tightens_the_explicit_step_at_low_speed():
    """Low speed is the stiff case (Lecture 2): the plant needs a smaller step.

    Stated on the OPEN loop so the claim does not depend on our LQR weights.
    """
    h_low = euler_stability_limit(np.linalg.eigvals(A_lateral(REFERENCE_CAR, 2.0)))
    h_high = euler_stability_limit(np.linalg.eigvals(A_lateral(REFERENCE_CAR, 25.0)))
    assert h_low < h_high
    # With the recovered lecture stiffnesses the affordable step grows ~8.6x
    # between the car park and the highway.
    assert h_high / h_low > 8.0


# --------------------------------------------------------------------------- #
# The lecture's reported poles
# --------------------------------------------------------------------------- #
def test_reproduces_lecture_closed_loop_eigenvalues(targets):
    cfg = targets["lqr_closed_loop"]
    missing = [k for k in ("Cf", "Cr", "Q", "R") if cfg.get(k) is None]
    if missing:
        pytest.skip(
            "config/lecture_targets.yaml: lqr_closed_loop "
            f"{missing} not filled in yet. The reported poles "
            "(-9.92+/-5.07i, -4.09+/-5.63i) depend on the lecture's weights and "
            "cornering stiffnesses and cannot be recovered without them."
        )

    from dataclasses import replace

    p = replace(REFERENCE_CAR, Cf=float(cfg["Cf"]), Cr=float(cfg["Cr"]))
    eigs = closed_loop_eigs(p, float(cfg["V"]), np.array(cfg["Q"]), np.array(cfg["R"]))
    expected = np.array([complex(re, im) for re, im in cfg["expected_eigs"]])

    got = np.sort_complex(eigs)
    want = np.sort_complex(expected)
    assert np.allclose(got, want, atol=cfg["tol"]), f"got {got}, want {want}"
