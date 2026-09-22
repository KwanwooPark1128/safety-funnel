"""Unit test #3 -- A(V) eigenvalues and the Euler/RK4 speed threshold.

Week 1-2 gate (design doc v6.0; DESIGN_NOTES.md).

Two speed dependences that the v1.0 rate justification conflated, both pinned
here. The CLOSED-loop dominant mode does NOT get harder at low speed: it peaks
near V = 8-10 m/s (`test_worst_case_rate_is_not_at_the_quoted_speed`) and moves
3x with the LQR weights (`test_tau_slow_is_a_design_choice_not_a_physical_constant`).
The 1/V divergence lives in the OPEN-loop fastest mode instead
(`test_plant_stiffness_rises_at_low_speed`), where it constrains the plant
integrator step, not the tracker rate.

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
    A_sideslip_yaw,
    B_lateral,
    closed_loop_eigs,
    euler_stability_limit,
    min_speed_for_step,
    open_loop_tau_fast,
    required_rate_hz,
    rk4_stability_limit,
    tau_slow,
    tau_slow_sweep,
)

# Rates the project commits to (DESIGN_NOTES.md).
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
# The revised tracker-rate argument (DESIGN_NOTES.md section 10)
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
    """The honesty check behind the tracker-rate argument.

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


def test_reproduces_lecture_open_loop_table(targets):
    """The p.28 table "A Failure You Will Meet", every row and both R columns.

    This is the table Cf and Cr were recovered from, so it is not independent
    evidence -- but it IS the regression guard: if anyone edits A(vx) or the
    stiffnesses, this breaks loudly instead of quietly shifting every result.
    """
    cfg = targets["open_loop_stability"]
    Ts = cfg["Ts"]

    for row in cfg["rows"]:
        vx = row["vx"]
        A = A_sideslip_yaw(REFERENCE_CAR, vx)

        got = np.sort_complex(np.linalg.eigvals(A))
        want = np.sort_complex(np.array([complex(re, im) for re, im in row["eigs"]]))
        assert np.allclose(got, want, atol=cfg["tol_eig"]), (
            f"vx={vx}: eigenvalues {got} vs lecture {want}"
        )

        # Amplification per step: |R(Ts*lambda)| for each scheme (lecture p.24).
        z = Ts * np.linalg.eigvals(A)
        r_euler = float(np.max(np.abs(1.0 + z)))
        r_rk4 = float(np.max(np.abs(1 + z + z**2 / 2 + z**3 / 6 + z**4 / 24)))

        assert r_euler == pytest.approx(row["R_euler"], abs=cfg["tol_amp"]), (
            f"vx={vx}: |R_Euler| {r_euler:.2f} vs lecture {row['R_euler']}"
        )
        assert r_rk4 == pytest.approx(row["R_rk4"], abs=cfg["tol_amp"]), (
            f"vx={vx}: |R_RK4| {r_rk4:.2f} vs lecture {row['R_rk4']}"
        )


def test_rk4_is_worse_than_euler_at_the_lowest_speed(targets):
    """The counter-intuitive row: four times the cost and it diverges harder.

    Outside the stability region the z^4/24 term dominates, so the higher-order
    scheme blows up faster. Lecture p.28: "RK4 does not rescue the low-speed
    rows." Worth a test of its own -- it is the reason we do not reach for RK4 to
    fix a low-speed problem.
    """
    rows = {r["vx"]: r for r in targets["open_loop_stability"]["rows"]}
    assert rows[2.0]["R_rk4"] > rows[2.0]["R_euler"], "lecture data itself disagrees"

    A = A_sideslip_yaw(REFERENCE_CAR, 2.0)
    z = 0.1 * np.linalg.eigvals(A)
    r_euler = float(np.max(np.abs(1.0 + z)))
    r_rk4 = float(np.max(np.abs(1 + z + z**2 / 2 + z**3 / 6 + z**4 / 24)))

    assert r_euler > 1.0 and r_rk4 > 1.0, "both should diverge at 2 m/s with Ts=0.1"
    assert r_rk4 > r_euler


def test_reproduces_lecture_min_speed_for_10hz(targets):
    """p.29: with Ts = 0.1 s, Euler needs 6.6 m/s and RK4 needs 5.3 m/s.

    The same failure as p.28 read along the speed axis. RK4 moves the threshold
    by about 1.3 m/s and leaves the failure in place -- which is why the slide's
    three honest fixes are a shorter step, an implicit step, or swapping to the
    kinematic model below walking pace.
    """
    cfg = targets["min_speed_for_10hz"]
    Ts, tol = cfg["Ts"], cfg["tol_mps"]

    v_euler = min_speed_for_step(REFERENCE_CAR, Ts, euler_stability_limit)
    v_rk4 = min_speed_for_step(REFERENCE_CAR, Ts, rk4_stability_limit)

    assert v_euler == pytest.approx(cfg["euler_mps"], abs=tol), (
        f"Euler needs {v_euler:.2f} m/s, lecture says {cfg['euler_mps']}"
    )
    assert v_rk4 == pytest.approx(cfg["rk4_mps"], abs=tol), (
        f"RK4 needs {v_rk4:.2f} m/s, lecture says {cfg['rk4_mps']}"
    )
    assert v_rk4 < v_euler, "RK4 should move the threshold down, not up"


def test_plant_rate_clears_the_threshold_everywhere(targets):
    """Our 200 Hz plant must be stable across the whole scenario envelope.

    The lecture's point is that 10 Hz is unavailable below ~5-6 m/s. Our
    scenarios go down to 2 m/s, so this checks the rate we actually chose rather
    than the one the slide warns about.
    """
    v_rk4_200 = min_speed_for_step(
        REFERENCE_CAR, 1.0 / PLANT_HZ, rk4_stability_limit, v_lo=0.05, v_hi=40.0
    )
    assert v_rk4_200 < 2.0, (
        f"200 Hz only stable above {v_rk4_200:.2f} m/s, but scenarios reach 2 m/s"
    )
