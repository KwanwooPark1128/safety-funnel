"""IDM and the calibration helpers, on synthetic data with known answers.

The exiD numbers in config/ are only as good as the functions that produced
them, and those functions are tested here without the dataset: generate data
from a known model, check the fit gets it back.
"""
from __future__ import annotations

import numpy as np
import pytest

from src.traffic.calibrate import (
    QUINTIC_WINDOW_FRACTION,
    fit_idm_spacing,
    lane_change_window,
    quintic_equivalent_T,
    simulate_follower,
)
from src.traffic.idm import TREIBER_2000, IDMParams, idm_accel

P = TREIBER_2000


# --------------------------------------------------------------------- #
# 1. The model says what IDM says
# --------------------------------------------------------------------- #
def test_standing_start_on_an_empty_road_accelerates_at_a():
    assert float(idm_accel(0.0, np.inf, 0.0, P)) == pytest.approx(P.a)


def test_at_desired_speed_on_an_empty_road_it_stops_accelerating():
    assert float(idm_accel(P.v0, np.inf, 0.0, P)) == pytest.approx(0.0, abs=1e-12)


def test_equilibrium_gap_gives_zero_acceleration():
    v = 20.0
    s_eq = (P.s0 + v * P.T) / np.sqrt(1.0 - (v / P.v0) ** P.delta)
    assert float(idm_accel(v, s_eq, 0.0, P)) == pytest.approx(0.0, abs=1e-9)


def test_closing_in_brakes_harder_than_holding_distance():
    assert float(idm_accel(20.0, 30.0, 3.0, P)) < float(idm_accel(20.0, 30.0, 0.0, P))


def test_a_receding_leader_never_pulls_harder_than_an_empty_road():
    """The max(0, .) in s*: without it a fast leader would drag the follower."""
    assert float(idm_accel(20.0, 30.0, -15.0, P)) <= float(idm_accel(20.0, np.inf, 0.0, P))


# --------------------------------------------------------------------- #
# 2. The spacing fit recovers what generated the data
# --------------------------------------------------------------------- #
def _synthetic_following(true: IDMParams, seconds: float = 40.0, dt: float = 0.2):
    """A leader that brakes and recovers, and an IDM follower behind it."""
    t = np.arange(0.0, seconds, dt)
    lead_v = 24.0 - 6.0 * np.exp(-((t - 12.0) / 3.0) ** 2) + 3.0 * np.sin(t / 5.0)
    lead_pos = 40.0 + np.concatenate([[0.0], np.cumsum(0.5 * (lead_v[1:] + lead_v[:-1]) * dt)])
    pos, v = simulate_follower(dt, lead_pos, lead_v, 0.0, 22.0, true)
    return dt, lead_pos, lead_v, pos, v


def test_spacing_fit_recovers_T_a_b_with_v0_and_s0_held():
    true = IDMParams(v0=33.0, T=1.1, s0=2.0, a=1.2, b=2.0)
    dt, lp, lv, pos, v = _synthetic_following(true)
    x0 = IDMParams(v0=33.0, T=1.6, s0=2.0, a=0.73, b=1.67)
    fit = fit_idm_spacing(dt, lp, lv, pos, v, x0=x0, free=("T", "a", "b"))

    assert fit.params.T == pytest.approx(true.T, rel=0.05)
    assert fit.params.a == pytest.approx(true.a, rel=0.15)
    assert fit.params.b == pytest.approx(true.b, rel=0.25)
    assert fit.rms < 0.05


def test_held_parameters_stay_held():
    true = IDMParams(v0=33.0, T=1.1, s0=2.0, a=1.2, b=2.0)
    dt, lp, lv, pos, v = _synthetic_following(true)
    x0 = IDMParams(v0=31.0, T=1.6, s0=3.0, a=0.73, b=1.67)
    fit = fit_idm_spacing(dt, lp, lv, pos, v, x0=x0, free=("T",))
    assert fit.params.v0 == 31.0 and fit.params.s0 == 3.0
    assert fit.params.a == 0.73 and fit.params.b == 1.67


def test_the_prior_keeps_an_unexcited_parameter_at_its_prior():
    """Steady following says nothing about b; with the prior it must not wander."""
    true = IDMParams(v0=40.0, T=1.2, s0=2.0, a=1.0, b=2.0)
    dt, v_lead = 0.2, 25.0
    # Start AT the equilibrium gap: nothing ever changes, so neither a nor b is
    # excited. (Starting further back makes the follower close in, which does
    # excite b -- and the fit then rightly moves it.)
    s_eq = (true.s0 + v_lead * true.T) / np.sqrt(1.0 - (v_lead / true.v0) ** 4)
    t = np.arange(0.0, 30.0, dt)
    lv = np.full(t.size, v_lead)
    lp = s_eq + v_lead * t
    pos, v = simulate_follower(dt, lp, lv, 0.0, v_lead, true)
    x0 = IDMParams(v0=40.0, T=1.6, s0=2.0, a=0.73, b=1.67)
    fit = fit_idm_spacing(dt, lp, lv, pos, v, x0=x0, free=("T", "a", "b"), prior_sigma=0.5)
    assert fit.params.a == pytest.approx(x0.a, rel=0.1)
    assert fit.params.b == pytest.approx(x0.b, rel=0.1)
    assert fit.params.T == pytest.approx(true.T, rel=0.05), "the gap still identifies T"


def test_a_follower_integrated_behind_itself_reproduces_the_recording():
    true = IDMParams(v0=33.0, T=1.1, s0=2.0, a=1.2, b=2.0)
    dt, lp, lv, pos, v = _synthetic_following(true)
    again, _ = simulate_follower(dt, lp, lv, 0.0, 22.0, true)
    assert np.max(np.abs(again - pos)) < 1e-12


# --------------------------------------------------------------------- #
# 3. Lane-change duration: the 10%-of-peak window and its quintic conversion
# --------------------------------------------------------------------- #
def test_quintic_window_fraction_matches_a_numerical_quintic():
    """Derived in closed form in calibrate.py; checked here by brute force."""
    u = np.linspace(0.0, 1.0, 2_000_001)
    v = 30.0 * u**2 * (1.0 - u) ** 2          # d/du of the unit quintic
    above = u[v > 0.10 * v.max()]
    assert above[-1] - above[0] == pytest.approx(QUINTIC_WINDOW_FRACTION, abs=1e-5)
    assert QUINTIC_WINDOW_FRACTION == pytest.approx(0.8269, abs=1e-4)


def test_a_measured_quintic_lane_change_converts_back_to_its_duration():
    T_true, dt = 5.0, 0.04
    t = np.arange(-3.0, T_true + 3.0, dt)
    u = np.clip(t / T_true, 0.0, 1.0)
    v_lat = 3.5 * 30.0 * u**2 * (1.0 - u) ** 2 / T_true
    i_cross = int(np.argmin(np.abs(t - T_true / 2)))
    t0, t1, peak = lane_change_window(t, v_lat, i_cross)
    assert quintic_equivalent_T(t1 - t0) == pytest.approx(T_true, abs=2 * dt)
    assert peak == pytest.approx(3.5 * 30.0 / 16.0 / T_true, rel=1e-3)


def test_no_lateral_motion_at_the_crossing_is_not_a_lane_change():
    """A lane that tapers away under a car going straight."""
    t = np.arange(0.0, 10.0, 0.04)
    assert lane_change_window(t, np.zeros_like(t), 100) is None


def test_a_pulse_cut_off_by_the_recording_has_no_duration():
    t = np.arange(0.0, 3.0, 0.04)
    v_lat = np.linspace(1.0, 0.1, t.size)
    assert lane_change_window(t, v_lat, 10) is None
