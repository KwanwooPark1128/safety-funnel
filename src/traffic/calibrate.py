"""Turning measured trajectories into model parameters. Pure functions, no I/O.

tools/exid_extract.py reads the dataset and calls these; the tests call them on
synthetic data with known answers, so nothing here needs the dataset to be
checked.

    fit_idm                 per-vehicle IDM by least squares on acceleration
    simulate_follower       replay a leader, integrate the follower under IDM
    quintic_equivalent_T    measured lane-change duration -> the planner's T
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares

from .idm import FIT_NAMES, IDMParams, TREIBER_2000, idm_accel

# Search box for the fit. Wide enough not to decide the answer, narrow enough to
# keep a poorly excited parameter from running off to a meaningless value.
# How often a fit lands ON a bound is reported, because that is what an
# unidentified parameter looks like.
FIT_LOWER = IDMParams(v0=10.0, T=0.3, s0=0.5, a=0.2, b=0.3)
FIT_UPPER = IDMParams(v0=50.0, T=3.5, s0=8.0, a=5.0, b=6.0)


@dataclass(frozen=True)
class IDMFit:
    params: IDMParams
    rms: float            # acceleration residual RMS          [m/s^2]
    n: int                # samples used
    at_bound: tuple[str, ...]   # parameters that ended on the search box


def _vec(p: IDMParams) -> np.ndarray:
    return np.array([getattr(p, k) for k in FIT_NAMES])


def fit_idm(v, gap, dv, a_obs, x0: IDMParams = TREIBER_2000) -> IDMFit:
    """Least squares on the acceleration residual, the objective the design declared.

    Acceleration-based calibration is the cheap choice and it is known to
    reproduce spacing worse than a trajectory-based fit (Punzo et al., 2021).
    That is why the fit is judged by `simulate_follower` on held-out data, not
    by its own residual.
    """
    v, gap, dv, a_obs = (np.asarray(z, dtype=float) for z in (v, gap, dv, a_obs))
    lo, hi = _vec(FIT_LOWER), _vec(FIT_UPPER)

    def residual(theta):
        return idm_accel(v, gap, dv, IDMParams(*theta)) - a_obs

    sol = least_squares(residual, np.clip(_vec(x0), lo, hi), bounds=(lo, hi),
                        x_scale=hi - lo, method="trf")
    theta = sol.x
    tol = 1e-3 * (hi - lo)
    at_bound = tuple(k for k, t, l, h, e in zip(FIT_NAMES, theta, lo, hi, tol)
                     if t - l < e or h - t < e)
    return IDMFit(params=IDMParams(*theta), rms=float(np.sqrt(np.mean(sol.fun**2))),
                  n=int(v.size), at_bound=at_bound)


def fit_idm_spacing(dt: float, leader_pos, leader_v, pos, v,
                    x0: IDMParams = TREIBER_2000,
                    free: tuple[str, ...] = FIT_NAMES,
                    prior_sigma: float | None = None,
                    gap_sigma: float = 1.0) -> IDMFit:
    """Least squares on the SPACING a replayed follower would keep.

    The follower is integrated behind the recorded leader from its recorded
    initial state, and the residual is simulated minus recorded gap -- the
    objective Punzo et al. (Transp. Res. C, 2021) recommend over acceleration.

    `free` names the parameters to fit; the rest are held at `x0`. Steady
    highway following cannot identify all five: s0 only matters near
    standstill, and v0 trades off against T along a ridge whenever the
    follower is below its desired speed. tools/exid_extract.py therefore fixes
    them from elsewhere and fits only what the data can see.

    `prior_sigma` adds a weak log-normal prior centred on `x0` (a MAP fit): the
    residual gains (log theta - log theta0) / prior_sigma next to the spacing
    errors in units of `gap_sigma`. Where a segment excites a parameter the
    data wins; where it does not -- b in a stretch without braking -- the
    parameter stays at x0 instead of sliding onto the search box.
    """
    leader_pos, leader_v, pos, v = (np.asarray(z, dtype=float)
                                    for z in (leader_pos, leader_v, pos, v))
    free_idx = [FIT_NAMES.index(k) for k in free]
    base = _vec(x0)
    lo, hi = _vec(FIT_LOWER)[free_idx], _vec(FIT_UPPER)[free_idx]
    gap_obs = leader_pos - pos

    def params(theta) -> IDMParams:
        full = base.copy()
        full[free_idx] = theta
        return IDMParams(*full, delta=x0.delta)

    log_prior = np.log(base[free_idx])

    def spacing_error(theta):
        sim, _ = simulate_follower(dt, leader_pos, leader_v, float(pos[0]), float(v[0]),
                                   params(theta))
        return (leader_pos - sim) - gap_obs

    def residual(theta):
        r = spacing_error(theta) / gap_sigma
        if prior_sigma is None:
            return r
        return np.concatenate([r, (np.log(theta) - log_prior) / prior_sigma])

    sol = least_squares(residual, np.clip(base[free_idx], lo, hi), bounds=(lo, hi),
                        x_scale=hi - lo, diff_step=1e-3, method="trf")
    tol = 1e-3 * (hi - lo)
    at_bound = tuple(k for k, t, l, h, e in zip(free, sol.x, lo, hi, tol)
                     if t - l < e or h - t < e)
    err = spacing_error(sol.x)
    return IDMFit(params=params(sol.x), rms=float(np.sqrt(np.mean(err**2))),
                  n=int(v.size), at_bound=at_bound)


def simulate_follower(dt: float, leader_pos, leader_v, pos0: float, v0: float,
                      p: IDMParams) -> tuple[np.ndarray, np.ndarray]:
    """Integrate a follower behind a replayed leader.

    Positions are the follower's FRONT bumper and the leader's REAR bumper on a
    common axis, so gap = leader_pos - pos. Ballistic update, the scheme
    recommended for IDM at a fixed step (Treiber & Kanagaraj, Physica A, 2015).
    """
    leader_pos = np.asarray(leader_pos, dtype=float)
    leader_v = np.asarray(leader_v, dtype=float)
    n = leader_pos.size
    pos = np.empty(n)
    vel = np.empty(n)
    pos[0], vel[0] = pos0, v0
    for k in range(n - 1):
        acc = float(idm_accel(vel[k], leader_pos[k] - pos[k], vel[k] - leader_v[k], p))
        v_next = max(0.0, vel[k] + acc * dt)
        pos[k + 1] = pos[k] + 0.5 * (vel[k] + v_next) * dt
        vel[k + 1] = v_next
    return pos, vel


# --------------------------------------------------------------------------- #
# Lane-change duration
# --------------------------------------------------------------------------- #
# The planner's lane change is a quintic whose lateral speed is proportional to
# u^2 (1-u)^2 and is exactly zero at both ends -- so "how long did it take" has
# no threshold-free answer on measured data, where lateral speed never reaches
# zero. We measure the time the lateral speed stays above 10% of its peak, and
# convert: for the quintic that window is a fixed fraction of T,
#
#     u^2 (1-u)^2 = 0.1 * (1/16)   ->   u = (1 - sqrt(1 - 4/sqrt(160))) / 2
#     fraction = 1 - 2u = 0.8269
#
# so T = measured / 0.8269. The number is a property of the quintic, not a
# tuning knob; tests/test_calibration.py derives it independently.
LC_THRESHOLD = 0.10
QUINTIC_WINDOW_FRACTION = float(np.sqrt(1.0 - 4.0 * np.sqrt(LC_THRESHOLD / 16.0)))


def lane_change_window(t, v_lat, i_cross: int, threshold: float = LC_THRESHOLD):
    """(t_start, t_end, peak) of the lateral-speed pulse that contains frame i_cross.

    `v_lat` is signed toward the target lane. Returns None if the vehicle was
    not moving sideways at the crossing (a lane that tapered away under it).
    """
    t = np.asarray(t, dtype=float)
    v = np.asarray(v_lat, dtype=float)
    if v[i_cross] <= 0.0:
        return None

    # The pulse is the connected stretch of positive lateral speed through the
    # crossing; its own peak sets the threshold.
    lo = i_cross
    while lo > 0 and v[lo - 1] > 0.0:
        lo -= 1
    hi = i_cross
    while hi < v.size - 1 and v[hi + 1] > 0.0:
        hi += 1
    peak = float(np.max(v[lo:hi + 1]))

    above = v > threshold * peak
    lo = i_cross
    while lo > 0 and above[lo - 1]:
        lo -= 1
    hi = i_cross
    while hi < v.size - 1 and above[hi + 1]:
        hi += 1
    # A pulse cut off by the edge of the recording has no measurable duration.
    if lo == 0 or hi == v.size - 1:
        return None
    return float(t[lo]), float(t[hi]), peak


def quintic_equivalent_T(measured_window: float) -> float:
    """The quintic duration T whose 10%-of-peak window equals the measured one."""
    return measured_window / QUINTIC_WINDOW_FRACTION
