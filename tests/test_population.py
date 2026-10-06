"""Traffic drivers are drawn from the exiD fit, with v0 conditioned on speed."""
from __future__ import annotations

import numpy as np

from src.traffic.calibrate import FIT_LOWER, FIT_UPPER
from src.traffic.idm import idm_accel
from src.traffic.population import distribution, sample_driver, sample_v0


def test_v0_is_never_below_the_speed_the_car_starts_at():
    rng = np.random.default_rng(0)
    for v in (15.0, 25.0, 35.0, 45.0, 55.0):
        draws = [sample_v0(v, rng) for _ in range(200)]
        assert min(draws) >= v


def test_unconditioned_v0_reproduces_the_free_driving_distribution():
    """From a standstill the truncation removes nothing: the draws follow the
    fitted log-normal, which itself stays within 1 m/s of exiD's free-driving
    p25/p50/p75 (config/idm_params.yaml)."""
    rng = np.random.default_rng(1)
    draws = np.array([sample_v0(0.0, rng) for _ in range(20000)])
    d = distribution()["v0"]
    for p, z in ((25, -0.6745), (50, 0.0), (75, 0.6745)):
        lognormal = np.exp(d["log_mean"] + z * d["log_std"])
        assert abs(np.percentile(draws, p) - lognormal) < 0.3
        assert abs(np.percentile(draws, p) - d[f"p{p}"]) < 1.0


def test_a_car_on_an_empty_road_does_not_brake_at_the_start():
    """The point of conditioning v0: free-road IDM acceleration at t = 0 is never
    negative, whatever speed the scene starts a car at."""
    rng = np.random.default_rng(2)
    for v in np.linspace(14.0, 40.0, 27):
        p = sample_driver(float(v), rng)
        assert float(idm_accel(v, np.inf, 0.0, p)) >= -1e-9


def test_driver_parameters_stay_inside_the_fit_box():
    rng = np.random.default_rng(3)
    for _ in range(500):
        p = sample_driver(25.0, rng)
        assert FIT_LOWER.T <= p.T <= FIT_UPPER.T
        assert FIT_LOWER.a <= p.a <= FIT_UPPER.a
        assert FIT_LOWER.b <= p.b <= FIT_UPPER.b
        assert p.s0 == distribution()["s0"]["fixed"]
