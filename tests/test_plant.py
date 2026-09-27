"""The plant and the sensor: what the experiment treats as the real car.

Everything the margin will measure passes through here, so each actuator effect
is pinned on its own: the lag is first order with the cited time constant, dead
time delays the command by exactly its length, the rack cannot slew
faster than it can, braking costs cornering grip, and the noise is the size the
citation says, reproducible from its seed and applied to the pose only.
"""
from __future__ import annotations

import math

import numpy as np
import pytest

from src.model import DynamicBicycle
from src.model.params import REFERENCE_CAR as P
from src.sim.plant import (
    PLANT_HZ,
    STEERING_AUTOWARE_SIM,
    STEERING_COSTLEY_2017,
    Plant,
    PlantConfig,
)
from src.sim.sensor import NOISE_LEVELS, REID_FREEWAY_95, Z95, Sensor

H = 1.0 / PLANT_HZ


# --------------------------------------------------------------------- #
# 1. Steering actuator
# --------------------------------------------------------------------- #
def test_steering_lag_is_first_order_with_the_declared_time_constant():
    """After one time constant a step has covered 1 - 1/e of the way."""
    plant = Plant(P, PlantConfig(steer_rate_limit=False))
    plant.reset([0, 0, 0, 20.0, 0, 0])
    step = 0.02
    n = round(P.tau_steer / H)
    for _ in range(n):
        plant.actuate(0.0, step)
    assert plant.delta / step == pytest.approx(1.0 - math.exp(-1.0), rel=1e-9)


def test_the_lag_is_the_one_measured_on_a_car():
    """Costley et al. 2017, Ford Focus Electric: tau = 0.2 s. Not a tuned number."""
    assert P.tau_steer == pytest.approx(STEERING_COSTLEY_2017["tau_steer"])
    assert P.steer_dead_time == 0.0


def test_dead_time_delays_the_command_by_exactly_its_length():
    """Autoware's configuration: nothing moves until 0.24 s have passed."""
    cfg = PlantConfig(steer_rate_limit=False, **STEERING_AUTOWARE_SIM)
    plant = Plant(P, cfg)
    plant.reset([0, 0, 0, 20.0, 0, 0])
    dead = round(STEERING_AUTOWARE_SIM["steer_dead_time"] / H)
    moved = [plant.actuate(0.0, 0.02)[1] for _ in range(dead + 1)]
    assert all(m == 0.0 for m in moved[:dead])
    assert moved[dead] > 0.0


def test_the_rack_cannot_slew_faster_than_it_can():
    plant = Plant(P)
    plant.reset([0, 0, 0, 20.0, 0, 0])
    history = [plant.actuate(0.0, 0.4)[1] for _ in range(40)]
    rates = np.diff([0.0, *history]) / H
    assert np.max(np.abs(rates)) <= P.delta_rate_max + 1e-12
    assert np.max(np.abs(rates)) == pytest.approx(P.delta_rate_max)


def test_the_steering_stop_holds():
    plant = Plant(P, PlantConfig(steer_rate_limit=False, tau_steer=0.0))
    plant.reset([0, 0, 0, 5.0, 0, 0])
    plant.actuate(0.0, 2.0)
    assert plant.delta == pytest.approx(P.delta_max)


def test_acceleration_is_limited_by_the_car_and_by_the_road():
    plant = Plant(P)
    plant.reset([0, 0, 0, 20.0, 0, 0])
    assert plant.actuate(99.0, 0.0)[0] == pytest.approx(P.a_max)
    # a_min = -8 is more than mu*g = 7.85 can deliver; the road wins.
    assert plant.actuate(-99.0, 0.0)[0] > P.a_min
    assert abs(plant.actuate(-99.0, 0.0)[0]) < P.mu * P.g


def test_with_no_lag_and_no_saturation_the_plant_is_the_model():
    """Everything the plant adds is actuator; the dynamics are the shared graph."""
    cfg = PlantConfig(tyre_saturation=False, tau_steer=0.0, steer_rate_limit=False)
    plant = Plant(P, cfg)
    x0 = [0.0, 0.0, 0.0, 15.0, 0.0, 0.0]
    plant.reset(x0)
    for _ in range(400):
        plant.step(0.5, 0.03)
    ref = DynamicBicycle(P).rollout(x0, [0.5, 0.03], H, 400)
    np.testing.assert_allclose(plant.x, np.array(ref).ravel(), atol=1e-12)


# --------------------------------------------------------------------- #
# 2. Tyres: saturation and combined slip
# --------------------------------------------------------------------- #
def _steady_lateral_accel(a_long: float, delta: float = 0.08, v: float = 20.0) -> float:
    """Lateral acceleration after 2 s of a held steer, with a held longitudinal command."""
    plant = Plant(P, PlantConfig(tau_steer=0.0, steer_rate_limit=False))
    plant.reset([0.0, 0.0, 0.0, v, 0.0, 0.0])
    for _ in range(round(2.0 / H)):
        plant.step(a_long, delta)
    vx, r = plant.x[3], plant.x[5]
    return abs(vx * r)


def test_saturated_tyres_cap_cornering_below_mu_g():
    assert _steady_lateral_accel(0.0, delta=0.3) < P.mu * P.g


def test_braking_costs_cornering_grip():
    """Friction circle: the same steer corners less while braking hard."""
    coasting = _steady_lateral_accel(0.0, delta=0.3)
    braking = _steady_lateral_accel(-6.0, delta=0.3)
    assert braking < 0.8 * coasting


# --------------------------------------------------------------------- #
# 3. Sensor
# --------------------------------------------------------------------- #
X = np.array([10.0, -2.0, 0.3, 20.0, 0.1, 0.02])


def test_no_noise_means_the_truth():
    s = Sensor(NOISE_LEVELS["none"], seed=3, dt=0.02)
    np.testing.assert_array_equal(s.measure(X), X)


def test_the_same_seed_gives_the_same_noise():
    a = [Sensor(NOISE_LEVELS["large"], seed=7, dt=0.02).measure(X) for _ in range(2)]
    np.testing.assert_array_equal(a[0], a[1])
    b = Sensor(NOISE_LEVELS["large"], seed=8, dt=0.02).measure(X)
    assert not np.array_equal(a[0], b)


def test_only_the_pose_is_perturbed():
    m = Sensor(NOISE_LEVELS["large"], seed=1, dt=0.02).measure(X)
    np.testing.assert_array_equal(m[3:], X[3:])
    assert not np.array_equal(m[:3], X[:3])


def test_large_noise_sits_at_the_freeway_requirement():
    """1.96 sigma equals Reid et al.'s 95% bound, measured in the body frame."""
    s = Sensor(NOISE_LEVELS["large"], seed=0, dt=0.02)
    x = np.array([0.0, 0.0, 0.0, 20.0, 0.0, 0.0])      # heading 0: body = world
    err = np.array([s.measure(x)[:3] for _ in range(40_000)])
    assert np.std(err[:, 0]) * Z95 == pytest.approx(REID_FREEWAY_95["longitudinal_m"], rel=0.03)
    assert np.std(err[:, 1]) * Z95 == pytest.approx(REID_FREEWAY_95["lateral_m"], rel=0.03)
    assert math.degrees(np.std(err[:, 2])) * Z95 == pytest.approx(
        REID_FREEWAY_95["attitude_deg"], rel=0.03)


def test_small_is_half_of_large():
    small, large = NOISE_LEVELS["small"], NOISE_LEVELS["large"]
    assert small.sigma_lat == pytest.approx(0.5 * large.sigma_lat)
    assert small.sigma_lon == pytest.approx(0.5 * large.sigma_lon)
    assert small.sigma_psi == pytest.approx(0.5 * large.sigma_psi)
