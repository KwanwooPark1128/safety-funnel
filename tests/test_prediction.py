import numpy as np
import pytest

from src.predict import rollout_constant_velocity


def test_one_vehicle_rolls_forward_at_constant_speed():
    predicted = rollout_constant_velocity(10.0, 20.0, [0.0, 1.0, 3.0])

    np.testing.assert_allclose(predicted, [10.0, 30.0, 70.0])


def test_multiple_vehicles_are_vectorized_over_the_time_axis():
    predicted = rollout_constant_velocity([0.0, 100.0], [10.0, 5.0], [0.0, 2.0])

    np.testing.assert_allclose(predicted, [[0.0, 20.0], [100.0, 110.0]])


def test_scalar_time_is_returned_as_one_time_sample():
    predicted = rollout_constant_velocity(2.0, 4.0, 2.5)

    np.testing.assert_allclose(predicted, [12.0])
    assert predicted.shape == (1,)


@pytest.mark.parametrize("speed", [-0.1, np.nan, np.inf])
def test_invalid_speed_is_rejected(speed):
    with pytest.raises(ValueError):
        rollout_constant_velocity(0.0, speed, [0.0, 1.0])


@pytest.mark.parametrize("times", [[-0.1], [np.nan], [[0.0, 1.0]]])
def test_invalid_times_are_rejected(times):
    with pytest.raises(ValueError):
        rollout_constant_velocity(0.0, 10.0, times)


def test_incompatible_vehicle_arrays_are_rejected():
    with pytest.raises(ValueError, match="broadcast-compatible"):
        rollout_constant_velocity([0.0, 1.0], [3.0, 4.0, 5.0], [1.0])

