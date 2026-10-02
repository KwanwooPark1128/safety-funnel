import numpy as np
import pytest

from src.planner.gap import (
    check_directional_clearance,
    check_gap_clearance,
    check_pairwise_clearance,
)


def test_bumper_clearance_accounts_for_vehicle_footprints_and_explicit_margin():
    result = check_gap_clearance(
        [100.0, 102.0],
        ego_length_m=4.0,
        leader_s_m=[115.0, 116.0],
        leader_length_m=4.5,
        follower_s_m=[86.0, 88.0],
        follower_length_m=4.0,
        required_clearance_m=[10.0, 9.5],
    )

    np.testing.assert_allclose(result.lead_clearance_m, [10.75, 9.75])
    np.testing.assert_allclose(result.rear_clearance_m, [10.0, 10.0])
    np.testing.assert_array_equal(result.accepted, [True, True])


def test_acceptance_compares_both_clearances_to_per_sample_requirement():
    result = check_gap_clearance(
        [100.0, 100.0],
        ego_length_m=4.0,
        leader_s_m=[112.0, 112.0],
        leader_length_m=4.0,
        follower_s_m=[88.0, 89.0],
        follower_length_m=4.0,
        required_clearance_m=[5.0, 7.5],
    )

    np.testing.assert_allclose(result.lead_clearance_m, [8.0, 8.0])
    np.testing.assert_allclose(result.rear_clearance_m, [8.0, 7.0])
    np.testing.assert_array_equal(result.accepted, [True, False])


def test_open_sides_are_infinite_and_do_not_restrict_acceptance():
    result = check_gap_clearance(
        [0.0, 10.0], ego_length_m=4.0, required_clearance_m=0.5
    )

    assert np.all(np.isinf(result.lead_clearance_m))
    assert np.all(np.isinf(result.rear_clearance_m))
    np.testing.assert_array_equal(result.accepted, [True, True])


def test_overlap_has_negative_clearance_and_is_rejected():
    result = check_gap_clearance(
        10.0, ego_length_m=5.0, leader_s_m=12.0, leader_length_m=5.0,
        required_clearance_m=0.0,
    )

    np.testing.assert_allclose(result.lead_clearance_m, [-3.0])
    np.testing.assert_array_equal(result.accepted, [False])


@pytest.mark.parametrize("value", [-0.1, np.nan, np.inf])
def test_invalid_required_clearance_is_rejected(value):
    with pytest.raises(ValueError):
        check_gap_clearance(0.0, ego_length_m=4.0, required_clearance_m=value)


def test_actor_length_without_actor_position_is_rejected():
    with pytest.raises(ValueError, match="requires leader_s_m"):
        check_gap_clearance(
            0.0, ego_length_m=4.0, required_clearance_m=0.0, leader_length_m=4.0
        )


def test_mismatched_sample_shapes_are_rejected():
    with pytest.raises(ValueError, match="broadcast-compatible"):
        check_gap_clearance(
            [0.0, 1.0], ego_length_m=4.0, required_clearance_m=0.0,
            leader_s_m=[10.0, 11.0, 12.0], leader_length_m=4.0,
        )


def test_empty_sample_series_is_rejected():
    with pytest.raises(ValueError, match="at least one sample"):
        check_gap_clearance([], ego_length_m=4.0, required_clearance_m=0.0)


def test_pairwise_clearance_is_symmetric_and_applies_per_sample_margin():
    result = check_pairwise_clearance(
        [10.0, 20.0],
        ego_length_m=4.0,
        other_s_m=[16.0, 15.0],
        other_length_m=4.0,
        required_clearance_m=[1.0, 2.0],
    )

    np.testing.assert_allclose(result.clearance_m, [2.0, 1.0])
    np.testing.assert_array_equal(result.accepted, [True, False])


def test_pairwise_clearance_rejects_overlap_even_with_zero_margin():
    result = check_pairwise_clearance(
        10.0, ego_length_m=4.0, other_s_m=11.0, other_length_m=4.0,
        required_clearance_m=0.0,
    )

    np.testing.assert_allclose(result.clearance_m, [-3.0])
    np.testing.assert_array_equal(result.accepted, [False])


def test_directional_clearance_uses_different_cog_fore_and_aft_reach():
    result = check_directional_clearance(
        [0.0, 0.0],
        ego_fore_m=[2.1, 2.1],
        ego_aft_m=[2.4, 2.4],
        other_s_m=[10.0, -10.0],
        other_fore_m=2.25,
        other_aft_m=2.25,
        required_clearance_m=0.0,
    )

    np.testing.assert_allclose(result.clearance_m, [5.65, 5.35])
    np.testing.assert_array_equal(result.accepted, [True, True])


def test_directional_clearance_rejects_negative_extents():
    with pytest.raises(ValueError, match="ego_aft_m"):
        check_directional_clearance(
            0.0,
            ego_fore_m=2.1,
            ego_aft_m=-0.1,
            other_s_m=10.0,
            other_fore_m=2.0,
            other_aft_m=2.0,
            required_clearance_m=0.0,
        )
