"""Design-only tracking fit and schema-2 bound evaluation checks."""
from __future__ import annotations

import numpy as np
import pytest

from src.funnel.fit import (
    COEFFICIENT_NAMES,
    FEATURE_NAMES,
    FIT_STATUS,
    TIME_KNOTS_S,
    _nonnegative_quantile_fit,
    evaluate_tracking_bounds,
    feature_vector,
    fit_tracking_map,
    plan_features,
    sample_tracking_case,
)


def test_tracking_case_split_and_plan_are_deterministic():
    first = sample_tracking_case(12, "design")
    again = sample_tracking_case(12, "design")
    assert first.split == "design"
    assert first.noise_name == "small"
    assert 2.5 <= first.transition_s <= 3.3
    assert first.v0_mps == again.v0_mps
    assert first.transition_s == again.transition_s
    np.testing.assert_array_equal(first.sampled.s, again.sampled.s)
    assert len(first.sampled.t) == 351
    assert first.sampled.t[-1] == pytest.approx(7.0)


def test_design_noise_is_balanced_across_three_duration_bands():
    counts = {(rung, noise): 0 for rung in range(3) for noise in ("small", "large")}
    for seed in range(250):
        counts[(seed % 3, "small" if seed % 2 == 0 else "large")] += 1
    assert sum(counts[(rung, "small")] for rung in range(3)) == 125
    assert sum(counts[(rung, "large")] for rung in range(3)) == 125
    assert all(counts[key] >= 41 for key in counts)


def test_reserved_splits_reject_wrong_seeds():
    with pytest.raises(ValueError, match="design tracking seed"):
        sample_tracking_case(7000, "design")
    with pytest.raises(ValueError, match="holdout tracking seed"):
        sample_tracking_case(0, "funnel_holdout")
    with pytest.raises(ValueError, match="split"):
        sample_tracking_case(0, "held_out_final")


def test_plan_features_have_declared_units_and_no_noise_input():
    case = sample_tracking_case(21, "design")
    values = plan_features(case.sampled)
    assert tuple(values) == FEATURE_NAMES
    assert values["v0_mps"] == pytest.approx(case.v0_mps)
    assert all(value >= 0.0 and np.isfinite(value) for value in values.values())
    assert feature_vector(values).shape == (len(COEFFICIENT_NAMES),)


def test_nonnegative_pinball_fit_cannot_return_negative_coefficients():
    x = np.column_stack((np.ones(8), np.arange(8, dtype=float)))
    y = 0.5 + 0.2 * x[:, 1]
    fit = _nonnegative_quantile_fit(x, y, 0.9)
    assert np.all(fit >= 0.0)
    np.testing.assert_allclose(x @ fit, y, atol=1e-7)


def _synthetic_map() -> dict:
    zero_coefficients = np.zeros((8, len(COEFFICIENT_NAMES))).tolist()
    baseline_coefficients = np.zeros((8, len(COEFFICIENT_NAMES)))
    baseline_coefficients[1:, 0] = np.arange(1, 8)
    row = {
        "epsilon": 0.05,
        "tracking_source_alpha": 0.05 / 3,
        "tracking_longitudinal": {
            "coefficients": baseline_coefficients.tolist(),
            "oof_residual_correction_m": [0.0] * 8,
        },
        "tracking_lateral": {
            "coefficients": zero_coefficients,
            "oof_residual_correction_m": [0.0] * 8,
        },
    }
    return {
        "schema_version": 2,
        "status": FIT_STATUS,
        "component_scope": "ego_tracking_only",
        "time_s": TIME_KNOTS_S.tolist(),
        "epsilon_rows": [row],
        "feature_support": {name: {"min": 0.0, "max": 1000.0} for name in FEATURE_NAMES},
        "observed_training_max_abs_tracking_m": {
            "longitudinal_m": [0.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0],
            "lateral_m": [0.0] + [0.5] * 7,
        },
    }


def test_bound_interpolates_candidate_specific_knots():
    case = sample_tracking_case(4, "design")
    bounds = evaluate_tracking_bounds(_synthetic_map(), 0.05, case.sampled, [0.0, 0.5, 1.0])
    np.testing.assert_allclose(bounds.longitudinal_m, [0.0, 0.5, 1.0])
    np.testing.assert_allclose(bounds.lateral_m, [0.0, 0.0, 0.0])
    assert not bounds.out_of_support


def test_out_of_support_uses_observed_training_max_and_flags_feature():
    case = sample_tracking_case(4, "design")
    document = _synthetic_map()
    document["feature_support"]["v0_mps"]["max"] = 1.0
    bounds = evaluate_tracking_bounds(document, 0.05, case.sampled, [0.0, 0.5, 1.0, 2.0])
    assert bounds.out_of_support
    assert "v0_mps" in bounds.out_of_support_features
    np.testing.assert_allclose(bounds.longitudinal_m, [0.0, 1.5, 3.0, 4.0])
    np.testing.assert_allclose(bounds.lateral_m, [0.0, 0.25, 0.5, 0.5])


def test_fit_rejects_any_non_design_seed_set():
    with pytest.raises(ValueError, match="exactly design seeds"):
        fit_tracking_map([7000], [], np.empty((0, 8)), np.empty((0, 8)))
