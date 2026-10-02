"""The 60-seed holdout must stay read-only, complete, and statistically honest."""
from __future__ import annotations

from hashlib import sha256
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from src.funnel import validate
from src.funnel.characterise import Deviation


def _declared_map(tmp_path):
    path = tmp_path / "fit-map.yaml"
    path.write_text(yaml.safe_dump({
        "schema_version": 2,
        "generated_by": "tools/fit_funnel.py",
        "status": validate.MAP_STATUS,
        "component_scope": "ego_tracking_only",
        "holdout_seeds_accessed": False,
        "fit_split": {"name": "design", "seed_range": [0, 249], "n_plans": 250},
        "epsilon_rows": [{"epsilon": e, "tracking_source_alpha": e / 3.0}
                         for e in validate.EPSILONS],
        "time_s": np.arange(8, dtype=float).tolist(),
        "sampling": {
            "v0_mps_uniform": [14.41, 26.54],
            "speed_offset_mps_uniform": [-7.17, 3.72],
            "funnel_holdout_transition_s_uniform": [4.06, 6.34],
        },
        "prediction_cv_component": None,
        "provenance": {
            "fit_module_path": "src/funnel/fit.py",
            "fit_module_sha256": sha256(validate.FIT_SOURCE.read_bytes()).hexdigest(),
        },
    }), encoding="utf-8")
    return path


def test_exact_one_sided_binomial_limit_and_inputs():
    zero = validate.exact_binomial_upper(0, 60)
    assert zero == pytest.approx(1.0 - 0.05 ** (1.0 / 60.0), abs=1e-12)
    assert 0.04 < zero < 0.05
    assert validate.exact_binomial_upper(1, 60) > zero
    assert validate.exact_binomial_upper(60, 60) == 1.0
    with pytest.raises(ValueError):
        validate.exact_binomial_upper(61, 60)
    with pytest.raises(ValueError):
        validate.exact_binomial_upper(0, 0)
    with pytest.raises(ValueError):
        validate.exact_binomial_upper(0, 60, confidence=1.0)


def test_map_guard_rejects_holdout_leak_or_incomplete_design(tmp_path):
    path = _declared_map(tmp_path)
    doc = yaml.safe_load(path.read_text(encoding="utf-8"))
    doc["holdout_seeds_accessed"] = True
    path.write_text(yaml.safe_dump(doc), encoding="utf-8")
    with pytest.raises(ValueError, match="holdout seeds"):
        validate._map_document(path)
    doc["holdout_seeds_accessed"] = False
    doc["fit_split"]["n_plans"] = 249
    path.write_text(yaml.safe_dump(doc), encoding="utf-8")
    with pytest.raises(ValueError, match="250 design seeds"):
        validate._map_document(path)


def test_map_guard_rejects_changed_fitter_hash(tmp_path):
    path = _declared_map(tmp_path)
    doc = yaml.safe_load(path.read_text(encoding="utf-8"))
    doc["provenance"]["fit_module_sha256"] = "0" * 64
    path.write_text(yaml.safe_dump(doc), encoding="utf-8")
    with pytest.raises(ValueError, match="fit code hash"):
        validate._map_document(path)


def test_all_60_seeds_are_evaluated_without_fitting(monkeypatch, tmp_path):
    path = _declared_map(tmp_path)
    seen_seeds: list[int] = []

    def fake_case(seed, split):
        assert split == "funnel_holdout"
        seen_seeds.append(seed)
        return SimpleNamespace(
            seed=seed, split=split,
            noise_name=("small" if (seed - 7000) % 2 == 0 else "large"),
            road=None, sampled=SimpleNamespace(t=np.array([0.0, 7.0])),
            noise=None, v0_mps=20.0, transition_s=5.0, speed_offset_mps=0.0,
        )

    def fake_track(road, sampled, noise, seed):
        lon = np.zeros(8)
        lat = np.zeros(8)
        if seed == 7000:
            lon[1] = 2.0
        if seed == 7001:
            lat[2] = 2.0
        return Deviation(t=np.arange(8, dtype=float), e_lon=lon, e_lat=lat)

    def fake_bounds(doc, epsilon, sampled, times):
        assert tuple(times) == tuple(validate.TIMES_S)
        return SimpleNamespace(
            longitudinal_m=np.ones(7), lateral_m=np.ones(7),
            out_of_support=False, out_of_support_features=(),
        )

    monkeypatch.setattr(validate, "sample_tracking_case", fake_case)
    monkeypatch.setattr(validate, "track_plan", fake_track)
    monkeypatch.setattr(validate, "evaluate_tracking_bounds", fake_bounds)
    report = validate.validate_tracking_holdout(path)

    assert seen_seeds == list(range(7000, 7060))
    assert report["seed_count"] == 60
    assert report["status"] == "synthetic_tracking_60_seed_holdout"
    assert report["source_map_sha256"] == sha256(path.read_bytes()).hexdigest()
    assert report["out_of_fit_feature_support_count"] == 0
    assert report["noise_counts"] == {"small": 30, "large": 30}
    for epsilon_row in report["epsilon_rows"]:
        assert epsilon_row["by_time"][0]["longitudinal"]["exceedances"] == 1
        assert epsilon_row["by_time"][1]["lateral"]["exceedances"] == 1
        assert epsilon_row["any_of_seven_times"]["either"]["exceedances"] == 2
        assert epsilon_row["any_of_seven_times"]["either"]["trials"] == 60
    stratified = validate.stratified_statistics_from_cases(report)
    for epsilon_row in stratified["epsilon_rows"]:
        assert epsilon_row["by_time"][0]["longitudinal"]["small"]["exceedances"] == 1
        assert epsilon_row["by_time"][1]["lateral"]["large"]["exceedances"] == 1
        both = epsilon_row["any_of_seven_times"]["either"]
        assert both["small"]["exceedances"] == 1
        assert both["large"]["exceedances"] == 1
        assert both["balanced_mixture_bonferroni_95pct_upper"] >= 2 / 60


def test_nonfinite_fitted_bound_fails_closed(monkeypatch, tmp_path):
    path = _declared_map(tmp_path)
    monkeypatch.setattr(validate, "sample_tracking_case", lambda seed, split: SimpleNamespace(
        seed=seed, split=split, noise_name="small", road=None,
        sampled=SimpleNamespace(t=np.array([0.0, 7.0])), noise=None,
        v0_mps=20.0, transition_s=5.0, speed_offset_mps=0.0,
    ))
    monkeypatch.setattr(validate, "track_plan", lambda *args: Deviation(
        t=np.arange(8, dtype=float), e_lon=np.zeros(8), e_lat=np.zeros(8)
    ))
    monkeypatch.setattr(validate, "evaluate_tracking_bounds", lambda *args: SimpleNamespace(
        longitudinal_m=np.array([np.nan] + [1.0] * 6), lateral_m=np.ones(7),
        out_of_support=False, out_of_support_features=(),
    ))
    with pytest.raises(ValueError, match="seven finite"):
        validate.validate_tracking_holdout(path)


def test_missing_integer_second_observation_fails_closed():
    dev = Deviation(t=np.array([0, 1, 2, 3, 4, 5, 6, 6.98], dtype=float),
                    e_lon=np.zeros(8), e_lat=np.zeros(8))
    with pytest.raises(ValueError, match="exact 1..7"):
        validate._at_integer_seconds(dev)
