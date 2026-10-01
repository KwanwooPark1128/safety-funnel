"""Independent, synthetic 60-seed check of the fitted *ego tracking* map.

The map is fitted using design seeds 0..249.  This module opens only the
predeclared funnel holdout seeds 7000..7059, exactly once per run, and never
fits or adjusts the map.  The seven integer-second checks are pointwise; an
``any_of_seven_times`` event is not a continuous-time whole-plan guarantee.
Other vehicles and their CV prediction errors are absent from this experiment.
"""
from __future__ import annotations

from hashlib import sha256
from pathlib import Path
from typing import Any, Mapping

import numpy as np
import yaml
from scipy.stats import beta

from .characterise import track_plan
from .fit import evaluate_tracking_bounds, sample_tracking_case


REPO = Path(__file__).resolve().parents[2]
EXID_SUMMARY = REPO / "config" / "exid_merge.yaml"
FIT_SOURCE = REPO / "src" / "funnel" / "fit.py"
HOLDOUT_SEEDS = tuple(range(7000, 7060))
TIMES_S = np.arange(1.0, 8.0, dtype=np.float64)
EPSILONS = (0.20, 0.10, 0.05, 0.01)
CONFIDENCE = 0.95
MAP_STATUS = "provisional_situation_conditioned_tracking_fit_not_holdout_validated"
COMPONENTS = ("longitudinal", "lateral", "either")


def exact_binomial_upper(exceedances: int, trials: int, confidence: float = CONFIDENCE) -> float:
    """Clopper-Pearson one-sided upper limit, for one Bernoulli endpoint."""
    if (not isinstance(exceedances, int) or not isinstance(trials, int)
            or trials < 1 or not 0 <= exceedances <= trials):
        raise ValueError("exceedances/trials must be integers with 0 <= exceedances <= trials")
    if not np.isfinite(confidence) or not 0.0 < confidence < 1.0:
        raise ValueError("confidence must lie strictly between zero and one")
    if exceedances == trials:
        return 1.0
    return float(beta.ppf(confidence, exceedances + 1, trials - exceedances))


def _map_document(map_path: Path) -> tuple[dict[str, Any], str]:
    raw = map_path.read_bytes()
    document = yaml.safe_load(raw.decode("utf-8"))
    if not isinstance(document, dict) or document.get("schema_version") != 2:
        raise ValueError("tracking map must have schema_version: 2")
    if document.get("generated_by") != "tools/fit_funnel.py":
        raise ValueError("tracking map must identify the declared design fitter")
    if document.get("status") != MAP_STATUS or document.get("component_scope") != "ego_tracking_only":
        raise ValueError("tracking map must be the provisional ego-tracking-only fit")
    if document.get("holdout_seeds_accessed") is not False:
        raise ValueError("tracking map does not attest that holdout seeds were untouched")
    provenance = document.get("provenance")
    if (not isinstance(provenance, dict)
            or provenance.get("fit_module_path") != "src/funnel/fit.py"
            or provenance.get("fit_module_sha256") != sha256(FIT_SOURCE.read_bytes()).hexdigest()):
        raise ValueError("tracking map fit code hash differs from the current fitter")
    fit_split = document.get("fit_split")
    if not isinstance(fit_split, dict) or fit_split.get("name") != "design" or (
        fit_split.get("seed_range") != [0, 249] or fit_split.get("n_plans") != 250
    ):
        raise ValueError("tracking map must be fitted on all and only 250 design seeds")
    rows = document.get("epsilon_rows")
    if not isinstance(rows, list) or len(rows) != len(EPSILONS):
        raise ValueError("tracking map must contain all four declared epsilon rows")
    try:
        eps = [float(row["epsilon"]) for row in rows]
    except (TypeError, ValueError, KeyError) as exc:
        raise ValueError("tracking map epsilon rows are malformed") from exc
    if sorted(eps) != sorted(EPSILONS) or len(set(eps)) != len(eps):
        raise ValueError("tracking map epsilon rows differ from the declared sweep")
    for row in rows:
        if not np.isclose(float(row.get("tracking_source_alpha", np.nan)),
                          float(row["epsilon"]) / 3.0, rtol=0.0, atol=1e-12):
            raise ValueError("tracking map source allocation must be epsilon/3")
    if document.get("time_s") != list(np.arange(8, dtype=float)):
        raise ValueError("tracking map must have integer time knots 0..7 s")
    if document.get("prediction_cv_component") is not None:
        raise ValueError("tracking holdout cannot validate a map with an included CV component")
    sampling = document.get("sampling")
    exid = yaml.safe_load(EXID_SUMMARY.read_text(encoding="utf-8"))
    expected = {
        "v0_mps_uniform": [float(exid["merges"]["entry_speed_mps"][key])
                           for key in ("p5", "p95")],
        "speed_offset_mps_uniform": [
            float(exid["accepted_gap"]["ego_minus_lead_speed_mps"][key])
            for key in ("p5", "p95")
        ],
        "funnel_holdout_transition_s_uniform": [
            float(exid["lane_change"]["quintic_T_s"][key])
            for key in ("p5", "p50")
        ],
    }
    if not isinstance(sampling, dict) or any(sampling.get(name) != bounds
                                              for name, bounds in expected.items()):
        raise ValueError("tracking map sampling ranges differ from exiD summary")
    return document, sha256(raw).hexdigest()


def _at_integer_seconds(deviation: Any) -> tuple[np.ndarray, np.ndarray]:
    t = np.asarray(deviation.t, dtype=np.float64)
    lon = np.asarray(deviation.e_lon, dtype=np.float64)
    lat = np.asarray(deviation.e_lat, dtype=np.float64)
    if (t.ndim != 1 or lon.ndim != 1 or lat.ndim != 1
            or len(t) != len(lon) or len(t) != len(lat) or len(t) < 8
            or not (np.all(np.isfinite(t)) and np.all(np.isfinite(lon))
                    and np.all(np.isfinite(lat))) or np.any(np.diff(t) <= 0)):
        raise ValueError("tracking trace must have finite, matching, strictly ordered arrays")
    indices = np.searchsorted(t, TIMES_S)
    if (np.any(indices >= len(t))
            or not np.allclose(t[indices], TIMES_S, rtol=0.0, atol=1e-9)):
        raise ValueError("tracking trace does not include exact 1..7 s observations")
    return np.abs(lon[indices]), np.abs(lat[indices])


def _finite_bounds(values: Any, label: str) -> np.ndarray:
    result = np.asarray(values, dtype=np.float64)
    if result.shape != TIMES_S.shape or not np.all(np.isfinite(result)) or np.any(result < 0):
        raise ValueError(f"{label} must have seven finite, nonnegative bounds")
    return result


def _rate(exceedances: int, trials: int) -> dict[str, float | int]:
    return {
        "exceedances": int(exceedances),
        "trials": int(trials),
        "observed_rate": float(exceedances / trials),
        "one_sided_95pct_upper": exact_binomial_upper(exceedances, trials),
    }


def validate_tracking_holdout(map_path: str | Path) -> dict[str, Any]:
    """Run fixed 60-case validation and return an auditable JSON-ready record.

    Never call this while fitting or revising the map.  A source hash change
    during the run aborts the result; validation does not write to the map.
    """
    source_path = Path(map_path).resolve(strict=True)
    document, map_sha = _map_document(source_path)
    exid_sha = sha256(EXID_SUMMARY.read_bytes()).hexdigest()
    fit_source_sha = sha256(FIT_SOURCE.read_bytes()).hexdigest()
    sampling = document["sampling"]

    counts = {
        eps: {
            "by_time": {component: np.zeros(len(TIMES_S), dtype=np.int64)
                        for component in COMPONENTS},
            "any_of_seven_times": {component: 0 for component in COMPONENTS},
        }
        for eps in EPSILONS
    }
    cases: list[dict[str, Any]] = []
    noise_names: list[str] = []
    out_of_support_seeds: list[int] = []
    for seed in HOLDOUT_SEEDS:
        case = sample_tracking_case(seed, "funnel_holdout")
        if case.seed != seed or case.split != "funnel_holdout":
            raise ValueError(f"holdout sampler returned a different seed or split for {seed}")
        if case.noise_name not in ("small", "large"):
            raise ValueError("holdout requires the predeclared small/large noise mixture")
        if case.noise_name != ("small" if (seed - 7000) % 2 == 0 else "large"):
            raise ValueError("holdout noise assignment differs from preregistered parity rule")
        for value, key in (
            (case.v0_mps, "v0_mps_uniform"),
            (case.speed_offset_mps, "speed_offset_mps_uniform"),
            (case.transition_s, "funnel_holdout_transition_s_uniform"),
        ):
            low, high = sampling[key]
            if not np.isfinite(value) or not low <= value <= high:
                raise ValueError(f"holdout case {seed} lies outside declared {key} range")
        if (not np.isclose(float(case.sampled.t[0]), 0.0, atol=1e-12)
                or not np.isclose(float(case.sampled.t[-1]), 7.0, atol=1e-9)):
            raise ValueError("holdout plan must cover the full 7 s horizon")
        noise_names.append(case.noise_name)
        deviation = track_plan(case.road, case.sampled, case.noise, seed)
        abs_lon, abs_lat = _at_integer_seconds(deviation)
        row: dict[str, Any] = {
            "seed": seed,
            "entry_speed_mps": float(case.v0_mps),
            "transition_duration_s": float(case.transition_s),
            "speed_offset_mps": float(case.speed_offset_mps),
            "noise": case.noise_name,
            "abs_tracking_longitudinal_m": abs_lon.tolist(),
            "abs_tracking_lateral_m": abs_lat.tolist(),
            "epsilon_rows": [],
        }
        case_out_of_support: bool | None = None
        for eps in EPSILONS:
            prediction = evaluate_tracking_bounds(document, eps, case.sampled, TIMES_S)
            if case_out_of_support is None:
                case_out_of_support = bool(prediction.out_of_support)
                row["out_of_fit_feature_support"] = case_out_of_support
                row["out_of_fit_feature_support_features"] = list(
                    prediction.out_of_support_features
                )
            elif case_out_of_support != bool(prediction.out_of_support):
                raise ValueError("feature support status changed across epsilon rows")
            bound_lon = _finite_bounds(prediction.longitudinal_m, "longitudinal")
            bound_lat = _finite_bounds(prediction.lateral_m, "lateral")
            events = {
                "longitudinal": abs_lon > bound_lon,
                "lateral": abs_lat > bound_lat,
            }
            events["either"] = events["longitudinal"] | events["lateral"]
            for component in COMPONENTS:
                counts[eps]["by_time"][component] += events[component].astype(np.int64)
                counts[eps]["any_of_seven_times"][component] += int(np.any(events[component]))
            row["epsilon_rows"].append({
                "epsilon": eps,
                "bound_longitudinal_m": bound_lon.tolist(),
                "bound_lateral_m": bound_lat.tolist(),
                "exceeded_longitudinal": events["longitudinal"].tolist(),
                "exceeded_lateral": events["lateral"].tolist(),
            })
        if case_out_of_support:
            out_of_support_seeds.append(seed)
        cases.append(row)

    if noise_names.count("small") != 30 or noise_names.count("large") != 30:
        raise ValueError("holdout requires exactly 30 small and 30 large noise cases")
    if (sha256(source_path.read_bytes()).hexdigest() != map_sha
            or sha256(EXID_SUMMARY.read_bytes()).hexdigest() != exid_sha
            or sha256(FIT_SOURCE.read_bytes()).hexdigest() != fit_source_sha):
        raise RuntimeError("map, summary, or sampler source changed during holdout")

    summary: list[dict[str, Any]] = []
    n = len(HOLDOUT_SEEDS)
    for eps in EPSILONS:
        by_time = []
        for i, time_s in enumerate(TIMES_S):
            by_time.append({
                "time_s": float(time_s),
                **{component: _rate(int(counts[eps]["by_time"][component][i]), n)
                   for component in COMPONENTS},
            })
        summary.append({
            "epsilon": eps,
            "nominal_pointwise_target_per_tracking_component": eps / 3.0,
            "nominal_pointwise_target_either_tracking_component": 2.0 * eps / 3.0,
            "by_time": by_time,
            "any_of_seven_times": {
                component: _rate(counts[eps]["any_of_seven_times"][component], n)
                for component in COMPONENTS
            },
        })
    return {
        "schema_version": 1,
        "status": "synthetic_tracking_60_seed_holdout",
        "map_path": str(source_path),
        "source_map_sha256": map_sha,
        "exid_summary_sha256": exid_sha,
        "fit_source_sha256": fit_source_sha,
        "seed_range": [HOLDOUT_SEEDS[0], HOLDOUT_SEEDS[-1]],
        "seed_count": n,
        "time_s": TIMES_S.tolist(),
        "noise_counts": {"small": 30, "large": 30},
        "out_of_fit_feature_support_count": len(out_of_support_seeds),
        "out_of_fit_feature_support_seeds": out_of_support_seeds,
        "sampling_ranges": {
            key: sampling[key] for key in (
                "v0_mps_uniform", "speed_offset_mps_uniform",
                "funnel_holdout_transition_s_uniform",
            )
        },
        "draw_scope": (
            "one synthetic open-loop plan per seed; independent continuous v0 and dv "
            "draws within exiD summary p5-p95, T within observed p5-p50 4.06-6.34 s; "
            "not an exiD trajectory replay or an exiD population sample"
        ),
        "statistics_scope": (
            "pooled Clopper-Pearson one-sided 95% values are iid-mixture reference "
            "limits only: noise is deterministically balanced 30 small/30 large, "
            "so pooled outcomes need not be identically distributed. Use separate "
            "exact binomial limits by noise and the Bonferroni balanced-mixture "
            "upper limit from stratified_statistics_from_cases for conditional "
            "95% inference on each endpoint; no multiple-endpoint adjustment"
        ),
        "limits": [
            "only ego longitudinal/lateral tracking at integer times 1..7 s",
            "any_of_seven_times is not continuous whole-plan coverage",
            "no CV prediction error, other vehicles, combined bound, or collision probability",
            "2.5 s brisk planner rung lies outside this holdout duration range",
            "out-of-support bounds use the fitter's empirical train-maximum fallback; this is not a statistical guarantee",
            "60 trials cannot resolve a 1% tail at 95% confidence: even zero exceedances have about 4.87% upper bound",
        ],
        "epsilon_rows": summary,
        "cases": cases,
    }


def stratified_statistics_from_cases(report: Mapping[str, Any]) -> dict[str, Any]:
    """Audit already-observed cases, without repeating the holdout simulation.

    Each 30-case noise stratum receives an exact one-sided 97.5% upper limit.
    Their equal-weight average is a conservative 95% upper limit for the
    predeclared 50/50 mixture by Bonferroni.  This is per endpoint, conditional
    on the synthetic generator and independent-trial model within each stratum.
    """
    cases = report.get("cases")
    if not isinstance(cases, list) or len(cases) != len(HOLDOUT_SEEDS):
        raise ValueError("stratified audit requires all 60 recorded holdout cases")
    if [row.get("seed") for row in cases] != list(HOLDOUT_SEEDS):
        raise ValueError("stratified audit requires ordered seeds 7000..7059")
    if [row.get("noise") for row in cases] != [
        "small" if (seed - 7000) % 2 == 0 else "large" for seed in HOLDOUT_SEEDS
    ]:
        raise ValueError("stratified audit requires declared 30/30 noise assignment")

    def events_of(case: Mapping[str, Any], epsilon: float) -> dict[str, np.ndarray]:
        rows = case.get("epsilon_rows")
        if not isinstance(rows, list) or [row.get("epsilon") for row in rows] != list(EPSILONS):
            raise ValueError("case epsilon rows differ from declared order")
        row = next(row for row in rows if row["epsilon"] == epsilon)
        out: dict[str, np.ndarray] = {}
        for name, field in (("longitudinal", "exceeded_longitudinal"),
                            ("lateral", "exceeded_lateral")):
            values = row.get(field)
            if (not isinstance(values, list) or len(values) != len(TIMES_S)
                    or any(type(value) is not bool for value in values)):
                raise ValueError("recorded exceedance array must contain seven booleans")
            out[name] = np.asarray(values, dtype=bool)
        out["either"] = out["longitudinal"] | out["lateral"]
        return out

    def endpoint_counts(epsilon: float, component: str, time_index: int | None) -> dict[str, Any]:
        count: dict[str, int] = {}
        for noise in ("small", "large"):
            count[noise] = sum(
                bool(np.any(events_of(case, epsilon)[component])) if time_index is None
                else bool(events_of(case, epsilon)[component][time_index])
                for case in cases if case["noise"] == noise
            )
        upper_small = exact_binomial_upper(count["small"], 30, confidence=0.975)
        upper_large = exact_binomial_upper(count["large"], 30, confidence=0.975)
        return {
            "small": {
                "exceedances": count["small"], "trials": 30,
                "observed_rate": count["small"] / 30.0,
                "exact_one_sided_97_5pct_upper": upper_small,
            },
            "large": {
                "exceedances": count["large"], "trials": 30,
                "observed_rate": count["large"] / 30.0,
                "exact_one_sided_97_5pct_upper": upper_large,
            },
            "pooled_exceedances": count["small"] + count["large"],
            "balanced_mixture_bonferroni_95pct_upper": 0.5 * (upper_small + upper_large),
        }

    audit_rows = []
    reported_rows = report.get("epsilon_rows")
    if not isinstance(reported_rows, list) or [r.get("epsilon") for r in reported_rows] != list(EPSILONS):
        raise ValueError("pooled summary is missing or in wrong epsilon order")
    for epsilon, reported in zip(EPSILONS, reported_rows):
        by_time = []
        for i, time_s in enumerate(TIMES_S):
            columns = {component: endpoint_counts(epsilon, component, i)
                       for component in COMPONENTS}
            for component in COMPONENTS:
                if columns[component]["pooled_exceedances"] != reported["by_time"][i][component]["exceedances"]:
                    raise ValueError("recorded cases disagree with pooled time summary")
            by_time.append({"time_s": float(time_s), **columns})
        any_time = {component: endpoint_counts(epsilon, component, None)
                    for component in COMPONENTS}
        for component in COMPONENTS:
            if any_time[component]["pooled_exceedances"] != reported["any_of_seven_times"][component]["exceedances"]:
                raise ValueError("recorded cases disagree with pooled any-time summary")
        audit_rows.append({"epsilon": epsilon, "by_time": by_time,
                           "any_of_seven_times": any_time})
    return {
        "schema_version": 1,
        "status": "synthetic_tracking_60_seed_holdout_stratified_statistics",
        "source_map_sha256": report["source_map_sha256"],
        "seed_range": [7000, 7059],
        "noise_counts": {"small": 30, "large": 30},
        "inference_scope": (
            "each noise stratum has its own exact Clopper-Pearson one-sided "
            "97.5% upper limit; the equal-weight average has at least 95% "
            "one-sided coverage for the predeclared 50/50 mixture by a two-stratum "
            "Bonferroni union bound, conditional on independent synthetic draws "
            "within each noise stratum; each time/component endpoint separately"
        ),
        "limits": [
            "not a simultaneous confidence statement across times, components, or epsilon rows",
            "not an exiD population or real-car bound",
            "not a combined ego tracking plus actor prediction or continuous whole-plan guarantee",
        ],
        "epsilon_rows": audit_rows,
    }
