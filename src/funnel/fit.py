"""Design-only, situation-conditioned ego tracking-error fit.

This is an empirical quantile model, not an invariant funnel or a coverage
certificate.  The CV error of other cars is deliberately outside this module.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from typing import Mapping, Sequence

import numpy as np
import yaml
from scipy.optimize import linprog

from ..funnel.characterise import track_plan
from ..planner.candidates import Candidate, Sampled, make_path, make_speed
from ..road import MergeRoad
from ..sim.sensor import NOISE_LEVELS, NoiseLevel


ROOT = Path(__file__).resolve().parents[2]
EPSILONS = (0.20, 0.10, 0.05, 0.01)
TIME_KNOTS_S = np.arange(8, dtype=np.float64)
FEATURE_NAMES = (
    "v0_mps", "peak_abs_a_lat_mps2", "peak_abs_a_lat_rate_mps3",
    "peak_abs_a_lon_mps2",
)
COEFFICIENT_NAMES = ("intercept", *FEATURE_NAMES)
FIT_STATUS = "provisional_situation_conditioned_tracking_fit_not_holdout_validated"
DESIGN_T_BANDS_S = ((2.5, 3.3), (3.3, 5.2), (5.2, 6.5))


@dataclass(frozen=True)
class TrackingCase:
    seed: int
    split: str
    road: MergeRoad
    sampled: Sampled
    noise_name: str
    noise: NoiseLevel
    v0_mps: float
    speed_offset_mps: float
    transition_s: float


@dataclass(frozen=True)
class TrackingBounds:
    longitudinal_m: np.ndarray
    lateral_m: np.ndarray
    out_of_support: bool
    out_of_support_features: tuple[str, ...]


@lru_cache(maxsize=1)
def sampling_ranges() -> dict[str, tuple[float, float]]:
    """Use summary quantiles, not raw exiD tracks or holdout outcomes."""
    source = yaml.safe_load((ROOT / "config" / "exid_merge.yaml").read_text(encoding="utf-8"))
    speed = source["merges"]["entry_speed_mps"]
    offset = source["accepted_gap"]["ego_minus_lead_speed_mps"]
    duration = source["lane_change"]["quintic_T_s"]
    return {
        "v0_mps": (float(speed["p5"]), float(speed["p95"])),
        "speed_offset_mps": (float(offset["p5"]), float(offset["p95"])),
        # The observed p5--p50 interval fits in the planner's 7 s horizon.
        "funnel_holdout_transition_s": (float(duration["p5"]), float(duration["p50"])),
    }


def sample_tracking_case(seed: int, split: str) -> TrackingCase:
    """Draw one reproducible 7 s plan from a declared design or holdout split.

    The fitter calls this only with design seeds.  The separate validation tool
    may call it with reserved holdout seeds after the fitted map is saved.
    """
    if isinstance(seed, bool) or not isinstance(seed, int):
        raise ValueError("seed must be an integer.")
    if split == "design":
        if not 0 <= seed <= 249:
            raise ValueError("design tracking seed must be in 0..249.")
        duration_range = DESIGN_T_BANDS_S[seed % len(DESIGN_T_BANDS_S)]
        noise_name = "small" if seed % 2 == 0 else "large"
    elif split == "funnel_holdout":
        if not 7000 <= seed <= 7059:
            raise ValueError("funnel holdout tracking seed must be in 7000..7059.")
        duration_range = sampling_ranges()["funnel_holdout_transition_s"]
        noise_name = "small" if (seed - 7000) % 2 == 0 else "large"
    else:
        raise ValueError("split must be design or funnel_holdout.")

    rng = np.random.default_rng(seed)
    ranges = sampling_ranges()
    v0 = float(rng.uniform(*ranges["v0_mps"]))
    dv = float(rng.uniform(*ranges["speed_offset_mps"]))
    transition = float(rng.uniform(*duration_range))
    road = MergeRoad()
    start_s_m = 40.0
    candidate = Candidate(
        make_path(
            road, road.through[0], start_s_m, road.dropping.d_center,
            0.0, 0.0, v0 * transition,
        ),
        make_speed(start_s_m, v0, 0.0, v0 + dv, 7.0),
    )
    sampled = candidate.sample(road, dt=0.02, T=7.0)
    return TrackingCase(
        seed=seed, split=split, road=road, sampled=sampled,
        noise_name=noise_name, noise=NOISE_LEVELS[noise_name],
        v0_mps=v0, speed_offset_mps=dv, transition_s=transition,
    )


def plan_features(sampled: Sampled) -> dict[str, float]:
    """Physical plan features in SI units, fixed before holdout evaluation."""
    if len(sampled.t) < 2:
        raise ValueError("plan features need at least two time samples.")
    features = {
        "v0_mps": float(sampled.v[0]),
        "peak_abs_a_lat_mps2": sampled.peak_a_lat,
        "peak_abs_a_lat_rate_mps3": sampled.peak_a_lat_rate,
        "peak_abs_a_lon_mps2": sampled.peak_a_lon,
    }
    if not all(np.isfinite(value) and value >= 0.0 for value in features.values()):
        raise ValueError("plan features must be finite and non-negative.")
    return features


def feature_vector(features: Mapping[str, float]) -> np.ndarray:
    return np.array([1.0, *(float(features[name]) for name in FEATURE_NAMES)], dtype=np.float64)


def observe_tracking(case: TrackingCase) -> tuple[np.ndarray, np.ndarray]:
    """Return absolute ego errors at the predeclared integer-second knots."""
    deviation = track_plan(
        case.road, case.sampled, case.noise, case.seed,
    )
    positions = np.searchsorted(deviation.t, TIME_KNOTS_S)
    if np.any(positions >= deviation.t.size) or not np.allclose(
        deviation.t[positions], TIME_KNOTS_S, rtol=0.0, atol=1e-9
    ):
        raise ValueError("tracking trajectory lacks a required time knot.")
    return np.abs(deviation.e_lon[positions]), np.abs(deviation.e_lat[positions])


def _nonnegative_quantile_fit(x: np.ndarray, y: np.ndarray, quantile: float) -> np.ndarray:
    """Pinball-loss linear fit with nonnegative intercept and slopes."""
    n, p = x.shape
    identity = np.eye(n)
    # y - X beta = positive residual - negative residual.
    a_eq = np.hstack((x, identity, -identity))
    cost = np.r_[np.zeros(p), np.full(n, quantile), np.full(n, 1.0 - quantile)]
    result = linprog(
        cost, A_eq=a_eq, b_eq=y, bounds=(0.0, None), method="highs",
    )
    if not result.success or result.x is None:
        raise RuntimeError(f"nonnegative quantile fit failed: {result.message}")
    coefficients = np.maximum(result.x[:p], 0.0)
    if not np.all(np.isfinite(coefficients)):
        raise RuntimeError("quantile fit returned non-finite coefficients.")
    return coefficients


def _fit_axis(
    x: np.ndarray, errors: np.ndarray, seeds: np.ndarray, alpha: float,
) -> dict[str, list]:
    quantile = 1.0 - alpha
    coefficients = np.zeros((len(TIME_KNOTS_S), x.shape[1]), dtype=np.float64)
    corrections = np.zeros(len(TIME_KNOTS_S), dtype=np.float64)
    fold_ids = seeds % 5
    for column in range(1, len(TIME_KNOTS_S)):
        target = errors[:, column]
        residual = np.empty(len(seeds), dtype=np.float64)
        for fold in range(5):
            train = fold_ids != fold
            validate = ~train
            beta = _nonnegative_quantile_fit(x[train], target[train], quantile)
            residual[validate] = target[validate] - x[validate] @ beta
        # This is an empirical OOF correction; fitting the final model on all
        # 250 plans is not a finite-sample conformal guarantee.
        corrections[column] = max(
            0.0, float(np.quantile(residual, quantile, method="higher")),
        )
        coefficients[column] = _nonnegative_quantile_fit(x, target, quantile)
    return {
        "coefficients": coefficients.tolist(),
        "oof_residual_correction_m": corrections.tolist(),
    }


def fit_tracking_map(
    seeds: Sequence[int], features: Sequence[Mapping[str, float]],
    longitudinal_abs_m: np.ndarray, lateral_abs_m: np.ndarray,
) -> dict:
    """Fit the fixed model from design-only rows; never read validation seeds."""
    seed_array = np.asarray(seeds, dtype=np.int64)
    if seed_array.shape != (250,) or not np.array_equal(seed_array, np.arange(250)):
        raise ValueError("fit requires exactly design seeds 0..249 in order.")
    x = np.stack([feature_vector(row) for row in features])
    lon = np.asarray(longitudinal_abs_m, dtype=np.float64)
    lat = np.asarray(lateral_abs_m, dtype=np.float64)
    if x.shape != (250, len(COEFFICIENT_NAMES)) or lon.shape != (250, 8) or lat.shape != (250, 8):
        raise ValueError("fit arrays must contain 250 feature rows and 8 time knots.")
    if (not np.all(np.isfinite(x)) or np.any(x < 0.0)
            or not np.all(np.isfinite(lon)) or np.any(lon < 0.0)
            or not np.all(np.isfinite(lat)) or np.any(lat < 0.0)):
        raise ValueError("fit inputs must be finite and non-negative.")
    if not np.allclose(lon[:, 0], 0.0, atol=1e-9) or not np.allclose(lat[:, 0], 0.0, atol=1e-9):
        raise ValueError("tracking errors at t=0 must be zero.")

    rows = []
    prior_longitudinal = prior_lateral = None
    for epsilon in EPSILONS:
        alpha = epsilon / 3.0
        fitted_lon = _fit_axis(x, lon, seed_array, alpha)
        fitted_lat = _fit_axis(x, lat, seed_array, alpha)
        # Componentwise nesting ensures smaller epsilon cannot yield a smaller
        # bound for any nonnegative feature vector, including out-of-fit plans.
        if prior_longitudinal is not None:
            for current, previous in (
                (fitted_lon, prior_longitudinal),
                (fitted_lat, prior_lateral),
            ):
                current["coefficients"] = np.maximum(
                    current["coefficients"], previous["coefficients"],
                ).tolist()
                current["oof_residual_correction_m"] = np.maximum(
                    current["oof_residual_correction_m"],
                    previous["oof_residual_correction_m"],
                ).tolist()
        rows.append({
            "epsilon": epsilon,
            "tracking_source_alpha": alpha,
            "tail_status": (
                "empirical_unresolved_tail" if alpha < 1.0 / 251.0
                else "empirical_oof_tail_not_finite_sample_guaranteed"
            ),
            "tracking_longitudinal": fitted_lon,
            "tracking_lateral": fitted_lat,
        })
        prior_longitudinal, prior_lateral = fitted_lon, fitted_lat

    support = {
        name: {"min": float(np.min(x[:, i + 1])), "max": float(np.max(x[:, i + 1]))}
        for i, name in enumerate(FEATURE_NAMES)
    }
    ranges = sampling_ranges()
    return {
        "schema_version": 2,
        "generated_by": "tools/fit_funnel.py",
        "status": FIT_STATUS,
        "component_scope": "ego_tracking_only",
        "holdout_seeds_accessed": False,
        "fit_split": {"name": "design", "seed_range": [0, 249], "n_plans": 250},
        "reserved_funnel_holdout_seed_range": [7000, 7059],
        "sampling": {
            "source": "config/exid_merge.yaml summary quantiles plus declared planner duration bands",
            "v0_mps_uniform": list(ranges["v0_mps"]),
            "speed_offset_mps_uniform": list(ranges["speed_offset_mps"]),
            "design_transition_bands_s": [list(band) for band in DESIGN_T_BANDS_S],
            "duration_band_assignment": "seed modulo 3; uniform draw within assigned band",
            "funnel_holdout_transition_s_uniform": list(ranges["funnel_holdout_transition_s"]),
            "noise_distribution": "small for even seed, large for odd seed; design 125 each",
            "start_s_m": 40.0,
            "sample_dt_s": 0.02,
            "horizon_s": 7.0,
            "plant_rate_hz": 200.0,
            "tracker_rate_hz": 50.0,
        },
        "feature_names": list(COEFFICIENT_NAMES),
        "feature_support": support,
        "feature_support_policy": (
            "outside any observed design-feature min/max, use max(fitted tracking bound, "
            "observed design maximum absolute tracking error) at each time knot; "
            "empirical fallback, not a coverage guarantee"
        ),
        "fit_method": (
            "nonnegative linear pinball quantile regression per axis/time/epsilon; "
            "five design-seed folds by seed modulo 5 for empirical OOF residual "
            "upper quantile correction; componentwise nesting across epsilon"
        ),
        "time_s": TIME_KNOTS_S.tolist(),
        "observed_training_max_abs_tracking_m": {
            "longitudinal_m": np.max(lon, axis=0).tolist(),
            "lateral_m": np.max(lat, axis=0).tolist(),
        },
        "prediction_cv_component": None,
        "epsilon_rows": rows,
    }


def evaluate_tracking_bounds(
    map_document: Mapping, epsilon: float, sampled: Sampled,
    times: Sequence[float] | np.ndarray,
) -> TrackingBounds:
    """Evaluate only ego tracking components at candidate prediction times."""
    if map_document.get("schema_version") != 2 or map_document.get("component_scope") != "ego_tracking_only":
        raise ValueError("expected schema 2 ego-tracking fit map.")
    if map_document.get("status") != FIT_STATUS:
        raise ValueError("unexpected tracking fit map status.")
    knot_time = np.asarray(map_document.get("time_s"), dtype=np.float64)
    if not np.array_equal(knot_time, TIME_KNOTS_S):
        raise ValueError("tracking fit map must have integer knots 0..7 s.")
    query = np.asarray(times, dtype=np.float64)
    if (not np.all(np.isfinite(query)) or np.any(query < 0.0)
            or np.any(query > 7.0 + 1e-9)):
        raise ValueError("tracking bound time must be finite and within 0..7 s.")
    matches = [row for row in map_document.get("epsilon_rows", ())
               if abs(float(row.get("epsilon", -1.0)) - float(epsilon)) < 1e-12]
    if len(matches) != 1:
        raise ValueError("epsilon is absent or duplicated in tracking fit map.")
    row = matches[0]
    features = plan_features(sampled)
    x = feature_vector(features)
    support = map_document["feature_support"]
    outside = tuple(name for name in FEATURE_NAMES
                    if features[name] < float(support[name]["min"]) - 1e-12
                    or features[name] > float(support[name]["max"]) + 1e-12)
    observed = map_document["observed_training_max_abs_tracking_m"]

    def axis_values(axis: str, max_key: str) -> np.ndarray:
        component = row[axis]
        beta = np.asarray(component["coefficients"], dtype=np.float64)
        correction = np.asarray(component["oof_residual_correction_m"], dtype=np.float64)
        if beta.shape != (8, len(COEFFICIENT_NAMES)) or correction.shape != (8,):
            raise ValueError("tracking fit coefficient shape is invalid.")
        if not np.all(np.isfinite(beta)) or np.any(beta < 0.0) or not np.all(np.isfinite(correction)) or np.any(correction < 0.0):
            raise ValueError("tracking fit coefficients must be finite and non-negative.")
        values = beta @ x + correction
        if outside:
            training_max = np.asarray(observed[max_key], dtype=np.float64)
            if training_max.shape != (8,) or not np.all(np.isfinite(training_max)) or np.any(training_max < 0.0):
                raise ValueError("observed tracking maximum has invalid values.")
            values = np.maximum(values, training_max)
        values[0] = 0.0
        return np.interp(np.clip(query, 0.0, 7.0), knot_time, values)

    return TrackingBounds(
        longitudinal_m=axis_values("tracking_longitudinal", "longitudinal_m"),
        lateral_m=axis_values("tracking_lateral", "lateral_m"),
        out_of_support=bool(outside),
        out_of_support_features=outside,
    )
