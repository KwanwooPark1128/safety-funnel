"""Opt-in Stage 5 candidate-conditioned C margin from separate error sources.

The tracking model and CV prediction quantiles have different data provenance.
Their pointwise sum is an empirical design budget, not a coverage certificate.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from hashlib import sha256
from pathlib import Path

import numpy as np
import yaml
from numpy.typing import NDArray

from ..planner.candidates import Sampled
from .fit import evaluate_tracking_bounds
from .margin import MarginProfile


_EPSILONS = (0.20, 0.10, 0.05, 0.01)
_CALIBRATION_RECORDINGS = (4, 9, 19, 24, 29, 39, 49, 54, 69, 79, 84)
_VALIDATION_RECORDINGS = (14, 34, 44, 59, 64, 74, 89)
_FIT_SOURCE = Path(__file__).resolve().with_name("fit.py")


def _document(path: str | Path, name: str) -> tuple[Path, bytes, dict]:
    location = Path(path).resolve()
    try:
        raw = location.read_bytes()
        result = yaml.safe_load(raw.decode("utf-8"))
    except (OSError, UnicodeDecodeError, yaml.YAMLError) as exc:
        raise ValueError(f"invalid {name}: {location}") from exc
    if not isinstance(result, dict):
        raise ValueError(f"{name} must be a YAML mapping.")
    return location, raw, result


def _one_row(rows: object, epsilon: float, name: str) -> dict:
    if not isinstance(rows, list) or len(rows) != len(_EPSILONS):
        raise ValueError(f"{name} must have exactly four declared epsilon rows.")
    seen: set[float] = set()
    chosen = None
    for row in rows:
        if not isinstance(row, dict):
            raise ValueError(f"{name} rows must be mappings.")
        value = float(row.get("epsilon", float("nan")))
        if not np.isfinite(value) or value not in _EPSILONS or value in seen:
            raise ValueError(f"{name} has an invalid or duplicate epsilon row.")
        seen.add(value)
        if value == epsilon:
            chosen = row
    if seen != set(_EPSILONS) or chosen is None:
        raise ValueError(f"{name} epsilon sweep is incomplete.")
    return chosen


@dataclass(frozen=True)
class SituationMargin:
    """Arm C's stage-5 tracking map plus recording-disjoint CV quantiles."""

    tracking_map: dict
    time_s: NDArray[np.float64]
    prediction_cv_m: NDArray[np.float64]
    epsilon: float
    source: str
    status: str
    budget_path: str
    budget_sha256: str
    prediction_budget_path: str
    prediction_budget_sha256: str
    coverage_scope: str
    arm: str = field(default="C", init=False)

    @classmethod
    def from_yaml(
        cls, map_path: str | Path, prediction_path: str | Path, epsilon: float,
    ) -> "SituationMargin":
        if float(epsilon) not in _EPSILONS:
            raise ValueError(f"stage-5 epsilon must be one of {_EPSILONS}.")
        map_location, map_bytes, tracking = _document(map_path, "tracking map")
        pred_location, pred_bytes, prediction = _document(
            prediction_path, "CV prediction budget"
        )
        if (tracking.get("schema_version") != 2
                or tracking.get("generated_by") != "tools/fit_funnel.py"
                or tracking.get("component_scope") != "ego_tracking_only"
                or tracking.get("holdout_seeds_accessed") is not False):
            raise ValueError("stage-5 tracking map provenance/schema is invalid.")
        provenance = tracking.get("provenance")
        if (not isinstance(provenance, dict)
                or provenance.get("fit_module_path") != "src/funnel/fit.py"
                or provenance.get("fit_module_sha256")
                != sha256(_FIT_SOURCE.read_bytes()).hexdigest()):
            raise ValueError("stage-5 tracking map fit code hash differs from the current fitter.")
        fit_split = tracking.get("fit_split")
        if (not isinstance(fit_split, dict) or fit_split.get("name") != "design"
                or fit_split.get("seed_range") != [0, 249]
                or fit_split.get("n_plans") != 250):
            raise ValueError("stage-5 tracking map must use only the 250 design seeds.")
        if (prediction.get("schema_version") != 1
                or prediction.get("generated_by") != "tools/exid_prediction_split.py"
                or prediction.get("predictor") != "constant_velocity"
                or prediction.get("status")
                != "internal_recording_disjoint_not_blind"):
            raise ValueError("stage-5 CV budget provenance/schema is invalid.")
        if prediction.get("validation_status") != "observed_undercoverage_against_epsilon_div_3":
            raise ValueError("stage-5 CV component validation status must be explicit.")
        calibration = prediction.get("calibration_recordings")
        validation = prediction.get("validation_recordings")
        if (calibration != list(_CALIBRATION_RECORDINGS)
                or validation != list(_VALIDATION_RECORDINGS)
                or prediction.get("calibration_starts") != 10421
                or prediction.get("validation_starts") != 5296):
            raise ValueError("CV recordings and starts must match the preregistered disjoint split.")
        track_row = _one_row(tracking.get("epsilon_rows"), float(epsilon), "tracking map")
        pred_row = _one_row(prediction.get("rows"), float(epsilon), "CV budget")
        allocation = float(epsilon) / 3.0
        if not np.isclose(float(track_row.get("tracking_source_alpha", -1)), allocation,
                          rtol=0.0, atol=1e-12):
            raise ValueError("tracking source allocation is not epsilon/3.")
        if not np.isclose(
            float(pred_row.get("quantile_percent_each_source", -1)),
            100.0 * (1.0 - allocation), rtol=0.0, atol=1e-8,
        ):
            raise ValueError("CV source quantile is not 1-epsilon/3.")
        try:
            track_time = np.asarray(tracking["time_s"], dtype=float)
            pred_time = np.asarray(pred_row["time_s"], dtype=float)
            pred_values = np.asarray(pred_row["prediction_cv_m"], dtype=float)
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError("stage-5 map time/budget arrays are invalid.") from exc
        if (track_time.shape != (8,) or not np.array_equal(track_time, np.arange(8.0))
                or not np.array_equal(pred_time, track_time)
                or pred_values.shape != track_time.shape
                or not np.all(np.isfinite(pred_values))
                or np.any(pred_values < 0.0) or pred_values[0] != 0.0):
            raise ValueError("stage-5 map and CV budget need a common 0..7 s grid.")
        pred_values = pred_values.copy()
        pred_values.setflags(write=False)
        track_time = track_time.copy()
        track_time.setflags(write=False)
        return cls(
            tracking_map=tracking,
            time_s=track_time,
            prediction_cv_m=pred_values,
            epsilon=float(epsilon),
            source="stage5_situation_tracking_plus_exid_cv",
            status="experimental_tracking_and_cv_undercoverage_observed",
            budget_path=str(map_location),
            budget_sha256=sha256(map_bytes).hexdigest(),
            prediction_budget_path=str(pred_location),
            prediction_budget_sha256=sha256(pred_bytes).hexdigest(),
            coverage_scope=(
                "nominal epsilon/3 per tracking-longitudinal, tracking-lateral, and "
                "CV prediction at one time and one ego-actor pair; separate "
                "tracking-60 and recording-disjoint CV validation observed "
                "undercoverage; no whole-plan, multi-actor, or calibrated "
                "chance guarantee"
            ),
        )

    def profile(self, sampled: Sampled) -> MarginProfile:
        times = np.asarray(sampled.t, dtype=float)
        if (times.ndim != 1 or times.size == 0 or not np.all(np.isfinite(times))
                or np.any(times < -1e-9) or np.any(times > self.time_s[-1] + 1e-9)):
            raise ValueError("candidate time exceeds the stage-5 margin map 0..7 s.")
        times = np.clip(times, self.time_s[0], self.time_s[-1])
        at_samples = evaluate_tracking_bounds(
            self.tracking_map, self.epsilon, sampled, times
        )
        at_knots = evaluate_tracking_bounds(
            self.tracking_map, self.epsilon, sampled, self.time_s
        )
        prediction_sampled = np.interp(times, self.time_s, self.prediction_cv_m)
        longitudinal = np.asarray(at_samples.longitudinal_m, dtype=float) + prediction_sampled
        lateral = np.asarray(at_samples.lateral_m, dtype=float)
        knot_longitudinal = (
            np.asarray(at_knots.longitudinal_m, dtype=float) + self.prediction_cv_m
        )
        knot_lateral = np.asarray(at_knots.lateral_m, dtype=float)
        if (not np.all(np.isfinite(longitudinal)) or np.any(longitudinal < 0.0)
                or not np.all(np.isfinite(lateral)) or np.any(lateral < 0.0)):
            raise ValueError("stage-5 fitted margin must be finite and non-negative.")
        return MarginProfile(
            longitudinal_m=longitudinal,
            lateral_m=lateral,
            knots=(self.time_s, knot_longitudinal, knot_lateral),
            out_of_support=bool(at_samples.out_of_support),
            out_of_support_features=tuple(at_samples.out_of_support_features),
        )
