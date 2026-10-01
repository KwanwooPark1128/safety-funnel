"""Explicit longitudinal/lateral clearance policies for planner arms A/B/C.

The policy inflates the ego footprint used by traffic-gap checks. It does not
change road/dynamics envelope limits. Arm A adds nothing, arm B adds one fixed
distance on every side, and arm C reads the measured pointwise budget produced
by ``tools/margin_budget.py``.

The current arm-C table is indexed only by prediction time. The design document
ultimately calls for a plan-conditioned map; keeping this API candidate-based
lets that richer fit replace the table without changing planner search.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from hashlib import sha256
from pathlib import Path
from typing import Protocol, runtime_checkable

import numpy as np
import yaml
from numpy.typing import NDArray

from ..planner.candidates import Sampled

DEFAULT_BUDGET_PATH = Path(__file__).resolve().parents[2] / "config" / "margin_budget.yaml"


@dataclass(frozen=True)
class MarginProfile:
    """Additional ego-footprint inflation at each candidate time sample."""

    longitudinal_m: NDArray[np.float64]
    lateral_m: NDArray[np.float64]
    # Internal time knots must travel with the candidate-specific profile.
    # A situation-conditioned policy may give each candidate different values.
    knots: tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.float64]] | None = None
    out_of_support: bool = False
    out_of_support_features: tuple[str, ...] = ()


@runtime_checkable
class MarginPolicy(Protocol):
    """Candidate-dependent clearance policy consumed by planner search."""

    arm: str

    def profile(self, sampled: Sampled) -> MarginProfile:
        """Return one longitudinal/lateral margin per candidate sample."""


def _finite_nonnegative(value: float, name: str, *, positive: bool = False) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be numeric.") from exc
    if not np.isfinite(result) or result < 0.0 or (positive and result == 0.0):
        qualifier = "positive" if positive else "non-negative"
        raise ValueError(f"{name} must be finite and {qualifier}.")
    return result


@dataclass(frozen=True)
class NoMargin:
    """Arm A: geometric non-overlap only after vehicle footprints."""

    arm: str = field(default="A", init=False)

    def profile(self, sampled: Sampled) -> MarginProfile:
        zeros = np.zeros_like(sampled.t, dtype=np.float64)
        return MarginProfile(longitudinal_m=zeros, lateral_m=zeros.copy())


@dataclass(frozen=True)
class ConstantMargin:
    """Arm B: one fixed inflation distance on every side of the ego body."""

    clearance_m: float
    arm: str = field(default="B", init=False)

    def __post_init__(self) -> None:
        object.__setattr__(
            self, "clearance_m",
            _finite_nonnegative(self.clearance_m, "clearance_m", positive=True),
        )

    def profile(self, sampled: Sampled) -> MarginProfile:
        values = np.full_like(sampled.t, self.clearance_m, dtype=np.float64)
        return MarginProfile(longitudinal_m=values, lateral_m=values.copy())


@dataclass(frozen=True)
class MeasuredMargin:
    """Arm C: measured pointwise margin as a function of prediction time."""

    time_s: NDArray[np.float64]
    longitudinal_m: NDArray[np.float64]
    lateral_m: NDArray[np.float64]
    epsilon: float
    source: str
    status: str = "manual"
    budget_path: str | None = None
    budget_sha256: str | None = None
    coverage_scope: str = "unspecified"
    arm: str = field(default="C", init=False)

    def __post_init__(self) -> None:
        arrays = []
        for name, values in (
            ("time_s", self.time_s),
            ("longitudinal_m", self.longitudinal_m),
            ("lateral_m", self.lateral_m),
        ):
            try:
                array = np.array(values, dtype=np.float64, copy=True)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"{name} must be numeric.") from exc
            if array.ndim != 1 or array.size < 2 or not np.all(np.isfinite(array)):
                raise ValueError(f"{name} must be a finite one-dimensional table.")
            arrays.append(array)

        time_s, longitudinal_m, lateral_m = arrays
        if not (time_s.size == longitudinal_m.size == lateral_m.size):
            raise ValueError("margin table columns must have equal lengths.")
        if time_s[0] != 0.0 or np.any(np.diff(time_s) <= 0.0):
            raise ValueError("time_s must start at 0 and increase strictly.")
        if np.any(longitudinal_m < 0.0) or np.any(lateral_m < 0.0):
            raise ValueError("margin values must be non-negative.")
        if longitudinal_m[0] != 0.0 or lateral_m[0] != 0.0:
            raise ValueError("measured margins must be zero at prediction time 0.")
        epsilon = _finite_nonnegative(self.epsilon, "epsilon", positive=True)
        if epsilon >= 1.0:
            raise ValueError("epsilon must be less than 1.")
        if not isinstance(self.source, str) or not self.source.strip():
            raise ValueError("source must be a non-empty string.")
        if not isinstance(self.status, str) or not self.status.strip():
            raise ValueError("status must be a non-empty string.")
        if self.budget_path is not None and (
            not isinstance(self.budget_path, str) or not self.budget_path.strip()
        ):
            raise ValueError("budget_path must be None or a non-empty string.")
        if self.budget_sha256 is not None and (
            not isinstance(self.budget_sha256, str)
            or len(self.budget_sha256) != 64
            or any(character not in "0123456789abcdefABCDEF" for character in self.budget_sha256)
        ):
            raise ValueError("budget_sha256 must be None or a 64-character hexadecimal digest.")
        if not isinstance(self.coverage_scope, str) or not self.coverage_scope.strip():
            raise ValueError("coverage_scope must be a non-empty string.")

        for array in (time_s, longitudinal_m, lateral_m):
            array.setflags(write=False)

        object.__setattr__(self, "time_s", time_s)
        object.__setattr__(self, "longitudinal_m", longitudinal_m)
        object.__setattr__(self, "lateral_m", lateral_m)
        object.__setattr__(self, "epsilon", epsilon)

    def profile(self, sampled: Sampled) -> MarginProfile:
        times = np.asarray(sampled.t, dtype=np.float64)
        tolerance = 1e-9
        if np.any(times < self.time_s[0] - tolerance) or np.any(times > self.time_s[-1] + tolerance):
            raise ValueError(
                f"candidate horizon [{times.min():g}, {times.max():g}] s exceeds "
                f"measured margin table [0, {self.time_s[-1]:g}] s"
            )
        clipped = np.clip(times, self.time_s[0], self.time_s[-1])
        return MarginProfile(
            longitudinal_m=np.interp(clipped, self.time_s, self.longitudinal_m),
            lateral_m=np.interp(clipped, self.time_s, self.lateral_m),
            knots=(self.time_s, self.longitudinal_m, self.lateral_m),
        )

    @classmethod
    def from_yaml(cls, path: str | Path, epsilon: float) -> "MeasuredMargin":
        """Load one epsilon row from the generated, machine-readable budget."""
        budget_path = Path(path)
        try:
            budget_bytes = budget_path.read_bytes()
            document = yaml.safe_load(budget_bytes.decode("utf-8"))
        except FileNotFoundError as exc:
            raise ValueError(f"measured margin budget not found: {budget_path}") from exc
        except (UnicodeDecodeError, yaml.YAMLError) as exc:
            raise ValueError(f"invalid measured margin YAML: {budget_path}") from exc
        if not isinstance(document, dict) or document.get("schema_version") != 1:
            raise ValueError("measured margin budget must have schema_version: 1.")
        if document.get("generated_by") != "tools/margin_budget.py":
            raise ValueError("measured margin budget must declare tools/margin_budget.py as generator.")
        if document.get("predictor") != "constant_velocity":
            raise ValueError("measured margin budget predictor must be constant_velocity.")
        status = document.get("status")
        if status != "provisional_time_indexed_budget_not_frozen":
            raise ValueError("schema_version 1 margin budget must declare its provisional status.")
        source = document.get("source")
        if not isinstance(source, str) or not source.strip():
            raise ValueError("measured margin budget must declare a non-empty source.")
        coverage_scope = document.get("coverage_scope")
        expected_scope = (
            "nominal longitudinal union budget epsilon; nominal joint longitudinal-lateral "
            "union budget 1.5*epsilon for one time and one ego-actor pair; "
            "out-of-sample coverage unvalidated; no whole-plan or multi-actor guarantee"
        )
        if coverage_scope != expected_scope:
            raise ValueError("schema_version 1 margin budget must declare its pointwise coverage scope.")

        requested = _finite_nonnegative(epsilon, "epsilon", positive=True)
        rows = document.get("budgets")
        if not isinstance(rows, list):
            raise ValueError("measured margin budget must contain a budgets list.")
        validated: list[tuple[float, MeasuredMargin]] = []
        seen_epsilons: set[float] = set()
        common_time: NDArray[np.float64] | None = None
        for row in rows:
            if not isinstance(row, dict):
                raise ValueError("every measured margin budget row must be a mapping.")
            row_epsilon = _finite_nonnegative(row.get("epsilon"), "row epsilon", positive=True)
            if row_epsilon in seen_epsilons:
                raise ValueError(f"duplicate epsilon row in measured margin budget: {row_epsilon:g}.")
            seen_epsilons.add(row_epsilon)
            try:
                tracking_lon = np.asarray(row["tracking_longitudinal_m"], dtype=np.float64)
                tracking_lat = np.asarray(row["tracking_lateral_m"], dtype=np.float64)
                prediction_cv = np.asarray(row["prediction_cv_m"], dtype=np.float64)
                applied_lon = np.asarray(row["longitudinal_margin_m"], dtype=np.float64)
                applied_lat = np.asarray(row["lateral_margin_m"], dtype=np.float64)
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError("measured margin budget rows must contain numeric component arrays.") from exc
            if not (
                tracking_lon.shape == tracking_lat.shape == prediction_cv.shape
                == applied_lon.shape == applied_lat.shape
            ):
                raise ValueError("measured margin budget component arrays must have equal shapes.")
            if not np.allclose(applied_lon, tracking_lon + prediction_cv, rtol=0.0, atol=1e-12):
                raise ValueError("longitudinal margin must equal tracking plus CV prediction components.")
            if not np.allclose(applied_lat, tracking_lat, rtol=0.0, atol=1e-12):
                raise ValueError("lateral margin must equal the tracking lateral component.")
            policy = cls(
                time_s=row.get("time_s"),
                longitudinal_m=applied_lon,
                lateral_m=applied_lat,
                epsilon=row_epsilon,
                source=source,
                status=status,
                budget_path=str(budget_path.resolve()),
                budget_sha256=sha256(budget_bytes).hexdigest(),
                coverage_scope=coverage_scope,
            )
            if common_time is None:
                common_time = policy.time_s
            elif not np.array_equal(policy.time_s, common_time):
                raise ValueError("all epsilon rows must use the same time grid.")
            validated.append((row_epsilon, policy))

        matches = [policy for row_epsilon, policy in validated
                   if np.isclose(row_epsilon, requested, rtol=0.0, atol=1e-12)]
        if len(matches) != 1:
            available = [row_epsilon for row_epsilon, _ in validated]
            raise ValueError(f"epsilon {requested:g} unavailable; choose one of {available}.")
        return matches[0]


def policy_for_arm(
    arm: str,
    *,
    fixed_margin_m: float | None = None,
    epsilon: float | None = None,
    budget_path: str | Path = DEFAULT_BUDGET_PATH,
    prediction_budget_path: str | Path | None = None,
) -> MarginPolicy:
    """Construct an explicit A/B/C policy and reject incomplete configurations."""
    label = str(arm).strip().upper()
    if label == "A":
        if fixed_margin_m is not None or epsilon is not None or prediction_budget_path is not None:
            raise ValueError("arm A accepts neither a fixed margin nor epsilon.")
        return NoMargin()
    if label == "B":
        if fixed_margin_m is None:
            raise ValueError("arm B requires a fixed_margin_m tuned on the design split.")
        if epsilon is not None:
            raise ValueError("arm B does not use epsilon.")
        if prediction_budget_path is not None:
            raise ValueError("arm B does not use a prediction budget.")
        return ConstantMargin(fixed_margin_m)
    if label == "C":
        if fixed_margin_m is not None:
            raise ValueError("arm C uses the measured budget, not fixed_margin_m.")
        if epsilon is None:
            raise ValueError("arm C requires an explicit epsilon from the declared sweep.")
        if prediction_budget_path is not None:
            from .situation_margin import SituationMargin
            return SituationMargin.from_yaml(budget_path, prediction_budget_path, epsilon)
        return MeasuredMargin.from_yaml(budget_path, epsilon)
    if label == "D":
        raise NotImplementedError("arm D needs its own measured bicycle-planner margin map.")
    raise ValueError(f"unknown planner arm {arm!r}; expected A, B, C, or D.")
