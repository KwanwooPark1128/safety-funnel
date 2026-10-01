"""Predeclared arm-B design-split rule.

This provisional rule is fixed before running the full 250-seed design sweep.
An initial seed-3 integration pilot exposed an unsafe fallback; subsequent
traffic audits found reactive traffic collisions and invalid no-ego background
scenes.  Their handling was added before the full design sweep.  It uses
only reactive-mode design results.  The collision term is *observed contact*,
which is a conservative provisional proxy until ego-at-fault attribution is
implemented.  It must not be described as the final safety comparison.
"""
from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from typing import Iterable, Mapping


# Fixed before the full 250-seed design sweep, after the disclosed integration
# pilots. Values bracket the provisional epsilon=.05 budget at 1--4 s
# (config/margin_budget.yaml); they are design choices, not measured optima.
B_MARGIN_CANDIDATES_M = (0.5, 1.0, 2.0, 4.0, 8.0)
DESIGN_SEEDS = tuple(range(250))


@dataclass(frozen=True)
class BRanking:
    margin_m: float
    observed_contacts: int
    traffic_collisions: int
    unresolved_traffic_emergencies: int
    unresolved_planning_emergencies: int
    off_road: int
    void_runs: int
    merged: int
    merged_time_s: float

    @property
    def score(self) -> tuple[float, ...]:
        """Lexicographic: unsafe/unknown, contact, road exit, progress, time."""
        adverse = (self.observed_contacts + self.traffic_collisions
                   + self.unresolved_traffic_emergencies + self.unresolved_planning_emergencies)
        return (adverse, self.observed_contacts, self.off_road, self.void_runs,
                -self.merged, self.merged_time_s, self.margin_m)


@dataclass(frozen=True)
class BSelection:
    selected_margin_m: float
    rankings: tuple[BRanking, ...]
    status: str = "provisional_design_observed_contact_proxy"


def select_b_on_design(
    rows: Iterable[Mapping[str, object]],
    *,
    expected_seeds: Iterable[int] = DESIGN_SEEDS,
    candidates_m: Iterable[float] = B_MARGIN_CANDIDATES_M,
) -> BSelection:
    """Rank B on a complete paired reactive design sweep; never read holdout.

    Required row keys: seed, split, mode, arm, margin_constant_m, outcome,
    void, collision_observed, t_end, t_max_config_s.  A missing candidate or seed is an error,
    rather than an invitation to select on a convenient subset.  The caller
    stores the result separately; this function never changes frozen_v1.yaml.
    """
    seeds = tuple(int(s) for s in expected_seeds)
    margins = tuple(float(m) for m in candidates_m)
    if not seeds or len(set(seeds)) != len(seeds) or any(s not in DESIGN_SEEDS for s in seeds):
        raise ValueError("expected_seeds must be unique design seeds 0..249.")
    if not margins or len(set(margins)) != len(margins) or any(
        not isfinite(m) or m <= 0 for m in margins
    ):
        raise ValueError("candidates_m must contain unique positive finite margins.")

    expected = {(margin, seed) for margin in margins for seed in seeds}
    found: dict[tuple[float, int], Mapping[str, object]] = {}
    for row in rows:
        if str(row.get("split")) != "design" or str(row.get("mode")) != "reactive":
            raise ValueError("B selection accepts reactive design rows only.")
        if str(row.get("arm")) != "B":
            raise ValueError("B selection accepts arm B rows only.")
        margin = float(row["margin_constant_m"])
        seed = int(row["seed"])
        key = (margin, seed)
        if key not in expected:
            raise ValueError(f"unexpected B margin/seed pair: {key!r}")
        if key in found:
            raise ValueError(f"duplicate B margin/seed pair: {key!r}")
        outcome = str(row["outcome"])
        if outcome == "invalid_background_collision":
            raise ValueError(
                f"B design sweep has invalid background collision at {key!r}; "
                "repair/resample the common scenario before selection."
            )
        if outcome not in {"merged", "stopped", "off_road", "timeout", "collision",
                           "traffic_collision", "unresolved_traffic_emergency", "unresolved_planning_emergency"}:
            raise ValueError(f"unknown outcome {outcome!r}")
        if not isinstance(row["void"], bool) or not isinstance(row["collision_observed"], bool):
            raise ValueError("void and collision_observed must be bool values.")
        if (outcome == "collision") != row["collision_observed"]:
            raise ValueError("collision outcome and collision_observed disagree.")
        t_end = float(row["t_end"])
        if not isfinite(t_end) or t_end < 0:
            raise ValueError("t_end must be finite and non-negative.")
        if float(row["t_max_config_s"]) != 40.0:
            raise ValueError("B design selection requires the predeclared 40 s horizon.")
        found[key] = row
    if set(found) != expected:
        missing = sorted(expected - set(found))
        raise ValueError(f"incomplete B design sweep: {len(missing)} missing pair(s), first {missing[:3]}")

    rankings: list[BRanking] = []
    for margin in margins:
        sample = [found[(margin, seed)] for seed in seeds]
        merged = [r for r in sample if r["outcome"] == "merged"]
        rankings.append(BRanking(
            margin_m=margin,
            observed_contacts=sum(bool(r["collision_observed"]) for r in sample),
            traffic_collisions=sum(r["outcome"] == "traffic_collision" for r in sample),
            unresolved_traffic_emergencies=sum(
                r["outcome"] == "unresolved_traffic_emergency" for r in sample
            ),
            unresolved_planning_emergencies=sum(
                r["outcome"] == "unresolved_planning_emergency" for r in sample
            ),
            off_road=sum(r["outcome"] == "off_road" for r in sample),
            void_runs=sum(bool(r["void"]) for r in sample),
            merged=len(merged),
            merged_time_s=sum(float(r["t_end"]) for r in merged),
        ))
    ordered = tuple(sorted(rankings, key=lambda r: r.score))
    return BSelection(selected_margin_m=ordered[0].margin_m, rankings=ordered)
