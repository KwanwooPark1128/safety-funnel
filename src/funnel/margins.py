"""The arms' margins, read from config/margins.yaml (tools/margin_budget.py).

  A  zero
  B  one longitudinal constant: own tracking and other cars' prediction error,
     each pooled over the whole 7 s horizon at its 1 - eps/2 quantile
  C  the same two sources, but per look-ahead tau: small for the next second,
     metres for the end of the plan
  D  C's rule with arm D's own tracking error (its plans followed by the same
     plant and tracker); the prediction part is C's

B and C share the lateral margin (own tracking only; traffic keeps lane), so
the B-C comparison asks one thing: does a margin that grows with look-ahead
beat one constant built from the same data at the same eps? Both come from the
TRAINING exiD recordings; the held-out ones are left to test them.

eps is the swept exceedance level, {0.20, 0.10, 0.05, 0.01}; 0.05 is the one
the pass criterion tests.
"""
from __future__ import annotations

from functools import lru_cache
from pathlib import Path

import yaml

from ..planner.conflict import MarginProfile

CONFIG = Path(__file__).resolve().parents[2] / "config" / "margins.yaml"
ARMS = ("A", "B", "C", "D")


@lru_cache(maxsize=1)
def _table() -> dict:
    with open(CONFIG) as fh:
        return yaml.safe_load(fh)


def epsilons() -> tuple[float, ...]:
    return tuple(float(e) for e in _table()["epsilon"])


def margin(arm: str, epsilon: float = 0.05) -> MarginProfile:
    if arm not in ARMS:
        raise ValueError(f"arm must be one of {ARMS}, got {arm!r}")
    if arm == "A":
        return MarginProfile.zero()
    t = _table()
    by_eps = {float(e): v for e, v in t["epsilon"].items()}
    if float(epsilon) not in by_eps:
        raise ValueError(f"epsilon {epsilon} is not one of the declared {sorted(by_eps)}")
    m = by_eps[float(epsilon)][arm]
    tau = tuple(float(x) for x in t["tau_s"])
    lon = m["lon"] if isinstance(m["lon"], list) else [m["lon"]] * len(tau)
    return MarginProfile(tau=tau, lon=tuple(float(x) for x in lon),
                         lat=tuple(float(x) for x in m["lat"]))
