"""Drawing traffic drivers from the exiD fit (config/idm_params.yaml).

Every number here is read from that file; nothing is chosen in this module.

v0, the desired speed, is drawn ABOVE the car's own starting speed: from the
free-driving log-normal, truncated at the speed the car is doing. That is the
rule the fit itself used for followers (a v0 below the speed a driver sustains
makes IDM brake it for no reason; config/idm_params.yaml, definitions.v0). An
earlier draft drew v0 independently of the speed, and about one car in ten then
braked hard at t = 0 on an empty road -- a transient no real road shows, which
the ego's constant-velocity prediction would then be judged against.

(T, a, b) come from their joint log-normal, so the correlations between them
survive, clipped to the fit's search box (outside it the fit has no evidence).
s0 is fixed (Treiber 2000; not identifiable from exiD).
"""
from __future__ import annotations

from functools import lru_cache
from pathlib import Path

import numpy as np
import yaml
from scipy.stats import norm

from .calibrate import FIT_LOWER, FIT_UPPER
from .idm import IDMParams

CONFIG = Path(__file__).resolve().parents[2] / "config"


@lru_cache(maxsize=1)
def distribution() -> dict:
    with open(CONFIG / "idm_params.yaml") as fh:
        return yaml.safe_load(fh)["distribution"]


def sample_v0(v_now: float, rng: np.random.Generator) -> float:
    """Desired speed from the free-driving log-normal, conditioned on v0 >= v_now."""
    d = distribution()["v0"]
    mu, sigma = float(d["log_mean"]), float(d["log_std"])
    lo = norm.cdf((np.log(max(v_now, 1e-6)) - mu) / sigma)
    u = rng.uniform(lo, 1.0)
    v0 = float(np.exp(mu + sigma * norm.ppf(min(u, 1.0 - 1e-12))))
    # The search box caps v0 at FIT_UPPER.v0; a car already faster keeps its speed.
    return max(v_now, min(v0, FIT_UPPER.v0))


def sample_driver(v_now: float, rng: np.random.Generator) -> IDMParams:
    """One driver for a car that starts at v_now."""
    fitted = distribution()["fitted"]
    T, a, b = np.exp(rng.multivariate_normal(np.asarray(fitted["log_mean"], dtype=float),
                                             np.asarray(fitted["log_cov"], dtype=float)))
    return IDMParams(
        v0=sample_v0(v_now, rng),
        T=float(np.clip(T, FIT_LOWER.T, FIT_UPPER.T)),
        s0=float(distribution()["s0"]["fixed"]),
        a=float(np.clip(a, FIT_LOWER.a, FIT_UPPER.a)),
        b=float(np.clip(b, FIT_LOWER.b, FIT_UPPER.b)),
    )
