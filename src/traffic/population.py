"""Draw hidden per-driver IDM parameters from exiD summary statistics.

The YAML contains fitted population log moments, not individual tracks.  The
published summary prescribes an independent v0 draw and a correlated log-normal
draw of (T, a, b), clipped to the original fitting search box.  This reproduces
that sampling rule; it does not recover per-driver behaviour from raw exiD.
"""
from __future__ import annotations

from functools import lru_cache
from pathlib import Path

import numpy as np
import yaml

from .idm import IDMParams

DEFAULT_IDM_CONFIG = Path(__file__).resolve().parents[2] / "config" / "idm_params.yaml"


@lru_cache(maxsize=4)
def _distribution(path: str) -> tuple[float, float, tuple[float, ...],
                                      tuple[tuple[float, ...], ...],
                                      dict[str, float], dict[str, float], float]:
    with open(path, encoding="utf-8") as handle:
        cfg = yaml.safe_load(handle)
    if cfg.get("source", {}).get("dataset") != "exiD":
        raise ValueError("IDM parameter source must identify exiD.")
    distribution = cfg["distribution"]
    box = cfg["method"]["search_box"]
    if tuple(distribution["fitted"]["order"]) != ("T", "a", "b"):
        raise ValueError("IDM fitted parameter order must be T, a, b.")
    v0 = distribution["v0"]
    fitted = distribution["fitted"]
    mean = tuple(float(value) for value in fitted["log_mean"])
    covariance = tuple(tuple(float(value) for value in row)
                       for row in fitted["log_cov"])
    cov = np.asarray(covariance)
    if cov.shape != (3, 3) or np.min(np.linalg.eigvalsh(cov)) <= 0.0:
        raise ValueError("IDM log covariance must be positive definite 3x3.")
    return (
        float(v0["log_mean"]), float(v0["log_std"]), mean, covariance,
        {name: float(value) for name, value in box["lower"].items()},
        {name: float(value) for name, value in box["upper"].items()},
        float(distribution["s0"]["fixed"]),
    )


def sample_idm_params(rng: np.random.Generator,
                      path: str | Path = DEFAULT_IDM_CONFIG) -> IDMParams:
    """One reproducible driver draw using the caller's scenario RNG."""
    if not isinstance(rng, np.random.Generator):
        raise TypeError("rng must be a NumPy Generator.")
    v0_mean, v0_std, fit_mean, fit_cov, lower, upper, s0 = _distribution(str(path))
    v0 = float(np.exp(rng.normal(v0_mean, v0_std)))
    fitted = np.exp(rng.multivariate_normal(fit_mean, fit_cov))
    values = {"v0": v0, "T": float(fitted[0]),
              "s0": s0, "a": float(fitted[1]), "b": float(fitted[2])}
    values = {name: float(np.clip(value, lower[name], upper[name]))
              for name, value in values.items()}
    return IDMParams(**values)
