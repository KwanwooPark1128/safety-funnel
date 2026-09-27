"""What the planner and tracker are told about the car: the true state, plus noise.

The plant state stays exact; only the copy handed to the controllers is
perturbed. Without this every run of the same plan deviates identically, the
measured margin collapses to one number per plan, and the chance-constraint
reading of it (a 1 - epsilon quantile) has nothing to be a quantile OF.

Which numbers. Reid et al., "Localization Requirements for Autonomous
Vehicles", SAE Int. J. CAV 2(3), 2019 (arXiv:1906.01061), derive what a
passenger car on a FREEWAY must achieve, at 95%:

    lateral 0.20 m     longitudinal 0.48 m     attitude 0.51 deg

A 95% bound of a zero-mean Gaussian is 1.96 sigma, so "large" below is a
localiser sitting exactly at that requirement -- the worst one still fit to
drive. "small" halves it. "none" is the idealised reference the other two are
reported against.

Only the pose is perturbed. Speed and yaw rate come from wheel encoders and a
gyro, far better than the pose, and the citation above says nothing about
them; they are passed through exact rather than given invented noise.

The errors are white at the rate they are sampled. A real localiser's error is
correlated in time, which hurts a controller more than white noise of the same
size; `tau_corr` models that as a first-order Gauss-Markov process, and is 0
until there is a number to put in it (config/constants.md, open items).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

Z95 = 1.959964  # two-sided 95% point of the standard normal

# Reid et al. 2019, freeway, passenger vehicle, 95% bounds.
REID_FREEWAY_95 = {"lateral_m": 0.20, "longitudinal_m": 0.48, "attitude_deg": 0.51}

# Independent random streams per seed, so that adding a noise draw somewhere
# never shifts the random numbers another component receives.
STREAM_SENSOR = 1


@dataclass(frozen=True)
class NoiseLevel:
    name: str
    sigma_lat: float      # m, across the body
    sigma_lon: float      # m, along the body
    sigma_psi: float      # rad
    tau_corr: float = 0.0  # s; 0 = white

    @property
    def is_zero(self) -> bool:
        return self.sigma_lat == 0.0 and self.sigma_lon == 0.0 and self.sigma_psi == 0.0


def _at_requirement(scale: float, name: str) -> NoiseLevel:
    return NoiseLevel(
        name=name,
        sigma_lat=scale * REID_FREEWAY_95["lateral_m"] / Z95,
        sigma_lon=scale * REID_FREEWAY_95["longitudinal_m"] / Z95,
        sigma_psi=scale * math.radians(REID_FREEWAY_95["attitude_deg"]) / Z95,
    )


NOISE_LEVELS: dict[str, NoiseLevel] = {
    "none": NoiseLevel("none", 0.0, 0.0, 0.0),
    "small": _at_requirement(0.5, "small"),
    "large": _at_requirement(1.0, "large"),
}


class Sensor:
    """Noisy pose, exact rates. Deterministic given (level, seed)."""

    def __init__(self, level: NoiseLevel, seed: int, dt: float):
        self.level = level
        self.rng = np.random.default_rng([int(seed), STREAM_SENSOR])
        self.dt = float(dt)
        self._err = np.zeros(3)          # (lon, lat, psi) error currently held
        if level.tau_corr > 0.0:
            self._rho = math.exp(-self.dt / level.tau_corr)
        else:
            self._rho = 0.0
        self._sigma = np.array([level.sigma_lon, level.sigma_lat, level.sigma_psi])

    def _draw(self) -> np.ndarray:
        # Stationary first-order Gauss-Markov; rho = 0 is white noise.
        innov = self.rng.standard_normal(3) * self._sigma * math.sqrt(1.0 - self._rho**2)
        self._err = self._rho * self._err + innov
        return self._err

    def measure(self, x: np.ndarray) -> np.ndarray:
        """(X, Y, psi, vx, vy, r) as the controllers see it."""
        out = np.array(x, dtype=float, copy=True)
        if self.level.is_zero:
            return out
        e_lon, e_lat, e_psi = self._draw()
        c, s = math.cos(x[2]), math.sin(x[2])
        out[0] += e_lon * c - e_lat * s
        out[1] += e_lon * s + e_lat * c
        out[2] += e_psi
        return out
