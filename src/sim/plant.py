"""The plant: what the experiment treats as the real car.

    command (a, delta_cmd)  ->  actuators  ->  dynamic bicycle, RK4 at 200 Hz

One rung above every planning model (DESIGN_NOTES.md section 7), so every arm,
D included, plans for a car that is not quite the one it drives.

Actuators, in the order a command passes through them:

    steering   first-order lag tau_steer -> rack slew limit -> steering stop
    longitudinal  acceleration limits [a_min, a_max], and never beyond mu*g

The lag is integrated exactly for a held command (zero-order hold, Lecture 2/3
p.10), then limited. Tyre saturation and combined slip live in the model
(src/model/dynamic_bicycle.py, saturate=True).

Every number here is a params.py field; config/constants.md has where each came
from. tau_steer is the one the contribution is most sensitive to -- it sets how
far the car falls behind a lane change -- so it is a constructor argument, ready
to be swept.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from ..model.dynamic_bicycle import DynamicBicycle
from ..model.params import REFERENCE_CAR, VehicleParams

# Plant rate. RK4 is stable for h * max|lambda| <= 2.785 (Lecture 2/3 p.29); the
# stiffest case of the reference car is 2 m/s with max|lambda| = 79.9 1/s, a
# 34.85 ms limit. 5 ms is 6.97x inside it, and a whole number of plant steps fits
# in one 50 Hz tracker period, so no signal is ever interpolated between rates.
PLANT_HZ = 200.0

# Never command more longitudinal grip than exists: the combined-slip term would
# otherwise have nothing left for cornering. 0.99 keeps a sliver of lateral force.
FRICTION_USE_MAX = 0.99

STATE = ("X", "Y", "psi", "vx", "vy", "r")


@dataclass(frozen=True)
class PlantConfig:
    rate_hz: float = PLANT_HZ
    integrator: str = "rk4"
    tyre_saturation: bool = True
    tau_steer: float | None = None      # None -> params.tau_steer
    steer_dead_time: float | None = None  # None -> params.steer_dead_time
    steer_rate_limit: bool = True


# The two cited steering actuators. Nominal is the one measured on a car.
STEERING_COSTLEY_2017 = {"tau_steer": 0.20, "steer_dead_time": 0.0}
STEERING_AUTOWARE_SIM = {"tau_steer": 0.27, "steer_dead_time": 0.24}


class Plant:
    """Dynamic bicycle behind a steering actuator. State is the CoG (frames.py)."""

    def __init__(self, params: VehicleParams = REFERENCE_CAR,
                 config: PlantConfig = PlantConfig()):
        self.p = params
        self.config = config
        self.h = 1.0 / config.rate_hz
        self.model = DynamicBicycle(params, saturate=config.tyre_saturation)
        self._F = self.model.discretiser(config.integrator)

        tau = params.tau_steer if config.tau_steer is None else config.tau_steer
        self.tau_steer = float(tau)
        # Exact discretisation of delta_dot = (delta_cmd - delta) / tau under a
        # held command: the step closes this fraction of the remaining error.
        self._lag = 1.0 - math.exp(-self.h / tau) if tau > 0.0 else 1.0
        # Dead time: the command reaches the lag this many plant steps late.
        dead = params.steer_dead_time if config.steer_dead_time is None \
            else config.steer_dead_time
        self.steer_dead_time = float(dead)
        self._dead_steps = int(round(dead / self.h))
        self._queue: deque[float] = deque()
        self._slew = params.delta_rate_max * self.h if config.steer_rate_limit else math.inf
        self._a_lo = max(params.a_min, -FRICTION_USE_MAX * params.mu * params.g)
        self._a_hi = min(params.a_max, FRICTION_USE_MAX * params.mu * params.g)

        self.x = np.zeros(6)
        self.delta = 0.0
        self.a = 0.0

    # ------------------------------------------------------------------ #
    def reset(self, x0, delta0: float = 0.0) -> None:
        x0 = np.asarray(x0, dtype=float).ravel()
        if x0.size != 6:
            raise ValueError(f"plant state is {STATE}, got {x0.size} values")
        self.x = x0.copy()
        self.delta = float(delta0)
        self.a = 0.0
        # The car has been holding delta0; that is what is in the pipe.
        self._queue = deque([float(delta0)] * self._dead_steps)

    def actuate(self, a_cmd: float, delta_cmd: float) -> tuple[float, float]:
        """Pass one held command through the actuators. Returns what reaches the car."""
        if self._dead_steps:
            self._queue.append(float(delta_cmd))
            delta_cmd = self._queue.popleft()
        target = self.delta + self._lag * (float(delta_cmd) - self.delta)
        step = float(np.clip(target - self.delta, -self._slew, self._slew))
        self.delta = float(np.clip(self.delta + step, -self.p.delta_max, self.p.delta_max))
        self.a = float(np.clip(a_cmd, self._a_lo, self._a_hi))
        return self.a, self.delta

    def step(self, a_cmd: float, delta_cmd: float) -> np.ndarray:
        """Advance one plant period under a held command."""
        a, delta = self.actuate(a_cmd, delta_cmd)
        self.x = np.asarray(self._F(self.x, [a, delta], self.h)).ravel()
        return self.x

    # ------------------------------------------------------------------ #
    @property
    def speed(self) -> float:
        return float(math.hypot(self.x[3], self.x[4]))

    def state_dict(self) -> dict[str, float]:
        return dict(zip(STATE, (float(v) for v in self.x)))
