"""Intelligent Driver Model -- the one copy of car-following in this repository.

    a = a_max * [ 1 - (v/v0)^delta - (s*/s)^2 ]
    s* = s0 + max(0, v*T + v*dv / (2*sqrt(a_max*b)))

The max(0, .) keeps s* >= s0 when a fast leader pulls away (Treiber & Kesting,
Traffic Flow Dynamics, 2013); without it a receding leader would pull the
follower forward harder than an empty road does.

    s    bumper-to-bumper gap to the leader           [m]
    dv   v - v_leader, positive when closing          [m/s]

The traffic simulator (week 5), the ego's prediction (week 6) and the exiD fit
(src/traffic/calibrate.py) all call `idm_accel`. Same rule as the vehicle
models: two implementations of the same model are two models.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass

import numpy as np

# Keeps s*/s finite when a gap closes to nothing. Collisions are the evaluation's
# business, not the acceleration law's.
GAP_FLOOR = 0.1  # m


@dataclass(frozen=True)
class IDMParams:
    v0: float      # desired speed                  [m/s]
    T: float       # desired time headway           [s]
    s0: float      # jam distance                   [m]
    a: float       # maximum acceleration           [m/s^2]
    b: float       # comfortable deceleration       [m/s^2]
    delta: float = 4.0   # free-road exponent, fixed by convention

    def as_dict(self) -> dict[str, float]:
        return {k: float(v) for k, v in asdict(self).items()}


# Treiber, Hennecke & Helbing, Phys. Rev. E 62 (2000), highway calibration. The
# literature default the exiD fit has to beat (config/idm_params.yaml).
TREIBER_2000 = IDMParams(v0=120.0 / 3.6, T=1.6, s0=2.0, a=0.73, b=1.67)

FIT_NAMES = ("v0", "T", "s0", "a", "b")


def idm_accel(v, gap, dv, p: IDMParams):
    """IDM acceleration. Vectorised over v, gap and dv. No leader: pass gap=np.inf."""
    v = np.asarray(v, dtype=float)
    gap = np.maximum(np.asarray(gap, dtype=float), GAP_FLOOR)
    dv = np.asarray(dv, dtype=float)

    s_star = p.s0 + np.maximum(0.0, v * p.T + v * dv / (2.0 * np.sqrt(p.a * p.b)))
    free = (np.maximum(v, 0.0) / p.v0) ** p.delta
    interaction = np.where(np.isfinite(gap), (s_star / gap) ** 2, 0.0)
    return p.a * (1.0 - free - interaction)
