"""Reference vehicle parameters. Single source of truth.

LECTURE = from the course reference car. ASSUMED = our own default. Full
provenance for every value: config/constants.md.
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class VehicleParams:
    # --- LECTURE: Introduction to Autonomy Behaviors reference car ---
    m: float = 1500.0        # mass                            [kg]
    Iz: float = 2400.0       # yaw inertia                     [kg m^2]
    lf: float = 1.2          # CoG -> front axle               [m]
    lr: float = 1.5          # CoG -> rear axle                [m]
    L: float = 2.7           # wheelbase (lf + lr)             [m]

    # --- LECTURE (recovered): cornering stiffness, PER TYRE. ---
    # Not in the slides; recovered by tools/calibrate_lecture.py and validated on
    # held-out lecture data. Axle stiffness is 2*C throughout lateral.py.
    Cf: float = 40_000.0     # front, per tyre                 [N/rad]
    Cr: float = 50_000.0     # rear, per tyre                  [N/rad]

    # --- LECTURE: stated in the discretisation slides ---
    length: float = 4.5      # vehicle length                  [m]

    # Overhangs. length - L = 1.8 m of overhang has to be split somehow and the
    # slides do not say; an even split is the neutral choice. The consequence is
    # that the BODY IS NOT SYMMETRIC about the reference point: with the CoG as
    # reference (src/model/frames.py) it reaches lf + overhang = 2.1 m forward
    # and lr + overhang = 2.4 m back. Those two sum to `length`, which
    # tests/test_frames.py checks.
    overhang_front: float = 0.9   # front axle -> front bumper  [m]
    overhang_rear: float = 0.9    # rear axle -> rear bumper    [m]

    # --- ASSUMED: limits the slides do not pin down. Defend in the report. ---
    mu: float = 0.8          # nominal friction coefficient    [-]
    delta_max: float = 0.55  # max road-wheel steer angle      [rad] (~31.5 deg)
    a_max: float = 4.0       # max longitudinal accel          [m/s^2]
    a_min: float = -8.0      # max longitudinal decel          [m/s^2]
    # Steering actuator, plant only. MEASURED on a production car: Costley et
    # al., arXiv:1708.07771 (2017), 2013 Ford Focus Electric, step inputs at
    # 5-25 mph fitted with a first-order model, tau = 0.2 s. Replaced an uncited
    # 0.08 s. The other cited setting -- Autoware's simple_planning_simulator
    # default, 0.27 s lag plus 0.24 s dead time -- is run alongside, not tuned
    # between (tools/tracking_error_probe.py).
    tau_steer: float = 0.2   # steering first-order lag        [s]
    steer_dead_time: float = 0.0  # pure delay before the lag  [s]
    width: float = 1.8       # vehicle width                   [m]
    # A guard, not a limit the scenario should meet: exiD's mainline p95 is
    # 37.7 m/s (config/exid_merge.yaml), so 30 would have bitten real traffic.
    v_max_abs: float = 40.0  # absolute speed cap              [m/s]

    # A production rack turns 400-600 deg/s at the wheel; through ~16:1 that is
    # 0.44-0.65 rad/s at the road wheel. The plant models the steering lag; the
    # planner is forbidden from demanding a rate the rack could not deliver.
    delta_rate_max: float = 0.5  # max road-wheel steer rate   [rad/s]

    # --- Numerical guards ---
    v_eps: float = 0.5       # speed floor inside 1/v terms    [m/s]

    @property
    def g(self) -> float:
        return 9.81

    @property
    def kappa_max(self) -> float:
        """Geometric curvature limit from the steering stop: kappa = tan(d)/L."""
        import math
        return math.tan(self.delta_max) / self.L

    @property
    def a_lat_max(self) -> float:
        """Lateral-acceleration planning bound, 0.5*mu*g [m/s^2]. Do not rewrite it elsewhere."""
        return 0.5 * self.mu * self.g

    @property
    def kappa_rate_max(self) -> float:
        """Curvature rate the rack can deliver [1/(m*s)], at delta = 0 (the conservative end)."""
        return self.delta_rate_max / self.L

    @property
    def v_crossover(self) -> float:
        """Speed where the curvature limit and the 0.5*mu*g bound swap [m/s]."""
        import math
        return math.sqrt(0.5 * self.mu * self.g / self.kappa_max)


REFERENCE_CAR = VehicleParams()
