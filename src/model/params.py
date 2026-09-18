"""Reference vehicle parameters.

Single source of truth. Every model, planner, tracker and plant reads from here.
Values marked LECTURE are taken from the course reference car; values marked
ASSUMED are our own defaults and must be defended in the report.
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
    # Not printed in the slides. Recovered in tools/calibrate_lecture.py by
    # fitting the open-loop eigenvalue table of "A Failure You Will Meet", then
    # validated on data held out of that fit: with these values the LQR
    # closed-loop poles at V = 15 with Q = diag(1,0,1,0), R = 1 come out as
    # -9.92 +/- 5.07i, -4.09 +/- 5.63i (max error 0.004), and both amplification
    # columns |R_Euler| / |R_RK4| of the stability table reproduce exactly.
    # Axle stiffness is 2*C -- that convention is used throughout lateral.py.
    Cf: float = 40_000.0     # front, per tyre                 [N/rad]
    Cr: float = 50_000.0     # rear, per tyre                  [N/rad]

    # --- LECTURE: stated in the discretisation slides ---
    length: float = 4.5      # vehicle length                  [m]

    # --- ASSUMED: limits the slides do not pin down. Defend in the report. ---
    mu: float = 0.8          # nominal friction coefficient    [-]
    delta_max: float = 0.55  # max road-wheel steer angle      [rad] (~31.5 deg)
    a_max: float = 4.0       # max longitudinal accel          [m/s^2]
    a_min: float = -8.0      # max longitudinal decel          [m/s^2]
    tau_steer: float = 0.08  # steering first-order lag        [s]  (plant only)
    width: float = 1.8       # vehicle width                   [m]
    v_max_abs: float = 30.0  # absolute speed cap              [m/s]

    # Road-wheel steer RATE limit. A production rack turns the steering wheel at
    # roughly 400-600 deg/s; through a ~16:1 ratio that is 0.44-0.65 rad/s at the
    # road wheel. 0.5 rad/s sits in that band. This is the limit the 80 ms lag is
    # the dynamic consequence of -- the plant models the lag, the planner is
    # forbidden from demanding a rate the rack could not deliver in the first place.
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
        """Conservative lateral-acceleration planning rule, 0.5*mu*g.

        LECTURE, "A Practical Validity Envelope": the bound under which the
        kinematic bicycle stays a usable model. The slides quote 4.4 m/s^2 at
        mu = 0.9; we run mu = 0.8 (wet-inclusive), which gives 3.92. That
        difference is deliberate and is stated in the report.

        This is the single source of the number -- nothing downstream should
        write 0.5 * mu * g again.
        """
        return 0.5 * self.mu * self.g

    @property
    def kappa_rate_max(self) -> float:
        """Curvature rate the steering rack can deliver, at the worst steer angle.

        kappa = tan(delta) / L, so d(kappa)/dt = delta_dot * sec^2(delta) / L.
        sec^2 >= 1, so evaluating at delta = 0 gives the SMALLEST available rate
        and is therefore the conservative choice.
        """
        return self.delta_rate_max / self.L

    @property
    def v_crossover(self) -> float:
        """Speed at which the curvature limit and the 0.5*mu*g lateral limit swap.

        kappa_max * v^2 == 0.5 * mu * g

        Below this speed the curvature constraint is the active one; above it the
        friction/validity bound binds. Design doc v2.0 Section 2.4 uses this number
        to justify stratified scenario sampling.
        """
        import math
        return math.sqrt(0.5 * self.mu * self.g / self.kappa_max)


REFERENCE_CAR = VehicleParams()
