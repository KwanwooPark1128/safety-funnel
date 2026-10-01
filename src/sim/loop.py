"""The closed loop.

    observe (50 Hz) -> plan (10 Hz) -> LATENCY -> track (50 Hz) -> plant (200 Hz)
         ^                                                              |
         +------------------------- true state ------------------------+

One integer clock, the plant tick (5 ms). The tracker runs every 4 ticks and
the planner every 20, so no rate ever drifts against another (Lecture 2/3
p.31) and nothing is interpolated between them.

Per planning tick:
  1. The planner starts from the state observed NOW, through the sensor.
  2. Its result is released `latency.ticks(work_units)` plant ticks later.
     Until then the previous plan stays active. The plan's clock starts at the
     OBSERVATION, so a late plan is read further along (tracker/reference.py).
  3. If the planner is still busy at the next planning tick, that tick is a
     deadline miss: hold the previous plan.
  4. If the active plan has less than `min_horizon_left` seconds left, switch to
     the declared fallback (hold lane, shed speed) from the current observation.
     Steps 3-4 are the deadline-miss policy fixed in advance (DESIGN_NOTES.md
     section 7).

Where a new plan starts -- TRAJECTORY STITCHING. While the car is within
0.5 m laterally and 2.5 m longitudinally of the active plan, the next plan
starts from the ACTIVE PLAN's own state at this instant, not from the measured
one; beyond that it is re-initialised from the measurement. The thresholds are
Apollo's defaults (planning_gflags.cc: replan_lateral_distance_threshold,
replan_longitudinal_distance_threshold). Measured, not assumed: restarting every
0.1 s from the measured state hands the quintic the curvature the lagging car
actually has, which at low speed leaves no candidate inside the envelope; the
planner falls back and brakes. Restarted every cycle, a 10 m/s start fell back
12 times and an 8 m/s one 58; stitched, none (tests/test_loop.py). Stitching
also halves the deviation from the plan under sensor noise (lateral p95 0.19 ->
0.10 m, longitudinal 0.45 -> 0.13 m at 21 m/s), because a plan no longer jumps
with every noisy measurement. And it keeps the tracking error honest:
restarted every cycle, the deviation from the plan resets to zero and the
"measured margin" would be nothing but sensor noise.

Either way the planner is handed the lateral SLOPE and CURVATURE, not just the
offset (tests/test_search.py shows why): from the plan when stitched; from the
course angle and yaw rate over speed when re-initialised.

These historical stitching measurements concern ego-only runs. With traffic,
every replan instead starts from the current observation: a gap checked from
a nominal plan state up to 2.5 m away is not a gap check for the observed body.
The effect of that choice on full traffic-scenario completion is not yet
measured. Sensor error and plan-release latency remain separate limitations.

Stitched onto a lane change in progress, the planner is also told where that
lane change ends, and is offered finishing it there instead of starting a fresh
one (planner/candidates.py, `carry`). Measured on the nine exiD-quantile starts
(entry speed p5/p50/p95 x acceleration-lane length p5/p50/p95): without it 7 of
9 merged, with 56 fallbacks, the 71 m lanes failing; with it 9 of 9, none.

The first plan is computed before t = 0 and is active from the start: the car
is taken to have been following it already.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np

from ..funnel.margin import MarginPolicy, NoMargin
from ..model.frames import lateral_half_extent, longitudinal_extents
from ..model.params import REFERENCE_CAR, VehicleParams
from ..planner.candidates import CandidateGrid
from ..planner.envelope import Envelope
from ..planner.gap import check_directional_clearance
from ..planner.interactions import check_candidate_clearance
from ..planner.search import fallback_plan, plan
from ..road.road import MergeRoad
from ..traffic.fleet import COURTESY_PROXY_VERSION, TrafficFleet, minimum_same_lane_clearance
from ..tracker import Reference, SpeedController, SpeedGains, StanleyGains, stanley
from ..tracker.stanley import wrap
from .latency import LatencyModel
from .plant import Plant, PlantConfig
from .sensor import NOISE_LEVELS, NoiseLevel, Sensor

OUTCOMES = ("merged", "stopped", "off_road", "collision",
            "traffic_collision", "invalid_background_collision",
            "unresolved_traffic_emergency", "unresolved_planning_emergency", "timeout")


@dataclass(frozen=True)
class Start:
    """Initial condition: CoG at (s0, d0), moving along the lane at v0."""

    s0: float
    d0: float
    v0: float
    v_ref: float | None = None     # planner's reference speed; default v0


@dataclass(frozen=True)
class LoopConfig:
    plant_hz: float = 200.0
    tracker_hz: float = 50.0
    planner_hz: float = 10.0
    t_max: float = 40.0
    noise: NoiseLevel = NOISE_LEVELS["none"]
    latency: LatencyModel = LatencyModel()
    seed: int = 0
    # Deadline-miss policy: below this much horizon, fall back.
    min_horizon_left: float = 1.0
    # A run that goes below this is outside the plant's validity (the linear
    # tyre model near standstill, Lecture 2/3 p.79) and is flagged void.
    v_void: float = 5.0
    v_stopped: float = 0.5
    # Merged = in a through lane this far past the drop.
    settle_after_drop: float = 40.0
    # Trajectory stitching (Apollo defaults). stitch=False re-initialises every
    # plan from the measurement, kept only to show what that costs.
    stitch: bool = True
    stitch_lat: float = 0.5
    stitch_lon: float = 2.5
    plant: PlantConfig = PlantConfig()
    stanley: StanleyGains = StanleyGains()
    speed: SpeedGains = SpeedGains()
    grid: CandidateGrid = field(default_factory=CandidateGrid)
    # Stage 6 candidate-pair telemetry has real wall cost and is opt-in.
    record_gap_candidate_events: bool = False
    planner_method: str = "grid"
    nlp_config: object | None = None
    nlp_cached: bool = False
    record_tracking_coverage: bool = False
    traffic_carry_endpoint: bool = False

    def ratios(self) -> tuple[int, int]:
        if self.planner_method not in ("grid", "nlp"):
            raise ValueError("planner_method must be grid or nlp")
        track = self.plant_hz / self.tracker_hz
        plan_ = self.plant_hz / self.planner_hz
        if abs(track - round(track)) > 1e-9 or abs(plan_ - round(plan_)) > 1e-9:
            raise ValueError("tracker and planner rates must divide the plant rate")
        if round(plan_) % round(track):
            raise ValueError("the planner rate must divide the tracker rate")
        return int(round(track)), int(round(plan_))


@dataclass(frozen=True)
class RoadState:
    """What the planner needs, read off one (observed) CoG state."""

    s: float
    d: float
    v: float
    dd: float      # dd/ds
    ddd: float     # d2d/ds2
    psi_rel: float


def lateral_derivatives(road: MergeRoad, s: float, d: float, course: float,
                        kappa: float) -> tuple[float, float]:
    """(dd/ds, d2d/ds2) of a path through (s, d) with this course and curvature.

    Inverts the composed-curvature formula of planner/candidates.py.
    """
    _, _, psi_lane, kappa_r = road.curve.pose_at(s)
    kappa_r = float(kappa_r)
    sigma = 1.0 - kappa_r * d
    dd = sigma * math.tan(wrap(course - float(psi_lane)))
    ddd = (kappa * (sigma**2 + dd**2) ** 1.5 - sigma**2 * kappa_r - 2.0 * kappa_r * dd**2) / sigma
    return dd, ddd


def road_state(x: np.ndarray, road: MergeRoad, p: VehicleParams = REFERENCE_CAR) -> RoadState:
    X, Y, psi, vx, vy, r = (float(v) for v in x)
    s, d = road.to_frenet(X, Y)
    v = math.hypot(vx, vy)
    # The CoG moves along its COURSE, heading plus sideslip; that is the path
    # whose slope and curvature a re-initialised quintic has to continue. Path
    # curvature ~ r / v (ignores the sideslip rate, small away from the limit).
    course = psi + math.atan2(vy, vx)
    dd, ddd = lateral_derivatives(road, float(s), float(d), course, r / max(v, p.v_eps))
    return RoadState(s=float(s), d=float(d), v=v, dd=dd, ddd=ddd,
                     psi_rel=wrap(psi - float(road.lane_heading(float(s)))))


def plan_state(ref: Reference, t: float, road: MergeRoad) -> tuple[RoadState, float]:
    """Where the active plan says the car is at time t, and its acceleration there.

    Exact from the plan's polynomials when it has them; from the sampled arrays
    otherwise (a planner that only returns samples, e.g. arm D).
    """
    if ref.candidate is not None:
        tau = float(t) - ref.t0
        sp, path = ref.candidate.speed, ref.candidate.path
        s = float(sp.s_of(tau))
        dd, ddd = float(path.slope_of(s)), float(path.curvature_rate_of(s))
        body_heading = (float(np.interp(tau, sp.ts, ref.candidate.body_heading))
                        if getattr(ref.candidate, "representation", None) == "bicycle_nlp_rk4"
                        else math.atan(dd))
        return RoadState(s=s, d=float(path.d_of(s)), v=float(sp.v_of(tau)), dd=dd, ddd=ddd,
                         psi_rel=body_heading), float(sp.a_of(tau))
    s, v, a = ref.at_time(t)
    d, psi, kappa = ref.at_s(s)
    dd, ddd = lateral_derivatives(road, s, d, psi, kappa)
    return RoadState(s=s, d=d, v=v, dd=dd, ddd=ddd,
                     psi_rel=wrap(psi - float(road.lane_heading(s)))), a


@dataclass
class LoopLog:
    frames: dict[str, np.ndarray]
    plans: list[dict]
    outcome: str
    void: bool
    deadline_misses: int
    fallbacks: int          # deadline-policy fallbacks (plan ran out)
    reinits: int            # plans started from the measurement, not stitched
    t_end: float
    s_merged: float | None
    traffic_mode: str | None = None
    traffic_frames: list[dict] = field(default_factory=list)
    collision_actor_id: str | None = None
    collision_time_s: float | None = None
    background_collision_pair: tuple[str, str] | None = None
    background_collision_time_s: float | None = None
    minimum_background_clearance_m: float | None = None
    minimum_actual_clearance_m: float | None = None
    induced_braking_mps: float = 0.0
    anticipatory_yield_steps: int = 0
    ego_leader_vehicle_seconds: float = 0.0
    traffic_replans_from_observation: bool = False
    first_target_lane_entry: dict | None = None
    unreleased_plans: list[dict] = field(default_factory=list)
    traffic_actor_count: int | None = None
    tracking_coverage_frames: list[dict] = field(default_factory=list)
    planner_period_s: float = .1

    def summary(self) -> dict:
        f = self.frames
        e_lat, e_lon = np.abs(f["e_lat"]), np.abs(f["e_lon"])
        wall = np.array([pl["wall_s"] for pl in self.plans])
        computed = np.array([pl["wall_s"] for pl in [*self.plans, *self.unreleased_plans]
                             if not pl.get("forced_fallback", False)])
        lat = np.array([pl["latency_s"] for pl in self.plans])
        return {
            "outcome": self.outcome, "void": self.void, "t_end": round(self.t_end, 3),
            "s_merged": None if self.s_merged is None else round(self.s_merged, 1),
            "n_plans": len(self.plans), "deadline_misses": self.deadline_misses,
            "unreleased_plan_evaluation_count": len(self.unreleased_plans),
            "fallbacks": self.fallbacks, "reinits": self.reinits,
            "planner_fallbacks": int(sum(pl["planner_fallback"] for pl in self.plans)),
            "traffic_emergency_plans": int(sum(
                pl.get("traffic_emergency_required", False) for pl in self.plans
            )),
            "traffic_mode": self.traffic_mode,
            "traffic_actor_count": self.traffic_actor_count,
            "traffic_observed_through_t_s": (float(f["t"][-1])
                                             if self.traffic_mode else None),
            "courtesy_proxy_version": COURTESY_PROXY_VERSION,
            "traffic_replans_from_observation": self.traffic_replans_from_observation,
            "first_target_lane_entry": self.first_target_lane_entry,
            "collision": self.collision_actor_id is not None,
            "collision_actor_id": self.collision_actor_id,
            "collision_time_s": self.collision_time_s,
            "background_collision": self.background_collision_pair is not None,
            "background_collision_pair": self.background_collision_pair,
            "background_collision_time_s": self.background_collision_time_s,
            "minimum_background_clearance_m": self.minimum_background_clearance_m,
            "minimum_actual_clearance_m": self.minimum_actual_clearance_m,
            "induced_braking_mps": self.induced_braking_mps,
            "anticipatory_yield_steps": self.anticipatory_yield_steps,
            "ego_leader_vehicle_seconds": self.ego_leader_vehicle_seconds,
            "e_lat_max": float(e_lat.max()), "e_lat_p95": float(np.percentile(e_lat, 95)),
            "e_lon_max": float(e_lon.max()), "e_lon_p95": float(np.percentile(e_lon, 95)),
            "latency_s_max": float(lat.max()) if lat.size else 0.0,
            "wall_s_p99": float(np.percentile(wall, 99)) if wall.size else 0.0,
            "wall_s_p99_scope": "legacy_released_rows_only_includes_forced_fallback",
            "computed_planning_wall_count": int(computed.size),
            "computed_planning_wall_s_p50": float(np.percentile(computed, 50)) if computed.size else None,
            "computed_planning_wall_s_p95": float(np.percentile(computed, 95)) if computed.size else None,
            "computed_planning_wall_s_p99": float(np.percentile(computed, 99)) if computed.size else None,
            "computed_planning_calls_above_period": int(np.sum(computed > self.planner_period_s)),
            "computed_planning_wall_scope": "all_computed_including_startup_and_unreleased_excluding_forced_fallback",
            "planner_period_s": self.planner_period_s,
            "latency_model_status": (
                self.plans[0].get("latency_model_status") if self.plans else None
            ),
            "forced_fallback_latency_unmodelled": any(
                pl.get("latency_status") == "unmodelled_instantaneous_forced_fallback"
                for pl in self.plans
            ),
        }


# --------------------------------------------------------------------------- #
def run(road: MergeRoad, start: Start, cfg: LoopConfig = LoopConfig(),
        p: VehicleParams = REFERENCE_CAR, *,
        traffic: TrafficFleet | None = None,
        margin_policy: MarginPolicy | None = None) -> LoopLog:
    """Run one ego closed loop with optional independent traffic and margin policy.

    The supplied traffic fleet is cloned, so paired arms begin from the same
    actor states. Actual contact is sampled at the 50 Hz tracker rate using body
    rectangles in lane coordinates; at-fault attribution remains a separate
    evaluation task.
    """
    track_every, plan_every = cfg.ratios()
    h = 1.0 / cfg.plant_hz
    dt_track = track_every * h
    v_ref = start.v0 if start.v_ref is None else start.v_ref

    plant = Plant(p, cfg.plant)
    X0, Y0 = road.to_global(start.s0, start.d0)
    plant.reset([float(X0), float(Y0), float(road.lane_heading(start.s0)), start.v0, 0.0, 0.0])
    sensor = Sensor(cfg.noise, cfg.seed, dt_track)
    speed_ctl = SpeedController(p, cfg.speed)
    envelope = Envelope(p, road)
    fleet = None if traffic is None else traffic.clone()
    # A same-initial-state, ego-invisible traffic replay.  Its trajectory is
    # observed only for Stage 6 interaction attribution, never by the planner.
    shadow_fleet = None if fleet is None else fleet.clone(mode="non_reactive")

    nlp_planner = None
    if cfg.planner_method == "nlp":
        from ..planner.nlp import NlpPlanner
        if cfg.nlp_cached:
            from ..planner.nlp_cached import CachedNlpPlanner
            nlp_planner = CachedNlpPlanner(config=cfg.nlp_config)
        else:
            nlp_planner = NlpPlanner(config=cfg.nlp_config)
        if cfg.latency.mode == "work":
            raise ValueError("D requires explicit zero, wall or NLP-profile latency")

    def observed_traffic():
        return () if fleet is None else fleet.snapshot()

    def emergency_kind(pl):
        if pl.requires_traffic_emergency_action:
            return "unresolved_traffic_emergency"
        if pl.is_fallback and pl.diagnostics.fallback_envelope_safe is False:
            return "unresolved_planning_emergency"
        return None

    def tracking_profile(sampled):
        if not cfg.record_tracking_coverage or margin_policy is None:
            return None
        evaluator = getattr(margin_policy, "tracking_profile", None)
        return None if evaluator is None else evaluator(sampled)

    def make_plan(rs: RoadState, acc0: float, carry=None):
        t_wall = time.perf_counter()
        planner = plan if nlp_planner is None else nlp_planner.plan
        extra = {} if nlp_planner is None else {"psi_rel0": rs.psi_rel}
        pl = planner(road, s0=rs.s, d0=rs.d, v0=rs.v, acc0=acc0, v_ref=v_ref, dd0=rs.dd,
                  ddd0=rs.ddd, envelope=envelope, grid=cfg.grid, params=p, carry=carry,
                  traffic=observed_traffic(), margin_policy=margin_policy,
                  record_gap_candidate_events=cfg.record_gap_candidate_events, **extra)
        return pl, time.perf_counter() - t_wall

    def actual_clearance(rs: RoadState):
        if fleet is None:
            return None, None
        ego_fore, ego_aft = longitudinal_extents(rs.psi_rel, p)
        ego_lateral = float(lateral_half_extent(rs.psi_rel, p))
        minimum = None
        limiting_actor = None
        for vehicle in fleet.vehicles:
            lane = next((item for item in road.lanes if item.index == vehicle.lane_index), None)
            if lane is None or not bool(lane.exists_at(vehicle.s_m)):
                continue
            if abs(rs.d - lane.d_center) > ego_lateral + 0.5 * vehicle.width_m:
                continue
            pair = check_directional_clearance(
                rs.s,
                ego_fore_m=float(ego_fore), ego_aft_m=float(ego_aft),
                other_s_m=vehicle.s_m,
                other_fore_m=0.5 * vehicle.length_m,
                other_aft_m=0.5 * vehicle.length_m,
                required_clearance_m=0.0,
            )
            clearance = float(pair.clearance_m[0])
            if minimum is None or clearance < minimum:
                minimum, limiting_actor = clearance, vehicle.actor_id
        return minimum, limiting_actor

    plans: list[dict] = []
    traffic_frames: list[dict] = []

    def record(pl, wall, t_obs, t_rel, ticks, fallback_forced=False):
        d = pl.diagnostics
        row = d.as_row()
        latency_model_status = cfg.latency.evidence_status(with_traffic=fleet is not None)
        row.update({"id": len(plans), "t_obs": t_obs, "t_release": t_rel,
                    "release_status": "released",
                    "latency_s": t_rel - t_obs, "latency_ticks": ticks,
                    "latency_model_status": latency_model_status,
                    "latency_profile_sha256": cfg.latency.profile_sha256,
                    "planner_family": cfg.planner_method,
                    "nlp_cached": cfg.nlp_cached if cfg.planner_method == "nlp" else None,
                    "wall_s": wall, "planner_fallback": d.fallback,
                    "forced_fallback": fallback_forced,
                    "selected_path_s_complete_m": float(pl.trajectory.candidate.path.s_complete),
                    "selected_path_length_m": float(pl.trajectory.candidate.path.L),
                    "planned_terminal_speed_mps": float(pl.trajectory.v[-1]),
                    "target_lane": pl.trajectory.candidate.path.target_lane.index})
        plans.append(row)

    # Startup: the first plan is already active at t = 0.
    obs = sensor.measure(plant.x)
    first, wall = make_plan(road_state(obs, road, p), 0.0)
    active = Reference.from_sampled(first.trajectory, t0=0.0, fallback=first.is_fallback)
    active_sampled = first.trajectory
    active_tracking_profile = tracking_profile(active_sampled)
    record(first, wall, 0.0, 0.0, 0)
    active_id = 0
    active_emergency_kind = emergency_kind(first)
    pending = None             # (plan, wall, t_obs, release_tick, ticks)

    names = ("t", "X", "Y", "psi", "vx", "vy", "r", "s", "d", "s_obs", "d_obs",
             "delta_cmd", "delta", "a_cmd", "a", "s_ref", "v_ref", "d_ref",
             "e_lat", "e_lon", "e_front", "plan_id", "fallback")
    rows: list[tuple] = []
    tracking_coverage_frames: list[dict] = []

    delta_cmd, a_cmd = 0.0, 0.0
    deadline_misses = fallbacks = reinits = 0
    outcome, void, s_merged = "timeout", False, None
    collision_actor_id = None
    collision_time_s = None
    background_collision_pair = None
    background_collision_time_s = None
    minimum_background_clearance_m = None
    minimum_actual_clearance_m = None
    traffic_previous_d = start.d0
    latest_traffic_updates: dict[str, object] = {}
    latest_traffic_input_cue = (None, False, 0.0, False)
    induced_braking_mps = 0.0
    anticipatory_yield_steps = 0
    ego_leader_vehicle_seconds = 0.0
    first_target_lane_entry = None
    started_in_dropping_lane = (road.lane_at(start.d0, start.s0) == road.dropping)
    n_ticks = int(round(cfg.t_max / h))

    for k in range(n_ticks + 1):
        t = k * h

        if pending is not None and k >= pending[3]:
            pl, wall, t_obs, _, ticks = pending
            record(pl, wall, t_obs, t, ticks)
            active = Reference.from_sampled(pl.trajectory, t0=t_obs, fallback=pl.is_fallback)
            active_sampled = pl.trajectory
            active_tracking_profile = tracking_profile(active_sampled)
            active_id = len(plans) - 1
            active_emergency_kind = emergency_kind(pl)
            pending = None

        # A released plan whose fallback fails the predicted traffic-gap check
        # must not be executed even for one plant step. The last full frame is
        # at the preceding tracker tick when release occurs between ticks.
        if active_emergency_kind and k % track_every:
            outcome = active_emergency_kind
            break

        if k % track_every == 0:
            obs = sensor.measure(plant.x)
            rs_obs = road_state(obs, road, p)

            if k % plan_every == 0 and k > 0:
                if pending is None:
                    start_rs, acc0, carry = rs_obs, plant.a, None
                    # A stitched nominal state may be up to stitch_lon/lat
                    # away from the currently observed body. A traffic-gap
                    # verdict for that state is not a verdict for the body at
                    # this planning instant, especially with C(t=0)=0.
                    # Traffic-coupled plans therefore start at the measured
                    # state until residual-aware gap inflation is implemented.
                    if cfg.stitch and fleet is None:
                        rs_plan, a_plan = plan_state(active, t, road)
                        if (abs(rs_obs.d - rs_plan.d) <= cfg.stitch_lat
                                and abs(rs_obs.s - rs_plan.s) <= cfg.stitch_lon):
                            start_rs, acc0 = rs_plan, a_plan
                            # Stitched onto a plan mid-lane-change: offer its
                            # remainder, so finishing what was started is an option.
                            if active.s_complete is not None and not active.fallback:
                                carry = (active.target_lane, active.s_complete - rs_plan.s)
                        else:
                            reinits += 1
                    else:
                        reinits += 1
                    if (fleet is not None and cfg.traffic_carry_endpoint
                            and active.candidate is not None and not active.fallback):
                        # Keep the observed start state; only the previously
                        # chosen terminal location is carried as an option.
                        # Reference.s_complete disappears at lane entry; the
                        # candidate path retains the actual completion point.
                        previous_path = active.candidate.path
                        if not previous_path.target_lane.is_dropping:
                            carry = (previous_path.target_lane, previous_path.s_complete - start_rs.s)
                    pl, wall = make_plan(start_rs, acc0, carry)
                    ticks = cfg.latency.planning_ticks(
                        pl.diagnostics, wall, h, planner_family=cfg.planner_method)
                    if ticks == 0:
                        # An idealized zero-delay plan is available at this
                        # tracker tick, not one plant tick later.
                        record(pl, wall, t, t, 0)
                        active = Reference.from_sampled(pl.trajectory, t0=t, fallback=pl.is_fallback)
                        active_sampled = pl.trajectory
                        active_tracking_profile = tracking_profile(active_sampled)
                        active_id = len(plans) - 1
                        active_emergency_kind = emergency_kind(pl)
                    else:
                        pending = (pl, wall, t, k + ticks, ticks)
                else:
                    deadline_misses += 1

            if active.remaining(t) < cfg.min_horizon_left and not active.fallback:
                forced_wall_start = time.perf_counter()
                fb = fallback_plan(road, rs_obs.s, rs_obs.d, rs_obs.v, plant.a,
                                   cfg.grid.horizon, 0.02)
                forced_policy = margin_policy or NoMargin()
                forced_margin = forced_policy.profile(fb)
                forced_verdict = check_candidate_clearance(
                    fb, road, observed_traffic(),
                    required_clearance_m=forced_margin.longitudinal_m,
                    lateral_margin_m=forced_margin.lateral_m,
                    params=p,
                    margin_knots=forced_margin.knots,
                )
                forced_wall = time.perf_counter() - forced_wall_start
                forced_emergency = fleet is not None and not forced_verdict.accepted
                forced_envelope = envelope.check(fb)
                plans.append({
                    "id": len(plans), "t_obs": t, "t_release": t,
                    "release_status": "forced_fallback",
                    "latency_s": 0.0, "latency_ticks": 0, "wall_s": forced_wall,
                    "latency_status": "unmodelled_instantaneous_forced_fallback",
                    "latency_model_status": "uncalibrated_forced_fallback_zero_delay",
                    "planner_fallback": False, "forced_fallback": True,
                    "fallback": True,
                    "target_lane": fb.candidate.path.target_lane.index,
                    "traffic_emergency_required": forced_emergency,
                    "fallback_gap_safe": forced_verdict.accepted,
                    "fallback_envelope_safe": forced_envelope.feasible,
                    "fallback_envelope_binding": forced_envelope.binding,
                    "minimum_predicted_clearance_m": forced_verdict.minimum_clearance_m,
                    "minimum_predicted_slack_m": forced_verdict.minimum_slack_m,
                    "minimum_interval_clearance_lower_bound_m": (
                        forced_verdict.minimum_interval_clearance_lower_bound_m
                    ),
                    "minimum_interval_slack_lower_bound_m": (
                        forced_verdict.minimum_interval_slack_lower_bound_m
                    ),
                    "interval_work_units": forced_verdict.checked_intervals,
                    "limiting_actor_id": forced_verdict.limiting_actor_id,
                })
                active = Reference.from_sampled(fb, t0=t, fallback=True)
                active_sampled = fb
                active_tracking_profile = tracking_profile(active_sampled)
                active_emergency_kind = ("unresolved_traffic_emergency" if forced_emergency
                    else "unresolved_planning_emergency" if not forced_envelope.feasible else None)
                fallbacks += 1
                active_id = len(plans) - 1

            lat = stanley(obs, active, road, p, cfg.stanley)
            a_cmd, _ = speed_ctl(obs[3], active, t, dt_track)
            delta_cmd = lat.delta_cmd

            # Truth, for logging and for judging the run -- never for control.
            tr = road_state(plant.x, road, p)
            if started_in_dropping_lane and first_target_lane_entry is None:
                entered = road.lane_at(tr.d, tr.s)
                if entered is not None and entered.index == 0:
                    selected_policy = margin_policy or NoMargin()
                    selected_margin = selected_policy.profile(active_sampled)
                    relative_t = float(np.clip(t - active.t0,
                                               active_sampled.t[0], active_sampled.t[-1]))
                    ego_fore, ego_aft = longitudinal_extents(tr.psi_rel, p)
                    first_target_lane_entry = {
                        "t_s": t, "ego_s_m": tr.s, "ego_d_m": tr.d,
                        "ego_fore_m": float(ego_fore), "ego_aft_m": float(ego_aft),
                        "required_clearance_m": float(np.interp(
                            relative_t, active_sampled.t, selected_margin.longitudinal_m
                        )),
                        "plan_relative_time_s": relative_t,
                        "plan_id": active_id,
                        "policy_source": getattr(selected_policy, "source", "none"),
                        "policy_status": getattr(selected_policy, "status", None),
                        "policy_budget_sha256": getattr(
                            selected_policy, "budget_sha256", None
                        ),
                        "policy_prediction_budget_sha256": getattr(
                            selected_policy, "prediction_budget_sha256", None
                        ),
                    }
            clearance, closest_actor = actual_clearance(tr)
            if clearance is not None:
                if (minimum_actual_clearance_m is None
                        or clearance < minimum_actual_clearance_m):
                    minimum_actual_clearance_m = clearance
            background_pair = (None if fleet is None else
                               minimum_same_lane_clearance(fleet.vehicles))
            if background_pair is not None:
                background_clearance, pair_ids = background_pair
                if (minimum_background_clearance_m is None
                        or background_clearance < minimum_background_clearance_m):
                    minimum_background_clearance_m = background_clearance
                if background_clearance <= 0.0:
                    if background_collision_pair is None:
                        background_collision_pair = pair_ids
                        background_collision_time_s = t
                    if fleet.mode == "non_reactive":
                        # Ego cannot influence this fleet. Its own collision
                        # makes the sampled traffic scene invalid for scoring.
                        void = True
            if fleet is not None:
                current_lane = road.lane_at(tr.d, tr.s)
                indicator_on = (
                    active.target_lane is not None
                    and current_lane is not None
                    and active.target_lane.index != current_lane.index
                )
                d_rate_mps = ((tr.d - traffic_previous_d) / dt_track
                              if k else 0.0)
                target_lane_lateral_overlap = (
                    abs(tr.d - road.through[0].d_center)
                    <= float(lateral_half_extent(tr.psi_rel, p))
                    + 0.5 * road.through[0].width
                )
                shadow_by_id = {v.actor_id: v for v in shadow_fleet.vehicles}
                for vehicle in fleet.vehicles:
                    update = latest_traffic_updates.get(vehicle.actor_id)
                    shadow = shadow_by_id[vehicle.actor_id]
                    traffic_frames.append({
                        "t": t, "actor_id": vehicle.actor_id,
                        "lane_index": vehicle.lane_index,
                        "length_m": vehicle.length_m,
                        "s_m": vehicle.s_m, "v_mps": vehicle.v_mps,
                        "counterfactual_no_ego_s_m": shadow.s_m,
                        "counterfactual_no_ego_v_mps": shadow.v_mps,
                        "ego_indicator_on": indicator_on,
                        "ego_d_rate_mps": d_rate_mps,
                        "target_lane_lateral_overlap": target_lane_lateral_overlap,
                        # Updates shown in this frame were computed from the
                        # ego state at the previous tracker tick.
                        "update_start_t_s": latest_traffic_input_cue[0],
                        "update_ego_indicator_on": latest_traffic_input_cue[1],
                        "update_ego_d_rate_mps": latest_traffic_input_cue[2],
                        "update_target_lane_lateral_overlap": latest_traffic_input_cue[3],
                        "applied_accel_mps2": None if update is None else update.applied_accel_mps2,
                        "baseline_accel_mps2": None if update is None else update.baseline_accel_mps2,
                        "ego_induced_decel_mps2": None if update is None else update.ego_induced_decel_mps2,
                        "leader_id": None if update is None else update.leader_id,
                        "ego_as_leader": False if update is None else update.ego_as_leader,
                        "anticipatory_yield": False if update is None else update.anticipatory_yield,
                        "courtesy_eligible": False if update is None else update.courtesy_eligible,
                        "courtesy_blockers": [] if update is None else list(update.courtesy_blockers),
                        "bumper_gap_m": None if update is None else update.bumper_gap_m,
                    })
                # Integrate only updates whose end state is now observed.
                # A plan may terminate the run between tracker ticks; the
                # already-computed next traffic step is not an observation.
                if latest_traffic_input_cue[0] is not None:
                    observed_dt = t - latest_traffic_input_cue[0]
                    induced_braking_mps += observed_dt * sum(
                        update.ego_induced_decel_mps2 for update in latest_traffic_updates.values()
                    )
                    anticipatory_yield_steps += sum(
                        update.anticipatory_yield for update in latest_traffic_updates.values()
                    )
                    ego_leader_vehicle_seconds += observed_dt * sum(
                        update.ego_as_leader for update in latest_traffic_updates.values()
                    )
            s_ref, v_ref_t, _ = active.at_time(t)
            d_ref, _, _ = active.at_s(tr.s)
            rows.append((t, *plant.x, tr.s, tr.d, rs_obs.s, rs_obs.d, delta_cmd, plant.delta,
                         a_cmd, plant.a, s_ref, v_ref_t, d_ref, tr.d - d_ref, tr.s - s_ref,
                         lat.e_front, active_id, active.fallback))
            if cfg.record_tracking_coverage:
                tau = t - active.t0
                in_horizon = active_sampled.t[0] <= tau <= active_sampled.t[-1]
                lon_error = tr.s - float(np.interp(tau, active_sampled.t, active_sampled.s))
                lat_error = tr.d - float(np.interp(tau, active_sampled.t, active_sampled.d))
                available = active_tracking_profile is not None and in_horizon
                lon_bound = (float(np.interp(tau, active_sampled.t, active_tracking_profile.longitudinal_m))
                             if available else None)
                lat_bound = (float(np.interp(tau, active_sampled.t, active_tracking_profile.lateral_m))
                             if available else None)
                tracking_coverage_frames.append({
                    "t_s": t, "plan_id": active_id, "plan_age_s": tau,
                    "fallback": active.fallback, "within_plan_horizon": bool(in_horizon),
                    "longitudinal_temporal_error_m": lon_error,
                    "lateral_temporal_error_m": lat_error,
                    "tracking_longitudinal_bound_m": lon_bound,
                    "tracking_lateral_bound_m": lat_bound,
                    "longitudinal_exceeded": None if lon_bound is None else abs(lon_error) > lon_bound,
                    "lateral_exceeded": None if lat_bound is None else abs(lat_error) > lat_bound,
                    "scope": "executed_prefix_diagnostic_not_independent_full_plan_validation",
                })

            if tr.v < cfg.v_void:
                void = True
            here = road.lane_at(tr.d, tr.s)
            if s_merged is None and here is not None and not here.is_dropping \
                    and abs(tr.d - here.d_center) < 0.3:
                s_merged = tr.s
            ext = float(lateral_half_extent(tr.psi_rel, p))
            if clearance is not None and clearance <= 0.0:
                outcome = "collision"
                collision_actor_id = closest_actor
                collision_time_s = t
                break
            if background_collision_pair is not None:
                # Reactive contact may be induced by ego and is an observed
                # outcome; non-reactive contact invalidates the scene itself.
                outcome = ("traffic_collision" if fleet.mode == "reactive"
                           else "invalid_background_collision")
                break
            if tr.d + ext > road.d_left_edge or tr.d - ext < float(road.right_edge_at(tr.s)):
                outcome = "off_road"
                break
            if tr.v < cfg.v_stopped:
                outcome = "stopped"
                break
            if active_emergency_kind:
                outcome = active_emergency_kind
                break
            if tr.s > road.drop_at + cfg.settle_after_drop and here is not None \
                    and not here.is_dropping:
                outcome = "merged"
                break

        if k < n_ticks:
            plant.step(a_cmd, delta_cmd)
            if fleet is not None and k % track_every == 0:
                # Advance traffic over [t, t+dt_track] using the ego state at
                # t. The resulting actor state is read at the next tracker
                # tick; using the post-step ego here leaks 20 ms of future
                # motion into a reactive driver's IDM decision.
                ego_truth = tr
                fleet_result = fleet.step(
                    dt_track,
                    ego_s_m=ego_truth.s,
                    ego_d_m=ego_truth.d,
                    ego_v_mps=ego_truth.v,
                    ego_length_m=p.length,
                    ego_aft_m=float(longitudinal_extents(ego_truth.psi_rel, p)[1]),
                    road=road,
                    ego_indicator_on=indicator_on,
                    ego_d_rate_mps=d_rate_mps,
                    ego_width_m=2.0 * float(lateral_half_extent(ego_truth.psi_rel, p)),
                )
                shadow_fleet.step(
                    dt_track,
                    ego_s_m=ego_truth.s,
                    ego_d_m=ego_truth.d,
                    ego_v_mps=ego_truth.v,
                    ego_length_m=p.length,
                    ego_aft_m=float(longitudinal_extents(ego_truth.psi_rel, p)[1]),
                    road=road,
                    ego_indicator_on=indicator_on,
                    ego_d_rate_mps=d_rate_mps,
                    ego_width_m=2.0 * float(lateral_half_extent(ego_truth.psi_rel, p)),
                )
                traffic_previous_d = ego_truth.d
                latest_traffic_updates = {
                    update.actor_id: update for update in fleet_result.updates
                }
                latest_traffic_input_cue = (
                    t, indicator_on, d_rate_mps, target_lane_lateral_overlap
                )

    unreleased_plans: list[dict] = []
    if pending is not None:
        pl, wall, t_obs, release_tick, ticks = pending
        unreleased = pl.diagnostics.as_row()
        unreleased.update({
            "id": len(plans), "t_obs": t_obs,
            "t_release_due": release_tick * h,
            "latency_ticks": ticks, "wall_s": wall,
            "latency_model_status": cfg.latency.evidence_status(with_traffic=fleet is not None),
            "latency_profile_sha256": cfg.latency.profile_sha256,
            "planner_family": cfg.planner_method,
            "release_status": "computed_unreleased_at_run_end",
            "selected_path_s_complete_m": float(pl.trajectory.candidate.path.s_complete),
            "selected_path_length_m": float(pl.trajectory.candidate.path.L),
            "planned_terminal_speed_mps": float(pl.trajectory.v[-1]),
            "target_lane": pl.trajectory.candidate.path.target_lane.index,
            "planner_fallback": pl.is_fallback,
        })
        unreleased_plans.append(unreleased)

    arr = np.array(rows, dtype=float)
    frames = {n: arr[:, i] for i, n in enumerate(names)}
    return LoopLog(frames=frames, plans=plans, outcome=outcome, void=void,
                   deadline_misses=deadline_misses, fallbacks=fallbacks, reinits=reinits,
                   t_end=t, s_merged=s_merged,
                   traffic_mode=None if fleet is None else fleet.mode,
                   traffic_frames=traffic_frames,
                   collision_actor_id=collision_actor_id,
                   collision_time_s=collision_time_s,
                   background_collision_pair=background_collision_pair,
                   background_collision_time_s=background_collision_time_s,
                   minimum_background_clearance_m=minimum_background_clearance_m,
                   minimum_actual_clearance_m=minimum_actual_clearance_m,
                   induced_braking_mps=induced_braking_mps,
                   anticipatory_yield_steps=anticipatory_yield_steps,
                   ego_leader_vehicle_seconds=ego_leader_vehicle_seconds,
                   traffic_replans_from_observation=fleet is not None,
                   first_target_lane_entry=first_target_lane_entry,
                   unreleased_plans=unreleased_plans,
                   tracking_coverage_frames=tracking_coverage_frames,
                   planner_period_s=1.0 / cfg.planner_hz,
                   traffic_actor_count=None if fleet is None else len(fleet.vehicles))
