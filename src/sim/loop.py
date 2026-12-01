"""The closed loop.

    observe (50 Hz) -> plan (10 Hz) -> LATENCY -> track (50 Hz) -> plant (200 Hz)
         ^                                                              |
         +------------------------- true state ------------------------+

One integer clock, the plant tick (5 ms). The tracker runs every 4 ticks and
the planner every 20, so no rate ever drifts against another (Lecture 2/3
p.31) and nothing is interpolated between them.

Per planning tick:
  1. The planner starts from the state observed NOW, through the sensor.
  2. Its result is released `latency.ticks(work_units, traffic_work)` plant
     ticks later.
     Until then the previous plan stays active. The plan's clock starts at the
     OBSERVATION, so a late plan is read further along (tracker/reference.py).
  3. If the planner is still busy at the next planning tick, that tick is a
     deadline miss: hold the previous plan.
  4. If the active plan has less than `min_horizon_left` seconds left, switch to
     the declared fallback (hold lane, shed speed) from the current observation.
     Steps 3-4 are the deadline-miss policy fixed in advance (DESIGN.md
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

Stitched onto a lane change in progress, the planner is also told where that
lane change ends, and is offered finishing it there instead of starting a fresh
one (planner/candidates.py, `carry`). Measured on the nine exiD-quantile starts
(entry speed p5/p50/p95 x acceleration-lane length p5/p50/p95): without it 7 of
9 merged, with 56 fallbacks, the 71 m lanes failing; with it 9 of 9, none.

The first plan is computed before t = 0 and is active from the start: the car
is taken to have been following it already.

How a run ends -- by what happened to the TRUE car, never by what the planner
predicted (a run cut short on a prediction never shows the collision it
feared, and the safety comparison loses its subject):
  merged    the whole body inside a through lane, still there
            `observe_after_merge` (7 s) later
  collision the ego's true body overlaps a traffic car (sim/contact.py); or,
            in REACTIVE traffic, two traffic cars collide -- the ego is in the
            world they reacted to, so the crash is one it set off ("induced")
  off_road  the body crosses a road edge (the end of the lane included)
  stopped   speed below `v_stopped`: safe, but the merge failed
  timeout   `t_max`, the slow tail of real merges plus the observation
  invalid_scene  two traffic cars collide in NON-REACTIVE traffic: the ego is
            invisible, so that is the ego-free world crashing -- a bad scene,
            which the scene generator is to reject before any run
A planner that finds nothing does not end the run: the declared fallback
drives on and is counted.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np

from ..model.frames import lateral_half_extent
from ..model.params import REFERENCE_CAR, VehicleParams
from ..planner.candidates import CandidateGrid
from ..planner.conflict import MarginProfile
from ..planner.envelope import Envelope
from ..planner.nlp import NlpPlanner
from ..planner.search import fallback_plan, plan
from ..road.road import MergeRoad
from ..tracker import Reference, SpeedController, SpeedGains, StanleyGains, stanley
from ..tracker.stanley import wrap
from ..traffic.fleet import TrafficFleet
from .contact import ego_hits, ego_view, side_hit
from .latency import LatencyModel
from .plant import Plant, PlantConfig
from .sensor import NOISE_LEVELS, NoiseLevel, Sensor

OUTCOMES = ("merged", "collision", "off_road", "stopped", "timeout", "invalid_scene")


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
    # exiD p99 from entering the acceleration lane to the end of the lane
    # change, 12.6 s (config/exid_merge.yaml), plus `observe_after_merge`. A
    # run still going then is slower than 99% of human merges.
    t_max: float = 19.6
    noise: NoiseLevel = NOISE_LEVELS["none"]
    latency: LatencyModel = LatencyModel()
    seed: int = 0
    # Deadline-miss policy: below this much horizon, fall back.
    min_horizon_left: float = 1.0
    # A run that goes below this is outside the plant's validity (the linear
    # tyre model near standstill, Lecture 2/3 p.79) and is flagged void.
    v_void: float = 5.0
    v_stopped: float = 0.5
    # Merged = the whole body inside a through lane, still there this long
    # after. The typical merge accident is the follower running into the car
    # that just cut in, so the run goes on past the lane change. 7 s is the
    # planning horizon: what one merge decision commits the car to.
    observe_after_merge: float = 7.0
    # Trajectory stitching (Apollo defaults). stitch=False re-initialises every
    # plan from the measurement, kept only to show what that costs.
    stitch: bool = True
    stitch_lat: float = 0.5
    stitch_lon: float = 2.5
    plant: PlantConfig = PlantConfig()
    stanley: StanleyGains = StanleyGains()
    speed: SpeedGains = SpeedGains()
    grid: CandidateGrid = field(default_factory=CandidateGrid)
    # The arm: zero is A; B and C are built in src/funnel/ (planner/conflict.py).
    margin: MarginProfile = field(default_factory=MarginProfile.zero)
    # Which planner: None is the grid search (planner/search.py); arm D passes a
    # factory for a planner with the same plan() call (planner/nlp.py). A
    # factory, because D keeps warm starts: each run gets a fresh one.
    planner: object = None

    def ratios(self) -> tuple[int, int]:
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
        return RoadState(s=s, d=float(path.d_of(s)), v=float(sp.v_of(tau)), dd=dd, ddd=ddd,
                         psi_rel=math.atan(dd)), float(sp.a_of(tau))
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
    s_merged: float | None   # where the whole body was first inside a through lane
    t_merged: float | None   # and when (it stayed there from then on)
    collision: dict | None = None   # t, car, induced, mode, ego_part (sim/contact.py)
    traffic: dict | None = None     # ids, lane, then t/s/v/a on the tracker clock

    def summary(self) -> dict:
        f = self.frames
        e_lat, e_lon = np.abs(f["e_lat"]), np.abs(f["e_lon"])
        wall = np.array([pl["wall_s"] for pl in self.plans])
        lat = np.array([pl["latency_s"] for pl in self.plans])
        return {
            "outcome": self.outcome, "void": self.void, "t_end": round(self.t_end, 3),
            "collision": self.collision,
            "s_merged": None if self.s_merged is None else round(self.s_merged, 1),
            "t_merged": None if self.t_merged is None else round(self.t_merged, 2),
            "n_plans": len(self.plans), "deadline_misses": self.deadline_misses,
            "fallbacks": self.fallbacks, "reinits": self.reinits,
            "planner_fallbacks": int(sum(pl["planner_fallback"] for pl in self.plans)),
            "e_lat_max": float(e_lat.max()), "e_lat_p95": float(np.percentile(e_lat, 95)),
            "e_lon_max": float(e_lon.max()), "e_lon_p95": float(np.percentile(e_lon, 95)),
            "latency_s_max": float(lat.max()) if lat.size else 0.0,
            "wall_s_p99": float(np.percentile(wall, 99)) if wall.size else 0.0,
        }


# --------------------------------------------------------------------------- #
def arm_d_planner(cfg: LoopConfig) -> NlpPlanner:
    """Arm D as this loop runs it: nodes one planning period apart, and every
    plan done within `horizon - min_horizon_left` of counted delay. Later than
    that the plan arrives with less than `min_horizon_left` of it left, and the
    deadline-miss policy above switches to the fallback instead: the time
    after it is spent for nothing. The same in both latency modes, so the
    modes differ in the delay only, never in the plan."""
    return NlpPlanner(1.0 / cfg.planner_hz, deadline_s=cfg.grid.horizon - cfg.min_horizon_left,
                      delay=LatencyModel.arm_d("work"))


# --------------------------------------------------------------------------- #
def run(road: MergeRoad, start: Start, cfg: LoopConfig = LoopConfig(),
        p: VehicleParams = REFERENCE_CAR, traffic: TrafficFleet | None = None) -> LoopLog:
    """One closed-loop run. `traffic` is advanced in place; pass a fresh fleet per run.

    The planner sees the traffic each cycle and keeps the arm's margin
    (`cfg.margin`) from it; traffic sees the ego in reactive mode; contact is
    judged here on the true bodies.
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
    planner = plan if cfg.planner is None else cfg.planner().plan

    def make_plan(rs: RoadState, acc0: float, carry=None):
        # The planner sees the cars as they are now (fleet.observe: position,
        # speed, size -- never a driver's parameters) and predicts them itself.
        actors = traffic.observe() if traffic is not None else ()
        t_wall = time.perf_counter()
        pl = planner(road, s0=rs.s, d0=rs.d, v0=rs.v, acc0=acc0, v_ref=v_ref, dd0=rs.dd,
                     ddd0=rs.ddd, envelope=envelope, grid=cfg.grid, params=p, carry=carry,
                     actors=actors, margin=cfg.margin)
        # Building a solver is set-up, not planning: logged apart (planner/nlp.py).
        return pl, time.perf_counter() - t_wall - getattr(pl.diagnostics, "build_wall_s", 0.0)

    plans: list[dict] = []

    def record(pl, wall, t_obs, t_rel, ticks, fallback_forced=False):
        d = pl.diagnostics
        plans.append({"id": len(plans), "t_obs": t_obs, "t_release": t_rel,
                      "latency_s": t_rel - t_obs, "latency_ticks": ticks,
                      "work_units": d.work_units, "wall_s": wall,
                      "n_candidates": d.n_candidates, "n_survivors": d.n_survivors,
                      "traffic_work": d.traffic_work,
                      "rejected_traffic": d.rejections.get("traffic", 0),
                      # Arm D: options IPOPT did not solve, and solver building
                      # (set-up, left out of wall_s) -- reported, not hidden.
                      "rejected_solver": d.rejections.get("solver", 0),
                      "build_wall_s": getattr(d, "build_wall_s", 0.0),
                      "planner_fallback": d.fallback, "forced_fallback": fallback_forced,
                      "target_lane": pl.trajectory.candidate.path.target_lane.index})

    # Startup: the first plan is already active at t = 0.
    obs = sensor.measure(plant.x)
    first, wall = make_plan(road_state(obs, road, p), 0.0)
    active = Reference.from_sampled(first.trajectory, t0=0.0)
    record(first, wall, 0.0, 0.0, 0)
    active_id = 0
    pending = None             # (plan, wall, t_obs, release_tick, ticks)

    names = ("t", "X", "Y", "psi", "vx", "vy", "r", "s", "d", "s_obs", "d_obs",
             "delta_cmd", "delta", "a_cmd", "a", "s_ref", "v_ref", "d_ref",
             "e_lat", "e_lon", "e_front", "plan_id", "fallback")
    rows: list[tuple] = []

    delta_cmd, a_cmd = 0.0, 0.0
    deadline_misses = fallbacks = reinits = 0
    outcome, void, s_merged, t_merged = "timeout", False, None, None
    collision = None
    n_ticks = int(round(cfg.t_max / h))

    # Traffic, logged on the tracker clock in the fleet's (fixed) car order.
    lane_d = {lane.index: lane.d_center for lane in road.through}
    traffic_rows: dict[str, list] = {"t": [], "s": [], "v": [], "a": []}

    def log_traffic(t_now: float) -> None:
        traffic_rows["t"].append(t_now)
        traffic_rows["s"].append([c.s for c in traffic.cars])
        traffic_rows["v"].append([c.v for c in traffic.cars])
        traffic_rows["a"].append([c.a for c in traffic.cars])

    for k in range(n_ticks + 1):
        t = k * h

        if pending is not None and k >= pending[3]:
            pl, wall, t_obs, _, ticks = pending
            record(pl, wall, t_obs, t, ticks)
            active = Reference.from_sampled(pl.trajectory, t0=t_obs, fallback=pl.is_fallback)
            active_id = len(plans) - 1
            pending = None

        if k % track_every == 0:
            obs = sensor.measure(plant.x)
            rs_obs = road_state(obs, road, p)

            if k % plan_every == 0 and k > 0:
                if pending is None:
                    start_rs, acc0, carry = rs_obs, plant.a, None
                    if cfg.stitch:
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
                    pl, wall = make_plan(start_rs, acc0, carry)
                    ticks = cfg.latency.ticks(pl.diagnostics.work_units, h,
                                              pl.diagnostics.traffic_work)
                    pending = (pl, wall, t, k + ticks, ticks)
                else:
                    deadline_misses += 1

            if active.remaining(t) < cfg.min_horizon_left and not active.fallback:
                fb = fallback_plan(road, rs_obs.s, rs_obs.d, rs_obs.v, plant.a,
                                   cfg.grid.horizon, 0.02)
                active = Reference.from_sampled(fb, t0=t, fallback=True)
                fallbacks += 1
                active_id = -1

            lat = stanley(obs, active, road, p, cfg.stanley)
            a_cmd, _ = speed_ctl(obs[3], active, t, dt_track)
            delta_cmd = lat.delta_cmd

            # Truth, for logging and for judging the run -- never for control.
            tr = road_state(plant.x, road, p)
            if tr.s >= road.curve.length:
                # Past the end a position projects onto the last point: the ego
                # would seem to stand there and be run into (road/road.py, LENGTH).
                raise RuntimeError(f"the ego reached the end of the road ({road.curve.length:.0f} m) "
                                   f"at t = {t:.2f} s; the road must be longer than any run")
            s_ref, v_ref_t, _ = active.at_time(t)
            d_ref, _, _ = active.at_s(tr.s)
            rows.append((t, *plant.x, tr.s, tr.d, rs_obs.s, rs_obs.d, delta_cmd, plant.delta,
                         a_cmd, plant.a, s_ref, v_ref_t, d_ref, tr.d - d_ref, tr.s - s_ref,
                         lat.e_front, active_id, active.fallback))

            # How the run ends: by what HAPPENED to the true car. Never by what
            # the planner predicted, and never because the planner found nothing
            # (the fallback drives on, counted in `plans`).
            if tr.v < cfg.v_void:
                void = True
            if traffic is not None:
                log_traffic(t)
                hit = [c for c in traffic.cars
                       if ego_hits(tr.s, tr.d, tr.psi_rel, p, c, lane_d[c.lane])]
                if hit:
                    c = hit[0]
                    outcome = "collision"
                    collision = {"t": t, "car": c.id, "induced": False, "mode": traffic.mode,
                                 "ego_part": side_hit(tr.s, c)}
                    break
                pairs = traffic.collisions()
                if pairs:
                    # Reactive: the ego is in the world those cars reacted to, so
                    # this is a crash it set off. Non-reactive: the ego is
                    # invisible, the world is the ego-free one, and a crash in it
                    # says the scene was bad, not the ego.
                    if traffic.mode == "reactive":
                        outcome = "collision"
                        collision = {"t": t, "car": pairs[0][0], "induced": True,
                                     "mode": traffic.mode, "ego_part": None, "pair": pairs[0]}
                    else:
                        outcome = "invalid_scene"
                    break
            ext = float(lateral_half_extent(tr.psi_rel, p))
            if tr.d + ext > road.d_left_edge or tr.d - ext < float(road.right_edge_at(tr.s)):
                outcome = "off_road"
                break
            if tr.v < cfg.v_stopped:
                outcome = "stopped"
                break
            here = road.lane_at(tr.d, tr.s)
            inside = (here is not None and not here.is_dropping
                      and abs(tr.d - here.d_center) + ext <= 0.5 * here.width)
            if not inside:
                t_merged = s_merged = None
            elif t_merged is None:
                t_merged, s_merged = t, tr.s
            elif t - t_merged >= cfg.observe_after_merge:
                outcome = "merged"
                break

            # Traffic moves on the tracker clock, seeing the ego's TRUE body
            # (reactive) or nothing (non-reactive).
            if traffic is not None:
                traffic.step(dt_track, ego_view(tr.s, tr.d, tr.v, tr.psi_rel, p))

        plant.step(a_cmd, delta_cmd)

    arr = np.array(rows, dtype=float)
    frames = {n: arr[:, i] for i, n in enumerate(names)}
    traffic_log = None
    if traffic is not None:
        traffic_log = {"ids": [c.id for c in traffic.cars], "lane": [c.lane for c in traffic.cars],
                       **{k: np.array(v) for k, v in traffic_rows.items()}}
    return LoopLog(frames=frames, plans=plans, outcome=outcome, void=void,
                   deadline_misses=deadline_misses, fallbacks=fallbacks, reinits=reinits,
                   t_end=float(frames["t"][-1]), s_merged=s_merged, t_merged=t_merged,
                   collision=collision, traffic=traffic_log)
