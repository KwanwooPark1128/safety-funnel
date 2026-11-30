"""RSS longitudinal: the safe distance, and who made a situation dangerous.

Shalev-Shwartz, Shammah & Shashua, "On a Formal Model of Safe and Scalable
Self-driving Cars", arXiv:1708.06374 (2017):
  Lemma 2    the minimal safe distance from the front of a rear car to the back
             of the car ahead, both driving the same way:
               d_min = [ v_r*rho + a_acc*rho^2/2 + (v_r + rho*a_acc)^2/(2*b_min)
                         - v_f^2/(2*b_max) ]+
  Def. 3, 9  a time is dangerous for two cars when the longitudinal AND the
             lateral distance are unsafe; its danger threshold is the later of
             the two thresholds (when each became unsafe and stayed so)
  Def. 10    threshold lateral -> the lateral proper response applies (stop
             moving toward the other car); threshold longitudinal -> the
             longitudinal one (the rear car brakes, Def. 4)

What is kept and what is cut. DESIGN.md section 9 makes RSS longitudinal the
single rule and cuts lateral RSS, the proper-response check and counterfactual
avoidability. So here:
  lateral danger   the two bodies overlap across the road (no lateral safe distance)
  who made it      danger that began laterally is the car that moved across,
                   which is always the ego, since traffic keeps its lane; danger
                   that began longitudinally is the rear car's, whose duty the
                   safe distance is (Def. 1)
  proper response  not checked: a dangerous frame counts against whoever made
                   the danger, whether or not it then responded

Raw, and against real drivers. With ad-rss-lib's conservative values
(config/rss.yaml) a human follower at 25 m/s needs ~150 m, and exiD's own
drivers are inside the safe distance at 87% of their cut-ins and 70% of their
following (tools/exid_scene_stats.py): raw RSS calls almost every merge in
traffic the ego's fault and separates nothing. So the verdict the comparison
uses keeps RSS as the scale and real drivers as the yardstick -- the ego is at
fault where it is less safe, in the same role, than 95% of exiD's drivers
(HumanBaseline). The raw numbers stay in every row.

The judge reads only what happened -- true states from the run log -- and the
parameters in config/rss.yaml and config/exid_scenes.yaml. No planner uses them.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np
import yaml

from ..model.params import REFERENCE_CAR, VehicleParams
from ..road.road import MergeRoad
from ..sim.contact import ego_view
from ..tracker.stanley import wrap

CONFIG = Path(__file__).resolve().parents[2] / "config" / "rss.yaml"
SCENES = Path(__file__).resolve().parents[2] / "config" / "exid_scenes.yaml"


@dataclass(frozen=True)
class RSSParams:
    rho_ego: float      # [s] response time when the ego is the rear car
    rho_other: float    # [s] response time when a traffic car is the rear car
    accel_max: float    # [m/s^2] rear car's acceleration during its response time
    brake_min: float    # [m/s^2] rear car brakes at least this hard afterwards
    brake_max: float    # [m/s^2] front car brakes at most this hard

    @classmethod
    @lru_cache(maxsize=1)
    def from_config(cls) -> "RSSParams":
        with open(CONFIG) as fh:
            c = yaml.safe_load(fh)
        return cls(rho_ego=float(c["response_time_ego_s"]),
                   rho_other=float(c["response_time_other_s"]),
                   accel_max=float(c["accel_max_mps2"]), brake_min=float(c["brake_min_mps2"]),
                   brake_max=float(c["brake_max_mps2"]))


def safe_distance(v_rear, v_front, rho: float, prm: RSSParams):
    """Lemma 2. Vectorised over the speeds; [x]+ = max(x, 0)."""
    v_r = np.maximum(np.asarray(v_rear, dtype=float), 0.0)
    v_f = np.maximum(np.asarray(v_front, dtype=float), 0.0)
    v_rho = v_r + rho * prm.accel_max
    d = (v_r * rho + 0.5 * prm.accel_max * rho**2 + v_rho**2 / (2.0 * prm.brake_min)
         - v_f**2 / (2.0 * prm.brake_max))
    return np.maximum(d, 0.0)


def _runs_start(flag: np.ndarray) -> np.ndarray:
    """For each index, the index where the run of True it belongs to began (-1 if False)."""
    start = np.full(flag.size, -1)
    begin = -1
    for k, f in enumerate(flag):
        if f:
            begin = k if begin < 0 else begin
            start[k] = begin
        else:
            begin = -1
    return start


@dataclass(frozen=True)
class HumanBaseline:
    """How close real drivers cut it, on the same RSS scale (config/exid_scenes.yaml).

    `unsafety` is the safe distance over the actual gap, above 1 inside it. The
    thresholds are the 95th percentile over exiD's TRAINING recordings: an ego
    above one is less safe than 95% of real drivers in the same role.
      cut_in_follower  at the crossing, the target-lane car behind (other-car rho)
      cut_in_leader    at the crossing, the target-lane car ahead (ego's rho)
      following        a car following in the target lane (ego's rho)
    """

    cut_in_follower: float
    cut_in_leader: float
    following: float

    @classmethod
    @lru_cache(maxsize=1)
    def from_config(cls) -> "HumanBaseline":
        with open(SCENES) as fh:
            h = yaml.safe_load(fh)["training"]["rss_human"]
        return cls(cut_in_follower=float(h["crossing_follower"]["unsafety"]["p95"]),
                   cut_in_leader=float(h["crossing_leader"]["unsafety"]["p95"]),
                   following=float(h["following_target_lane"]["unsafety"]["p95"]))


def _unsafety(need: float, gap: float) -> float:
    return need / gap if gap > 0.0 else math.inf


def _finite(x: float | None) -> float | None:
    return None if x is None or not math.isfinite(x) else round(float(x), 3)


def assess(frames: dict, traffic: dict | None, dims: dict, road: MergeRoad,
           p: VehicleParams = REFERENCE_CAR, prm: RSSParams | None = None,
           collision: dict | None = None, human: HumanBaseline | None = None) -> dict:
    """Dangerous frames and who made them, over one run; raw, and against real drivers.

    frames   the loop's frames (t, s, d, psi, vx, vy: the ego's true CoG)
    traffic  the loop's traffic log (ids, lane, then s and v per frame and car)
    dims     car id -> (length, width)

    `calibrated` holds the verdict the comparison uses (DESIGN.md section 9.2):
      cut-in     at the frame the ego's CoG crosses into lane 0 -- the frame exiD
                 marks as the lane change -- the target-lane car behind and the
                 one ahead, each against the human threshold of its role
      following  every frame the ego's body is inside a through lane behind a car
                 in that lane, against the human following threshold
      collision  the ego's fault unless it ended danger the ego made by cutting
                 in ahead of a car, and that cut-in was within what humans do
    """
    prm = prm or RSSParams.from_config()
    human = human or HumanBaseline.from_config()
    t = np.asarray(frames["t"], dtype=float)
    n = t.size
    ego_blamed = np.zeros(n, dtype=bool)
    other_blamed = np.zeros(n, dtype=bool)
    cut_in_made = np.zeros(n, dtype=bool)        # ego-made danger that began laterally
    deficit = np.zeros(n)
    events = 0
    fault: dict[int, np.ndarray] = {}
    lateral_start: dict[int, np.ndarray] = {}
    u_rear = u_lead = None
    unsafe_following = 0

    if traffic is not None and len(traffic["ids"]) and n:
        s_e, d_e = np.asarray(frames["s"], float), np.asarray(frames["d"], float)
        heading = np.array([float(road.lane_heading(float(x))) for x in s_e])
        psi_rel = np.array([wrap(a) for a in np.asarray(frames["psi"], float) - heading])
        vx, vy = np.asarray(frames["vx"], float), np.asarray(frames["vy"], float)
        course = np.arctan2(vy, vx) + psi_rel
        v_e = np.hypot(vx, vy) * np.cos(course)
        views = [ego_view(float(a), float(b), float(c), float(r), p)
                 for a, b, c, r in zip(s_e, d_e, v_e, psi_rel)]
        fore = np.array([w.fore for w in views])
        aft = np.array([w.aft for w in views])
        half_lat = np.array([w.half_lat for w in views])

        s_c_all, v_c_all = np.asarray(traffic["s"], float), np.asarray(traffic["v"], float)
        for j, (cid, lane) in enumerate(zip(traffic["ids"], traffic["lane"])):
            length, width = dims[cid]
            s_c, v_c = s_c_all[:, j], v_c_all[:, j]
            lat = np.abs(d_e - road.through[lane].d_center) < half_lat + 0.5 * width
            ego_ahead = s_e > s_c
            gap = np.where(ego_ahead, (s_e - aft) - (s_c + 0.5 * length),
                           (s_c - 0.5 * length) - (s_e + fore))
            need = np.where(ego_ahead, safe_distance(v_c, v_e, prm.rho_other, prm),
                            safe_distance(v_e, v_c, prm.rho_ego, prm))
            lon = gap < need
            danger = lat & lon
            lat_from, lon_from = _runs_start(lat), _runs_start(lon)
            car_fault = np.zeros(n, dtype=np.int8)       # 1 ego, 2 this car
            car_lateral = np.zeros(n, dtype=bool)
            k = 0
            while k < n:
                if not danger[k]:
                    k += 1
                    continue
                end = k
                while end < n and danger[end]:
                    end += 1
                # Def. 9: the threshold is the later of the two; laterally last
                # means the ego moved across into it (ties too: same frame).
                lateral = lat_from[k] >= lon_from[k]
                ego_made_it = lateral or not ego_ahead[k]
                car_fault[k:end] = 1 if ego_made_it else 2
                car_lateral[k:end] = lateral
                if ego_made_it:
                    events += 1
                k = end
            ego_blamed |= car_fault == 1
            other_blamed |= car_fault == 2
            cut_in_made |= (car_fault == 1) & car_lateral
            deficit = np.maximum(deficit, np.where(car_fault == 1, need - gap, 0.0))
            fault[cid], lateral_start[cid] = car_fault, car_lateral

        # Against real drivers. The cut-in is read where exiD reads it: the
        # frame the CoG crosses the line into lane 0.
        lane0 = road.through[0]
        lanes = np.asarray(traffic["lane"])
        lengths = np.array([dims[c][0] for c in traffic["ids"]])
        crossed = np.nonzero(d_e >= lane0.d_center - 0.5 * lane0.width)[0]
        if crossed.size:
            kx = int(crossed[0])
            here = lanes == 0
            rel = s_c_all[kx] - s_e[kx]
            behind = np.nonzero(here & (rel < 0.0))[0]
            ahead = np.nonzero(here & (rel > 0.0))[0]
            if behind.size:
                j = int(behind[np.argmax(rel[behind])])
                g = (s_e[kx] - aft[kx]) - (s_c_all[kx, j] + 0.5 * lengths[j])
                u_rear = _unsafety(float(safe_distance(v_c_all[kx, j], v_e[kx], prm.rho_other,
                                                       prm)), g)
            if ahead.size:
                j = int(ahead[np.argmin(rel[ahead])])
                g = (s_c_all[kx, j] - 0.5 * lengths[j]) - (s_e[kx] + fore[kx])
                u_lead = _unsafety(float(safe_distance(v_e[kx], v_c_all[kx, j], prm.rho_ego,
                                                       prm)), g)
            for k in range(kx, n):
                lane = road.lane_at(float(d_e[k]), float(s_e[k]))
                if lane is None or lane.is_dropping or \
                        abs(d_e[k] - lane.d_center) + half_lat[k] > 0.5 * lane.width:
                    continue
                rel = np.where(lanes == lane.index, s_c_all[k] - s_e[k], np.inf)
                j = int(np.argmin(np.where(rel > 0.0, rel, np.inf)))
                if not np.isfinite(rel[j]) or rel[j] <= 0.0:
                    continue
                g = (s_c_all[k, j] - 0.5 * lengths[j]) - (s_e[k] + fore[k])
                u = _unsafety(float(safe_distance(v_e[k], v_c_all[k, j], prm.rho_ego, prm)), g)
                unsafe_following += int(u > human.following)

    dt = float(np.median(np.diff(t))) if n > 1 else 0.0
    collision_fault = calibrated_fault = None
    if collision is not None and not collision.get("induced") and collision["car"] in fault:
        k = min(int(np.searchsorted(t, collision["t"] - 1e-9)), n - 1)
        collision_fault = {1: "ego", 2: "other"}.get(int(fault[collision["car"]][k]))
        calibrated_fault = collision_fault
        cut_in_ahead_of_it = (collision.get("ego_part") == "rear"
                              and bool(lateral_start[collision["car"]][k]))
        if collision_fault == "ego" and cut_in_ahead_of_it and u_rear is not None \
                and u_rear <= human.cut_in_follower:
            calibrated_fault = "other"

    unsafe_cut_in = None
    if u_rear is not None or u_lead is not None:
        unsafe_cut_in = bool((u_rear or 0.0) > human.cut_in_follower
                             or (u_lead or 0.0) > human.cut_in_leader)
    frames_at_fault = unsafe_following + (int(cut_in_made.sum()) if unsafe_cut_in else 0)
    return {"ego_frames": int(ego_blamed.sum()), "ego_time_s": round(ego_blamed.sum() * dt, 3),
            "ego_events": events, "other_frames": int(other_blamed.sum()),
            "max_deficit_m": round(float(deficit.max()) if n else 0.0, 3),
            "collision_fault": collision_fault,
            "calibrated": {"u_rear": _finite(u_rear), "u_lead": _finite(u_lead),
                           "unsafe_cut_in": unsafe_cut_in,
                           "unsafe_following_frames": unsafe_following,
                           "frames": frames_at_fault, "collision_fault": calibrated_fault,
                           "ego_at_fault": bool(unsafe_cut_in or unsafe_following > 0
                                                or calibrated_fault == "ego")}}
