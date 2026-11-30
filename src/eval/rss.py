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

The judge reads only what happened -- true states from the run log -- and the
parameters in config/rss.yaml. No planner uses either.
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


def assess(frames: dict, traffic: dict | None, dims: dict, road: MergeRoad,
           p: VehicleParams = REFERENCE_CAR, prm: RSSParams | None = None,
           collision: dict | None = None) -> dict:
    """Dangerous frames and who made them, over one run.

    frames   the loop's frames (t, s, d, psi, vx, vy: the ego's true CoG)
    traffic  the loop's traffic log (ids, lane, then s and v per frame and car)
    dims     car id -> (length, width)
    """
    prm = prm or RSSParams.from_config()
    t = np.asarray(frames["t"], dtype=float)
    n = t.size
    ego_blamed = np.zeros(n, dtype=bool)
    other_blamed = np.zeros(n, dtype=bool)
    deficit = np.zeros(n)
    events = 0
    fault: dict[int, np.ndarray] = {}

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
                if ego_made_it:
                    events += 1
                k = end
            ego_blamed |= car_fault == 1
            other_blamed |= car_fault == 2
            deficit = np.maximum(deficit, np.where(car_fault == 1, need - gap, 0.0))
            fault[cid] = car_fault

    dt = float(np.median(np.diff(t))) if n > 1 else 0.0
    collision_fault = None
    if collision is not None and not collision.get("induced") and collision["car"] in fault:
        k = int(np.searchsorted(t, collision["t"] - 1e-9))
        collision_fault = {1: "ego", 2: "other"}.get(int(fault[collision["car"]][min(k, n - 1)]))
    return {"ego_frames": int(ego_blamed.sum()), "ego_time_s": round(ego_blamed.sum() * dt, 3),
            "ego_events": events, "other_frames": int(other_blamed.sum()),
            "max_deficit_m": round(float(deficit.max()) if n else 0.0, 3),
            "collision_fault": collision_fault}
