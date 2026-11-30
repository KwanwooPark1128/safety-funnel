"""RSS longitudinal (eval/rss.py): the safe distance is Lemma 2, and the
danger is put on the car that made it (Shalev-Shwartz et al. 2017, Defs. 3, 9, 10).

The safe distance is pinned twice: against a worked example, and against its
own definition (Def. 1) played out in time -- two independently written
expressions of one rule that have to agree (DESIGN.md section 10).
"""
from __future__ import annotations

import numpy as np
import pytest

from src.eval.rss import HumanBaseline, RSSParams, assess, safe_distance
from src.road import MergeRoad

ROAD = MergeRoad()
DT = 0.02
LEN, WID = 4.5, 1.8


def test_the_safe_distance_is_lemma_2():
    prm = RSSParams(rho_ego=1.0, rho_other=1.0, accel_max=2.0, brake_min=4.0, brake_max=8.0)
    # 20*1 + 2*1/2 + 22^2/8 - 20^2/16 = 20 + 1 + 60.5 - 25
    assert safe_distance(20.0, 20.0, 1.0, prm) == pytest.approx(56.5)
    assert safe_distance(0.0, 30.0, 1.0, prm) == 0.0           # [x]+


def _closest_approach(d0, v_r, v_f, rho, prm):
    """Def. 1 played out: the front car brakes at brake_max, the rear one speeds
    up at accel_max for rho and then brakes at brake_min, both until they stop."""
    t = np.arange(0.0, 60.0, 1e-3)
    s_f = d0 + np.where(t < v_f / prm.brake_max, v_f * t - 0.5 * prm.brake_max * t**2,
                        v_f**2 / (2 * prm.brake_max))
    v_rho = v_r + prm.accel_max * rho
    tb = np.clip(t - rho, 0.0, v_rho / prm.brake_min)
    s_r = np.where(t < rho, v_r * t + 0.5 * prm.accel_max * t**2,
                   v_r * rho + 0.5 * prm.accel_max * rho**2 + v_rho * tb
                   - 0.5 * prm.brake_min * tb**2)
    return float(np.min(s_f - s_r))


@pytest.mark.parametrize("v_r, v_f", [(25.0, 20.0), (20.0, 25.0), (30.0, 30.0)])
def test_the_safe_distance_is_exactly_enough(v_r, v_f):
    prm = RSSParams.from_config()
    d = float(safe_distance(v_r, v_f, prm.rho_other, prm))
    assert _closest_approach(d + 0.05, v_r, v_f, prm.rho_other, prm) > 0.0
    assert _closest_approach(d - 0.05, v_r, v_f, prm.rho_other, prm) < 0.0


def _frames(s, d, v):
    n = len(s)
    return {"t": np.arange(n) * DT, "s": np.asarray(s, float), "d": np.asarray(d, float),
            "psi": np.zeros(n), "vx": np.asarray(v, float), "vy": np.zeros(n)}


def _traffic(lane, s, v):
    return {"ids": [1], "lane": [lane], "s": np.asarray(s, float)[:, None],
            "v": np.asarray(v, float)[:, None]}


DIMS = {1: (LEN, WID)}


def test_cutting_in_close_ahead_of_a_car_is_the_egos():
    """15 m ahead of a car at the same speed: inside its safe distance, and the
    danger begins when the ego's body moves across into its lane."""
    t = np.arange(0.0, 6.0, DT)
    s_e = 50.0 + 20.0 * t
    d_e = np.interp(t, [1.0, 3.0], [ROAD.dropping.d_center, 0.0])
    out = assess(_frames(s_e, d_e, np.full(t.size, 20.0)),
                 _traffic(0, s_e - 15.0, np.full(t.size, 20.0)), DIMS, ROAD)
    assert out["ego_frames"] > 0 and out["ego_events"] == 1 and out["other_frames"] == 0
    assert out["max_deficit_m"] > 0.0


def test_a_car_closing_on_the_ego_from_behind_is_that_cars():
    """Same lane all along, safe at first; the faster car behind closes the gap."""
    t = np.arange(0.0, 10.0, DT)
    s_e = 300.0 + 20.0 * t
    car = 40.0 + 30.0 * t
    out = assess(_frames(s_e, np.zeros(t.size), np.full(t.size, 20.0)),
                 _traffic(0, car, np.full(t.size, 30.0)), DIMS, ROAD)
    assert out["ego_frames"] == 0 and out["other_frames"] > 0


def test_the_ego_closing_on_a_slower_leader_is_the_egos():
    t = np.arange(0.0, 15.0, DT)
    s_e = 30.0 * t
    lead = 260.0 + 20.0 * t
    out = assess(_frames(s_e, np.zeros(t.size), np.full(t.size, 30.0)),
                 _traffic(0, lead, np.full(t.size, 20.0)), DIMS, ROAD)
    assert out["ego_frames"] > 0 and out["other_frames"] == 0


def test_a_car_two_lanes_over_is_never_dangerous():
    t = np.arange(0.0, 4.0, DT)
    s_e = 20.0 * t
    out = assess(_frames(s_e, np.zeros(t.size), np.full(t.size, 20.0)),
                 _traffic(2, s_e - 5.0, np.full(t.size, 20.0)), DIMS, ROAD)
    assert out["ego_frames"] == out["other_frames"] == 0


def test_a_collision_takes_the_fault_of_the_danger_it_ends():
    t = np.arange(0.0, 10.0, DT)
    s_e = 300.0 + 20.0 * t
    car = 40.0 + 30.0 * t
    frames = _frames(s_e, np.zeros(t.size), np.full(t.size, 20.0))
    traffic = _traffic(0, car, np.full(t.size, 30.0))
    hit = {"t": float(t[-1]), "car": 1, "induced": False}
    assert assess(frames, traffic, DIMS, ROAD, collision=hit)["collision_fault"] == "other"
    assert assess(frames, traffic, DIMS, ROAD,
                  collision={**hit, "induced": True})["collision_fault"] is None

    s_e2 = 50.0 + 20.0 * t
    d_e2 = np.interp(t, [1.0, 3.0], [ROAD.dropping.d_center, 0.0])
    cut = assess(_frames(s_e2, d_e2, np.full(t.size, 20.0)),
                 _traffic(0, s_e2 - 15.0, np.full(t.size, 20.0)), DIMS, ROAD,
                 collision={"t": 4.0, "car": 1, "induced": False})
    assert cut["collision_fault"] == "ego"


def test_no_traffic_means_no_danger():
    t = np.arange(0.0, 2.0, DT)
    out = assess(_frames(20.0 * t, np.zeros(t.size), np.full(t.size, 20.0)), None, {}, ROAD)
    assert out == {"ego_frames": 0, "ego_time_s": 0.0, "ego_events": 0, "other_frames": 0,
                   "max_deficit_m": 0.0, "collision_fault": None,
                   "calibrated": {"u_rear": None, "u_lead": None, "unsafe_cut_in": None,
                                  "unsafe_following_frames": 0, "frames": 0,
                                  "collision_fault": None, "ego_at_fault": False}}


# --- against real drivers --------------------------------------------------- #
# Thresholds stated in the test, so the logic is pinned whatever exiD gives.
HUMAN = HumanBaseline(cut_in_follower=10.0, cut_in_leader=5.0, following=5.0)


def _cut_in(gap_behind):
    """The ego crosses into lane 0 at t = 2 s, a car `gap_behind` metres (centre to
    centre) behind it at the same 20 m/s."""
    t = np.arange(0.0, 6.0, DT)
    s_e = 50.0 + 20.0 * t
    d_e = np.interp(t, [1.0, 3.0], [ROAD.dropping.d_center, 0.0])
    return t, _frames(s_e, d_e, np.full(t.size, 20.0)), _traffic(0, s_e - gap_behind,
                                                                  np.full(t.size, 20.0))


def test_a_cut_in_closer_than_real_drivers_cut_it_is_the_egos():
    prm = RSSParams.from_config()
    t, frames, traffic = _cut_in(10.0)
    out = assess(frames, traffic, DIMS, ROAD, human=HUMAN)["calibrated"]
    # Behind the ego's back (2.4 m) and the car's front (2.25 m): 5.35 m of gap.
    need = float(safe_distance(20.0, 20.0, prm.rho_other, prm))
    assert out["u_rear"] == pytest.approx(need / 5.35, rel=1e-3)
    assert out["unsafe_cut_in"] and out["ego_at_fault"] and out["frames"] > 0


def test_a_cut_in_real_drivers_also_make_is_not_the_egos():
    t, frames, traffic = _cut_in(30.0)
    raw = assess(frames, traffic, DIMS, ROAD, human=HUMAN)
    assert raw["ego_frames"] > 0                       # raw RSS still calls it the ego's
    out = raw["calibrated"]
    assert out["u_rear"] < HUMAN.cut_in_follower
    assert out["unsafe_cut_in"] is False and not out["ego_at_fault"] and out["frames"] == 0


def test_a_follower_hitting_after_a_normal_cut_in_is_the_followers():
    t, frames, traffic = _cut_in(30.0)
    hit = {"t": 4.0, "car": 1, "induced": False, "ego_part": "rear"}
    out = assess(frames, traffic, DIMS, ROAD, collision=hit, human=HUMAN)
    assert out["collision_fault"] == "ego"             # raw: danger began with the cut-in
    assert out["calibrated"]["collision_fault"] == "other"
    unsafe = assess(*_cut_in(10.0)[1:], DIMS, ROAD, collision=hit, human=HUMAN)
    assert unsafe["calibrated"]["collision_fault"] == "ego"


def test_following_closer_than_real_drivers_follow_is_the_egos():
    t = np.arange(0.0, 4.0, DT)
    s_e = 100.0 + 25.0 * t
    out = assess(_frames(s_e, np.zeros(t.size), np.full(t.size, 25.0)),
                 _traffic(0, s_e + 15.0, np.full(t.size, 25.0)), DIMS, ROAD,
                 human=HUMAN)["calibrated"]
    assert out["unsafe_following_frames"] == t.size and out["ego_at_fault"]
    far = assess(_frames(s_e, np.zeros(t.size), np.full(t.size, 25.0)),
                 _traffic(0, s_e + 80.0, np.full(t.size, 25.0)), DIMS, ROAD,
                 human=HUMAN)["calibrated"]
    assert far["unsafe_following_frames"] == 0


def test_the_human_thresholds_come_from_exid_and_sit_inside_raw_rss():
    """Real drivers are inside the raw safe distance at most cut-ins, so their
    95th percentile of safe-distance-over-gap is well above 1."""
    h = HumanBaseline.from_config()
    assert h.cut_in_follower > 1.0 and h.cut_in_leader > 1.0 and h.following > 1.0
