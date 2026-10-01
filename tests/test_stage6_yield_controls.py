"""Constructed Stage 6 controls for the fleet's two kinds of ego response.

The 27 m clearance in this file is a chosen seam between two deliberately
separated synthetic trajectories.  It is not a fitted margin or a claim about
the exiD yielding frequency, comfort, or real driver behaviour.
"""
from __future__ import annotations

from dataclasses import asdict

from src.eval.interaction_events import classify_take_gap, target_lane_gap
from src.road import MergeRoad
from src.traffic.fleet import TrafficFleet, TrafficVehicle
from src.traffic.idm import IDMParams


ROAD = MergeRoad()
DRIVER = IDMParams(v0=33.152, T=0.76, s0=2.0, a=0.701, b=2.285)
DT_S = 0.02  # the simulator's tracker tick
CONTROL_CLEARANCE_M = 27.0  # constructed classifier seam, not calibration


def _seed(courtesy_decel_mps2: float = 2.0) -> TrafficFleet:
    # Identical hidden driver truth is cloned into the visible/no-ego worlds.
    return TrafficFleet(
        [
            TrafficVehicle("rear", 0, 175.0, 20.0, 4.5, DRIVER, courteous=True),
            TrafficVehicle("front", 0, 285.0, 20.0, 4.5, DRIVER),
        ],
        courtesy_decel_mps2=courtesy_decel_mps2,
    )


def _ego_at(t_s: float) -> dict[str, float | bool]:
    # The cue is physically consistent with positive lateral travel.  For the
    # first two seconds the footprint is entirely outside the through lane.
    d_m = -3.5 + (0.4 * t_s if t_s < 2.0 else 0.8 + 2.2 * (t_s - 2.0))
    return {
        "ego_s_m": 205.0 + 20.0 * t_s,
        "ego_d_m": d_m,
        "ego_v_mps": 20.0,
        "ego_length_m": 4.5,
        "ego_width_m": 1.8,
        "ego_indicator_on": True,
        "ego_d_rate_mps": 0.4 if t_s < 2.0 else 2.2,
        "road": ROAD,
    }


def _paired_run(courtesy_decel_mps2: float = 2.0) -> dict[str, object]:
    seed = _seed(courtesy_decel_mps2)
    reactive = seed.clone(mode="reactive")
    shadow = seed.clone(mode="non_reactive")
    assert reactive.vehicles == shadow.vehicles == seed.vehicles
    cue_time_s = overlap_time_s = take_time_s = None
    anticipatory_events: list[tuple[float, str]] = []
    reflexive_events: list[tuple[float, str]] = []
    take_ego_s_m = None
    for tick in range(150):
        t_s = tick * DT_S
        ego = _ego_at(t_s)
        d_m = float(ego["ego_d_m"])
        if cue_time_s is None and ego["ego_indicator_on"] and ego["ego_d_rate_mps"] > 0:
            cue_time_s = t_s
        if overlap_time_s is None and abs(d_m) <= 0.5 * (1.8 + ROAD.lane_width):
            overlap_time_s = t_s
        # Compare the two fleets at the same old-state tick and actual ego pose.
        # Advancing traffic first would silently compare t+dt traffic with t ego.
        if ROAD.lane_at(d_m, s=float(ego["ego_s_m"])).index == 0:
            take_time_s = t_s
            take_ego_s_m = float(ego["ego_s_m"])
            break
        reactive_step = reactive.step(DT_S, **ego)
        shadow_step = shadow.step(DT_S, **ego)
        for update in reactive_step.updates:
            if update.anticipatory_yield:
                anticipatory_events.append((t_s, update.actor_id))
            if update.ego_as_leader and update.ego_induced_decel_mps2 > 0:
                reflexive_events.append((t_s, update.actor_id))
        assert all(not update.anticipatory_yield and not update.ego_as_leader
                   and update.ego_induced_decel_mps2 == 0.0
                   for update in shadow_step.updates)
    assert cue_time_s is not None and overlap_time_s is not None
    assert take_time_s is not None and take_ego_s_m is not None
    reactive_gap = target_lane_gap(
        reactive.vehicles, lane_index=0, ego_s_m=take_ego_s_m,
        ego_fore_m=2.25, ego_aft_m=2.25,
    )
    shadow_gap = target_lane_gap(
        shadow.vehicles, lane_index=0, ego_s_m=take_ego_s_m,
        ego_fore_m=2.25, ego_aft_m=2.25,
    )
    decision = classify_take_gap(
        reactive_gap, shadow_gap, take_time_s=take_time_s,
        required_clearance_m=CONTROL_CLEARANCE_M,
        cue_time_s=cue_time_s, overlap_time_s=overlap_time_s,
        anticipatory_actor_events=anticipatory_events,
    )
    return {
        "seed": seed,
        "reactive": reactive,
        "shadow": shadow,
        "cue_time_s": cue_time_s,
        "overlap_time_s": overlap_time_s,
        "take_time_s": take_time_s,
        "take_ego_s_m": take_ego_s_m,
        "anticipatory_events": tuple(anticipatory_events),
        "reflexive_events": tuple(reflexive_events),
        "decision": decision,
    }


def test_preoverlap_cue_opens_constructed_gap_against_same_state_no_ego_shadow():
    run = _paired_run()
    decision = run["decision"]
    assert run["cue_time_s"] < run["overlap_time_s"] < run["take_time_s"]
    assert run["anticipatory_events"]
    assert all(t < run["overlap_time_s"] and actor_id == "rear"
               for t, actor_id in run["anticipatory_events"])
    assert decision.same_bounding_pair
    assert decision.reactive.rear_actor_id == "rear"
    assert decision.reactive_gate_pass and not decision.shadow_gate_pass
    assert decision.reactive.rear_clearance_m > decision.shadow.rear_clearance_m
    assert decision.category == "opened_by_anticipatory_response"
    assert decision.negotiation_success
    assert run["seed"].vehicles[0].s_m == 175.0  # clone did not mutate source


def test_no_ego_shadow_is_invariant_to_ego_cue_and_pose():
    seed = _seed()
    with_cue = seed.clone(mode="non_reactive")
    without_cue = seed.clone(mode="non_reactive")
    for tick in range(100):
        cue = _ego_at(tick * DT_S)
        hidden = {**cue, "ego_indicator_on": False,
                  "ego_d_rate_mps": 0.0, "ego_s_m": 5.0,
                  "ego_d_m": 1.0, "ego_v_mps": 0.0}
        assert with_cue.step(DT_S, **cue) == without_cue.step(DT_S, **hidden)
        assert with_cue.vehicles == without_cue.vehicles


def test_reflexive_ego_as_leader_braking_is_not_preoverlap_negotiation():
    fleet = TrafficFleet([
        TrafficVehicle("rear", 0, 0.0, 20.0, 4.5, DRIVER, courteous=True)
    ])
    step = fleet.step(
        DT_S, ego_s_m=30.0, ego_d_m=0.0, ego_v_mps=10.0,
        ego_length_m=4.5, road=ROAD, ego_indicator_on=True,
        ego_d_rate_mps=0.5,
    )
    update = step.updates[0]
    assert update.ego_as_leader and update.leader_id == "ego"
    assert update.ego_induced_decel_mps2 > 0.0
    assert not update.anticipatory_yield

    # Even when the constructed shadow gate fails, a post-overlap IDM response
    # cannot supply the pre-overlap follower event required by the classifier.
    run = _paired_run()
    opened = run["decision"]
    assert run["reflexive_events"]
    assert all(t >= run["overlap_time_s"] and actor_id == "rear"
               for t, actor_id in run["reflexive_events"])
    reflexive_only = classify_take_gap(
        opened.reactive, opened.shadow, take_time_s=opened.time_s,
        required_clearance_m=CONTROL_CLEARANCE_M,
        cue_time_s=run["cue_time_s"], overlap_time_s=run["overlap_time_s"],
        anticipatory_actor_events=run["reflexive_events"],
    )
    assert reflexive_only.category == "unclassified"
    assert reflexive_only.reason == "no_preoverlap_response_from_bounding_follower"
    assert not reflexive_only.negotiation_success


def test_observable_snapshot_excludes_courtesy_and_idm_truth():
    seed = _seed()
    rear = seed.snapshot()[0]
    assert asdict(rear) == {
        "actor_id": "rear", "lane_index": 0,
        "s0_m": 175.0, "v0_mps": 20.0, "length_m": 4.5,
    }
    assert not hasattr(rear, "courteous")
    assert not hasattr(rear, "params")


def test_missing_indicator_blocks_preoverlap_courtesy():
    seed = _seed()
    cue = _ego_at(0.0)
    without_indicator = {**cue, "ego_indicator_on": False}
    active = seed.clone().step(DT_S, **cue).updates[0]
    inactive = seed.clone().step(DT_S, **without_indicator).updates[0]
    assert active.anticipatory_yield and not active.ego_as_leader
    assert active.applied_accel_mps2 < inactive.applied_accel_mps2
    assert not inactive.anticipatory_yield
    assert inactive.ego_induced_decel_mps2 == 0.0
    assert "no_indicator" in inactive.courtesy_blockers


def test_default_courtesy_strength_can_respond_before_overlap_in_a_control():
    # Prescribed ego motion enables the actual default 0.5 m/s² rule. This
    # tests response availability, not closed-loop negotiation success.
    result = _paired_run(courtesy_decel_mps2=0.5)
    decision = result["decision"]
    assert result["anticipatory_events"]
    assert decision.reactive.rear_clearance_m > decision.shadow.rear_clearance_m
    assert result["seed"].courtesy_decel_mps2 == 0.5


def constructed_control_evidence() -> dict[str, object]:
    """Serializable rows for the separately saved synthetic control record."""
    run = _paired_run()
    decision = run["decision"]
    return {
        "control": "amplified_courtesy_known_answer_only",
        "dt_s": DT_S,
        "synthetic_courtesy_decel_mps2": 2.0,
        "constructed_required_clearance_m": CONTROL_CLEARANCE_M,
        "cue_time_s": run["cue_time_s"],
        "overlap_time_s": run["overlap_time_s"],
        "take_time_s": run["take_time_s"],
        "take_ego_s_m": run["take_ego_s_m"],
        "preoverlap_anticipatory_tick_count": len(run["anticipatory_events"]),
        "postoverlap_reflexive_tick_count": len(run["reflexive_events"]),
        "first_anticipatory_event": run["anticipatory_events"][0],
        "classification": decision.as_row(),
        "initial_truth": [
            {"actor_id": v.actor_id, "s_m": v.s_m, "v_mps": v.v_mps,
             "lane_index": v.lane_index, "courteous": v.courteous,
             "idm_params": v.params.as_dict()}
            for v in run["seed"].vehicles
        ],
        "observable_snapshot": [asdict(a) for a in run["seed"].snapshot()],
        "qualification": "Synthetic control only; no exiD fit or population inference.",
    }
