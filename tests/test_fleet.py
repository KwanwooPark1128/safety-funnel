"""Traffic semantics: ego visibility, hidden driver behaviour, and time update."""
from __future__ import annotations

import pytest

from src.road import MergeRoad
from src.traffic.fleet import TrafficFleet, TrafficVehicle
from src.traffic.idm import IDMParams

ROAD = MergeRoad()
DRIVER = IDMParams(v0=33.152, T=0.76, s0=2.0, a=0.701, b=2.285)


def vehicle(actor_id: str, s: float, v: float, *, lane: int = 0,
            courteous: bool = False) -> TrafficVehicle:
    return TrafficVehicle(actor_id, lane, s, v, 4.5, DRIVER,
                          courteous=courteous)


def tick(fleet: TrafficFleet, **ego):
    return fleet.step(0.1, ego_s_m=ego.get("s", 30.0),
                      ego_d_m=ego.get("d", 0.0),
                      ego_v_mps=ego.get("v", 10.0),
                      ego_length_m=4.5, road=ROAD,
                      ego_indicator_on=ego.get("indicator", False),
                      ego_d_rate_mps=ego.get("d_rate", 0.0),
                      ego_aft_m=ego.get("aft", None))


def test_nonreactive_traffic_is_invariant_to_ego_state_and_still_uses_idm():
    seed = TrafficFleet([vehicle("follower", 0.0, 20.0),
                         vehicle("leader", 30.0, 15.0)], "non_reactive")
    a = seed.clone()
    b = seed.clone()
    step_a = tick(a, s=5.0, d=0.0, v=0.0)
    step_b = tick(b, s=1000.0, d=-3.5, v=35.0,
                  indicator=True, d_rate=2.0)

    assert a.vehicles == b.vehicles
    assert step_a == step_b
    assert step_a.updates[0].leader_id == "leader"
    assert step_a.updates[0].applied_accel_mps2 < 0.0
    assert step_a.induced_deceleration_mps2 == 0.0
    assert seed.vehicles[0].s_m == 0.0  # clone owns independent state


def test_reactive_follower_brakes_for_ego_after_lateral_overlap():
    seed = TrafficFleet([vehicle("follower", 0.0, 20.0)])
    reactive = seed.clone(mode="reactive")
    invisible = seed.clone(mode="non_reactive")
    reacts = tick(reactive, s=30.0, d=0.0, v=10.0)
    does_not = tick(invisible, s=30.0, d=0.0, v=10.0)

    assert reacts.updates[0].leader_id == "ego"
    assert reacts.updates[0].ego_as_leader
    assert reacts.updates[0].ego_induced_decel_mps2 > 0.0
    assert reactive.vehicles[0].v_mps < invisible.vehicles[0].v_mps
    assert does_not.updates[0].leader_id is None
    assert not does_not.updates[0].ego_as_leader
    assert seed.snapshot()[0].v0_mps == 20.0


def test_ego_does_not_become_leader_before_lane_overlap():
    fleet = TrafficFleet([vehicle("follower", 0.0, 20.0)])
    result = tick(fleet, s=30.0, d=-3.5, v=10.0)
    assert result.updates[0].leader_id is None
    assert not result.updates[0].ego_as_leader


def test_ego_footprint_entering_lane_area_triggers_reflexive_braking():
    seed = TrafficFleet([vehicle("follower", 0.0, 20.0)])
    before_lane_area = tick(seed.clone(), s=30.0, d=-2.7, v=10.0)
    lane_area = tick(seed.clone(), s=30.0, d=-2.6, v=10.0)

    assert before_lane_area.updates[0].leader_id is None
    assert lane_area.updates[0].leader_id == "ego"


def test_reactive_idm_uses_cog_referenced_ego_aft_extent():
    seed = TrafficFleet([vehicle("follower", 0.0, 20.0)])
    centred = tick(seed.clone(), s=30.0, d=0.0, v=10.0, aft=2.25)
    cog_rear = tick(seed.clone(), s=30.0, d=0.0, v=10.0, aft=2.4)

    assert cog_rear.updates[0].bumper_gap_m == pytest.approx(
        centred.updates[0].bumper_gap_m - 0.15
    )
    assert cog_rear.updates[0].idm_accel_mps2 < centred.updates[0].idm_accel_mps2


def test_anticipatory_braking_requires_hidden_courtesy_and_observable_intent():
    seed = TrafficFleet([vehicle("follower", 190.0, 20.0, courteous=True)])
    active = seed.clone()
    no_indicator = seed.clone()
    invisible = seed.clone(mode="non_reactive")

    cue = dict(s=220.0, d=-3.5, v=20.0, indicator=True, d_rate=0.5)
    active_update = tick(active, **cue).updates[0]
    no_cue_update = tick(no_indicator, s=220.0, d=-3.5, v=20.0,
                         indicator=False, d_rate=0.5).updates[0]
    invisible_update = tick(invisible, **cue).updates[0]

    assert active_update.anticipatory_yield
    assert not active_update.ego_as_leader  # before physical lane overlap
    assert active_update.applied_accel_mps2 == pytest.approx(-0.5)
    assert active_update.ego_induced_decel_mps2 > 0.0
    assert not no_cue_update.anticipatory_yield
    assert not invisible_update.anticipatory_yield
    assert no_cue_update.applied_accel_mps2 == pytest.approx(
        invisible_update.applied_accel_mps2
    )


def test_all_accelerations_use_same_old_state_regardless_of_actor_order():
    first = [vehicle("follower", 0.0, 20.0), vehicle("leader", 35.0, 15.0)]
    forward = TrafficFleet(first, "non_reactive")
    reverse = TrafficFleet(list(reversed(first)), "non_reactive")
    tick(forward)
    tick(reverse)
    by_id_forward = {v.actor_id: (v.s_m, v.v_mps) for v in forward.vehicles}
    by_id_reverse = {v.actor_id: (v.s_m, v.v_mps) for v in reverse.vehicles}
    assert by_id_forward == by_id_reverse


def test_snapshot_excludes_hidden_idm_and_courtesy():
    fleet = TrafficFleet([vehicle("driver", 7.0, 21.0, courteous=True)])
    observed = fleet.snapshot()[0]
    assert observed.actor_id == "driver"
    assert observed.s0_m == 7.0
    assert observed.v0_mps == 21.0
    assert not hasattr(observed, "params")
    assert not hasattr(observed, "courteous")


def test_duplicate_id_and_non_mainline_lane_are_rejected():
    with pytest.raises(ValueError, match="unique"):
        TrafficFleet([vehicle("same", 0.0, 20.0),
                      vehicle("same", 100.0, 20.0)])
    fleet = TrafficFleet([vehicle("ramp", 0.0, 20.0, lane=-1)])
    with pytest.raises(ValueError, match="through lane"):
        tick(fleet)
