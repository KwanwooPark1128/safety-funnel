"""Known-answer Stage 6 offered-gap and no-ego-shadow event classification."""
from __future__ import annotations

import pytest
from types import SimpleNamespace
import numpy as np

from src.eval.interaction_events import (
    TargetLaneGap, available_target_lane_gaps, classify_take_gap,
    summarize_run_interaction, summarize_checked_pairs, target_lane_gap,
)
from src.road import MergeRoad
from src.traffic.actors import TrafficActor
from src.traffic.fleet import TrafficVehicle
from src.traffic.idm import IDMParams


DRIVER = IDMParams(v0=30.0, T=1.0, s0=2.0, a=1.0, b=2.0)


def _vehicle(actor_id: str, s_m: float, lane_index: int = 0) -> TrafficVehicle:
    return TrafficVehicle(actor_id, lane_index, s_m, 20.0, 4.0, DRIVER)


def _gap(*, front: float = 10.0, rear: float = 8.0,
         front_id: str | None = "lead", rear_id: str | None = "rear") -> TargetLaneGap:
    return TargetLaneGap(front_id, rear_id, front, rear)


def _classify(reactive: TargetLaneGap, shadow: TargetLaneGap, **changes):
    args = dict(take_time_s=1.0, required_clearance_m=5.0,
                cue_time_s=0.1, overlap_time_s=0.5,
                anticipatory_actor_events=((0.3, "rear"),))
    args.update(changes)
    return classify_take_gap(reactive, shadow, **args)


def test_observed_adjacent_gaps_are_finite_and_retain_pair_and_distance():
    actors = (
        TrafficActor("lead", 0, 30.0, 21.0, 4.0),
        TrafficActor("other_lane", 1, 20.0, 22.0, 4.0),
        TrafficActor("rear", 0, 10.0, 19.0, 4.0),
    )
    gaps = available_target_lane_gaps(actors, lane_index=0, ego_s_m=15.0)
    assert len(gaps) == 1
    assert (gaps[0].follower_actor_id, gaps[0].leader_actor_id) == ("rear", "lead")
    assert gaps[0].bumper_gap_m == pytest.approx(16.0)
    assert gaps[0].signed_ego_to_gap_midpoint_m == pytest.approx(5.0)
    assert available_target_lane_gaps(actors[:1], lane_index=0, ego_s_m=15.0) == ()


def test_take_gaps_use_same_ego_pose_and_directional_body_extents():
    vehicles = (_vehicle("lead", 50.0), _vehicle("rear", 0.0),
                _vehicle("other_lane", 21.0, lane_index=1))
    gap = target_lane_gap(vehicles, lane_index=0, ego_s_m=20.0,
                          ego_fore_m=2.5, ego_aft_m=2.0)
    assert gap.front_actor_id == "lead" and gap.rear_actor_id == "rear"
    assert gap.front_clearance_m == pytest.approx(25.5)
    assert gap.rear_clearance_m == pytest.approx(16.0)


def test_existing_gap_stays_existing_even_with_anticipatory_braking():
    result = _classify(_gap(), _gap(rear=7.0))
    assert result.category == "preexisting_gap_taken"
    assert result.reactive_gate_pass and result.shadow_gate_pass
    assert result.rear_gap_delta_m == pytest.approx(1.0)
    assert not result.negotiation_success


def test_opened_gap_requires_same_follower_preoverlap_response_and_shadow_failure():
    result = _classify(_gap(), _gap(rear=1.0))
    assert result.category == "opened_by_anticipatory_response"
    assert result.reactive_gate_pass and not result.shadow_gate_pass
    assert result.negotiation_success and result.eligible_cue
    assert result.as_row()["take_reactive_rear_actor_id"] == "rear"


@pytest.mark.parametrize("changes, reason", [
    ({"cue_time_s": None}, "no_observed_cue"),
    ({"anticipatory_actor_events": ((0.3, "unrelated"),)},
     "no_preoverlap_response_from_bounding_follower"),
    ({"anticipatory_actor_events": ((0.6, "rear"),)},
     "no_preoverlap_response_from_bounding_follower"),
    ({"overlap_time_s": None}, "cue_overlap_take_order_unavailable"),
])
def test_reflexive_or_unrelated_braking_is_not_negotiation(changes, reason):
    result = _classify(_gap(), _gap(rear=1.0), **changes)
    assert result.category == "unclassified"
    assert result.reason == reason
    assert not result.negotiation_success


def test_nominal_clearance_failure_is_kept_separate_from_contact():
    result = _classify(_gap(rear=4.0), _gap(rear=1.0))
    assert result.category == "taken_without_nominal_clearance"
    assert not result.reactive_gate_pass
    assert result.reactive.rear_clearance_m > 0.0  # no physical contact


def test_zero_bumper_clearance_is_contact_even_for_arm_a():
    result = _classify(_gap(rear=0.0), _gap(rear=-1.0), required_clearance_m=0.0)
    assert result.category == "taken_without_nominal_clearance"
    assert not result.negotiation_success


def test_missing_cue_cannot_silently_classify_a_preexisting_gap():
    result = _classify(_gap(), _gap(), cue_time_s=None)
    assert result.category == "unclassified"
    assert result.reason == "no_observed_cue"


@pytest.mark.parametrize("reactive,shadow,reason", [
    (_gap(rear_id=None, rear=None), _gap(rear_id=None, rear=None),
     "one_sided_or_unbounded_gap"),
    (_gap(), _gap(rear_id="different"), "bounding_actor_changed"),
])
def test_one_sided_or_pair_changed_is_unclassified(reactive, shadow, reason):
    result = _classify(reactive, shadow)
    assert result.category == "unclassified"
    assert result.reason == reason
    assert result.reactive_gate_pass is None


def test_missing_policy_does_not_inherit_zero_clearance():
    result = _classify(_gap(), _gap(rear=1.0), required_clearance_m=None)
    assert result.category == "unclassified"
    assert result.reason == "missing_policy_clearance"
    assert result.required_clearance_m is None


def test_invalid_margin_and_event_time_are_rejected():
    with pytest.raises(ValueError, match="required_clearance_m"):
        _classify(_gap(), _gap(), required_clearance_m=-1.0)
    with pytest.raises(ValueError, match="anticipatory event time"):
        _classify(_gap(), _gap(), anticipatory_actor_events=((-1.0, "rear"),))


def _logged_run(*, outcome="merged", void=False, take=True):
    traffic_frames = []
    for t, previous, cue, overlap, rear_s, shadow_rear_s, anticipatory in (
        (0.0, None, False, False, 10.0, 10.0, False),
        (0.1, 0.0, True, False, 10.0, 10.0, False),
        (0.2, 0.1, True, True, 10.0, 14.0, True),
        (0.3, 0.2, False, True, 10.0, 14.0, False),
    ):
        for actor_id, s_m, shadow_s_m in (
            ("rear", rear_s, shadow_rear_s), ("lead", 40.0, 40.0),
        ):
            traffic_frames.append({
                "t": t, "actor_id": actor_id, "lane_index": 0,
                "length_m": 4.0, "s_m": s_m, "v_mps": 20.0,
                "counterfactual_no_ego_s_m": shadow_s_m,
                "counterfactual_no_ego_v_mps": 20.0,
                "ego_indicator_on": cue,
                "ego_d_rate_mps": 0.5 if cue else 0.0,
                "target_lane_lateral_overlap": overlap,
                "update_start_t_s": previous,
                "update_ego_indicator_on": previous == 0.1,
                "update_ego_d_rate_mps": 0.5 if previous == 0.1 else 0.0,
                "update_target_lane_lateral_overlap": previous == 0.2,
                "ego_induced_decel_mps2": (0.5 if actor_id == "rear" and anticipatory
                                             else 0.0) if previous is not None else None,
                "ego_as_leader": False,
                "anticipatory_yield": actor_id == "rear" and anticipatory,
            })
    entry = ({"t_s": 0.3, "ego_s_m": 20.0, "ego_fore_m": 2.0,
              "ego_aft_m": 2.0, "required_clearance_m": 5.0,
              "plan_id": 0, "plan_relative_time_s": 0.3,
              "policy_source": "known_answer", "policy_status": "experimental",
              "policy_budget_sha256": "a" * 64,
              "policy_prediction_budget_sha256": None} if take else None)
    return SimpleNamespace(
        traffic_mode="reactive", traffic_frames=traffic_frames,
        frames={"t": np.array([0.0, 0.1, 0.2, 0.3]),
                "s": np.array([20.0, 20.0, 20.0, 20.0])},
        plans=[{"id": 0, "t_obs": 0.0, "gap_candidate_events":
                [{"candidate_index": 0, "accepted": False,
                  "reason": "sampled_clearance"}]}],
        first_target_lane_entry=entry, outcome=outcome, void=void,
    )


def test_full_log_recomputes_cue_episode_shadow_gap_and_candidate_rows():
    result = summarize_run_interaction(_logged_run(), MergeRoad())
    assert result["interaction_cue_time_s"] == pytest.approx(0.1)
    assert result["interaction_overlap_time_s"] == pytest.approx(0.2)
    assert result["interaction_take_time_s"] == pytest.approx(0.3)
    assert result["interaction_anticipatory_episode_count"] == 1
    assert result["interaction_anticipatory_episodes"][0]["actor_id"] == "rear"
    assert result["interaction_anticipatory_episodes"][0]["induced_delta_v_mps"] == pytest.approx(0.05)
    assert result["take_gap_category"] == "opened_by_anticipatory_response"
    assert result["take_reactive_rear_gap_m"] == pytest.approx(6.0)
    assert result["take_shadow_rear_gap_m"] == pytest.approx(2.0)
    assert result["interaction_negotiation_success"] is True
    assert result["interaction_take_policy_budget_sha256"] == "a" * 64
    assert result["interaction_available_gap_events"][0]["available_gap_m"] == pytest.approx(26.0)
    assert result["interaction_candidate_gap_events"][0]["reason"] == "sampled_clearance"


def test_contact_cannot_be_counted_as_negotiation_success():
    result = summarize_run_interaction(_logged_run(outcome="collision"), MergeRoad())
    assert result["take_gap_category"] == "opened_by_anticipatory_response"
    assert result["interaction_negotiation_success"] is False
    assert result["negotiation_success"] is False


def test_cued_run_without_take_stays_in_denominator():
    result = summarize_run_interaction(_logged_run(take=False), MergeRoad())
    assert result["interaction_eligible_cue"] is True
    assert result["interaction_status"] == "no_take"
    assert result["take_gap_reason"] == "no_take"
    assert result["interaction_negotiation_success"] is False


def test_cued_response_without_observed_overlap_keeps_episode_but_not_success():
    log = _logged_run(take=False)
    for row in log.traffic_frames:
        row["target_lane_lateral_overlap"] = False
        row["update_target_lane_lateral_overlap"] = False
    result = summarize_run_interaction(log, MergeRoad())
    assert result["interaction_overlap_time_s"] is None
    assert result["interaction_anticipatory_episode_count"] == 1
    assert result["interaction_negotiation_success"] is False


def test_empty_traffic_trace_has_explicit_no_actor_status():
    log = SimpleNamespace(
        traffic_mode="reactive", traffic_frames=[],
        frames={"t": np.array([0.0]), "s": np.array([40.0])},
        plans=[], unreleased_plans=[], first_target_lane_entry=None,
        outcome="timeout", void=False, traffic_actor_count=0,
    )
    result = summarize_run_interaction(log, MergeRoad())
    assert result["interaction_status"] == "no_target_actors"
    assert result["take_gap_reason"] == "no_target_actors"
    assert not result["interaction_negotiation_success"]


def test_missing_nonempty_traffic_trace_is_an_error():
    log = _logged_run()
    log.traffic_frames = []
    log.traffic_actor_count = 2
    with pytest.raises(ValueError, match="no traffic frames"):
        summarize_run_interaction(log, MergeRoad())


def test_sample_and_interval_counts_do_not_double_count_a_candidate_pair():
    checks = [{"method": method, "pair_status": "finite_pair", "check_count": 5,
               "rejected_check_count": int(method == "interval"),
               "rear_actor_id": "rear", "front_actor_id": "front",
               "minimum_gap_m": 20.0, "maximum_gap_m": 22.0}
              for method in ("sample", "interval")]
    candidates = [
        {"plan_id": 0, "candidate_index": 0, "accepted": False,
         "checked_gaps": {"pair_checks": checks}},
        {"plan_id": 0, "candidate_index": 1, "accepted": True,
         "selected_lane_change": True, "plan_release_status": "computed_unreleased_at_run_end",
         "checked_gaps": {"pair_checks": [{**row, "rejected_check_count": 0} for row in checks]}},
    ]
    result = summarize_checked_pairs(candidates)
    assert result["interaction_evaluated_finite_pair_candidate_count"] == 2
    assert result["interaction_unique_evaluated_replan_pair_count"] == 1
    assert result["interaction_rejected_finite_pair_candidate_count"] == 1
    assert result["interaction_selected_released_lane_change_pair_count"] == 0
