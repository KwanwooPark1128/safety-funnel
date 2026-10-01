"""Observed actors must reach planning, while the true fleet stays independent."""
from __future__ import annotations

from dataclasses import replace

import numpy as np
import pytest

from src.funnel.margin import MeasuredMargin, policy_for_arm
from src.planner.interactions import check_candidate_clearance
from src.planner.search import fallback_plan
from src.road import MergeRoad
from src.sim.latency import LatencyModel
from src.sim.loop import LoopConfig, Start, run
from src.traffic.fleet import TrafficFleet, TrafficVehicle
from src.traffic.idm import IDMParams
import src.sim.loop as loop_module


ROAD = MergeRoad()
DRIVER = IDMParams(v0=33.152, T=0.76, s0=2.0, a=0.701, b=2.285)


def _fleet(s_m: float, mode: str = "non_reactive") -> TrafficFleet:
    return TrafficFleet(
        [TrafficVehicle("target", 0, s_m, 18.0, 4.5, DRIVER)],
        mode=mode,
    )


def test_loop_passes_fleet_snapshots_and_c_margin_into_the_planner():
    initial = _fleet(52.0)
    log = run(
        ROAD, Start(40.0, -3.5, 18.0), LoopConfig(t_max=0.1),
        traffic=initial, margin_policy=policy_for_arm("C", epsilon=0.05),
    )

    assert log.plans[0]["gap_rejections"] > 0
    assert log.plans[0]["margin_policy"] == "C"
    assert log.plans[0]["margin_epsilon"] == pytest.approx(0.05)
    assert log.summary()["latency_model_status"] == "uncalibrated_traffic_interval_work_proxy"
    assert log.traffic_mode == "non_reactive"
    assert len(log.traffic_frames) > 1
    assert log.traffic_frames[-1]["s_m"] > log.traffic_frames[0]["s_m"]
    assert all(frame["counterfactual_no_ego_s_m"] == pytest.approx(frame["s_m"])
               for frame in log.traffic_frames)
    assert initial.vehicles[0].s_m == 52.0  # the run used an independent clone


def test_loop_reports_physical_contact_without_claiming_fault():
    log = run(
        ROAD, Start(40.0, 0.0, 18.0), LoopConfig(t_max=0.1),
        traffic=_fleet(40.0), margin_policy=policy_for_arm("A"),
    )

    assert log.outcome == "collision"
    assert log.summary()["collision"] is True
    assert log.collision_actor_id == "target"
    assert log.collision_time_s == pytest.approx(0.0)
    assert log.minimum_actual_clearance_m is not None
    assert log.minimum_actual_clearance_m < 0.0


def test_unsafe_fallback_stops_before_ego_moves():
    # The lead car is initially separated, but even the planner's fallback
    # predicts inadequate clearance. Returning a merge would hide that fact.
    lead = TrafficVehicle("lead", 0, 48.0, 0.0, 4.5, DRIVER)
    log = run(
        ROAD, Start(40.0, 0.0, 18.0), LoopConfig(t_max=0.1),
        traffic=TrafficFleet([lead], mode="non_reactive"),
        margin_policy=policy_for_arm("A"),
    )

    assert log.plans[0]["traffic_emergency_required"] is True
    assert log.outcome == "unresolved_traffic_emergency"
    assert log.collision_actor_id is None
    assert log.t_end == pytest.approx(0.0)
    assert log.frames["s"].tolist() == pytest.approx([40.0])


def test_traffic_replans_use_current_observation_even_if_stitch_is_configured():
    cfg = LoopConfig(t_max=0.22, stitch=True)
    with_stitch_setting = run(
        ROAD, Start(40.0, -3.5, 18.0), cfg,
        traffic=_fleet(120.0), margin_policy=policy_for_arm("A"),
    )
    explicitly_unstitched = run(
        ROAD, Start(40.0, -3.5, 18.0), replace(cfg, stitch=False),
        traffic=_fleet(120.0), margin_policy=policy_for_arm("A"),
    )

    assert with_stitch_setting.traffic_replans_from_observation is True
    assert with_stitch_setting.reinits >= 1
    assert with_stitch_setting.frames["s"].tolist() == pytest.approx(
        explicitly_unstitched.frames["s"].tolist()
    )
    assert [row["t_obs"] for row in with_stitch_setting.plans] == [
        row["t_obs"] for row in explicitly_unstitched.plans
    ]


def test_computed_but_unreleased_plan_is_logged_separately():
    cfg = LoopConfig(t_max=0.1, record_gap_candidate_events=True,
                     latency=LatencyModel(seconds_fixed=0.2,
                                          seconds_per_unit=0.0))
    log = run(ROAD, Start(40.0, -3.5, 18.0), cfg,
              traffic=_fleet(120.0), margin_policy=policy_for_arm("A"))
    assert log.outcome == "timeout"
    assert len(log.unreleased_plans) == 1
    pending = log.unreleased_plans[0]
    assert pending["release_status"] == "computed_unreleased_at_run_end"
    assert pending["t_obs"] == pytest.approx(0.1)
    assert pending["t_release_due"] > log.t_end
    assert pending["gap_candidate_events"]
    assert log.summary()["unreleased_plan_evaluation_count"] == 1


def test_deadline_forced_fallback_is_also_gap_checked_and_logged():
    log = run(
        ROAD, Start(40.0, -3.5, 18.0),
        LoopConfig(t_max=0.02, min_horizon_left=8.0),
        traffic=_fleet(120.0), margin_policy=policy_for_arm("B", fixed_margin_m=2.0),
    )

    forced = [row for row in log.plans if row["forced_fallback"]]
    assert len(forced) == 1
    assert forced[0]["fallback_gap_safe"] is True
    assert forced[0]["traffic_emergency_required"] is False
    assert forced[0]["planner_fallback"] is False


def test_forced_fallback_applies_off_grid_c_knot_and_records_unmodelled_cost():
    policy = MeasuredMargin(
        time_s=np.array([0.0, 0.01, 0.02, 7.0]),
        longitudinal_m=np.array([0.0, 5.0, 0.0, 0.0]),
        lateral_m=np.zeros(4), epsilon=0.05, source="test_off_grid_knot",
    )
    fleet = _fleet(60.0)
    log = run(
        ROAD, Start(40.0, 0.0, 18.0),
        LoopConfig(t_max=0.02, min_horizon_left=8.0),
        traffic=fleet, margin_policy=policy,
    )
    forced = [row for row in log.plans if row["forced_fallback"]]
    assert len(forced) == 1
    assert forced[0]["wall_s"] > 0.0
    assert forced[0]["latency_status"] == "unmodelled_instantaneous_forced_fallback"
    assert forced[0]["interval_work_units"] > 0
    assert log.summary()["forced_fallback_latency_unmodelled"] is True

    fallback = fallback_plan(ROAD, 40.0, 0.0, 18.0, 0.0, 7.0, 0.02)
    margin = policy.profile(fallback)
    without_knot = check_candidate_clearance(
        fallback, ROAD, fleet.snapshot(),
        required_clearance_m=margin.longitudinal_m,
        lateral_margin_m=margin.lateral_m,
    )
    assert forced[0]["minimum_interval_slack_lower_bound_m"] < (
        without_knot.minimum_interval_slack_lower_bound_m - 4.9
    )


def test_reactive_fleet_sees_ego_at_start_of_traffic_step():
    rear = TrafficVehicle("rear", 0, 20.0, 18.0, 4.5, DRIVER)
    log = run(
        ROAD, Start(40.0, 0.0, 18.0), LoopConfig(t_max=0.02),
        traffic=TrafficFleet([rear], mode="reactive"),
        margin_policy=policy_for_arm("A"),
    )

    assert log.outcome == "timeout"
    assert log.traffic_frames[-1]["ego_as_leader"] is True
    assert log.traffic_frames[-1]["counterfactual_no_ego_s_m"] > log.traffic_frames[-1]["s_m"]
    # 40 m ego centre - 2.4 m projected rear - (20 + 2.25) m actor front.
    assert log.traffic_frames[-1]["bumper_gap_m"] == pytest.approx(15.35)


def test_unobserved_traffic_tail_is_not_counted_after_between_tick_termination(monkeypatch):
    original = loop_module.plan
    calls = 0
    def terminate_second_plan(*args, **kwargs):
        nonlocal calls
        result = original(*args, **kwargs)
        calls += 1
        if calls > 1:
            result = replace(result, diagnostics=replace(
                result.diagnostics, traffic_emergency_required=True
            ))
        return result
    monkeypatch.setattr(loop_module, "plan", terminate_second_plan)
    rear = TrafficVehicle("rear", 0, 20.0, 18.0, 4.5, DRIVER)
    log = run(ROAD, Start(40.0, 0.0, 18.0),
              LoopConfig(t_max=0.2, latency=LatencyModel(
                  seconds_fixed=0.005, seconds_per_unit=0.0)),
              traffic=TrafficFleet([rear], mode="reactive"))
    assert log.t_end == pytest.approx(0.105)
    assert log.frames["t"][-1] == pytest.approx(0.1)
    observed = sum(row["ego_induced_decel_mps2"] * (row["t"] - row["update_start_t_s"])
                   for row in log.traffic_frames if row["update_start_t_s"] is not None)
    assert log.induced_braking_mps == pytest.approx(observed, abs=1e-12)
