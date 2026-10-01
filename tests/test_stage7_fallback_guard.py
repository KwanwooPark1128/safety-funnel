from src.road import MergeRoad
from src.planner.search import plan
from src.sim.loop import run, Start, LoopConfig
from src.sim.latency import LatencyModel


def test_gap_free_fallback_can_still_violate_road():
    road = MergeRoad()
    result = plan(road, road.drop_at-10., -3.5, 20., 0., v_ref=20.)
    assert result.is_fallback
    assert result.diagnostics.fallback_envelope_safe is False
    assert result.diagnostics.fallback_envelope_binding == 'road_bounds'
    assert result.diagnostics.traffic_emergency_required is False


def test_road_invalid_fallback_is_not_executed_as_safe_braking():
    road = MergeRoad()
    log = run(road, Start(road.drop_at-10., -3.5, 20.),
              LoopConfig(t_max=2., latency=LatencyModel(mode='zero')))
    assert log.outcome == 'unresolved_planning_emergency'
    assert log.t_end == 0.
    assert len(log.frames['t']) == 1
    assert log.collision_actor_id is None
