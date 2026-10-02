"""Cache tests keep every planner observation current; no timing assertions."""
import numpy as np
from src.planner.nlp import NlpPlanner
from src.planner.nlp_cached import CachedNlpPlanner
from src.road.road import MergeRoad
from src.traffic.actors import TrafficActor
from src.funnel.margin import ConstantMargin


def assert_same(left,right):
    assert left.is_fallback==right.is_fallback
    assert left.trajectory.candidate.path.target_lane.index==right.trajectory.candidate.path.target_lane.index
    for field in ('s','d','v','psi','a_lon'):
        np.testing.assert_allclose(getattr(left.trajectory,field),getattr(right.trajectory,field),atol=2e-3,rtol=1e-4)
    if not left.is_fallback:
        assert abs(left.diagnostics.cost.total-right.diagnostics.cost.total)<2e-3


def test_cached_cold_matches_uncached():
    road=MergeRoad()
    a=NlpPlanner().plan(road,0,-3.5,18,0,v_ref=18)
    b=CachedNlpPlanner().plan(road,0,-3.5,18,0,v_ref=18)
    assert_same(a,b)


def test_cached_updates_actor_state_margin_and_ego():
    road=MergeRoad(); cached=CachedNlpPlanner()
    actors=(TrafficActor('f',0,40,18,4.5),TrafficActor('r',0,-30,18,4.5))
    cached.plan(road,0,-3.5,18,0,v_ref=18,traffic=actors)
    updated=(TrafficActor('f',0,30,19,5.),TrafficActor('r',0,-20,17,5.))
    cached.previous.clear()
    kwargs=dict(v_ref=19,traffic=updated,margin_policy=ConstantMargin(.5))
    a=cached.plan(road,2,-3.5,19,.1,**kwargs)
    b=CachedNlpPlanner().plan(road,2,-3.5,19,.1,**kwargs)
    assert_same(a,b)
    assert all(item.get('nlp_graph_cache_reused') for item in a.diagnostics.nlp_attempts)


def test_cached_road_geometry_changes_key():
    p=CachedNlpPlanner();p.plan(MergeRoad(),0,-3.5,18,0,v_ref=18)
    z=p.plan(MergeRoad(drop_at=200),0,-3.5,18,0,v_ref=18)
    assert all(not item.get('nlp_graph_cache_reused') for item in z.diagnostics.nlp_attempts)
