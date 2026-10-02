import numpy as np
from src.planner.nlp import NlpPlanner,NlpConfig,validate_trajectory,rk4_numpy
from src.road.road import MergeRoad
from src.road.curve import Segment
from src.funnel.margin import NoMargin
from src.traffic.actors import TrafficActor

def test_nlp_generates_checked_merge():
    road=MergeRoad(); result=NlpPlanner().plan(road,0,-3.5,18,0,v_ref=18)
    assert not result.is_fallback
    assert result.trajectory.candidate.path.target_lane.index==0
    assert result.trajectory.candidate.representation=='bicycle_nlp_rk4'
    assert result.diagnostics.nlp_attempts[-1]['validation']['accepted']
    assert np.all(np.diff(result.trajectory.t)>1e-6)
    assert np.max(np.abs(result.trajectory.jerk))<100

def test_nlp_does_not_accept_tampered_dynamics():
    road=MergeRoad(); sam=NlpPlanner().plan(road,0,-3.5,18,0,v_ref=18).trajectory
    sam.candidate.state_nodes[5,0]+=1
    verdict=validate_trajectory(sam,road,(),NoMargin().profile(sam))
    assert not verdict['accepted']
    assert verdict['violations']['dynamics_residual']>.9

def test_nlp_closed_gap_rejects_or_avoids():
    road=MergeRoad(); traffic=(TrafficActor('front',0,5,18,4.5),TrafficActor('rear',0,-5,18,4.5))
    result=NlpPlanner().plan(road,0,-3.5,18,0,v_ref=18,traffic=traffic,record_gap_candidate_events=True)
    if not result.is_fallback:
        check=validate_trajectory(result.trajectory,road,traffic,NoMargin().profile(result.trajectory))
        assert check['accepted']
    assert result.diagnostics.method=='bicycle_nlp'

def test_nlp_solver_failure_is_visible():
    result=NlpPlanner(NlpConfig(max_iter=1)).plan(MergeRoad(),0,-3.5,18,0,v_ref=18)
    assert result.is_fallback
    assert result.diagnostics.nlp_status=='all_options_failed_fallback'
    assert all(not item['solver_success'] for item in result.diagnostics.nlp_attempts)

def test_nlp_rejects_unsupported_curve():
    import pytest
    with pytest.raises(ValueError,match='straight'):
        NlpPlanner().plan(MergeRoad(segments=[Segment(400,500)]),0,-3.5,18,0,v_ref=18)

def test_nlp_cog_yaw_moves_cog_laterally():
    a=rk4_numpy(np.array([0.,0.,0.,10.,.05]),np.array([0.,0.]),.1)
    assert a[1]>0
    assert a[2]>0

def test_nlp_interior_margin_knot_is_checked():
    from src.funnel.margin import MarginProfile
    road=MergeRoad();sam=NlpPlanner().plan(road,0,-3.5,18,0,v_ref=18).trajectory
    actor=TrafficActor('f',0,30,18,4.5)
    assert validate_trajectory(sam,road,(actor,),NoMargin().profile(sam))['accepted']
    zeros=np.zeros_like(sam.t)
    profile=MarginProfile(zeros,zeros,knots=(np.array([0.,2.01001,7.]),np.array([0.,100.,0.]),np.zeros(3)))
    result=validate_trajectory(sam,road,(actor,),profile)
    assert not result['accepted']
    assert result['interval_rejections']>0

def test_nlp_no_telemetry_still_counts_checks():
    actor=TrafficActor('f',0,40,18,4.5)
    result=NlpPlanner().plan(MergeRoad(),0,-3.5,18,0,v_ref=18,traffic=(actor,),record_gap_candidate_events=False)
    assert result.diagnostics.interaction_work_units>0
    assert result.diagnostics.gap_candidate_events==()

def test_cog_equations_transform_to_existing_rear_axle_model():
    from src.planner.nlp import dynamics_numpy
    from src.model.params import REFERENCE_CAR as p
    from src.model.kinematic_bicycle import KinematicBicycle
    original=KinematicBicycle(p)
    for heading in (-.3,0.,.3):
        for steering in (-.15,0.,.15):
            x=np.array([10.,-2.,heading,18.,steering]);xd=dynamics_numpy(x,np.array([.5,.02]))
            beta=np.arctan(p.lr/p.L*np.tan(steering));rear_speed=x[3]*np.cos(beta)
            rear_xdot=xd[0]+p.lr*np.sin(heading)*xd[2]
            rear_ydot=xd[1]-p.lr*np.cos(heading)*xd[2]
            np.testing.assert_allclose([rear_xdot,rear_ydot,xd[2]],
                np.asarray(original.f([0.,0.,heading,rear_speed],[.5,steering])).reshape(-1)[:3],atol=1e-12)

def test_nlp_rk4_solution_agrees_with_fine_independent_integration():
    from scipy.integrate import solve_ivp
    from src.planner.nlp import dynamics_numpy
    sam=NlpPlanner().plan(MergeRoad(),0,-3.5,18,0,v_ref=18).trajectory
    c=sam.candidate;x=c.state_nodes[0].copy();max_error=0.
    for k,u in enumerate(c.controls):
        step=c.node_times[k+1]-c.node_times[k]
        result=solve_ivp(lambda t,z:dynamics_numpy(z,u),(0,step),x,method='DOP853',rtol=1e-11,atol=1e-12)
        assert result.success
        x=result.y[:,-1]
        max_error=max(max_error,float(np.max(np.abs(x-c.state_nodes[k+1]))))
    assert max_error<2e-4

def test_failed_nlp_safe_common_fallback_is_checked():
    result=NlpPlanner(NlpConfig(max_iter=1)).plan(MergeRoad(),0,-3.5,18,0,v_ref=18,
        traffic=(TrafficActor('far',0,100,18,4.5),))
    assert result.is_fallback
    assert result.diagnostics.fallback_envelope_safe is True
    assert result.diagnostics.fallback_gap_safe is True
    assert not result.requires_traffic_emergency_action
    assert result.diagnostics.method=='bicycle_nlp'

def test_failed_nlp_unsafe_common_fallback_is_marked():
    result=NlpPlanner(NlpConfig(max_iter=1)).plan(MergeRoad(drop_at=30),0,-3.5,18,0,v_ref=18)
    assert result.is_fallback
    assert result.diagnostics.fallback_envelope_safe is False

def test_nlp_respects_optional_route_target_lanes():
    from types import SimpleNamespace
    from src.planner.candidates import CandidateGrid
    grid=SimpleNamespace(**{**CandidateGrid().__dict__,'allowed_target_lane_indices':(0,)})
    result=NlpPlanner().plan(MergeRoad(),0,0,18,0,v_ref=18,grid=grid)
    assert not result.is_fallback
    assert result.diagnostics.n_candidates==1
    assert result.trajectory.candidate.path.target_lane.index==0
