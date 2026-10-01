"""Stage7 courtesy ablation preserves normal reactive IDM."""
import pytest
from src.traffic.fleet import TrafficFleet,TrafficVehicle
from src.traffic.idm import IDMParams
from src.road import MergeRoad
P=IDMParams(33.152,.76,2.,.701,2.285)
def fleet(enabled=True):
 return TrafficFleet([TrafficVehicle('rear',0,175.,20.,4.5,P,True),TrafficVehicle('front',0,285.,20.,4.5,P)],courtesy_enabled=enabled)
def step(f,d=-3.4):
 return f.step(.02,ego_s_m=205.,ego_d_m=d,ego_v_mps=20.,ego_length_m=4.5,road=MergeRoad(),ego_indicator_on=True,ego_d_rate_mps=.4)
def test_off_disables_only_anticipation():
 on,off=fleet(),fleet(False);a,b=step(on).updates[0],step(off).updates[0]
 assert a.anticipatory_yield and not b.anticipatory_yield
 assert b.courtesy_blockers==('courtesy_disabled',)
 assert b.applied_accel_mps2==pytest.approx(b.idm_accel_mps2)
def test_off_preserves_reactive_ego_leader():
 a=step(fleet(False),-2.).updates[0]
 assert a.ego_as_leader and not a.anticipatory_yield
 assert a.applied_accel_mps2==pytest.approx(a.idm_accel_mps2)
def test_clone_preserves_switch_and_hidden_state():
 f=fleet(False);g=f.clone()
 assert g.vehicles==f.vehicles and not g.courtesy_enabled
 assert g.snapshot()==f.snapshot()
def test_switch_requires_bool():
 with pytest.raises(ValueError):TrafficFleet([],courtesy_enabled=0)

def test_deadline_endpoint_is_opt_in_and_keeps_existing_candidates():
 from src.planner.candidates import CandidateGrid,generate
 road=MergeRoad()
 args=dict(road=road,s0=210.,d0=-3.5,v0=20.,acc0=0.,v_ref=20.)
 old=generate(**args,grid=CandidateGrid())
 new=generate(**args,grid=CandidateGrid(deadline_completion_path=True))
 old_keys={(x.path.target_lane.index,x.path.L,x.speed.v_target) for x in old}
 new_keys={(x.path.target_lane.index,x.path.L,x.speed.v_target) for x in new}
 assert old_keys <= new_keys
 added=new_keys-old_keys
 assert added and all(lane==0 and length==47. for lane,length,_ in added)

def test_deadline_endpoint_does_not_extend_past_drop():
 from src.planner.candidates import CandidateGrid,generate
 road=MergeRoad()
 candidates=generate(road,s0=258.,d0=-3.5,v0=20.,acc0=0.,v_ref=20.,grid=CandidateGrid(deadline_completion_path=True))
 assert all(x.path.target_lane.is_dropping for x in candidates)

def test_controlled_real_planner_yield_and_refusal():
 from tools.stage7_yield_probe import execute
 args=dict(v=20.,remaining=70.,rear=5.,front=40.,margin=4.,deadline_path=True)
 on=execute(**args,mode='on');off=execute(**args,mode='off')
 assert on['outcome']=='merged' and not on['void']
 assert on['interaction']['interaction_anticipatory_response_ticks']>0
 assert on['interaction']['take_gap_category']=='opened_by_anticipatory_response'
 assert off['outcome'] in ('unresolved_traffic_emergency','unresolved_planning_emergency')
 assert off['interaction']['interaction_overlap_time_s'] is None
 assert off['interaction']['interaction_anticipatory_response_ticks']==0

def test_non_yielding_faster_follower_is_allowed_to_pass():
 from tools.stage7_yield_probe import execute
 r=execute(v=15.,remaining=75.,rear=5.,front=40.,delta=3.,margin=.5,deadline_path=True,mode='off')
 assert r['outcome']=='merged' and not r['void'] and not r['collision']
 assert r['minimum_actual_clearance_m']>0.5
 assert r['interaction']['interaction_anticipatory_response_ticks']==0
 assert r['interaction']['take_reactive_front_actor_id']=='target_rear'
 assert r['interaction']['take_reactive_rear_actor_id'] is None
 assert r['interaction']['take_gap_category']=='unclassified'

def test_route_terminal_constraint_is_observed_route_only():
 from src.planner.candidates import CandidateGrid,generate
 args=dict(road=MergeRoad(),s0=270.,d0=0.,v0=15.,acc0=0.,v_ref=15.)
 ordinary=generate(**args,grid=CandidateGrid())
 restricted=generate(**args,grid=CandidateGrid(allowed_target_lane_indices=(-1,0)))
 assert any(x.path.target_lane.index==1 for x in ordinary)
 assert restricted and all(x.path.target_lane.index==0 for x in restricted)
 for bad in ((),(0,0),(99,),(True,)):
  with pytest.raises(ValueError):generate(**args,grid=CandidateGrid(allowed_target_lane_indices=bad))

def test_carry_extension_floor_only_changes_opt_in_paths():
 from src.planner.candidates import CandidateGrid,generate
 road=MergeRoad();args=dict(road=road,s0=100.,d0=-.5,v0=20.,acc0=0.,v_ref=20.,carry=(road.through[0],5.))
 a=generate(**args,grid=CandidateGrid(allowed_target_lane_indices=(-1,0)))
 b=generate(**args,grid=CandidateGrid(allowed_target_lane_indices=(-1,0),carry_extension_lengths_m=(0.,5.),carry_min_duration_s=1.))
 assert {x.path.L for x in a if x.path.target_lane.index==0}=={5.}
 assert {x.path.L for x in b if x.path.target_lane.index==0}=={20.,25.}
 for bad in ((-1.,),(0.,0.),(float('nan'),),()):
  with pytest.raises(ValueError):generate(**args,grid=CandidateGrid(carry_extension_lengths_m=bad))

def test_progress_priority_never_rescues_rejected_path():
 from src.planner.candidates import CandidateGrid,generate
 from src.planner.search import plan
 from src.planner.envelope import Envelope
 from src.model.params import REFERENCE_CAR
 road=MergeRoad();grid=CandidateGrid(allowed_target_lane_indices=(-1,0),carry_extension_lengths_m=(0.,20.),prefer_minimum_carry_extension=True)
 args=dict(road=road,s0=100.,d0=-.5,v0=10.,acc0=0.,v_ref=10.,carry=(road.through[0],10.),grid=grid)
 candidates=generate(**args);survivors,_=Envelope(REFERENCE_CAR,road).filter([c.sample(road,dt=.02,T=grid.horizon) for c in candidates])
 lengths=[x.candidate.path.L for x in survivors if x.candidate.path.target_lane.index==0]
 result=plan(**args)
 assert not result.is_fallback
 assert result.trajectory.candidate.path.L==min(lengths)

def test_sampled_motion_audit_uses_body_acceleration_and_does_not_certify_empty():
 from tools.audit_stage7_yield_motion import audit
 row={'settings':{},'outcome':'diagnostic','trace':{'ego_frames':{'t':[]}}}
 assert audit(row)['status']=='NOT_EVALUATED_INSUFFICIENT_SAMPLES'
 t=[0.,.02,.04,.06,.08]
 f=dict(t=t,vx=[20.]*5,vy=[5*x for x in t],r=[0.]*5,psi=[0.]*5,delta=[0.]*5,s=[100+20*x for x in t],d=[0.]*5)
 row['trace']['ego_frames']=f
 a=audit(row)
 assert a['metrics']['abs_lateral_accel_mps2']['maximum']==pytest.approx(5.)
 assert 'abs_lateral_accel_mps2' in a['failed_checks']
 f['t']=[0.]*5
 with pytest.raises(ValueError):audit(row)

@pytest.mark.parametrize("latency_mode", ["work", "zero"])
def test_selected_progress_demo_settles_without_changing_default_family(latency_mode):
 from tools.stage7_yield_probe import execute
 r=execute(v=20.,remaining=70.,rear=5.,front=40.,margin=4.,deadline_path=True,route_restrict=True,progress_priority=True,carry_min_duration_s=1.5,settle_after_drop=100.,mode='on',latency_mode=latency_mode)
 assert r['outcome']=='merged' and not r['void'] and not r['collision']
 assert r['settling']['passed'] and r['settling']['longest_stable_interval_s']>=1.
 assert r['interaction']['take_gap_category']=='opened_by_anticipatory_response'


def test_yield_probe_constant_delay_requires_explicit_value():
 from tools.stage7_yield_probe import execute
 with pytest.raises(ValueError,match='requires constant_latency_s'):
  execute(latency_mode='constant')
 with pytest.raises(ValueError,match='requires constant mode'):
  execute(latency_mode='zero',constant_latency_s=.1)
 with pytest.raises(ValueError,match='finite and non-negative'):
  execute(latency_mode='constant',constant_latency_s=-.1)
