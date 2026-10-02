"""Replay diagnostic: same observed ego inputs, anticipation ablated; not planner success."""
from pathlib import Path
import argparse,json,sys,math
from dataclasses import asdict,replace
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from src.traffic.fleet import TrafficFleet,TrafficVehicle
from src.traffic.idm import IDMParams
from src.road import MergeRoad
from src.model.params import REFERENCE_CAR
from src.model.frames import longitudinal_extents,lateral_half_extent
from src.eval.interaction_events import target_lane_gap

def analyze(row):
 traffic=row['trace']['traffic_frames'];ef=row['trace']['ego_frames'];road=MergeRoad();p=REFERENCE_CAR
 vehicles=[TrafficVehicle(**{**x,'params':IDMParams(**x['params'])}) for x in row['initial_vehicles']]
 fleets={'on':TrafficFleet(vehicles),'off':TrafficFleet(vehicles,courtesy_enabled=False),'noego':TrafficFleet(vehicles,mode='non_reactive')}
 bytime={}
 for x in traffic:bytime.setdefault(float(x['t']),{})[x['actor_id']]=x
 errors=[];series=[];decision_checks=[]
 for i,t in enumerate(ef['t']):
  if float(t) not in bytime:continue
  logged=bytime[float(t)];fore,aft=map(float,longitudinal_extents(ef['psi'][i],p))
  gaps={name:asdict(target_lane_gap(f.vehicles,lane_index=0,ego_s_m=ef['s'][i],ego_fore_m=fore,ego_aft_m=aft)) for name,f in fleets.items()}
  for name in ('on','noego'):
   for v in fleets[name].vehicles:
    key='s_m' if name=='on' else 'counterfactual_no_ego_s_m';errors.append(abs(v.s_m-logged[v.actor_id][key]))
  series.append({'t':t,'ego_s':ef['s'][i],'ego_d':ef['d'][i],**gaps})
  if any(abs(t-check)<1e-9 for check in (1.,1.2,1.3,1.4)):
   from src.sim.loop import road_state
   from src.planner.search import plan
   from src.planner.candidates import CandidateGrid
   from src.funnel.margin import policy_for_arm
   rs=road_state([ef[k][i] for k in ('X','Y','psi','vx','vy','r')],road,p)
   grid=CandidateGrid(deadline_completion_path=row['settings']['deadline_path'],allowed_target_lane_indices=(-1,0) if row['settings'].get('route_restrict',False) else None)
   if row['settings'].get('transition_times') is not None:grid=replace(grid,transition_times=tuple(row['settings']['transition_times']))
   carry=None
   if row['settings'].get('progress_priority',False):
    grid=replace(grid,carry_extension_lengths_m=(0.,5.,10.,20.),prefer_minimum_carry_extension=True,carry_min_duration_s=row['settings'].get('carry_min_duration_s',0.))
    available=[p for p in row['trace']['plans'] if p['t_release']<=t]
    previous=max(available,key=lambda p:p['t_release'])
    if not previous['fallback'] and previous['target_lane']>=0:
     carry=(road.through[previous['target_lane']],previous['selected_path_s_complete_m']-rs.s)
   comparisons={}
   for name,f in fleets.items():
    pl=plan(road,rs.s,rs.d,rs.v,ef['a'][i],v_ref=row['settings']['v'],dd0=rs.dd,ddd0=rs.ddd,traffic=f.snapshot(),grid=grid,carry=carry,margin_policy=policy_for_arm('B',fixed_margin_m=row['settings']['margin']),record_gap_candidate_events=False)
    comparisons[name]={'diagnostics':pl.diagnostics.as_row(),'observed_traffic':[asdict(x) for x in f.snapshot()]}
   decision_checks.append({'t':t,'same_ego':asdict(rs),'comparisons':comparisons})

  if i+1==len(ef['t']):break
  # Fleet dynamics always used a fixed 50Hz tracker interval, not variable floating dt.
  cue=next(iter(logged.values()))
  for f in fleets.values():
   f.step(.02,ego_s_m=ef['s'][i],ego_d_m=ef['d'][i],ego_v_mps=math.hypot(ef['vx'][i],ef['vy'][i]),ego_length_m=p.length,ego_aft_m=aft,road=road,ego_indicator_on=cue['ego_indicator_on'],ego_d_rate_mps=cue['ego_d_rate_mps'],ego_width_m=2.*float(lateral_half_extent(ef['psi'][i],p)))
 take=row['interaction']['interaction_take_time_s'];take_row=next((r for r in series if r['t']==take),None)
 return {'maximum_replay_position_error_m':max(errors),'replay_matches':max(errors)<1e-8,'same_ego_take':take_row,'series':series,'same_ego_planner_checks':decision_checks}
if __name__=='__main__':
 a=argparse.ArgumentParser();a.add_argument('--input',required=True);a.add_argument('--output',required=True);args=a.parse_args()
 rows=[json.loads(x) for x in Path(args.input).read_text().splitlines()];on=next(r for r in rows if r['settings']['mode']=='on')
 out=analyze(on);Path(args.output).write_text(json.dumps(out,indent=2,allow_nan=False));print(json.dumps({k:v for k,v in out.items() if k not in ('series','same_ego_planner_checks')}))

