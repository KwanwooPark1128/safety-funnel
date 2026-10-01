"""Declared synthetic closed-loop yielding design probe, never held-out evidence."""
from pathlib import Path
import sys, argparse, json, time, hashlib, math
from dataclasses import asdict, replace
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from src.sim.loop import run,Start,LoopConfig
from src.sim.latency import LatencyModel
from src.planner.candidates import CandidateGrid
from src.road import MergeRoad
from src.traffic.fleet import TrafficFleet,TrafficVehicle
from src.traffic.idm import IDMParams
from src.model.params import REFERENCE_CAR
from src.funnel.margin import policy_for_arm
from src.eval.interaction_events import summarize_run_interaction

def execute(v=20.,remaining=60.,rear=15.,front=40.,delta=0.,margin=8.,mode='on',trace=False,deadline_path=False,arm="B",route_restrict=False,transition_times=None,progress_priority=False,settle_after_drop=40.,carry_min_duration_s=0.,candidate_trace=True,latency_mode="work",constant_latency_s=None):
 if mode not in ('on','off','nonreactive'):raise ValueError('mode must be on/off/nonreactive')
 road=MergeRoad();s=road.drop_at-remaining;p=REFERENCE_CAR
 driver=IDMParams(v0=33.152,T=.76,s0=2.,a=.701,b=2.285)
 vehicles=[TrafficVehicle('target_rear',0,s-p.lr-p.overhang_rear-p.length/2-rear,v+delta,p.length,driver,True),TrafficVehicle('target_lead',0,s+p.lf+p.overhang_front+p.length/2+front,v,p.length,driver)]
 fleet=TrafficFleet(vehicles,mode='non_reactive' if mode=='nonreactive' else 'reactive',courtesy_enabled=mode!='off')
 grid=CandidateGrid(deadline_completion_path=deadline_path,allowed_target_lane_indices=(-1,0) if route_restrict else None)
 if progress_priority:grid=replace(grid,carry_extension_lengths_m=(0.,5.,10.,20.),prefer_minimum_carry_extension=True,carry_min_duration_s=carry_min_duration_s)
 if transition_times is not None:grid=replace(grid,transition_times=tuple(transition_times))
 if latency_mode=='constant':
  if constant_latency_s is None:raise ValueError('constant mode requires constant_latency_s')
  latency=LatencyModel(mode='profile',seconds_fixed=constant_latency_s,seconds_per_unit=0.,feature_coefficients=(('work_units',0.),),planner_family='grid',profile_status='declared_constant_latency_stress_not_calibrated')
 else:
  if constant_latency_s is not None:raise ValueError('constant_latency_s requires constant mode')
  latency=LatencyModel(mode=latency_mode)
 cfg=LoopConfig(latency=latency,t_max=20.,record_gap_candidate_events=trace and candidate_trace,grid=grid,traffic_carry_endpoint=progress_priority,settle_after_drop=settle_after_drop)
 start=Start(s0=s,d0=-3.5,v0=v,v_ref=v)
 if arm == 'C':
  from src.funnel.stage7_residual import Stage7ResidualMargin
  policy=Stage7ResidualMargin.from_yaml(ROOT/'config/stage7_temporal_margin_cv_v2.yaml')
 elif arm == 'B':policy=policy_for_arm('B',fixed_margin_m=margin)
 else:raise ValueError('yield probe supports B/C only')
 tic=time.perf_counter();log=run(road,start,cfg,traffic=fleet,margin_policy=policy)
 summary=summarize_run_interaction(log,road)
 if not cfg.record_gap_candidate_events:
  for key in tuple(summary):
   if any(token in key for token in ('candidate_gap','finite_pair_candidate','evaluated_replan_pair','selected_released_lane_change_pair','one_sided_sample_checks','one_sided_interval_checks','ambiguous_pair_interval_checks','rejected_candidates_without','finite_entry_pair','predicted_entry_pair')):summary[key]=None
  summary['interaction_candidate_pair_attribution_status']='candidate_trace_disabled'

 longest=0.;begin=None;stable_intervals=[]
 frames=log.frames
 for i,t in enumerate(frames['t']):
  course=float(frames['psi'][i])+math.atan2(float(frames['vy'][i]),float(frames['vx'][i]))
  stable=abs(float(frames['d'][i]))<.3 and abs(course)<.03
  if stable and begin is None:begin=float(t)
  if begin is not None and (not stable or i==len(frames['t'])-1):
   end=float(t) if stable else float(frames['t'][i-1]);duration=end-begin
   longest=max(longest,duration);stable_intervals.append([begin,end]);begin=None
 settling={'criterion':'abs_d_lt_0.3m_abs_course_lt_0.03rad_continuous_1s','longest_stable_interval_s':longest,'stable_intervals_s':stable_intervals,'passed':longest>=1.,'terminal_d_m':float(frames['d'][-1]) if len(frames['t']) else None}
 row={'settings':dict(v=v,remaining=remaining,rear=rear,front=front,delta=delta,margin=margin,mode=mode,deadline_path=deadline_path,arm=arm,route_restrict=route_restrict,transition_times=transition_times,progress_priority=progress_priority,settle_after_drop=settle_after_drop,carry_min_duration_s=carry_min_duration_s,candidate_trace=candidate_trace,latency_mode=latency_mode,constant_latency_s=constant_latency_s),'candidate_gap_logging_enabled':cfg.record_gap_candidate_events,'settling':settling,'initial_vehicles':[asdict(x) for x in vehicles],**log.summary(),'interaction':summary,'wall_s':time.perf_counter()-tic}
 if trace:row['trace']={'traffic_frames':log.traffic_frames,'plans':log.plans,'ego_frames':{k:x.tolist() for k,x in log.frames.items()}}
 return row

if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--settings',required=True);p.add_argument('--trace',action='store_true');p.add_argument('--resume',action='store_true');a=p.parse_args()
 settings=json.loads(a.settings)
 paths=[*sorted((ROOT/'src').rglob('*.py')),*sorted((ROOT/'config').rglob('*.yaml')),Path(__file__)]
 hashes={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
 source_hash=hashlib.sha256(json.dumps(hashes,sort_keys=True).encode()).hexdigest()
 output=Path(a.output);meta=Path(str(a.output)+'.source.json');completed=[]
 if output.exists():
  if not a.resume:raise FileExistsError('use new output or explicit --resume')
  if json.loads(meta.read_text())!=hashes:raise ValueError('resume source/config mismatch')
  completed=[json.loads(line) for line in output.read_text().splitlines()]
 else:meta.write_text(json.dumps(hashes,indent=2))
 with output.open('a',encoding='utf8') as f:
  for x in settings:
   if any(all(row['settings'].get(k)==v for k,v in x.items()) for row in completed):continue
   r=execute(**x,trace=a.trace);r['source_sha256']=source_hash
   if any(hashlib.sha256((ROOT/name).read_bytes()).hexdigest()!=h for name,h in hashes.items()):raise RuntimeError('source drift during case; no verified row written')
   f.write(json.dumps(r,allow_nan=False)+'\n');f.flush()
   print(json.dumps({k:r[k] for k in ('settings','outcome','wall_s')}),flush=True)
