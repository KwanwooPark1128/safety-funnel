"""C3/D3 controlled release experiment. One seed is one three-delay maximum."""
from __future__ import annotations
import argparse, hashlib, json, sys, time
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import yaml
from scipy.stats import binom
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from src.road import MergeRoad
from src.funnel.fit import sampling_ranges
from src.funnel.margin import NoMargin
from src.funnel.validate import exact_binomial_upper
from src.funnel.stage7_release_tracking import DELAYS,release_rollout
from src.planner.candidates import CandidateGrid
from src.planner.search import plan as grid_plan
from src.planner.nlp import NlpPlanner
from src.sim.loop import road_state
from src.sim.sensor import Sensor,NOISE_LEVELS

SPLITS={'C':{'calibration':(16100,16499),'validation':(16500,16899)},
        'D':{'calibration':(17100,17499),'validation':(17500,17899)}}

def one(job):
    arm,seed,split=job;start=time.perf_counter();rng=np.random.default_rng(seed)
    ranges=sampling_ranges();v=float(rng.uniform(*ranges['v0_mps']))
    dv=float(rng.uniform(*ranges['speed_offset_mps']));noise='small' if rng.random()<.5 else 'large'
    road=MergeRoad();X,Y=road.to_world(40.,road.dropping.d_center)
    true=np.array([float(X),float(Y),float(road.lane_heading(40.)),v,0.,0.])
    obs=Sensor(NOISE_LEVELS[noise],seed,.02).measure(true);rs=road_state(obs,road)
    row=dict(arm=arm,seed=seed,split=split,noise=noise,true_initial=true.tolist(),
        observed_initial=obs.tolist(),v_ref_mps=max(5.,v+dv),speed_offset_mps=dv,
        sensor_stream=[seed,1],sensor_draw_protocol='draw0 planner; draw1 tracker at0; identical innovations across delays',
        terminal_lane_indices=[0],traffic=[],status='pending')
    try:
        grid=CandidateGrid(allowed_target_lane_indices=(0,))
        kwargs=dict(v_ref=row['v_ref_mps'],grid=grid,dd0=rs.dd,ddd0=rs.ddd,
                    traffic=(),margin_policy=NoMargin(),record_gap_candidate_events=False)
        if arm=='D':
            kwargs['psi_rel0']=rs.psi_rel
            plan=NlpPlanner().plan(road,rs.s,rs.d,rs.v,0.,**kwargs)
        else:plan=grid_plan(road,rs.s,rs.d,rs.v,0.,**kwargs)
        row.update(diagnostics=plan.diagnostics.as_row(),fallback=bool(plan.is_fallback),
                   planning_elapsed_s=time.perf_counter()-start)
        if plan.is_fallback:row['status']='planner_fallback'
        else:
            sam=plan.trajectory
            trials=[release_rollout(road,sam,true,obs,noise,seed,d) for d in DELAYS]
            row.update(status='scored',rollouts=trials,
                score_lon_m=max(t['score_lon_m'] for t in trials),
                score_lat_m=max(t['score_lat_m'] for t in trials),
                plan_t_s=sam.t.tolist(),plan_s_m=sam.s.tolist(),plan_d_m=sam.d.tolist())
    except Exception as exc:row.update(status='error',error_type=type(exc).__name__,error=str(exc))
    row['elapsed_s']=time.perf_counter()-start
    return row

def summarize(rows,bounds):
    good=[r for r in rows if r['status']=='scored'];counts={s:sum(r['status']==s for r in rows) for s in sorted(set(r['status'] for r in rows))}
    out=dict(attempted=len(rows),status_counts=counts,all_cases_scored=len(good)==len(rows),denominator='all attempted independent seeds; three delays form one maximum')
    if bounds is not None:
        out['axis']={}
        for i,axis in enumerate(('lon','lat')):
            errors=sum(r[f'score_{axis}_m']>bounds[i]+1e-12 for r in good)
            failures=len(rows)-len(good);k=errors+failures;n=len(rows);upper=exact_binomial_upper(k,n)
            out['axis'][axis]=dict(measured_exceedances=errors,unscored_counted_as_failure=failures,
                n=n,k=k,rate=k/n,upper95=upper,confidence_source_gate='PASS' if upper<=.05/3 else 'INCONCLUSIVE_OR_FAIL')
    return out

def main():
    p=argparse.ArgumentParser();p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--arm',choices=['C','D'],required=True);p.add_argument('--workers',type=int,choices=[1,2],default=2)
    p.add_argument('--pilot',action='store_true');a=p.parse_args();a.output_dir.mkdir(parents=True,exist_ok=True)
    hashes={str(f.relative_to(ROOT)).replace('\\','/'):hashlib.sha256(f.read_bytes()).hexdigest()
        for folder in ('src','config','tools') for f in (ROOT/folder).rglob('*') if f.is_file() and f.suffix in ('.py','.yaml')}
    mp=a.output_dir/'source_manifest.json'
    if mp.exists() and json.loads(mp.read_text())!=hashes:raise ValueError('snapshot changed')
    if not mp.exists():mp.write_text(json.dumps(hashes,indent=2),encoding='utf8')
    reports={};bounds=None
    for split in (['pilot'] if a.pilot else ['calibration','validation']):
        lo,hi=(16000,16011) if a.pilot else SPLITS[a.arm][split]
        path=a.output_dir/f'{split}.jsonl';rows=[]
        if path.exists():rows=[json.loads(line) for line in path.read_text().splitlines()]
        if [r['seed'] for r in rows]!=list(range(lo,lo+len(rows))):raise ValueError('seed prefix changed')
        with ProcessPoolExecutor(max_workers=a.workers) as pool,path.open('a',encoding='utf8') as stream:
            for row in pool.map(one,[(a.arm,s,split) for s in range(lo+len(rows),hi+1)],chunksize=1):
                stream.write(json.dumps(row,allow_nan=False)+'\n');stream.flush();rows.append(row)
                if len(rows)%10==0:print(a.arm,split,len(rows),flush=True)
        if split=='calibration':
            if any(r['status']!='scored' for r in rows):
                reports[split]=summarize(rows,None);reports['status']='CALIBRATION_INVALID_UNSCORED_CASES'
                (a.output_dir/'report.json').write_text(json.dumps(reports,indent=2),encoding='utf8')
                print(json.dumps(reports),flush=True);return
            k=int(binom.ppf(.95,len(rows),1-.05/3))+1
            if k>len(rows):raise ValueError('insufficient calibration n for tolerance rank')
            bounds=[float(np.sort([r[f'score_{axis}_m'] for r in rows])[k-1]) for axis in ('lon','lat')]
            doc=dict(schema_version=1,kind='stage7_noisy_start_release_global',arm=a.arm,
                status='experimental_controlled_holding_reference_no_replanning_no_traffic',
                epsilon=.05,rank=k,calibration_seed_range=[lo,hi],n=len(rows),
                delays_s=list(DELAYS),score_unit='max_time_and_all_three_delays_per_independent_seed',
                tracking_bound_m=bounds,time_s=[0.,7.26],tracking_longitudinal_m=[bounds[0]]*2,
                tracking_lateral_m=[bounds[1]]*2,source_manifest_sha256=hashlib.sha256(mp.read_bytes()).hexdigest(),
                validation_accessed_at_fit=False)
            target=a.output_dir/f'stage7_{a.arm}3_tracking.yaml'
            if target.exists() and yaml.safe_load(target.read_text())!=doc:raise ValueError('calibration changed')
            if not target.exists():target.write_text(yaml.safe_dump(doc,sort_keys=False),encoding='utf8')
            print('FROZEN',a.arm,bounds,flush=True)
        reports[split]=summarize(rows,bounds)
    reports['scope']='Noisy observed initial pose; true plant independent; fixed lane holding reference before delay; no replanning or traffic; specified finite delays only; held trajectory endpoint after7s'
    (a.output_dir/'report.json').write_text(json.dumps(reports,indent=2),encoding='utf8')
    print(json.dumps(reports),flush=True)
if __name__=='__main__':main()
