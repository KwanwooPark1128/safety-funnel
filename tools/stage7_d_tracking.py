"""D own trajectory measurements; no C tracking model is read."""
from __future__ import annotations
import argparse,hashlib,json,sys,time
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from src.planner.nlp import NlpPlanner
from src.road import MergeRoad
from src.funnel.fit import sampling_ranges,plan_features
from src.funnel.stage7_d_tracking import track_d_plan
from src.funnel.stage7_residual import temporal_errors,calibration_quantile,correction_weight
from src.funnel.validate import exact_binomial_upper
from src.sim.sensor import NOISE_LEVELS
ROOT=Path(__file__).resolve().parents[1]
D_SPLITS={'pilot':(9000,9011),'calibration':(9100,9499),'validation':(9500,9899)}


def one(job):
    seed,split=job;rng=np.random.default_rng(seed);ranges=sampling_ranges()
    v0=float(rng.uniform(*ranges['v0_mps']));dv=float(rng.uniform(*ranges['speed_offset_mps']))
    noise='small' if rng.random()<.5 else 'large';road=MergeRoad();start=time.perf_counter()
    plan=NlpPlanner().plan(road,40.,road.dropping.d_center,v0,0.,v_ref=max(5.,v0+dv))
    row=dict(seed=seed,split=split,v0_mps=v0,speed_offset_mps=dv,noise=noise,
             diagnostics=plan.diagnostics.as_row(),fallback=plan.is_fallback)
    if not plan.is_fallback:
        sam=plan.trajectory;dev=track_d_plan(road,sam,NOISE_LEVELS[noise],seed)
        lon,lat=temporal_errors(sam,dev);w=correction_weight(dev.t);active=w>0
        row.update(t_s=dev.t.tolist(),signed_lon_m=lon.tolist(),signed_temporal_lat_m=lat.tolist(),
                   signed_geometric_lat_m=dev.e_lat.tolist(),features=plan_features(sam),
                   score_lon_m=float(np.max(np.abs(lon[active])/w[active])),
                   score_lat_m=float(np.max(np.abs(lat[active])/w[active])),
                   plan_d_m=sam.d.tolist(),plan_t_s=sam.t.tolist(),plan_s_m=sam.s.tolist(),
                   plan_speed_mps=sam.v.tolist(),max_abs_kappa_rate=float(np.max(np.abs(sam.kappa_rate))))
    row['elapsed_s']=time.perf_counter()-start
    return row


def summarize(rows,bounds):
    usable=[r for r in rows if not r['fallback']];out={}
    for axis in ('lon','lat'):
        count=sum(r[f'score_{axis}_m']>bounds[0 if axis=='lon' else 1]+1e-12 for r in usable)
        n=len(usable);rate=count/n if n else None
        out[axis]={'exceedances':count,'n':n,'rate':rate,
                   'upper95':exact_binomial_upper(count,n) if n else None,
                   'empirical_source_gate':'PASS' if n and rate<=.05/3 else 'FAIL_OR_UNAVAILABLE'}
    return dict(attempted=len(rows),fallback_count=len(rows)-len(usable),conditional_tracking=out,
                scope='successful no-traffic cold-start D plans only; no release latency; no traffic-conditioned validation')


def main():
    p=argparse.ArgumentParser();p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--workers',type=int,default=1);p.add_argument('--pilot',action='store_true');a=p.parse_args()
    a.output_dir.mkdir(parents=True,exist_ok=True)
    hashes={str(f.relative_to(ROOT)).replace('\\','/'):hashlib.sha256(f.read_bytes()).hexdigest()
            for folder in ('src','config','tools') for f in (ROOT/folder).rglob('*')
            if f.is_file() and f.suffix in ('.py','.yaml')}
    mp=a.output_dir/'source_manifest.json'
    if mp.exists() and json.loads(mp.read_text())!=hashes:raise ValueError('source changed')
    if not mp.exists():mp.write_text(json.dumps(hashes,indent=2),encoding='utf8')
    allrows={}
    for split in (['pilot'] if a.pilot else ['calibration','validation']):
        lo,hi=D_SPLITS[split];path=a.output_dir/f'{split}.jsonl';rows=[]
        if path.exists():rows=[json.loads(s) for s in path.read_text().splitlines()]
        if [r['seed'] for r in rows]!=list(range(lo,lo+len(rows))):raise ValueError('resume seed mismatch')
        with ProcessPoolExecutor(max_workers=a.workers) as pool,path.open('a',encoding='utf8') as stream:
            for row in pool.map(one,[(s,split) for s in range(lo+len(rows),hi+1)],chunksize=1):
                stream.write(json.dumps(row,allow_nan=False)+'\n');stream.flush();rows.append(row)
                if len(rows)%10==0:print(split,len(rows),flush=True)
        allrows[split]=rows
        if split=='calibration':
            good=[r for r in rows if not r['fallback']]
            qlon,k=calibration_quantile([r['score_lon_m'] for r in good],.05/3)
            qlat,_=calibration_quantile([r['score_lat_m'] for r in good],.05/3)
            doc=dict(schema_version=1,kind='stage7_D_own_tracking',epsilon=.05,
                status='experimental_D_own_tracking_no_latency_no_traffic',
                calibration_seed_range=[lo,hi],n_attempted=len(rows),n_success=len(good),
                order_statistic=k,tracking_bound_m=[qlon,qlat],
                time_s=[0.,.02,7.],tracking_longitudinal_m=[0.,qlon,qlon],tracking_lateral_m=[0.,qlat,qlat],
                nlp_source_sha256=hashes['src/planner/nlp.py'],
                source_manifest_sha256=hashlib.sha256(mp.read_bytes()).hexdigest(),
                validation_accessed_at_fit=False,
                scope='successful cold-start no-traffic D plans; no computational latency')
            target=a.output_dir/'stage7_D_tracking.yaml'
            if target.exists() and yaml.safe_load(target.read_text())!=doc:raise ValueError('fit changed')
            if not target.exists():target.write_text(yaml.safe_dump(doc,sort_keys=False),encoding='utf8')
            print('FROZEN D bounds',qlon,qlat,flush=True)
    if a.pilot:
        report={'attempts':len(allrows['pilot']),'fallbacks':sum(r['fallback'] for r in allrows['pilot']),
                'successes':[dict(seed=r['seed'],lon_m=r.get('score_lon_m'),lat_m=r.get('score_lat_m'),
                                 elapsed_s=r['elapsed_s']) for r in allrows['pilot']]}
    else:report={s:summarize(rows,[qlon,qlat]) for s,rows in allrows.items()}
    (a.output_dir/'report.json').write_text(json.dumps(report,indent=2),encoding='utf8')
    print(json.dumps(report),flush=True)
if __name__=='__main__':main()

