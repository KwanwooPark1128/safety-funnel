"""Run the frozen Stage7 independent temporal-error calibration and validation."""
from __future__ import annotations
import argparse, hashlib, json, platform, sys, time
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from src.funnel.stage7_residual import (sample_case, temporal_errors, residual_score,
    calibration_quantile, correction_weight, SPLITS, STATUS)
from src.funnel.characterise import track_plan
from src.funnel.fit import evaluate_tracking_bounds, plan_features
from src.funnel.validate import exact_binomial_upper
ROOT=Path(__file__).resolve().parents[1]


def one(job):
    seed,split,base=job
    start=time.perf_counter()
    case=sample_case(seed,split)
    dev=track_plan(case.road,case.sampled,case.noise,seed)
    lon,lat=temporal_errors(case.sampled,dev)
    bound=evaluate_tracking_bounds(base,.05,case.sampled,dev.t)
    return dict(seed=seed,split=split,noise=case.noise_name,v0_mps=case.v0_mps,
        transition_s=case.transition_s,speed_offset_mps=case.speed_offset_mps,
        features=plan_features(case.sampled),out_of_support=bound.out_of_support,
        out_of_support_features=list(bound.out_of_support_features),
        t_s=dev.t.tolist(),signed_lon_m=lon.tolist(),signed_temporal_lat_m=lat.tolist(),
        signed_geometric_lat_m=dev.e_lat.tolist(),base_lon_m=bound.longitudinal_m.tolist(),
        base_lat_m=bound.lateral_m.tolist(),score_lon_m=residual_score(lon,bound.longitudinal_m,dev.t),
        score_lat_m=residual_score(lat,bound.lateral_m,dev.t),elapsed_s=time.perf_counter()-start)


def stats(events):
    n=len(events); k=int(np.count_nonzero(events)); u=exact_binomial_upper(k,n)
    return dict(n=n,exceedances=k,rate=k/n,one_sided_95_upper=u,
                empirical_source_gate='PASS' if k/n<=.05/3 else 'FAIL',
                confidence_source_gate='PASS' if u<=.05/3 else 'INCONCLUSIVE_OR_FAIL',
                team_S5_5pct_descriptive_gate='PASS' if k/n<=.05 else 'FAIL')


def summarize(rows,corr):
    variants={name:{axis:[] for axis in ('longitudinal','lateral','either')}
              for name in ('old_geometric','old_temporal','new_temporal')}
    integer={name:{axis:[] for axis in ('longitudinal','lateral')}
             for name in variants}
    for r in rows:
        t=np.array(r['t_s']); lon=np.abs(r['signed_lon_m']); lat=np.abs(r['signed_temporal_lat_m'])
        geom=np.abs(r['signed_geometric_lat_m']); b0=np.array(r['base_lon_m']); b1=np.array(r['base_lat_m'])
        w=correction_weight(t); ix=[int(np.argmin(np.abs(t-h))) for h in range(1,8)]
        for name,e0,e1,q0,q1 in (
            ('old_geometric',lon,geom,b0,b1),('old_temporal',lon,lat,b0,b1),
            ('new_temporal',lon,lat,b0+w*corr[0],b1+w*corr[1])):
            a=e0>q0+1e-12; b=e1>q1+1e-12
            variants[name]['longitudinal'].append(bool(a.any()))
            variants[name]['lateral'].append(bool(b.any()))
            variants[name]['either'].append(bool((a|b).any()))
            integer[name]['longitudinal'].append(a[ix].tolist())
            integer[name]['lateral'].append(b[ix].tolist())
    report={name:{'any_tracker_sample':{axis:stats(e) for axis,e in axes.items()},
                  'integer_times':{axis:[stats(np.array(integer[name][axis])[:,j]) for j in range(7)]
                                   for axis in ('longitudinal','lateral')}} for name,axes in variants.items()}
    # Either is explicitly a two-source endpoint; do not apply per-source gate.
    for item in report.values():
        e=item['any_tracker_sample']['either']; e['nominal_target']=2*.05/3
        e.pop('empirical_source_gate'); e.pop('confidence_source_gate')
        e['empirical_two_source_gate']='PASS' if e['rate']<=2*.05/3 else 'FAIL'
    strata={}
    for kind, labels in [('noise',['small','large']),('out_of_support',[False,True])]:
        strata[kind]={}
        for label in labels:
            ids=[i for i,r in enumerate(rows) if r[kind]==label]
            strata[kind][str(label)]={'n':len(ids),'new_temporal_any':{
                axis:int(sum(variants['new_temporal'][axis][i] for i in ids))
                for axis in ('longitudinal','lateral','either')}}
    return dict(variants=report,strata=strata,n=len(rows),
        limits=['No computational release latency','No replanning or traffic',
                'Tracker samples only; not continuous-time guarantee',
                'Confidence intervals per endpoint, not simultaneous across reported endpoints'])


def main():
    p=argparse.ArgumentParser();p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--workers',type=int,default=1); a=p.parse_args()
    a.output_dir.mkdir(parents=True,exist_ok=True)
    manifest={str(f.relative_to(ROOT)).replace('\\','/'):hashlib.sha256(f.read_bytes()).hexdigest()
              for folder in ('src','config','tools') for f in (ROOT/folder).rglob('*')
              if f.is_file() and f.suffix in ('.py','.yaml')}
    mp=a.output_dir/'source_manifest.json'
    if mp.exists() and json.loads(mp.read_text())!=manifest: raise ValueError('resume source differs')
    if not mp.exists():mp.write_text(json.dumps(manifest,indent=2),encoding='utf8')
    base=yaml.safe_load((ROOT/'config/funnel_map.yaml').read_text(encoding='utf8'))
    allrows={}
    for split in ('calibration','validation'):
        path=a.output_dir/f'{split}.jsonl'; rows=[]
        if path.exists():rows=[json.loads(s) for s in path.read_text(encoding='utf8').splitlines()]
        lo,hi=SPLITS[split]
        if [r['seed'] for r in rows]!=list(range(lo,lo+len(rows))) or any(r['split']!=split for r in rows):
            raise ValueError('resume split differs')
        jobs=[(s,split,base) for s in range(lo+len(rows),hi+1)]
        with ProcessPoolExecutor(max_workers=a.workers) as pool, path.open('a',encoding='utf8') as out:
            for row in pool.map(one,jobs,chunksize=1):
                out.write(json.dumps(row,allow_nan=False)+'\n');out.flush();rows.append(row)
                if len(rows)%25==0:print(split,len(rows),flush=True)
        allrows[split]=rows
        if split=='calibration':
            qlon,k=calibration_quantile([r['score_lon_m'] for r in rows],.05/3)
            qlat,_=calibration_quantile([r['score_lat_m'] for r in rows],.05/3)
            pred=yaml.safe_load((ROOT/'config/prediction_cv_stage5.yaml').read_text(encoding='utf8'))
            cv=next(r['prediction_cv_m'] for r in pred['rows'] if r['epsilon']==.05)
            doc=dict(schema_version=1,kind='stage7_temporal_residual',status=STATUS,
                epsilon=.05,source_alpha=.05/3,calibration_seed_range=[lo,hi],calibration_n=len(rows),
                calibration_order_statistic=k,correction_m=[qlon,qlat],base_tracking_map=base,
                prediction_cv_m=cv,computational_latency_s=0,validation_seeds_accessed_at_fit=False,
                source_manifest_sha256=hashlib.sha256(mp.read_bytes()).hexdigest(),
                temporal_error_definition='d_actual(t)-d_plan(t); s_actual(t)-s_plan(t)',
                time_scope='max residual over 0.02s tracker samples over7s; no continuous guarantee')
            cp=a.output_dir/'stage7_temporal_margin.yaml'
            if cp.exists() and yaml.safe_load(cp.read_text(encoding='utf8'))!=doc:raise ValueError('frozen fit differs')
            if not cp.exists():cp.write_text(yaml.safe_dump(doc,sort_keys=False),encoding='utf8')
            print('FROZEN correction',qlon,qlat,'k',k,flush=True)
    report=dict(python=platform.python_version(),workers=a.workers,status=STATUS,
                calibration=summarize(allrows['calibration'],[qlon,qlat]),
                validation=summarize(allrows['validation'],[qlon,qlat]),
                correction_m=[qlon,qlat])
    (a.output_dir/'report.json').write_text(json.dumps(report,indent=2,allow_nan=False),encoding='utf8')
    print(json.dumps({'correction_m':[qlon,qlat],'validation':report['validation']['variants']}),flush=True)

if __name__=='__main__':main()
