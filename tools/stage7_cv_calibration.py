"""New-recording CV residual-shape calibration; summaries only are portable."""
from __future__ import annotations
import argparse,json,hashlib,sys,time
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from tools.exid_prediction_split import (_recording_meta,_target_lanelets,_errors_from_columns,RecordingErrors)
from zipfile import ZipFile
from src.funnel.stage7_residual import calibration_quantile
CAL=[0,5,20,25,40,45,53,55,61,65,73,75,78,80]
VAL=[1,6,21,26,41,46,56,57,62,66,76,77,81,82]
ROOT=Path(__file__).resolve().parents[1]


def process_recording(job):
    zip_path,recording=job
    with ZipFile(zip_path) as archive:
        meta=_recording_meta(archive,recording)
        location=int(meta['locationId'])
        targets=_target_lanelets(archive,location)
        with archive.open(f'data/{recording:02d}_tracks.csv') as stream:
            data=np.loadtxt(stream,delimiter=',',skiprows=1,usecols=(1,13,17,20),ndmin=2,
                converters={20:lambda value:float(value) if value.strip() else -1.})
    errors=_errors_from_columns(data[:,0].astype(np.int64),data[:,3].astype(np.int64),
        data[:,1],data[:,2],fps=float(meta['frameRate']),target_lanelets=targets)
    return RecordingErrors(recording,location,errors)


def metrics(records,bound):
    errors=np.concatenate([r[1] for r in records]); events=errors>bound
    by=[]
    for rid,e,loc in records:
        hit=e>bound
        by.append(dict(recording=rid,location=loc,n=len(e),pointwise_count=hit.sum(0).tolist(),
                       pointwise_rate=hit.mean(0).tolist(),any_count=int(hit.any(1).sum()),
                       any_rate=float(hit.any(1).mean())))
    return dict(n=len(errors),pointwise_count=events.sum(0).tolist(),pointwise_rate=events.mean(0).tolist(),
                any_count=int(events.any(1).sum()),any_rate=float(events.any(1).mean()),
                recording_macro_pointwise_rate=np.mean([r['pointwise_rate'] for r in by],0).tolist(),
                recording_macro_any_rate=float(np.mean([r['any_rate'] for r in by])),by_recording=by,
                empirical_source_pointwise_gate='PASS' if events.mean(0).max()<=.05/3 else 'FAIL',
                empirical_source_any_horizon_gate='PASS' if events.any(1).mean()<=.05/3 else 'FAIL',
                team_S5_5pct_pointwise_descriptive_gate='PASS' if events.mean(0).max()<=.05 else 'FAIL')


def main():
    p=argparse.ArgumentParser();p.add_argument('--zip',type=Path,required=True)
    p.add_argument('--output-dir',type=Path,required=True);p.add_argument('--workers',type=int,default=1)
    a=p.parse_args();a.output_dir.mkdir(parents=True,exist_ok=True)
    cache=a.output_dir/'LOCAL_ONLY_error_cache';cache.mkdir(exist_ok=True)
    spec={'calibration':CAL,'validation':VAL,'extractor_sha256':hashlib.sha256((ROOT/'tools/exid_prediction_split.py').read_bytes()).hexdigest(),
          'cli_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
          'zip_path':str(a.zip.resolve()),'zip_bytes':a.zip.stat().st_size,
          'zip_mtime_ns':a.zip.stat().st_mtime_ns}
    mf=a.output_dir/'provenance.json'
    if mf.exists() and json.loads(mf.read_text())!=spec:raise ValueError('resume provenance differs')
    if not mf.exists():mf.write_text(json.dumps(spec,indent=2),encoding='utf8')
    old=yaml.safe_load((ROOT/'config/prediction_cv_stage5.yaml').read_text(encoding='utf8'))
    bound=np.array(next(r['prediction_cv_m'] for r in old['rows'] if r['epsilon']==.05))[1:]
    if np.any(bound<=0):raise ValueError('nonpositive base bound')
    output={};frozen=None
    for split,ids in [('calibration',CAL),('validation',VAL)]:
        missing=[r for r in ids if not (cache/f'{r:02d}.npz').exists()]
        with ProcessPoolExecutor(max_workers=a.workers) as pool:
            for r in pool.map(process_recording,[(str(a.zip),i) for i in missing],chunksize=1):
                if not len(r.absolute_error_m):raise ValueError(f'no eligible starts:{r.recording_id}')
                np.savez_compressed(cache/f'{r.recording_id:02d}.npz',error=r.absolute_error_m,location=r.location_id)
                print(split,r.recording_id,len(r.absolute_error_m),flush=True)
        records=[]
        for rid in ids:
            with np.load(cache/f'{rid:02d}.npz') as z:records.append((rid,z['error'],int(z['location'])))
        if split=='calibration':
            scores=np.max(np.concatenate([r[1] for r in records])/bound,axis=1)
            q,k=calibration_quantile(scores,.05/3);scale=max(1.,q)
            frozen=dict(schema_version=1,kind='stage7_cv_max_horizon_scale',epsilon=.05,
                status='experimental_new_recording_validation_not_probability_guarantee',
                calibration_recordings=CAL,validation_recordings=VAL,
                calibration_starts=len(scores),order_statistic=k,scale=scale,
                time_s=list(map(float,range(8))),prediction_cv_m=[0.]+(bound*scale).tolist(),
                base_prediction_sha256=hashlib.sha256((ROOT/'config/prediction_cv_stage5.yaml').read_bytes()).hexdigest(),
                validation_errors_accessed_at_fit=False,
                provenance_sha256=hashlib.sha256(mf.read_bytes()).hexdigest())
            fp=a.output_dir/'prediction_cv_stage7.yaml'
            if fp.exists() and yaml.safe_load(fp.read_text())!=frozen:raise ValueError('fit changed')
            if not fp.exists():fp.write_text(yaml.safe_dump(frozen,sort_keys=False),encoding='utf8')
            print('FROZEN scale',scale,flush=True)
        output[split]={'old':metrics(records,bound),'new':metrics(records,bound*scale)}
    output['limits']=['Correlated overlapping starts: descriptive rates only',
       'New prediction recordings, previously used in marginal summaries',
       'No whole-traffic or collision coverage claim','No validation tuning']
    output['scale']=scale
    (a.output_dir/'report.json').write_text(json.dumps(output,indent=2,allow_nan=False),encoding='utf8')
    print(json.dumps({s:{v:output[s][v]['pointwise_rate'] for v in ('old','new')} for s in ('calibration','validation')}),flush=True)
if __name__=='__main__':main()
