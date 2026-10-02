"""One preregistered fresh validation of the Stage7 C2 tolerance-rank candidate."""
import argparse,hashlib,json,sys
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import yaml
from scipy.stats import binom
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from tools.stage7_tracking_calibration import one,summarize
from src.funnel.stage7_residual import STATUS_C2
ROOT=Path(__file__).resolve().parents[1]

def main():
    p=argparse.ArgumentParser();p.add_argument('--calibration',type=Path,required=True)
    p.add_argument('--output-dir',type=Path,required=True);p.add_argument('--workers',type=int,default=1)
    a=p.parse_args();a.output_dir.mkdir(parents=True,exist_ok=True)
    rows=[json.loads(s) for s in a.calibration.read_text().splitlines()]
    if [r['seed'] for r in rows]!=list(range(8100,8500)):raise ValueError('wrong calibration')
    k=int(binom.ppf(.95,len(rows),1-.05/3))+1
    if k>len(rows):raise ValueError('insufficient tolerance sample')
    corr=[float(np.sort([r['score_'+axis+'_m'] for r in rows])[k-1]) for axis in ('lon','lat')]
    doc=yaml.safe_load((ROOT/'config/stage7_temporal_margin_cv_v2.yaml').read_text(encoding='utf8'))
    doc.update(status=STATUS_C2,correction_m=corr,calibration_order_statistic=k,
        tolerance_source_confidence=.95,validation_seed_range=[12000,12399],
        earlier_validation_exposure='8500..8899 used to select C2 method; not independent for C2',
        calibration_input_sha256=hashlib.sha256(a.calibration.read_bytes()).hexdigest(),
        rank_coverage_nominal=float(binom.cdf(k-1,len(rows),1-.05/3)))
    cp=a.output_dir/'stage7_temporal_margin_c2.yaml'
    if cp.exists() and yaml.safe_load(cp.read_text())!=doc:raise ValueError('frozen candidate changed')
    if not cp.exists():cp.write_text(yaml.safe_dump(doc,sort_keys=False),encoding='utf8')
    hashes={str(f.relative_to(ROOT)).replace('\\','/'):hashlib.sha256(f.read_bytes()).hexdigest()
            for folder in ('src','config','tools') for f in (ROOT/folder).rglob('*')
            if f.is_file() and f.suffix in ('.py','.yaml')}
    mp=a.output_dir/'source_manifest.json'
    if mp.exists() and json.loads(mp.read_text())!=hashes:raise ValueError('resume source changed')
    if not mp.exists():mp.write_text(json.dumps(hashes,indent=2),encoding='utf8')
    path=a.output_dir/'validation.jsonl';val=[]
    if path.exists():val=[json.loads(s) for s in path.read_text().splitlines()]
    if [r['seed'] for r in val]!=list(range(12000,12000+len(val))):raise ValueError('resume seeds differ')
    base=doc['base_tracking_map']
    with ProcessPoolExecutor(max_workers=a.workers) as pool,path.open('a',encoding='utf8') as out:
        for r in pool.map(one,[(s,'validation_c2',base) for s in range(12000+len(val),12400)],chunksize=1):
            out.write(json.dumps(r,allow_nan=False)+'\n');out.flush();val.append(r)
            if len(val)%25==0:print('validation_c2',len(val),flush=True)
    report=summarize(val,corr);report.update(correction_m=corr,rank=k,calibration_reused=True,
        prior_validation_used_for_method_selection=True,status=STATUS_C2)
    (a.output_dir/'report.json').write_text(json.dumps(report,indent=2),encoding='utf8')
    print(json.dumps(report['variants']['new_temporal']),flush=True)
if __name__=='__main__':main()
