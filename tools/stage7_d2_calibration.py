"""D2 tolerance calibration using preserved D1 data and a fresh validation split."""
import argparse,hashlib,json,sys
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import yaml
from scipy.stats import binom
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from tools.stage7_d_tracking import one,summarize
ROOT=Path(__file__).resolve().parents[1]

def main():
 p=argparse.ArgumentParser();p.add_argument('--calibration-dir',type=Path,required=True)
 p.add_argument('--output-dir',type=Path,required=True);p.add_argument('--workers',type=int,default=1)
 a=p.parse_args();a.output_dir.mkdir(parents=True,exist_ok=True)
 rows=[json.loads(s) for s in (a.calibration_dir/'calibration.jsonl').read_text().splitlines()]
 if [r['seed'] for r in rows]!=list(range(9100,9500)):raise ValueError('wrong Dcalibration')
 good=[r for r in rows if not r['fallback']];k=int(binom.ppf(.95,len(good),1-.05/3))+1
 if k>len(good):raise ValueError('insufficienttolerancesample')
 bound=[float(np.sort([r['score_'+axis+'_m'] for r in good])[k-1]) for axis in ('lon','lat')]
 doc=yaml.safe_load((a.calibration_dir/'stage7_D_tracking.yaml').read_text())
 current=hashlib.sha256((ROOT/'src/planner/nlp.py').read_bytes()).hexdigest()
 if current!=doc['nlp_source_sha256']:raise ValueError('NLP changed from calibration')
 doc.update(tracking_bound_m=bound,order_statistic=k,tracking_longitudinal_m=[0.,bound[0],bound[0]],
  tracking_lateral_m=[0.,bound[1],bound[1]],tolerance_source_confidence=.95,
  validation_seed_range=[10000,10399],prior_validation_exposure='9500..9899 used for D2 selection',
  calibration_input_sha256=hashlib.sha256((a.calibration_dir/'calibration.jsonl').read_bytes()).hexdigest())
 fp=a.output_dir/'stage7_D_tracking_d2.yaml'
 if fp.exists() and yaml.safe_load(fp.read_text())!=doc:raise ValueError('frozen D2 changed')
 if not fp.exists():fp.write_text(yaml.safe_dump(doc,sort_keys=False),encoding='utf8')
 hashes={str(f.relative_to(ROOT)).replace('\\','/'):hashlib.sha256(f.read_bytes()).hexdigest()
  for folder in ('src','config','tools') for f in (ROOT/folder).rglob('*') if f.is_file() and f.suffix in ('.py','.yaml')}
 mp=a.output_dir/'source_manifest.json'
 if mp.exists() and json.loads(mp.read_text())!=hashes:raise ValueError('resume source changed')
 if not mp.exists():mp.write_text(json.dumps(hashes,indent=2),encoding='utf8')
 path=a.output_dir/'validation.jsonl';val=[]
 if path.exists():val=[json.loads(s) for s in path.read_text().splitlines()]
 if [r['seed'] for r in val]!=list(range(10000,10000+len(val))):raise ValueError('resume seeds differ')
 with ProcessPoolExecutor(max_workers=a.workers) as pool,path.open('a',encoding='utf8') as out:
  for row in pool.map(one,[(s,'validation_d2') for s in range(10000+len(val),10400)],chunksize=1):
   out.write(json.dumps(row,allow_nan=False)+'\n');out.flush();val.append(row)
   if len(val)%25==0:print('validation_d2',len(val),flush=True)
 report=summarize(val,bound);report.update(tracking_bound_m=bound,rank=k,prior_validation_used_for_method_selection=True)
 (a.output_dir/'report.json').write_text(json.dumps(report,indent=2),encoding='utf8')
 print(json.dumps(report),flush=True)
if __name__=='__main__':main()
