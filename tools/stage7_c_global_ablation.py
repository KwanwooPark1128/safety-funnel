"""Common-global C tracking family ablation; preserve primary C2 unchanged."""
import argparse,hashlib,json,sys
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import yaml
from scipy.stats import binom
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from tools.stage7_tracking_calibration import one
from src.funnel.stage7_residual import correction_weight
from src.funnel.validate import exact_binomial_upper
ROOT=Path(__file__).resolve().parents[1]

def score(r,key):
 w=correction_weight(r['t_s']);active=w>0
 return float(np.max(np.abs(np.asarray(r[key])[active])/w[active]))

def main():
 p=argparse.ArgumentParser();p.add_argument('--calibration',type=Path,required=True)
 p.add_argument('--output-dir',type=Path,required=True);p.add_argument('--workers',type=int,default=1)
 a=p.parse_args();a.output_dir.mkdir(parents=True,exist_ok=True)
 rows=[json.loads(s) for s in a.calibration.read_text().splitlines()]
 if [r['seed'] for r in rows]!=list(range(8100,8500)):raise ValueError('wrong calibration')
 k=int(binom.ppf(.95,400,1-.05/3))+1
 bound=[float(np.sort([score(r,key) for r in rows])[k-1]) for key in ('signed_lon_m','signed_temporal_lat_m')]
 features={key:{'min':min(r['features'][key] for r in rows),'max':max(r['features'][key] for r in rows)} for key in rows[0]['features']}
 doc=dict(schema_version=1,kind='stage7_C_global_tracking',epsilon=.05,status='experimental_ablation_global_tracking_no_computational_latency',
  calibration_seed_range=[8100,8499],n=400,order_statistic=k,tracking_bound_m=bound,feature_support=features,
  validation_seed_range=[13000,13399],selection='diagnostic_only_main_C2_unchanged',
  calibration_sha256=hashlib.sha256(a.calibration.read_bytes()).hexdigest())
 fp=a.output_dir/'stage7_C_global_tracking.yaml'
 if fp.exists() and yaml.safe_load(fp.read_text())!=doc:raise ValueError('frozenablationchanged')
 if not fp.exists():fp.write_text(yaml.safe_dump(doc,sort_keys=False),encoding='utf8')
 hashes={str(f.relative_to(ROOT)).replace('\\','/'):hashlib.sha256(f.read_bytes()).hexdigest() for folder in ('src','config','tools') for f in (ROOT/folder).rglob('*') if f.is_file() and f.suffix in ('.py','.yaml')}
 mp=a.output_dir/'source_manifest.json'
 if mp.exists() and json.loads(mp.read_text())!=hashes:raise ValueError('resumesourcediffers')
 if not mp.exists():mp.write_text(json.dumps(hashes,indent=2),encoding='utf8')
 base=yaml.safe_load((ROOT/'config/funnel_map.yaml').read_text(encoding='utf8'))
 path=a.output_dir/'validation.jsonl';val=[]
 if path.exists():val=[json.loads(s) for s in path.read_text().splitlines()]
 if [r['seed'] for r in val]!=list(range(13000,13000+len(val))):raise ValueError('resumeseedsdiffer')
 with ProcessPoolExecutor(max_workers=a.workers) as pool,path.open('a',encoding='utf8') as out:
  for row in pool.map(one,[(s,'validation_global',base) for s in range(13000+len(val),13400)],chunksize=1):
   out.write(json.dumps(row,allow_nan=False)+'\n');out.flush();val.append(row)
   if len(val)%25==0:print('validation_global',len(val),flush=True)
 report={'n':400,'tracking_bound_m':bound,'selection':'diagnostic_not_main_model_selection','axes':{}}
 for axis,key,j in [('longitudinal','signed_lon_m',0),('lateral','signed_temporal_lat_m',1)]:
  count=sum(score(r,key)>bound[j]+1e-12 for r in val)
  report['axes'][axis]={'count':count,'n':400,'rate':count/400,'upper95':exact_binomial_upper(count,400),
   'empirical_source_gate':'PASS' if count/400<=.05/3 else 'FAIL'}
 (a.output_dir/'report.json').write_text(json.dumps(report,indent=2),encoding='utf8')
 print(json.dumps(report),flush=True)
if __name__=='__main__':main()
