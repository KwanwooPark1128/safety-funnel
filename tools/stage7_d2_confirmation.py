"""Fixed D2 model, separately preregistered 1600-case confirmation; no refit."""
import argparse,hashlib,json,sys,platform
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from tools.stage7_d_tracking import one,summarize
ROOT=Path(__file__).resolve().parents[1]

def main():
 p=argparse.ArgumentParser();p.add_argument('--map',type=Path,required=True)
 p.add_argument('--output-dir',type=Path,required=True);p.add_argument('--workers',type=int,choices=[1,2],default=2)
 a=p.parse_args();a.output_dir.mkdir(parents=True,exist_ok=True)
 raw=a.map.read_bytes();d=yaml.safe_load(raw)
 if d.get('order_statistic')!=398 or d.get('validation_seed_range')!=[10000,10399]:raise ValueError('requires frozenD2map')
 source_sha=hashlib.sha256((ROOT/'src/planner/nlp.py').read_bytes()).hexdigest()
 if source_sha!=d['nlp_source_sha256']:raise ValueError('sourcechangedfromD2')
 hashes={str(f.relative_to(ROOT)).replace('\\','/'):hashlib.sha256(f.read_bytes()).hexdigest()
  for folder in ('src','config','tools') for f in (ROOT/folder).rglob('*') if f.is_file() and f.suffix in ('.py','.yaml')}
 provenance={'source_sha256':hashes,'map_sha256':hashlib.sha256(raw).hexdigest(),'seeds':[14000,15599],'n':1600,'model_fixed':True,'python':platform.python_version(),'python_executable':sys.executable,'argv':sys.argv,'workers':a.workers,'timing_scope':'concurrent_not_isolated'}
 mp=a.output_dir/'provenance.json'
 if mp.exists() and json.loads(mp.read_text())!=provenance:raise ValueError('resumeinputs changed')
 if not mp.exists():mp.write_text(json.dumps(provenance,indent=2),encoding='utf8')
 path=a.output_dir/'confirmation.jsonl';rows=[]
 if path.exists():rows=[json.loads(s) for s in path.read_text().splitlines()]
 if [r['seed'] for r in rows]!=list(range(14000,14000+len(rows))):raise ValueError('resume seed prefix differs')
 with ProcessPoolExecutor(max_workers=a.workers) as pool,path.open('a',encoding='utf8') as out:
  for row in pool.map(one,[(s,'confirmation_d2') for s in range(14000+len(rows),15600)],chunksize=1):
   out.write(json.dumps(row,allow_nan=False)+'\n');out.flush();rows.append(row)
   if len(rows)%50==0:print('confirmation_d2',len(rows),'of1600',flush=True)
 if hashlib.sha256(a.map.read_bytes()).hexdigest()!=provenance['map_sha256']:raise ValueError('mapchangedmidrun')
 result=summarize(rows,d['tracking_bound_m']);result.update(seed_range=[14000,15599],block='independent1600_only',
  previous400_not_pooled=True,fixed_model=True,tracking_bound_m=d['tracking_bound_m'],completed=len(rows)==1600)
 for x in result['conditional_tracking'].values():x['confidence_source_gate']='PASS' if x['upper95']<=.05/3 else 'INCONCLUSIVE_OR_FAIL'
 (a.output_dir/'report.json').write_text(json.dumps(result,indent=2),encoding='utf8')
 print(json.dumps(result),flush=True)
if __name__=='__main__':main()
