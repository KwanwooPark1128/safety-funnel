"""Small diagnostic run with immediate per-plan persistence (not a timing benchmark)."""
from __future__ import annotations
import argparse
import json
import time
from pathlib import Path
from src.planner.nlp import NlpPlanner
from src.sim.loop import run, LoopConfig, Start
from src.sim.latency import LatencyModel
from src.road.road import MergeRoad


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--t-max',type=float,default=1.)
    args=ap.parse_args()
    if args.output.exists(): raise FileExistsError(args.output)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    original=NlpPlanner.plan
    count=0
    def wrapped(self,*a,**kw):
        nonlocal count
        before=time.perf_counter();result=original(self,*a,**kw);count+=1
        record={'plan':count,'s0':kw.get('s0'),'d0':kw.get('d0'),
                'wall_s':time.perf_counter()-before,**result.diagnostics.as_row()}
        with args.output.open('a',encoding='utf8') as stream:
            stream.write(json.dumps(record,allow_nan=False)+'\n')
        print(count,record['wall_s'],result.is_fallback,
              [(x.get('solver_status'),x.get('iterations')) for x in result.diagnostics.nlp_attempts],flush=True)
        return result
    NlpPlanner.plan=wrapped
    try:
        log=run(MergeRoad(),Start(0,-3.5,18),LoopConfig(planner_method='nlp',latency=LatencyModel(mode='zero'),t_max=args.t_max))
        summary=log.summary()
        args.output.with_suffix('.summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False),encoding='utf8')
        print(json.dumps(summary,allow_nan=False))
    finally:
        NlpPlanner.plan=original

if __name__=='__main__': main()
