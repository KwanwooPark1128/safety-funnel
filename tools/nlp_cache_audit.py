"""Deterministic cold-start equivalence of cached and rebuilt stock IPOPT graphs.

Timing here includes concurrent host work and is diagnostic, not an idle-host
benchmark. Repeated cases deliberately clear primal warm starts to isolate the
symbolic-graph cache from trajectory warm starts.
"""
from __future__ import annotations
import argparse,json,hashlib,time
from pathlib import Path
import numpy as np
from src.planner.nlp import NlpPlanner
from src.planner.nlp_cached import CachedNlpPlanner
from src.road.road import MergeRoad
from src.traffic.actors import TrafficActor
from src.funnel.margin import NoMargin,ConstantMargin


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--output',type=Path,required=True);args=ap.parse_args()
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.open('x').close()
    root=Path(__file__).resolve().parents[1]
    hashes={name:hashlib.sha256((root/name).read_bytes()).hexdigest() for name in ('src/planner/nlp.py','src/planner/nlp_cached.py')}
    planner=CachedNlpPlanner();road=MergeRoad()
    cases=[(0.,18.,18.,0.,(),NoMargin()),(2.,19.,20.,.2,(),NoMargin()),
           (0.,18.,18.,0.,(TrafficActor('front',0,40,18,4.5),TrafficActor('rear',0,-30,18,4.5)),NoMargin()),
           (2.,19.,19.,.1,(TrafficActor('front',0,30,19,5),TrafficActor('rear',0,-20,17,5)),ConstantMargin(.5))]
    for i,(s,v,ref,acc,traffic,margin) in enumerate(cases):
        planner.previous.clear()
        kwargs=dict(v_ref=ref,traffic=traffic,margin_policy=margin)
        a=NlpPlanner().plan(road,s,-3.5,v,acc,**kwargs)
        b=planner.plan(road,s,-3.5,v,acc,**kwargs)
        differences={key:float(np.max(np.abs(getattr(a.trajectory,key)-getattr(b.trajectory,key)))) for key in ('s','d','v','psi','a_lon')}
        status_equal=(a.is_fallback==b.is_fallback and a.trajectory.candidate.path.target_lane.index==b.trajectory.candidate.path.target_lane.index)
        costs=None if a.is_fallback or b.is_fallback else abs(a.diagnostics.cost.total-b.diagnostics.cost.total)
        row={'case':i,'source_sha256':hashes,'scope':'deterministic_graph_equivalence_concurrent_timing_diagnostic',
             'same_selected_status':status_equal,'max_abs_differences':differences,'cost_difference':costs,
             'passed':status_equal and max(differences.values())<.002 and (costs is None or costs<.002),
             'rebuilt':a.diagnostics.as_row(),'cached':b.diagnostics.as_row()}
        with args.output.open('a',encoding='utf8') as stream:stream.write(json.dumps(row,allow_nan=False)+'\n')
        print(i,row['passed'],differences,flush=True)
        if not row['passed']:raise SystemExit(1)

if __name__=='__main__':main()
