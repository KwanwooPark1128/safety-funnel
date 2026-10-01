"""C2 structural profile; synthetic predicted midpoint, not a performance benchmark."""
from __future__ import annotations
import argparse,cProfile,pstats,json,hashlib
from dataclasses import replace
from pathlib import Path
from src.eval.scenarios import design_scenario,design_road
from src.funnel.stage7_residual import Stage7ResidualMargin
from src.planner.search import plan


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--output-dir',type=Path,required=True);args=ap.parse_args()
    args.output_dir.mkdir(parents=True,exist_ok=False)
    root=Path(__file__).resolve().parents[1]
    sources={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [root/'src/planner/search.py',root/'src/planner/interactions.py',root/'src/planner/gap_audit.py',root/'src/funnel/stage7_residual.py',root/'config/stage7_temporal_margin_c2.yaml']}
    road=design_road();scenario=design_scenario(0);actors=scenario.fleet('reactive').snapshot()
    policy=Stage7ResidualMargin.from_yaml(root/'config/stage7_temporal_margin_c2.yaml')
    st=scenario.start
    initial=dict(s0=st.s0,d0=st.d0,v0=st.v0,acc0=0.,v_ref=st.v_ref if st.v_ref is not None else st.v0,traffic=actors,margin_policy=policy)
    rows=[];first=None
    for position in ('initial','predicted_midpoint_3.5s'):
        if position=='initial':kwargs=initial
        else:
            sam=first.trajectory;sp=sam.candidate.speed;path=sam.candidate.path;t=3.5;s=float(sp.s_of(t))
            kwargs=dict(initial,s0=s,d0=float(path.d_of(s)),v0=float(sp.v_of(t)),acc0=float(sp.a_of(t)),dd0=float(path.slope_of(s)),ddd0=float(path.curvature_rate_of(s)),carry=(path.target_lane,max(0.,path.s_complete-s)),traffic=tuple(replace(a,s0_m=a.s0_m+a.v0_mps*t) for a in actors))
        for trace in (True,False):
            name=f'{position}_trace_{trace}';pr=cProfile.Profile();pr.enable();result=plan(road,record_gap_candidate_events=trace,**kwargs);pr.disable()
            if first is None:first=result
            pr.dump_stats(str(args.output_dir/(name+'.pstats')))
            stats=pstats.Stats(pr);funcs=[]
            for (file,line,function),(primitive,total,selftime,cumulative,callers) in stats.stats.items():
                funcs.append(dict(file=file,line=line,function=function,primitive_calls=primitive,total_calls=total,self_s=selftime,cumulative_s=cumulative))
            funcs.sort(key=lambda x:x['cumulative_s'],reverse=True)
            row=dict(case=name,scope='concurrent_host_cProfile_structural_diagnostic_only',source_sha256=sources,total_s=stats.total_tt,total_calls=stats.total_calls,primitive_calls=stats.prim_calls,top_cumulative=funcs[:45],top_self=sorted(funcs,key=lambda x:x['self_s'],reverse=True)[:30],diagnostics=result.diagnostics.as_row())
            with (args.output_dir/'summary.jsonl').open('a',encoding='utf8') as stream:stream.write(json.dumps(row,allow_nan=False)+'\n')
            print(name,stats.total_tt,[(f['function'],round(f['cumulative_s'],3),f['total_calls']) for f in funcs[:10]],flush=True)

if __name__=='__main__':main()
