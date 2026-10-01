"""Paired design-only summaries; failures, missing pairs and ties are explicit."""
from pathlib import Path
import argparse
import collections
import hashlib
import json
import numpy as np
from scipy.stats import binomtest

PAIRS = (('A','B'),('B','C'),('C','D'))
SEEDS = (0,3,17,30,33,69,82,145,157,174,211,245)
LEGACY_D_NLP_SHA256 = '732e4e7f0e6fd7e34e80847af30d2aa92864cab982279296400efdace0cb99ca'


def contacts(rows):
    ego = [bool(r['collision_observed']) for r in rows]
    background = [bool(r.get('background_collision', False)) or
                  r['outcome'] in ('traffic_collision', 'invalid_background_collision') for r in rows]
    return {'ego_contact_cases': sum(ego), 'background_contact_cases': sum(background),
            'any_contact_cases': sum(a or b for a, b in zip(ego, background)),
            'contact_count_scope': 'cases with observed contact, not distinct contact events; no fault attribution'}


def contract_status(a, b):
    ca, cb = a.get('common_evaluation_contract'), b.get('common_evaluation_contract')
    if ca is None or cb is None:
        return 'manual_provenance_review_required'
    if ca != cb:
        raise ValueError('common evaluation contract differs between paired arms')
    return 'declared_common_settings_verified_source_semantics_require_review'


def success(row):
    return row['outcome']=='merged' and not row['void'] and not row['collision_observed']


def paired(a,b):
    if a['initial_state_sha256'] != b['initial_state_sha256']:
        raise ValueError('initial state differs between paired arms')
    if a['t_max_config_s'] != b['t_max_config_s'] or a['latency_model_status'] != b['latency_model_status']:
        raise ValueError('horizon/latency regime differs')
    contract_status(a, b)
    return int(success(b))-int(success(a))


def summarize(rows, selected_b, expected_seeds=SEEDS):
    indexed = {}
    for row in rows:
        if row['seed'] not in expected_seeds:
            continue
        if row['arm']=='B' and row['margin_constant_m']!=selected_b:
            continue
        key=(row['seed'],row['mode'],row['arm'])
        if key in indexed:
            raise ValueError(f'duplicate pair key {key}; separate model variants/files')
        indexed[key]=row
    groups={}
    for mode in ('reactive','non_reactive'):
        for arm in ('A','B','C','D'):
            group=[r for (s,m,a),r in indexed.items() if m==mode and a==arm]
            groups[f'{mode}_{arm}']={
                'n':len(group),'expected_n':len(expected_seeds),
                'status':'OBSERVED_DESIGN' if group else 'NOT_EVALUATED',
                'outcomes':dict(collections.Counter(r['outcome'] for r in group)),
                'successful_valid_merges':sum(success(r) for r in group),
                **contacts(group),
                'void':sum(r['void'] for r in group),
                'fault_attribution':'NOT_EVALUATED','RSS':'NOT_EVALUATED',
                'source_signatures':sorted({r['run_signature'] for r in group}),
                'missing_seeds':[s for s in expected_seeds if (s,mode,arm) not in indexed],
                'completion_time_penalized_mean_s':float(np.mean([
                    r['t_end'] if success(r) else r['t_max_config_s'] for r in group])) if group else None,
            }
    comparisons=[]
    for mode in ('reactive','non_reactive'):
        for a,b in PAIRS:
            seeds=[s for s in expected_seeds if (s,mode,a) in indexed and (s,mode,b) in indexed]
            diff=np.array([paired(indexed[s,mode,a],indexed[s,mode,b]) for s in seeds])
            wins,losses=int(np.sum(diff>0)),int(np.sum(diff<0))
            p=(float(binomtest(wins,wins+losses,.5).pvalue) if wins+losses else 1.) if len(diff) else None
            interval=None
            if len(diff):
                rng=np.random.default_rng(20261001)
                samples=diff[rng.integers(0,len(diff),size=(10000,len(diff)))].mean(axis=1)
                interval=np.quantile(samples,[.025,.975]).tolist()
            comparisons.append({'mode':mode,'pair':[a,b],'paired_n':len(seeds),
                'paired_contract_status': ('NOT_EVALUATED' if not seeds else
                    'manual_provenance_review_required' if any(contract_status(indexed[s,mode,a],indexed[s,mode,b]) == 'manual_provenance_review_required' for s in seeds)
                    else 'declared_common_settings_verified_source_semantics_require_review'),
                'manual_provenance_review_seeds': [s for s in seeds if contract_status(indexed[s,mode,a],indexed[s,mode,b]) == 'manual_provenance_review_required'],
                'b_wins':wins,'a_wins':losses,'ties':int(np.sum(diff==0)),
                'merge_rate_difference_b_minus_a':float(diff.mean()) if len(diff) else None,
                'descriptive_seed_bootstrap95':interval,
                'mcnemar_exact_p':p,'missing_pair_seeds':[s for s in expected_seeds if s not in seeds]})
    for item in comparisons:
        item['holm_p_six_primary_mode_pairs']=None
    order=sorted([i for i in range(len(comparisons)) if comparisons[i]['mcnemar_exact_p'] is not None],
                 key=lambda i:comparisons[i]['mcnemar_exact_p'])
    running=0.
    for rank,index in enumerate(order):
        running=max(running,min(1.,comparisons[index]['mcnemar_exact_p']*(len(comparisons)-rank)))
        comparisons[index]['holm_p_six_primary_mode_pairs']=running
    d_rows = [r for r in indexed.values() if r['arm'] == 'D']
    d_sources = sorted({r.get('input_sha256', {}).get('src/planner/nlp.py', 'unavailable') for r in d_rows})
    return {'scope':'exploratory designated design seeds; not held-out or real-world population inference',
        'd_checker_provenance': {'nlp_source_sha256': d_sources,
            'legacy_checker_rows': sum(r.get('input_sha256', {}).get('src/planner/nlp.py') == LEGACY_D_NLP_SHA256 for r in d_rows),
            'scope': 'frozen comparison rows retain their own checker version; historical rows are not revalidated by the strengthened checker; AST generation identity is not closed-loop identity'},
        'uncertainty_scope':'descriptive resampling of synthetic design seeds; selection/model bias remain; a zero-width all-tie bootstrap interval does not establish equivalence',
        'selected_b_margin_m':selected_b,'groups':groups,'paired_comparisons':comparisons,
        'timing':'concurrent wall times not benchmarked here; use isolated timing report',
        'model_comparison_limitations':['D front-bumper road-drop versus grid CoG approximation',
            'C feature-conditioned versus D global tracking margins',
            'D piecewise-control jerk uses fixed .02s output convention',
            'different frozen source snapshots require semantic provenance review']}


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--input',nargs='+',type=Path,required=True)
    ap.add_argument('--selection',type=Path,required=True)
    ap.add_argument('--output',type=Path,required=True)
    args=ap.parse_args()
    selection=json.loads(args.selection.read_text(encoding='utf-8'))
    rows=[json.loads(line) for p in args.input for line in p.read_text(encoding='utf-8').splitlines()]
    report=summarize(rows,selection['selected_margin_m'])
    report['source_files']={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in [*args.input,args.selection]}
    with args.output.open('x',encoding='utf-8') as stream:
        json.dump(report,stream,indent=2,allow_nan=False)
    print(json.dumps({'output':str(args.output),'groups':report['groups']}))


if __name__=='__main__':
    main()
