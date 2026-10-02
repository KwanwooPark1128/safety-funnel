"""Describe fixed delay/noise cases without treating correlated frames as trials."""
import argparse
import collections
import hashlib
import json
from pathlib import Path


def prefix_group(trace):
    if trace is None:
        return {'status': 'NOT_EVALUATED', 'reason': 'tracking_coverage_trace_not_stored',
                'observed_frames': None, 'bound_available_frames': None, 'plans_with_bound': None,
                'longitudinal_exceeded_frames': None, 'lateral_exceeded_frames': None,
                'either_exceeded_frames': None, 'plans_with_either_exceedance': None,
                'maximum_absolute_longitudinal_error_m': None, 'maximum_absolute_lateral_error_m': None}
    valid = [r for r in trace if r.get('tracking_longitudinal_bound_m') is not None]
    return {
        'status': 'OBSERVED_PREFIX_DIAGNOSTIC' if trace else 'EMPTY_OBSERVED_SUBSET',
        'observed_frames': len(trace), 'bound_available_frames': len(valid),
        'plans_with_bound': len({r['plan_id'] for r in valid}),
        'longitudinal_exceeded_frames': sum(r['longitudinal_exceeded'] for r in valid) if valid else None,
        'lateral_exceeded_frames': sum(r['lateral_exceeded'] for r in valid) if valid else None,
        'either_exceeded_frames': sum(r['longitudinal_exceeded'] or r['lateral_exceeded'] for r in valid) if valid else None,
        'plans_with_either_exceedance': len({r['plan_id'] for r in valid if r['longitudinal_exceeded'] or r['lateral_exceeded']}) if valid else None,
        'maximum_absolute_longitudinal_error_m': max((abs(r['longitudinal_temporal_error_m']) for r in valid), default=None),
        'maximum_absolute_lateral_error_m': max((abs(r['lateral_temporal_error_m']) for r in valid), default=None),
    }


def summarize(rows):
    keys = [r['stress_id'] for r in rows]
    if len(keys) != len(set(keys)):
        raise ValueError('duplicate stress cases')
    cases = []
    for r in rows:
        trace = r.get('tracking_coverage_trace')
        cases.append({
            'stress_id': r['stress_id'], 'seed': r['seed'], 'arm': r['arm'],
            'delay_s': r['imposed_delay_s'], 'noise': r['noise_label'],
            'outcome': r['outcome'], 't_end_s': r['t_end'],
            'ego_contact_observed': r['collision_observed'],
            'background_contact_observed': bool(r.get('background_collision', False)) or r['outcome'] in ('traffic_collision', 'invalid_background_collision'), 'void': r['void'],
            'all_prefixes': prefix_group(trace),
            'plan_age_zero': prefix_group(None if trace is None else [x for x in trace if abs(x['plan_age_s']) < 1e-9]),
            'positive_plan_age': prefix_group(None if trace is None else [x for x in trace if x['plan_age_s'] > 1e-9]),
            'fallback_prefixes': prefix_group(None if trace is None else [x for x in trace if x['fallback']]),
            'actual_constraints': r.get('actual_constraint_audit', {'status': 'NOT_EVALUATED', 'reason': 'actual plant truth not stored by this frozen runner'}),
        })
    groups = []
    for noise in sorted({r['noise_label'] for r in rows}):
        for delay in sorted({r['imposed_delay_s'] for r in rows}):
            for arm in sorted({r['arm'] for r in rows}):
                selected = [r for r in rows if (r['noise_label'],r['imposed_delay_s'],r['arm']) == (noise,delay,arm)]
                groups.append({'noise':noise, 'delay_s':delay, 'arm':arm, 'n':len(selected),
                    'outcomes':dict(collections.Counter(r['outcome'] for r in selected)),
                    'ego_contact_cases':sum(r['collision_observed'] for r in selected),
                    'background_contact_cases':sum(bool(r.get('background_collision', False)) or r['outcome'] in ('traffic_collision', 'invalid_background_collision') for r in selected),
                    'any_contact_cases':sum(bool(r['collision_observed']) or bool(r.get('background_collision', False)) or r['outcome'] in ('traffic_collision', 'invalid_background_collision') for r in selected)})
    return {'schema':'stage7_delay_noise_diagnostics_v1', 'n_cases':len(rows),
        'scope':'fixed imposed-delay sensitivity on previously exposed design seeds; not measured host timing or independent validation',
        'prefix_scope':'frames and replans are correlated; counts are diagnostics, not independent failure probabilities; excluded age-zero rows do not repair coverage',
        'calibration_mismatch':'C2/D2 open-loop calibration starts plant at exact nominal pose, unlike noisy closed-loop replanning; controller noise alone does not cover initial pose error',
        'comparisons':'B is the predeclared 0.5m sensitivity reference, not necessarily the final selected B; varying delay also changes the resulting closed-loop state distribution',
        'groups':groups, 'cases':cases}


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--input',type=Path,required=True)
    ap.add_argument('--output',type=Path,required=True)
    args=ap.parse_args()
    rows=[json.loads(line) for line in args.input.read_text(encoding='utf-8').splitlines()]
    report=summarize(rows)
    report['input_file']=str(args.input.resolve())
    report['input_sha256']=hashlib.sha256(args.input.read_bytes()).hexdigest()
    with args.output.open('x',encoding='utf-8') as out:
        json.dump(report,out,indent=2,allow_nan=False)
    print(json.dumps({'n_cases':report['n_cases'],'groups':report['groups']}))


if __name__=='__main__':
    main()
