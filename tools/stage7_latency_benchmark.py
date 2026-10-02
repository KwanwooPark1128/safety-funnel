"""Stage 7 host-specific timing collection and frozen-split nonnegative profiles.

Run sequentially in an explicitly reserved idle CPU window. This measures a
partial six-second, zero-injected-latency closed loop, NOT full-merge performance
or validation of the subsequent profile-delayed state distribution.
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
from hashlib import sha256
import importlib.metadata
import json
import math
import os
from pathlib import Path
import platform
import sys
import time
import traceback

import numpy as np
from scipy.optimize import nnls

ROOT = Path(__file__).resolve().parents[1]
SPLITS = {'fit': (0, 3, 17, 30), 'calibration': (33, 69), 'validation': (82, 145, 157)}
ARMS = ('B', 'C', 'D')
FEATURES = {
    'B': ('n_candidates', 'interaction_work_units', 'interval_work_units'),
    'C': ('n_candidates', 'interaction_work_units', 'interval_work_units'),
    'D': ('n_candidates', 'nlp_solver_iterations_total', 'nlp_graph_build_count',
          'nlp_solver_failure_count', 'interaction_work_units', 'interval_work_units'),
}
STATUS = 'experimental_host_partial_zero_latency_workload_not_revalidated_with_profile_delay'


def digest(document):
    return sha256(json.dumps(document, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


def environment():
    cpu = platform.processor()
    if os.name == 'nt':
        try:
            import winreg
            with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r'HARDWARE\DESCRIPTION\System\CentralProcessor\0') as key:
                cpu = winreg.QueryValueEx(key, 'ProcessorNameString')[0]
        except OSError:
            pass
    versions = {}
    for name in ('numpy', 'scipy', 'casadi', 'PyYAML'):
        try: versions[name] = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError: versions[name] = None
    try:
        from threadpoolctl import threadpool_info
        native_pools=threadpool_info()
    except ImportError:
        native_pools=None
    return {'native_threadpools': native_pools, 'platform': platform.platform(), 'machine': platform.machine(), 'cpu': cpu,
            'logical_cpus': os.cpu_count(), 'python': platform.python_version(),
            'packages': versions,
            'thread_environment': {k: os.environ.get(k) for k in
                                   ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS',
                                    'NUMEXPR_NUM_THREADS', 'VECLIB_MAXIMUM_THREADS')}}


def source_hashes(root=ROOT):
    files = sorted((root / 'src').rglob('*.py')) + sorted((root / 'config').rglob('*.yaml')) + sorted((root / 'config').rglob('*.json'))
    for relative in ('scenarios/manifest.yaml', 'requirements.lock', 'tools/stage7_latency_benchmark.py'):
        candidate = root / relative
        if candidate.exists(): files.append(candidate)
    return {str(p.relative_to(root)).replace('\\', '/'): sha256(p.read_bytes()).hexdigest() for p in files}


def run_contract(args):
    from dataclasses import asdict
    from src.planner.candidates import CandidateGrid
    return {'schema': 'stage7_latency_benchmark_contract_v1', 'splits': SPLITS,
            'arms': ARMS, 'modes': args.modes, 't_max_s': args.t_max,
            'b_margin_m': args.b_margin, 'noise': 'none', 'traffic_carry_endpoint': False,
            'candidate_grid': asdict(CandidateGrid(deadline_completion_path=True)),
            'allowed_target_lane_indices': None, 'trace_enabled': False, 'injected_latency': 'zero',
            'tracking_coverage_enabled': args.tracking_coverage,
            'nlp_backend': 'CachedNlpPlanner', 'features': FEATURES,
            'calibration_quantile': .95, 'deadline_s': .1,
            'fit_includes_cold_graph_builds': True,
            'warmup_definition': 'first planning call of each case OR any D graph build',
            'functional_design_scenes_previously_exposed': True,
            'timing_split_frozen_before_this_measurement': True,
            'source_sha256': source_hashes(), 'environment': environment(),
            'config_sha256': {name: sha256(Path(path).read_bytes()).hexdigest() for name, path in
                             [('c2', args.c2_config), ('d2', args.d2_config), ('cv', args.cv_config)]}}


def append_record(path, record):
    with Path(path).open('a', encoding='utf8') as stream:
        stream.write(json.dumps(record, ensure_ascii=False, allow_nan=False) + '\n')
        stream.flush()
        os.fsync(stream.fileno())


def read_records(path, signature):
    path = Path(path)
    if not path.exists(): return []
    records = []
    lines = path.read_text(encoding='utf8').splitlines()
    for index, line in enumerate(lines):
        if not line.strip(): continue
        try: row = json.loads(line)
        except json.JSONDecodeError as exc:
            raise ValueError(f'partial/corrupt journal line {index + 1}; preserve it and recover explicitly') from exc
        if row.get('signature') != signature:
            raise ValueError('resume source/environment/experiment signature mismatch')
        records.append(row)
    return records


def latest_cases(records):
    latest = {}
    for record in records:
        latest[record['case_id']] = record
    return list(latest.values())


def feature_row(arm, plan):
    if plan.get('forced_fallback', False): return None, 'forced_common_fallback_not_planner_fit'
    values = []
    for name in FEATURES[arm]:
        value = plan.get(name)
        if not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
            return None, f'unavailable_or_invalid_feature:{name}'
        values.append(float(value))
    wall = plan.get('wall_s')
    if not isinstance(wall, (int, float)) or not math.isfinite(wall) or wall < 0:
        return None, 'unavailable_or_invalid_wall_s'
    return np.asarray(values), None


def collect_samples(records, arm, split):
    included, excluded = [], []
    for case in latest_cases(records):
        if case['arm'] != arm or case['split'] != split: continue
        if case.get('source_drift_detected'):
            excluded.append({'case_id':case['case_id'],'reason':'source_drift_case_not_fit'})
            continue
        for order, plan in enumerate(case.get('plans', ())):
            x, reason = feature_row(arm, plan)
            item = {'case_id': case['case_id'], 'seed': case['seed'], 'plan_order': order,
                    'cold': order == 0 or plan.get('nlp_graph_build_count', 0) > 0,
                    'planner_fallback': plan.get('planner_fallback', plan.get('fallback'))}
            if reason:
                excluded.append({**item, 'reason': reason})
            else:
                included.append({**item, 'x': x, 'wall_s': float(plan['wall_s'])})
    return included, excluded


def fit_nonnegative(samples):
    if not samples: raise ValueError('no fit samples')
    matrix = np.column_stack([np.ones(len(samples)), np.array([s['x'] for s in samples])])
    target = np.array([s['wall_s'] for s in samples])
    scale = np.maximum(np.sqrt(np.mean(matrix * matrix, axis=0)), 1.)
    coeff, _ = nnls(matrix / scale, target, maxiter=10000)
    return coeff / scale


def predict(samples, coefficient):
    return np.array([coefficient[0] + np.dot(coefficient[1:], sample['x']) for sample in samples])


def describe(samples, coefficient, deadline=.1):
    if not samples: return {'n': 0, 'status': 'NOT_EVALUATED'}
    observed = np.array([s['wall_s'] for s in samples]); predicted = predict(samples, coefficient)
    residual = observed - predicted
    def pct(x): return {f'p{q}': float(np.percentile(x, q)) for q in (50, 95, 99)}
    return {'n': len(samples), 'case_count': len({s['case_id'] for s in samples}),
            'actual_wall_s': pct(observed), 'predicted_wall_s': pct(predicted),
            'residual_actual_minus_predicted_s': pct(residual),
            'mean_absolute_error_s': float(np.mean(np.abs(residual))),
            'root_mean_square_error_s': float(np.sqrt(np.mean(residual ** 2))),
            'mean_signed_error_s': float(np.mean(residual)),
            'underprediction_count': int(np.sum(residual > 1e-12)),
            'underprediction_rate': float(np.mean(residual > 1e-12)),
            'actual_deadline_exceedance_count': int(np.sum(observed > deadline)),
            'actual_deadline_exceedance_rate': float(np.mean(observed > deadline)),
            'deadline_s': deadline,
            'scope': 'correlated plans from stated partial closed-loop cases; descriptive statistics'}


def actual_only(records, arm, split):
    values=[]
    for case in latest_cases(records):
        if case['arm']!=arm or case['split']!=split:continue
        for plan in case.get('plans',()):
            value=plan.get('wall_s')
            if isinstance(value,(int,float)) and math.isfinite(value) and value>=0:values.append(value)
    if not values:return {'n':0,'status':'NOT_EVALUATED'}
    return {'n':len(values),'p50_s':float(np.percentile(values,50)),
            'p95_s':float(np.percentile(values,95)),'p99_s':float(np.percentile(values,99)),
            'actual_deadline_exceedance_count':int(np.sum(np.asarray(values)>.1)),
            'scope':'all recorded finite planner/fallback wall times including rows unavailable for regression; planner call only, not total control pipeline'}


def make_profile(records, arm, signature, contract):
    groups, exclusions = {}, {}
    for split in SPLITS:
        groups[split], exclusions[split] = collect_samples(records, arm, split)
    if not groups['fit'] or not groups['calibration']:
        return {'status': 'NOT_EVALUATED', 'arm': arm, 'reason': 'fit_or_calibration_samples_missing',
                'counts': {key: len(rows) for key, rows in groups.items()}, 'excluded': exclusions}
    base = fit_nonnegative(groups['fit'])
    design_matrix=np.column_stack([np.ones(len(groups['fit'])),np.array([s['x'] for s in groups['fit']])])
    matrix_rank=int(np.linalg.matrix_rank(design_matrix))
    residual = np.array([s['wall_s'] for s in groups['calibration']]) - predict(groups['calibration'], base)
    uplift = max(0., float(np.quantile(residual, .95, method='higher')))
    adjusted = base.copy(); adjusted[0] += uplift
    metrics = {}
    for split, samples in groups.items():
        metrics[split] = {'all': describe(samples, adjusted),
                          'cold': describe([s for s in samples if s['cold']], adjusted),
                          'steady': describe([s for s in samples if not s['cold']], adjusted)}
    cases = [c for c in latest_cases(records) if c['arm'] == arm]
    return {'schema': 'stage7_latency_profile_v1', 'status': STATUS,
            'planner_family': 'nlp' if arm == 'D' else 'grid',
            'nlp_backend': 'CachedNlpPlanner' if arm == 'D' else None,
            'planner_backend': 'CachedNlpPlanner' if arm == 'D' else 'grid',
            'arm': arm, 'seconds_fixed': float(adjusted[0]),
            'feature_coefficients': dict(zip(FEATURES[arm], map(float, adjusted[1:]))),
            'fit_matrix_rank': matrix_rank, 'coefficient_count': len(base),
            'coefficient_identifiability': 'rank_deficient_nonunique_no_extrapolation' if matrix_rank<len(base) else 'full_column_rank_on_observed_fit',
            'base_seconds_fixed': float(base[0]), 'calibration_uplift_s': uplift,
            'calibration_rule': 'max(0, higher empirical 95th quantile of all signed actual-minus-predicted residuals)',
            'calibration_quantile': .95, 'source_signature': signature,
            'source_sha256': contract['source_sha256'], 'environment': contract['environment'],
            'workload_contract': {k: contract.get(k) for k in ('splits', 'modes', 't_max_s',
                                  'trace_enabled', 'injected_latency', 'tracking_coverage_enabled', 'config_sha256',
                                  'noise', 'b_margin_m', 'traffic_carry_endpoint', 'candidate_grid', 'allowed_target_lane_indices')},
            'fit_includes_cold_graph_builds': True, 'metrics': metrics, 'actual_all_recorded': {split:actual_only(records,arm,split) for split in SPLITS},
            'excluded_samples': exclusions,
            'expected_case_count': sum(len(seeds) for seeds in SPLITS.values()) * len(contract['modes']),
            'retained_latest_case_count': len(cases),
            'completed_case_count': sum(c['status']=='completed' for c in cases),
            'case_statuses': [{'case_id': c['case_id'], 'status': c['status'],
                               'outcome': c.get('summary', {}).get('outcome')} for c in cases],
            'validation_descriptive_underprediction_target': .05,
            'validation_target_observed': (metrics['validation']['all'].get('underprediction_rate', 1.) <= .05
                                           if groups['validation'] else None),
            'validity': 'prototype; one host and partial zero-delay workload only; no real-time or whole-run guarantee; recalibrate on laptop; revalidate tracking and planning with injected profile delay'}


def execute_case(seed, arm, mode, args, policies):
    from src.eval.scenarios import design_scenario, design_road
    from src.eval.batch import initial_state_sha256
    from src.sim.loop import run, LoopConfig
    from src.sim.latency import LatencyModel
    from src.sim.sensor import NOISE_LEVELS
    from src.planner.candidates import CandidateGrid
    scenario = design_scenario(seed)
    config = LoopConfig(seed=seed, t_max=args.t_max, latency=LatencyModel(mode='zero'),
                        planner_method='nlp' if arm == 'D' else 'grid', nlp_cached=arm == 'D',
                        record_gap_candidate_events=False, record_tracking_coverage=args.tracking_coverage,
                        grid=CandidateGrid(deadline_completion_path=True), noise=NOISE_LEVELS['none'],
                        traffic_carry_endpoint=False)
    log = run(design_road(), scenario.start, config, traffic=scenario.fleet(mode), margin_policy=policies[arm])
    plans = sorted([*log.plans, *log.unreleased_plans], key=lambda row: (row.get('t_obs', 0), row.get('id', 0)))
    return {'summary': log.summary(), 'plans': plans, 'initial_state_sha256': initial_state_sha256(scenario),
            'tracking_coverage': log.tracking_coverage_frames if args.tracking_coverage else None}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output-dir', type=Path, required=True)
    ap.add_argument('--c2-config', type=Path, required=True)
    ap.add_argument('--d2-config', type=Path, required=True)
    ap.add_argument('--cv-config', type=Path, required=True)
    ap.add_argument('--t-max', type=float, default=6.)
    ap.add_argument('--b-margin', type=float, default=2., help='use the frozen design-selected B value when available; recorded in workload contract')
    ap.add_argument('--modes', nargs='+', choices=['reactive', 'non_reactive'], default=['reactive'])
    ap.add_argument('--tracking-coverage', action='store_true')
    ap.add_argument('--resume', action='store_true')
    ap.add_argument('--retry-errors', action='store_true')
    ap.add_argument('--fit-only', action='store_true')
    ap.add_argument('--idle-window-declared', action='store_true')
    args = ap.parse_args(argv)
    if args.t_max <= 0 or not math.isfinite(args.t_max): ap.error('positive t-max required')
    if args.b_margin <= 0 or not math.isfinite(args.b_margin): ap.error('finite positive B margin required')
    if len(args.modes) != len(set(args.modes)): ap.error('duplicate modes')
    contract = run_contract(args); signature = digest(contract)
    directory = args.output_dir.resolve()
    if directory.exists() and not args.resume: raise FileExistsError('use a fresh directory or explicit --resume')
    directory.mkdir(parents=True, exist_ok=True)
    manifest = directory / 'contract.json'; journal = directory / 'cases.jsonl'
    if manifest.exists():
        previous = json.loads(manifest.read_text(encoding='utf8'))
        if previous['signature'] != signature: raise ValueError('resume contract mismatch')
    else:
        manifest.write_text(json.dumps({'signature': signature, 'contract': contract}, indent=2), encoding='utf8')
    records = read_records(journal, signature)
    if not args.fit_only:
        from src.funnel.margin import ConstantMargin
        from src.funnel.stage7_residual import Stage7ResidualMargin
        from src.funnel.stage7_d_margin import Stage7DMeasuredMargin
        policies = {'B': ConstantMargin(args.b_margin), 'C': Stage7ResidualMargin.from_yaml(args.c2_config),
                    'D': Stage7DMeasuredMargin.from_yaml(args.d2_config, args.cv_config)}
        for split, seeds in SPLITS.items():
            for seed in seeds:
                for mode in args.modes:
                    for arm in ARMS:
                        case_id = f'{split}_seed{seed}_{mode}_{arm}'
                        previous = [row for row in records if row['case_id'] == case_id]
                        if previous and previous[-1]['status'] != 'interrupted' and not (args.retry_errors and previous[-1]['status'] == 'error'): continue
                        row = {'signature': signature, 'case_id': case_id, 'split': split, 'seed': seed,
                               'mode': mode, 'arm': arm, 'attempt': len(previous) + 1,
                               'started_utc': datetime.now(timezone.utc).isoformat(),
                               'idle_window_declared': args.idle_window_declared,
                               'cpu_exclusivity_independently_verified': False}
                        begin = time.perf_counter()
                        try:
                            row.update(execute_case(seed, arm, mode, args, policies)); row['status'] = 'completed'
                        except KeyboardInterrupt:
                            row.update(status='interrupted', summary={}, plans=[], error='user/process interrupted; unfinished case has no retained plan rows')
                            row['case_wall_s'] = time.perf_counter() - begin
                            append_record(journal, row)
                            return 130
                        except Exception as exc:
                            row.update(status='error', summary={}, plans=[], error=repr(exc), traceback=traceback.format_exc())
                        row['case_wall_s'] = time.perf_counter() - begin
                        row['native_threadpools_after_case'] = environment()['native_threadpools']
                        if source_hashes() != contract['source_sha256']:
                            row['source_drift_detected'] = True
                            append_record(journal, row)
                            raise RuntimeError('source changed during benchmark; case preserved, stop and use a new frozen source')
                        append_record(journal, row); records.append(row)
                        print(case_id, row['status'], row.get('summary', {}).get('outcome'), flush=True)
    reports = {}
    for arm in ARMS:
        profile = make_profile(records, arm, signature, contract)
        path = directory / f'profile_{arm}.json'
        text=json.dumps(profile, indent=2, allow_nan=False)
        if path.exists() and path.read_text(encoding='utf8') != text:
            path=directory / f'profile_{arm}_{digest(profile)[:12]}.json'
        path.write_text(text, encoding='utf8')
        reports[arm] = {'path': str(path), 'status': profile['status']}
    print(json.dumps(reports))
    return 0


if __name__ == '__main__':
    sys.exit(main())
