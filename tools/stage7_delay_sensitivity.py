"""Design-only deterministic delay/noise stress of frozen C/D tracking budgets.

These are imposed delays, not measured or calibrated host performance. Every
case is saved immediately; executed-prefix coverage is correlated diagnostics.
"""
from __future__ import annotations
import argparse
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import sys
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'tools'))
from design_batch import signature
from src.eval.batch import DesignCase, run_design_case
from src.funnel.margin import ConstantMargin
from src.funnel.stage7_residual import Stage7ResidualMargin
from src.funnel.stage7_d_margin import Stage7DMeasuredMargin
from src.sim.latency import LatencyModel
from src.sim.loop import LoopConfig
from src.sim.sensor import NOISE_LEVELS


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--seeds', nargs='+', type=int, default=[0,3,17])
    ap.add_argument('--delays', nargs='+', type=float, default=[0.,.1,.25,.5])
    ap.add_argument('--noise', choices=tuple(NOISE_LEVELS), default='small')
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--resume', action='store_true')
    args = ap.parse_args()
    if any(not 0 <= x <= 249 for x in args.seeds) or len(args.seeds) != len(set(args.seeds)):
        ap.error('unique design seeds only')
    if any(x < 0 or x > 2 for x in args.delays) or len(args.delays) != len(set(args.delays)):
        ap.error('unique finite delays in0..2')
    policies = {'B': ConstantMargin(.5),
        'C': Stage7ResidualMargin.from_yaml(ROOT/'config/stage7_temporal_margin_c2.yaml'),
        'D': Stage7DMeasuredMargin.from_yaml(ROOT/'config/stage7_D_tracking_d2.yaml',
                                           ROOT/'config/prediction_cv_stage7.yaml')}
    settings = {'seeds': args.seeds, 'delays_s': args.delays, 'noise': args.noise,
        'arms': ['B','C','D'], 'b_constant_m': .5, 'mode': 'reactive', 't_max':40.,
        'scope': 'imposed_delay_stress_not_hardware_timing',
        'runner_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}
    sig, hashes, runtime = signature(settings)
    done = set()
    if args.resume:
        for line in args.output.read_text(encoding='utf-8').splitlines():
            r = json.loads(line)
            if r['run_signature'] != sig or r['stress_id'] in done:
                raise ValueError('resume mismatch/duplicate')
            done.add(r['stress_id'])
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('a' if args.resume else 'x', encoding='utf-8') as out:
        for seed in args.seeds:
            for delay in args.delays:
                for arm, policy in policies.items():
                    key = f'{seed}_{arm}_{args.noise}_{delay:g}s'
                    if key in done:
                        continue
                    family = 'nlp' if arm=='D' else 'grid'
                    latency = (LatencyModel(mode='zero') if delay==0 else LatencyModel(
                        mode='profile', seconds_fixed=delay, feature_coefficients=(('work_units',0.),),
                        planner_family=family, planner_backend='CachedNlpPlanner' if arm=='D' else None,
                        profile_status='imposed_constant_delay_sensitivity_not_host_calibration'))
                    cfg = LoopConfig(seed=seed, latency=latency, noise=NOISE_LEVELS[args.noise],
                        planner_method=family, nlp_cached=arm=='D', record_tracking_coverage=True)
                    cfg = replace(cfg, grid=replace(cfg.grid, deadline_completion_path=True))
                    case = DesignCase(seed,'reactive',arm,.5 if arm=='B' else None,.05 if arm=='C' else None)
                    if signature(settings)[0] != sig:
                        raise RuntimeError('source changed before case')
                    row = run_design_case(case, cfg=cfg, margin_policy=policy)
                    if signature(settings)[0] != sig:
                        raise RuntimeError('source changed during case')
                    row.update(stress_id=key, imposed_delay_s=delay, noise_label=args.noise,
                        run_signature=sig,input_sha256=hashes,runtime_versions=runtime,settings=settings)
                    out.write(json.dumps(row, allow_nan=False)+'\n');out.flush()
                    print(f"{key}: {row['outcome']}",flush=True)


if __name__=='__main__':
    main()
