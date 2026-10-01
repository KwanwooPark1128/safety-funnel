"""Resumable complete B design sweep under explicitly idealized zero latency.

Two workers collect functional outcomes; concurrent wall times are not a
performance benchmark. The predeclared 250 x 5 selection rule is unchanged.
"""
from __future__ import annotations
import os
for _name in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[_name] = '1'
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from datetime import datetime, timezone
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'tools'))
from design_batch import signature
from src.eval.batch import design_cases, run_design_case
from src.sim.loop import LoopConfig
from src.sim.latency import LatencyModel


def execute(payload):
    case, stop_at = payload
    if time.time() >= stop_at:
        return None
    cfg = LoopConfig(seed=case.seed, latency=LatencyModel(mode='zero'))
    cfg = replace(cfg, grid=replace(cfg.grid, deadline_completion_path=True))
    start = time.perf_counter()
    result = run_design_case(case, cfg=cfg)
    result['execution_wall_s'] = time.perf_counter() - start
    result['timing_measurement_scope'] = 'concurrent_functional_experiment_not_performance_benchmark'
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--workers', type=int, default=2)
    parser.add_argument('--stop-at', required=True, help='timezone-aware ISO timestamp')
    parser.add_argument('--resume', action='store_true')
    args = parser.parse_args()
    if not 1 <= args.workers <= 4:
        parser.error('workers must be 1..4')
    deadline = datetime.fromisoformat(args.stop_at)
    if deadline.tzinfo is None:
        parser.error('stop-at requires timezone')
    cases = design_cases(range(250), arms=('B',), modes=('reactive',), b_margins_m=(.5,1,2,4,8))
    settings = {'seeds': list(range(250)), 'margins_m': [.5,1,2,4,8], 't_max': 40.,
                'latency': 'zero', 'deadline_completion_path': True, 'workers': args.workers,
                'runner_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                'scope': 'design_only_provisional_contact_proxy_idealized_latency'}
    sig, hashes, runtime = signature(settings)
    done = set()
    if args.resume:
        for line in args.output.read_text(encoding='utf-8').splitlines():
            row = json.loads(line)
            if row['run_signature'] != sig or row['case_id'] in done:
                raise ValueError('resume signature mismatch or duplicate')
            done.add(row['case_id'])
        if done - {c.case_id for c in cases}:
            raise ValueError('unexpected cases in evidence')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    count = len(done)
    with args.output.open('a' if args.resume else 'x', encoding='utf-8') as stream:
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            futures = {pool.submit(execute, (case, deadline.timestamp())): case
                       for case in cases if case.case_id not in done}
            for future in as_completed(futures):
                row = future.result()
                if row is None:
                    continue
                if signature(settings)[0] != sig:
                    raise RuntimeError('source changed during sweep; stop')
                row.update(run_signature=sig, input_sha256=hashes, runtime_versions=runtime,
                           comparison_settings=settings)
                stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + '\n')
                stream.flush()
                count += 1
                print(f"[{count}/1250] {row['case_id']} {row['outcome']}", flush=True)
    status = {'completed': count, 'expected': len(cases), 'complete': count == len(cases),
              'run_signature': sig, 'finished_utc': datetime.now(timezone.utc).isoformat()}
    args.output.with_suffix('.status.json').write_text(json.dumps(status, indent=2), encoding='utf-8')
    print(json.dumps(status), flush=True)


if __name__ == '__main__':
    main()
