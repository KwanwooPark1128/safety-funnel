"""One-command B/C/D full-termination design demonstration, portable paths.

No raw exiD, WSL, CARLA or extra packages are needed. Uses the current Python
environment and requirements.lock. Zero computational latency is explicit.
"""
from pathlib import Path
import argparse
import json
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output', type=Path, default=ROOT/'results/stage7_reproduction.jsonl')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--b-margin', type=float, help='explicit development override, not design-selected')
    ap.add_argument('--resume', action='store_true')
    args = ap.parse_args()
    if not 0 <= args.seed <= 249:
        ap.error('only design seeds allowed')
    if args.b_margin is None:
        selection = ROOT/'config/stage7_B_selection.json'
        if not selection.is_file():
            ap.error('complete B selection is not yet available; development requires --b-margin')
        choice = json.loads(selection.read_text(encoding='utf-8'))
        b_margin = choice['selected_margin_m']
        print('B selection status:', choice['status'], flush=True)
    else:
        b_margin = args.b_margin
        print('Development B override; not claimed design-selected:', b_margin, flush=True)
    command = [sys.executable, str(ROOT/'tools/design_batch.py'), '--seeds', str(args.seed),
        '--arms','B','C','D','--modes','reactive','--b-margins',str(b_margin),
        '--c-epsilons','.05','--stage7-c-map','config/stage7_temporal_margin_c2.yaml',
        '--d-tracking-map','config/stage7_D_tracking_d2.yaml',
        '--d-prediction-cv-budget','config/prediction_cv_stage7.yaml',
        '--nlp-cached','--latency','zero','--deadline-completion-path',
        '--interaction-summary','--tracking-coverage','--output',str(args.output.resolve())]
    if args.resume:
        command.append('--resume')
    print('Scope: complete simulated run, idealized zero computation delay, no sensor noise;',
          'experimental margin transfer, not real-time or final held-out validation.', flush=True)
    raise SystemExit(subprocess.run(command, cwd=ROOT).returncode)


if __name__=='__main__':
    main()
