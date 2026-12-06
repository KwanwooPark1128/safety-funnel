# Reproduction check (quick)

- commit: `f311d9a71a5b7e8f5fab2d47ddad6d75b0d70308`
- command: `python tools/reproduce.py --quick`
- held-out seeds 1000-1299; configuration as frozen in config/frozen_v1.yaml

## Steps

- `python tools/pass_criteria.py --prefix heldout --out /mnt/c/Users/pkpp1/projects/safety-funnel/results/reproduce/pass-criteria.md`: ok
  - pass-criteria.md matches results/2026-12-03-pass-criteria.md below its header
- `python tools/fault_diagnosis.py --run heldout-abc-eps0.05 --arm C --against B --out /mnt/c/Users/pkpp1/projects/safety-funnel/results/reproduce/c-fault-diagnosis.md`: ok
  - c-fault-diagnosis.md matches results/2026-12-03-c-fault-diagnosis-heldout.md below its header
- `python tools/fault_diagnosis.py --run heldout-d-eps0.05 --arm D --against D --out /mnt/c/Users/pkpp1/projects/safety-funnel/results/reproduce/d-fault-diagnosis.md`: ok
  - d-fault-diagnosis.md matches results/2026-12-03-d-fault-diagnosis-heldout.md below its header
- `python tools/fault_diagnosis.py --run heldout-d-eps0.05-latency-zero --arm D --against D --out /mnt/c/Users/pkpp1/projects/safety-funnel/results/reproduce/d-fault-diagnosis-latency-zero.md`: ok
  - d-fault-diagnosis-latency-zero.md matches results/2026-12-03-d-fault-diagnosis-heldout-latency-zero.md below its header
- S5 recording check skipped: set EXID_ROOT to the licensed exiD data
- `python tools/render_gif.py --cases`: ok

**All steps matched.**
