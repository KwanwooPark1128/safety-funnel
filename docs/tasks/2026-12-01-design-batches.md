# Task: the design-split batches for arms A, B, C and D

For: Seongmin (or the AI agent he runs). Read `AGENTS.md` first; its rules
apply throughout. Asked by the owner on 2026-12-01.

**What to do in one line.** Run the committed commands below on design seeds
0–249, check reproducibility first, and open one pull request that adds only
the run folders. No analysis, no code changes.

## Why these runs (again)

The A/B/C runs of PR #6 were done correctly, but on a road that ended at
400 m: past that point a car's position froze, and the car behind could "hit"
it. 87 of 1,500 runs reached it and 5 of 61 collisions were of that kind. The
road is fixed (DESIGN.md section 10), the old runs were withdrawn from `main`,
and arm D is now in the repository. So all arms are run on the fixed code.

## Rules (from AGENTS.md, the ones that matter here)

- Do not edit any file in the repository. Do not use `--allow-dirty`.
- Design seeds `0-249` only. Never run 1000–1299 or 7000–7059.
- If anything fails or a check does not match: stop and report the output as
  it is. Do not change settings, seeds or code and run again.
- Put every log and every check run OUTSIDE the repository (for example in
  `~` or `/tmp`), so that the pull request holds nothing but the run folders.
  (The runner itself refuses only changes to tracked files.)
- Do not `pip install` anything outside the project's venv.

## 0. Machine and code

Linux or WSL with Ubuntu 24.04 and Python 3.12. Plugged in, set not to sleep,
and with no other heavy job running (outcomes do not depend on it, but the run
takes hours).

```bash
cd ~/safety-funnel            # or wherever the clone is
git checkout main && git pull --ff-only
git log -1 --oneline          # this file's commit or later
make venv                     # installs the pinned requirements.lock
make test 2>&1 | tail -1      # must say: 320 passed
```

`make venv` prints the versions: they must be `casadi 3.8.0 | numpy 2.5.3`.
An older venv is brought back to these automatically. The Makefile also pins
OpenBLAS to one thread per run; leave that as it is.

## 1. Reproducibility checks (about 10 minutes) — S7

Same commit, same outcomes, on any machine. Both must print `MATCH`:

```bash
make batch ARGS="--name check-abc --seeds 0-9 --out /tmp/check-abc"
make batch ARGS="--name check-d --seeds 0-9 --arms D --out /tmp/check-d"
```

```bash
python3 - <<'EOF'
import json
def rows(path):
    return {(r["seed"], r["arm"], r["mode"]): r["outcome"] for r in map(json.loads, open(path))}
for mine, ref in (("/tmp/check-abc", "results/runs/reference-check-abc"),
                  ("/tmp/check-d", "results/runs/reference-check-d")):
    a, b = rows(mine + "/episodes.jsonl"), rows(ref + "/episodes.jsonl")
    print(ref, "MATCH" if a == b else "DIFFERENT", sum(a.get(k) == v for k, v in b.items()), "/", len(b))
EOF
```

Expected: `reference-check-abc MATCH 60 / 60` and `reference-check-d MATCH 20 / 20`.
If either says `DIFFERENT`, stop here and send the output and both summary.md files.

## 2. The runs — 14 batches, one after another

| # | name | arms | settings | time with 6 jobs (approx.) |
|---|---|---|---|---|
| 1 | `design-abc-eps0.05` | A B C | `--epsilon 0.05` | 40 min |
| 2 | `design-abc-eps0.20` | A B C | `--epsilon 0.2` | 40 min |
| 3 | `design-abc-eps0.10` | A B C | `--epsilon 0.1` | 40 min |
| 4 | `design-abc-eps0.01` | A B C | `--epsilon 0.01` | 40 min |
| 5 | `design-abc-eps0.05-latency-zero` | A B C | `--latency zero` | 40 min |
| 6 | `design-abc-eps0.05-noise-none` | A B C | `--noise none` | 40 min |
| 7 | `design-abc-eps0.05-noise-small` | A B C | `--noise small` | 40 min |
| 8 | `design-d-eps0.05` | D | `--epsilon 0.05` | 1–1.5 h |
| 9 | `design-d-eps0.20` | D | `--epsilon 0.2` | 1–1.5 h |
| 10 | `design-d-eps0.10` | D | `--epsilon 0.1` | 1–1.5 h |
| 11 | `design-d-eps0.01` | D | `--epsilon 0.01` | 1–1.5 h |
| 12 | `design-d-eps0.05-noise-none` | D | `--noise none` | 1–1.5 h |
| 13 | `design-d-eps0.05-noise-small` | D | `--noise small` | 1–1.5 h |
| 14 | `design-d-eps0.05-latency-zero` | D | `--latency zero` | about a day (150–170 CPU-hours) |

Batch 14 is last on purpose: with latency off, arm D replans in full every
0.1 s. Give it as many jobs as the machine allows (`$(nproc) - 2`).

To run them all unattended, save this script OUTSIDE the repository, for
example as `~/run_design_batches.sh`:

```bash
#!/usr/bin/env bash
# Runs the 14 design batches in order; stops at the first failure.
cd ~/safety-funnel || exit 1
JOBS=$(( $(nproc) - 2 ))
while read -r name args; do
    [ -z "$name" ] && continue
    if [ -f "results/runs/$name/summary.md" ]; then echo "SKIP $name (finished)"; continue; fi
    echo "START $name $(date -Is)"
    make batch ARGS="--name $name --seeds 0-249 $args --jobs $JOBS" || { echo "FAILED $name"; exit 1; }
    echo "DONE $name $(date -Is)"
done <<'LIST'
design-abc-eps0.05 --epsilon 0.05
design-abc-eps0.20 --epsilon 0.2
design-abc-eps0.10 --epsilon 0.1
design-abc-eps0.01 --epsilon 0.01
design-abc-eps0.05-latency-zero --latency zero
design-abc-eps0.05-noise-none --noise none
design-abc-eps0.05-noise-small --noise small
design-d-eps0.05 --arms D --epsilon 0.05
design-d-eps0.20 --arms D --epsilon 0.2
design-d-eps0.10 --arms D --epsilon 0.1
design-d-eps0.01 --arms D --epsilon 0.01
design-d-eps0.05-noise-none --arms D --noise none
design-d-eps0.05-noise-small --arms D --noise small
design-d-eps0.05-latency-zero --arms D --latency zero
LIST
echo "ALL DONE $(date -Is)"
```

Start it so that it survives closing the terminal:

```bash
nohup bash ~/run_design_batches.sh > ~/design_batches.log 2>&1 &
tail -n 5 ~/design_batches.log      # progress at any time
```

A batch is finished only once its `summary.md` exists; the script skips
finished batches, so it can simply be started again.

- **Interrupted** (power cut, reboot, the process killed): the unfinished
  batch leaves a folder without `summary.md`, and the runner refuses to write
  into it. Delete that one folder and start the script again. This produced
  no result, so rerunning it is not a "rerun after seeing results".
- **Failed with an error message**: stop. Do not delete or edit anything;
  report the last lines of `~/design_batches.log`.

## 3. Check each finished batch (no analysis, just these)

For every folder in `results/runs/design-*`:
- `run.json`: `"reportable": true`; the same `"commit"` in all 14; `"blas_threads": "1"`;
  `"casadi": "3.8.0"`; `"numpy": "2.5.3"`; seeds first 0, last 249, split `design`.
- `episodes.jsonl`: 1,500 lines for A/B/C batches, 500 for D batches.
- `summary.md` opens with the commit and the command.

## 4. Upload

When all 14 are done and checked, commit them on a new branch:

```bash
cd ~/safety-funnel && git checkout -b design-batches-$(date +%Y%m%d)
git add results/runs/design-* && git commit -m "Design batches A-D, design seeds 0-249"
git push -u origin HEAD
```

Open one pull request from that branch into `main`. It must add only the 14
`results/runs/design-*` folders (generated files; the size limit does not
apply to them). Write the description in plain Korean with the AGENTS.md
template:

```
무엇을 했나:
왜:
다시 만드는 법: (명령어, 커밋, 사용한 seed)
바뀐 파일: (results/runs/ 아래 폴더만)
확인 못 한 것 / 한계:
```

Include: the `make test` line, both MATCH lines from step 1, the machine
(`nproc`, CPU), and how long each batch took (the START/DONE lines of the log).

## What not to do

- No analysis, tables or figures — the owner reviews the results.
- No changes to code, config, scenarios or tests, and no reruns with
  different settings if something looks odd. Report it instead.
- Do not run anything outside seeds 0–249.
