# Task: the held-out test — arms A, B, C and D, run once

For: Seongmin (or the AI agent he runs). Read `AGENTS.md` first; its rules
apply throughout. Asked by the owner on 2026-12-02, after the freeze.

**What to do in one line.** On the frozen code, run the held-out seeds
1000–1299 exactly once — first the two core batches that decide S1–S8, then
the rest — and open a pull request after each phase. No analysis, no changes.

## Why, and why only once

The method was frozen on 2026-12-02 (tag `frozen-v1`, `config/frozen_v1.yaml`)
after the design runs of PR #10. The held-out seeds are the final exam: S1–S8
(DESIGN.md section 9.4) are judged on them, and they are run **once**. A batch
that is run again after its results were seen is no longer a test, so the
rules below on failures matter more than last time.

## Rules

- Do not edit any file in the repository. Do not use `--allow-dirty`.
- Seeds `1000-1299` only (the runner allows them now that the freeze is set).
  Never run 7000–7059.
- **Each batch once.** If a batch stops with an error message: stop everything,
  do not delete, rerun or change anything, and report the last lines of the log.
- If a batch was **interrupted** (power cut, reboot, the process killed) it
  leaves a folder without `summary.md` and no result was seen: delete that one
  folder and start the script again.
- Logs and checks go OUTSIDE the repository (`~` or `/tmp`).

## 0. Machine and code

Same machine as PR #10 (Ubuntu, Python 3.12), plugged in, not sleeping, no
other heavy job.

```bash
cd ~/safety-funnel
git checkout main && git pull --ff-only
git describe --tags --abbrev=0             # must print: frozen-v1
grep '^frozen:' config/frozen_v1.yaml      # must print: frozen: true
make venv                                  # casadi 3.8.0 | numpy 2.5.3
make test 2>&1 | tail -1                   # must say: N passed, nothing failed (321 or more)
```

Then the same reproducibility check as last time (about 10 minutes); both
lines must say `MATCH`:

```bash
make batch ARGS="--name check-abc --seeds 0-9 --out /tmp/check-abc-frozen"
make batch ARGS="--name check-d --seeds 0-9 --arms D --out /tmp/check-d-frozen"
python3 - <<'EOF'
import json
def rows(path):
    return {(r["seed"], r["arm"], r["mode"]): r["outcome"] for r in map(json.loads, open(path))}
for mine, ref in (("/tmp/check-abc-frozen", "results/runs/reference-check-abc"),
                  ("/tmp/check-d-frozen", "results/runs/reference-check-d")):
    a, b = rows(mine + "/episodes.jsonl"), rows(ref + "/episodes.jsonl")
    print(ref, "MATCH" if a == b else "DIFFERENT", sum(a.get(k) == v for k, v in b.items()), "/", len(b))
EOF
```

If either says `DIFFERENT`, stop and report; do not start the held-out runs.

## 1. The script

Save OUTSIDE the repository as `~/run_held_out.sh`:

```bash
#!/usr/bin/env bash
# Held-out batches, each run once, in priority order; stops at the first failure.
cd ~/safety-funnel || exit 1
JOBS=$(( $(nproc) - 2 ))
case "$1" in
  core) LIST="heldout-abc-eps0.05 --epsilon 0.05
heldout-d-eps0.05 --arms D --epsilon 0.05" ;;
  rest) LIST="heldout-abc-eps0.20 --epsilon 0.2
heldout-abc-eps0.10 --epsilon 0.1
heldout-abc-eps0.01 --epsilon 0.01
heldout-d-eps0.20 --arms D --epsilon 0.2
heldout-d-eps0.10 --arms D --epsilon 0.1
heldout-d-eps0.01 --arms D --epsilon 0.01
heldout-abc-eps0.05-noise-none --noise none
heldout-abc-eps0.05-noise-small --noise small
heldout-d-eps0.05-noise-none --arms D --noise none
heldout-d-eps0.05-noise-small --arms D --noise small
heldout-abc-eps0.05-latency-zero --latency zero
heldout-d-eps0.05-latency-zero --arms D --latency zero" ;;
  *) echo "usage: $0 core|rest"; exit 2 ;;
esac
while read -r name args; do
    [ -z "$name" ] && continue
    if [ -f "results/runs/$name/summary.md" ]; then echo "SKIP $name (finished)"; continue; fi
    echo "START $name $(date -Is)"
    make batch ARGS="--name $name --seeds 1000-1299 $args --jobs $JOBS" || { echo "FAILED $name"; exit 1; }
    echo "DONE $name $(date -Is)"
done <<< "$LIST"
echo "ALL DONE $(date -Is)"
```

## 2. Phase 1 — the core (about 3 hours with 6 jobs)

These two batches alone decide S1, S2, S3, S4, S6 and S8.

```bash
nohup bash ~/run_held_out.sh core > ~/held_out_core.log 2>&1 &
tail -n 5 ~/held_out_core.log        # progress at any time
```

When the log says `ALL DONE`, check both folders (section 4), then upload
them at once — the owner judges S1–S8 from these while phase 2 runs:

```bash
cd ~/safety-funnel && git checkout -b heldout-core-$(date +%Y%m%d)
git add results/runs/heldout-abc-eps0.05 results/runs/heldout-d-eps0.05
git commit -m "Held-out core: A-D at eps 0.05, seeds 1000-1299" && git push -u origin HEAD
git checkout main                    # back to main before phase 2
```

Open the pull request (description per section 5).

## 3. Phase 2 — the rest (about 2 days with 6 jobs)

Back on `main`, same checks as in section 0 (`frozen-v1`, `frozen: true`, tests pass).
`main` may have moved on since phase 1 (new tools, tests, reports); that is fine
as long as nothing the simulation uses changed since the freeze. This must
print nothing:

```bash
git diff --stat frozen-v1 HEAD -- src config scenarios Makefile requirements.lock
```

If it prints anything, stop and report. Otherwise:

```bash
nohup bash ~/run_held_out.sh rest > ~/held_out_rest.log 2>&1 &
```

| order | batches | what for | time with 6 jobs |
|---|---|---|---|
| 1–6 | eps 0.20 / 0.10 / 0.01 for A–C and D | the conclusion figure | about 8 h |
| 7–10 | noise none / small for A–C and D | sensitivity | about 5 h |
| 11 | A–C, latency off | the price of compute | about 50 min |
| 12 | D, latency off | D with compute for free | about 1.5 days |

When `ALL DONE`, check (section 4), then:

```bash
cd ~/safety-funnel && git checkout -b heldout-rest-$(date +%Y%m%d)
git add results/runs/heldout-* && git commit -m "Held-out sweep, noise and latency-off runs, seeds 1000-1299" && git push -u origin HEAD
```

## 4. Check each finished batch (no analysis)

- `run.json`: `"reportable": true`; seeds first 1000, last 1299, split `held_out`;
  the same `"commit"` in every held-out batch (or a later commit that changes
  only documentation — say so in the PR); `"blas_threads": "1"`;
  `"casadi": "3.8.0"`; `"numpy": "2.5.3"`.
- `episodes.jsonl`: 1,800 lines for A/B/C batches, 600 for D batches.
- `summary.md` opens with the commit and the command.

## 5. Pull request description (plain Korean, AGENTS.md template)

```
무엇을 했나:
왜:
다시 만드는 법: (명령어, 커밋, 사용한 seed)
바뀐 파일: (results/runs/heldout-* 폴더만)
확인 못 한 것 / 한계:
```

Include: the `make test` line, both MATCH lines, the machine (`nproc`, CPU),
and the START/DONE lines of the log.

## 6. S5 — the margin exceedance test, run once (about 10–20 minutes)

S5 asks whether the measured margin holds on data it was not fitted on
(`tools/margin_exceedance.py` says exactly how). It needs the raw exiD
recordings, so it runs on **the computer that has them** — not necessarily the
one running the batches. Any OS works; it does not need the batches' machine.

**Setup on that computer** (a fresh clone, or `git pull` an existing one):

```bash
git clone https://github.com/KwanwooPark1128/safety-funnel.git && cd safety-funnel
git log -1 --oneline                       # the commit that added this setup, or later
git diff --stat frozen-v1 HEAD -- src config scenarios Makefile requirements.lock   # must print nothing
```

Then a Python 3.12 environment with the pinned packages, outside the repository:
- Linux, macOS or WSL: `make venv`, then use `~/.venvs/safety-funnel/bin/python`.
- Windows without WSL: `py -3.12 -m venv %USERPROFILE%\venvs\safety-funnel`, then
  `%USERPROFILE%\venvs\safety-funnel\Scripts\python -m pip install -r requirements.lock`,
  and use that `python` (add `-X utf8` to every command below).

Check the environment with the tool's own tests (must say `6 passed`):

```bash
python -m pytest -q tests/test_tool_margin_exceedance.py
```

**The one run** (`/path/to/exiD` is the folder that holds `data/NN_tracks.csv`
and `maps/`; about 10–20 minutes):

```bash
python tools/margin_exceedance.py --root /path/to/exiD --out results/2026-12-DD-s5-margin-exceedance.md
```

(DD: today's date.) The tool refuses to overwrite an existing report: **run it
once.** If it stops with an error, report it; do not change anything and run
again. The report records the machine and the numpy/casadi versions; they must
be numpy 2.5.3 and casadi 3.8.0. Commit only the report, on its own branch, and
open a pull request:

```bash
git checkout -b s5-$(date +%Y%m%d) && git add results/*-s5-margin-exceedance.md
git commit -m "S5: margin exceedance on held-out data" && git push -u origin HEAD && git checkout main
```

Never copy the exiD data into the repository or upload it anywhere (licence;
AGENTS.md rule 6).

## What not to do

- No analysis, tables or figures; the owner judges S1–S8.
- No reruns of a batch that finished or failed with an error.
- No seeds outside 1000–1299.
