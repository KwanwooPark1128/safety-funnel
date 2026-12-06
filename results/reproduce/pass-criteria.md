# Pass criteria S1-S8: `heldout` split

- commit: `f311d9a71a5b7e8f5fab2d47ddad6d75b0d70308` (uncommitted changes)
- command: `python tools/pass_criteria.py --prefix heldout --out /mnt/c/Users/pkpp1/projects/safety-funnel/results/reproduce/pass-criteria.md`
- bootstrap: 10000 resamples over seeds, generator seed 0
- run files (results/runs/), each with its commit, seeds and split:
  - `heldout-abc-eps0.01`: commit `a5957dd`, seeds 1000-1299 (held_out), eps 0.01, latency work, noise large, reportable True
  - `heldout-abc-eps0.05`: commit `a5957dd`, seeds 1000-1299 (held_out), eps 0.05, latency work, noise large, reportable True
  - `heldout-abc-eps0.05-latency-zero`: commit `a5957dd`, seeds 1000-1299 (held_out), eps 0.05, latency zero, noise large, reportable True
  - `heldout-abc-eps0.05-noise-none`: commit `a5957dd`, seeds 1000-1299 (held_out), eps 0.05, latency work, noise none, reportable True
  - `heldout-abc-eps0.05-noise-small`: commit `a5957dd`, seeds 1000-1299 (held_out), eps 0.05, latency work, noise small, reportable True
  - `heldout-abc-eps0.10`: commit `a5957dd`, seeds 1000-1299 (held_out), eps 0.1, latency work, noise large, reportable True
  - `heldout-abc-eps0.20`: commit `a5957dd`, seeds 1000-1299 (held_out), eps 0.2, latency work, noise large, reportable True
  - `heldout-d-eps0.01`: commit `a5957dd`, seeds 1000-1299 (held_out), eps 0.01, latency work, noise large, reportable True
  - `heldout-d-eps0.05`: commit `a5957dd`, seeds 1000-1299 (held_out), eps 0.05, latency work, noise large, reportable True
  - `heldout-d-eps0.05-latency-zero`: commit `a5957dd`, seeds 1000-1299 (held_out), eps 0.05, latency zero, noise large, reportable True
  - `heldout-d-eps0.05-noise-none`: commit `a5957dd`, seeds 1000-1299 (held_out), eps 0.05, latency work, noise none, reportable True
  - `heldout-d-eps0.05-noise-small`: commit `a5957dd`, seeds 1000-1299 (held_out), eps 0.05, latency work, noise small, reportable True
  - `heldout-d-eps0.10`: commit `a5957dd`, seeds 1000-1299 (held_out), eps 0.1, latency work, noise large, reportable True
  - `heldout-d-eps0.20`: commit `a5957dd`, seeds 1000-1299 (held_out), eps 0.2, latency work, noise large, reportable True

How each criterion is read is in the tool's docstring (DESIGN.md sections 9.4 and 9.7).

## Verdicts (eps 0.05, noise large, latency on)

| ID | measured | verdict |
|---|---|---|
| S1 | at fault: A 12.0%, B 0.0% | pass |
| S2 | merged: C 91.5%, B 86.3%; at fault: C 1.7%, B 0.0% | **fail** (more often at fault) |
| S3 | collision: C 1.0%, D 6.5%, C - D -5.5 pp [-7.5, -3.7] pp (limit +1.0 pp); ego's fault: C 0.0%, D 2.3%; reactive only: C 0.0%, D 1.3%; merged C/D 1.166 [1.102, 1.235] (limit 0.95) | pass |
| S4 | p99 wall per run, median over runs: C 27.2 ms, D 11008.0 ms (C/D 0.0025); largest counted delay per run, p99 over runs: C 30.0 ms, D 5266.1 ms (C/D 0.0057); limit 0.2 | pass |
| S5 | margin exceedance on the hold-out trajectories: tools/margin_exceedance.py | see its report |
| S6 | merged in reactive traffic (exact 95% interval): A 280/300 = 93.3% [89.9, 95.9]; B 272/300 = 90.7% [86.8, 93.7]; C 278/300 = 92.7% [89.1, 95.3]; D 247/300 = 82.3% [77.5, 86.5] | **fail** (D below 90%) |
| S7 | reference check, seeds 0-9 on another machine: docs/tasks/2026-12-02-held-out-batches.md | see the held-out pull requests |
| S8 | merged: C - D reactive +10.3 pp, non-reactive +15.7 pp, difference -5.3 pp [-9.0, -1.7] pp, sign test 8/24 seeds p = 0.007; at fault: C - D reactive -6.0 pp, non-reactive -4.7 pp, difference -1.3 pp [-3.7, 1.0] pp, sign test 5/9 seeds p = 0.424 | reported |

## Tests of the three declared pairs (paired by seed, Holm over all seven)

`+`/`-`: seeds where the first arm's count over its two runs is higher / lower.

| pair | outcome | test | + | - | p | p, Holm |
|---|---|---|---|---|---|---|
| A - B | at fault | sign | 44 | 0 | 1.14e-13 | 7.96e-13 |
| A - B | frames at fault | wilcoxon | 33 | 0 | 5.39e-07 | 2.15e-06 |
| C - B | merged | sign | 31 | 7 | 0.000116 | 0.000349 |
| C - B | at fault | sign | 6 | 0 | 0.0312 | 0.0625 |
| C - B | frames at fault | wilcoxon | 6 | 0 | 0.0312 | 0.0625 |
| C - D | collision | sign | 1 | 32 | 7.92e-09 | 4.75e-08 |
| C - D | merged | sign | 63 | 17 | 2.27e-07 | 1.13e-06 |

## Planning time

| arm | p99 wall per run, median [ms] | largest counted delay per run, median [ms] | the same, p99 [ms] |
|---|---|---|---|
| C | 27.2 | 20.0 | 30.0 |
| D | 11008.0 | 3225.0 | 5266.1 |

Wall times were taken with 30 runs in parallel (run.json `jobs`); the loop itself runs on counted delay.

## The conclusion figure (DESIGN.md section 9.5)

| curve | eps | modes | merged | 95% | at fault | 95% | C lon. margin at 7 s [m] |
|---|---|---|---|---|---|---|---|
| A | 0.05 | both | 86.7% | [83.5, 89.7] | 12.0% | [8.7, 15.5] |  |
| A | 0.05 | reactive | 93.3% | [90.3, 96.0] | 12.0% | [8.7, 15.7] |  |
| A | 0.05 | non_reactive | 80.0% | [75.3, 84.3] | 12.0% | [8.3, 15.7] |  |
| B | 0.20 | both | 88.7% | [85.7, 91.5] | 2.5% | [1.0, 4.2] |  |
| B | 0.20 | reactive | 94.7% | [92.0, 97.0] | 2.0% | [0.7, 3.7] |  |
| B | 0.20 | non_reactive | 82.7% | [78.3, 86.7] | 3.0% | [1.3, 5.0] |  |
| B | 0.10 | both | 88.7% | [85.7, 91.7] | 0.7% | [0.0, 1.5] |  |
| B | 0.10 | reactive | 94.7% | [92.0, 97.0] | 0.3% | [0.0, 1.0] |  |
| B | 0.10 | non_reactive | 82.7% | [78.3, 87.0] | 1.0% | [0.0, 2.3] |  |
| B | 0.05 | both | 86.3% | [82.7, 89.8] | 0.0% | [0.0, 0.0] |  |
| B | 0.05 | reactive | 90.7% | [87.3, 94.0] | 0.0% | [0.0, 0.0] |  |
| B | 0.05 | non_reactive | 82.0% | [77.7, 86.3] | 0.0% | [0.0, 0.0] |  |
| B | 0.01 | both | 80.5% | [76.0, 84.7] | 0.0% | [0.0, 0.0] |  |
| B | 0.01 | reactive | 82.3% | [78.0, 86.7] | 0.0% | [0.0, 0.0] |  |
| B | 0.01 | non_reactive | 78.7% | [74.0, 83.3] | 0.0% | [0.0, 0.0] |  |
| C | 0.20 | both | 91.2% | [88.2, 94.0] | 2.5% | [1.0, 4.3] | 11.86 |
| C | 0.20 | reactive | 94.7% | [92.0, 97.0] | 2.0% | [0.7, 3.7] | 11.86 |
| C | 0.20 | non_reactive | 87.7% | [83.7, 91.3] | 3.0% | [1.3, 5.0] | 11.86 |
| C | 0.10 | both | 91.8% | [88.8, 94.7] | 1.7% | [0.5, 3.2] | 16.66 |
| C | 0.10 | reactive | 94.0% | [91.3, 96.7] | 1.3% | [0.3, 2.7] | 16.66 |
| C | 0.10 | non_reactive | 89.7% | [86.0, 93.0] | 2.0% | [0.7, 3.7] | 16.66 |
| C | 0.05 | both | 91.5% | [88.3, 94.3] | 1.7% | [0.5, 3.2] | 21.55 |
| C | 0.05 | reactive | 92.7% | [89.7, 95.3] | 1.3% | [0.3, 2.7] | 21.55 |
| C | 0.05 | non_reactive | 90.3% | [87.0, 93.3] | 2.0% | [0.7, 3.7] | 21.55 |
| C | 0.01 | both | 88.5% | [84.8, 91.8] | 0.3% | [0.0, 1.0] | 32.94 |
| C | 0.01 | reactive | 90.0% | [86.3, 93.3] | 0.3% | [0.0, 1.0] | 32.94 |
| C | 0.01 | non_reactive | 87.0% | [83.0, 90.7] | 0.3% | [0.0, 1.0] | 32.94 |
| D, latency on | 0.20 | both | 78.8% | [74.8, 82.8] | 9.8% | [7.0, 13.0] |  |
| D, latency on | 0.20 | reactive | 85.0% | [81.0, 89.0] | 10.7% | [7.3, 14.3] |  |
| D, latency on | 0.20 | non_reactive | 72.7% | [67.7, 77.7] | 9.0% | [6.0, 12.3] |  |
| D, latency on | 0.10 | both | 79.0% | [74.8, 83.0] | 7.7% | [5.2, 10.3] |  |
| D, latency on | 0.10 | reactive | 83.7% | [79.3, 87.7] | 8.3% | [5.3, 11.7] |  |
| D, latency on | 0.10 | non_reactive | 74.3% | [69.3, 79.0] | 7.0% | [4.3, 10.0] |  |
| D, latency on | 0.05 | both | 78.5% | [74.2, 82.7] | 7.0% | [4.5, 9.7] |  |
| D, latency on | 0.05 | reactive | 82.3% | [78.0, 86.3] | 7.3% | [4.7, 10.3] |  |
| D, latency on | 0.05 | non_reactive | 74.7% | [69.7, 79.7] | 6.7% | [4.0, 9.7] |  |
| D, latency on | 0.01 | both | 78.0% | [73.7, 82.3] | 6.5% | [4.0, 9.3] |  |
| D, latency on | 0.01 | reactive | 80.7% | [76.3, 85.0] | 7.0% | [4.3, 10.0] |  |
| D, latency on | 0.01 | non_reactive | 75.3% | [70.3, 80.0] | 6.0% | [3.3, 8.7] |  |
| D, latency off | 0.05 | both | 88.8% | [85.8, 91.5] | 5.7% | [3.3, 8.2] |  |
| D, latency off | 0.05 | reactive | 94.7% | [92.0, 97.0] | 5.7% | [3.3, 8.3] |  |
| D, latency off | 0.05 | non_reactive | 83.0% | [78.7, 87.3] | 5.7% | [3.3, 8.3] |  |

## Where C crosses B and D (paired differences)

| eps | pair | merged, difference | 95% | at fault, difference | 95% |
|---|---|---|---|---|---|
| 0.20 | C - B | +2.5 pp | [0.3, 4.5] pp | +0.0 pp | [-1.3, 1.3] pp |
| 0.20 | C - D | +12.3 pp | [8.0, 16.7] pp | -7.3 pp | [-10.5, -4.3] pp |
| 0.10 | C - B | +3.2 pp | [1.3, 5.2] pp | +1.0 pp | [0.0, 2.3] pp |
| 0.10 | C - D | +12.8 pp | [8.8, 17.0] pp | -6.0 pp | [-8.8, -3.3] pp |
| 0.05 | C - B | +5.2 pp | [2.5, 7.8] pp | +1.7 pp | [0.5, 3.2] pp |
| 0.05 | C - D | +13.0 pp | [8.3, 17.7] pp | -5.3 pp | [-8.2, -2.5] pp |
| 0.05 | C - D, latency off | +2.7 pp | [-0.3, 5.7] pp | -4.0 pp | [-6.5, -1.8] pp |
| 0.01 | C - B | +8.0 pp | [5.0, 11.2] pp | +0.3 pp | [0.0, 1.0] pp |
| 0.01 | C - D | +10.5 pp | [5.8, 15.2] pp | -6.2 pp | [-9.0, -3.5] pp |

## Most merges within an allowed at-fault rate (read off the sweep; exploratory)

Each cell: the eps of that curve that merges most among those whose at-fault rate stays within the limit. `—`: no tested eps stays within it.

| allowed at fault | B | C | D, latency on | D, latency off |
|---|---|---|---|---|
| 0% | 86.3% (eps 0.05, at fault 0.0%) | — | — | — |
| 0.5% | 86.3% (eps 0.05, at fault 0.0%) | 88.5% (eps 0.01, at fault 0.3%) | — | — |
| 1% | 88.7% (eps 0.10, at fault 0.7%) | 88.5% (eps 0.01, at fault 0.3%) | — | — |
| 2% | 88.7% (eps 0.10, at fault 0.7%) | 91.8% (eps 0.10, at fault 1.7%) | — | — |
| 5% | 88.7% (eps 0.20, at fault 2.5%) | 91.8% (eps 0.10, at fault 1.7%) | — | — |
| 10% | 88.7% (eps 0.20, at fault 2.5%) | 91.8% (eps 0.10, at fault 1.7%) | 79.0% (eps 0.10, at fault 7.7%) | 88.8% (eps 0.05, at fault 5.7%) |

## Sensitivity at eps 0.05 (exploratory)

| run | arm | merged | at fault | collision |
|---|---|---|---|---|
| large noise, latency on | A | 86.7% | 12.0% | 10.3% |
| large noise, latency on | B | 86.3% | 0.0% | 3.3% |
| large noise, latency on | C | 91.5% | 1.7% | 1.0% |
| large noise, latency on | D | 78.5% | 7.0% | 6.5% |
| noise-none | A | 86.7% | 12.2% | 10.5% |
| noise-none | B | 87.5% | 0.0% | 3.0% |
| noise-none | C | 91.3% | 1.0% | 1.3% |
| noise-none | D | 80.3% | 6.2% | 6.8% |
| noise-small | A | 86.2% | 12.7% | 10.3% |
| noise-small | B | 86.5% | 0.0% | 3.7% |
| noise-small | C | 91.2% | 1.7% | 1.2% |
| noise-small | D | 79.7% | 5.8% | 6.5% |
| latency-zero | A | 86.7% | 12.0% | 10.3% |
| latency-zero | B | 86.3% | 0.0% | 3.3% |
| latency-zero | C | 91.5% | 1.7% | 1.0% |
| latency-zero | D | 88.8% | 5.7% | 5.5% |

A-C with latency off: the same outcome as with latency on in 1800 of 1800 runs.

Arm A has no margin, so its runs must not depend on eps: outcomes identical to eps 0.05 at eps 0.20, 0.10, 0.05, 0.01.

The figure is not split by traffic density: DESIGN.md section 12 allows a dense/sparse split only with boundaries from exiD quantiles, and none was declared.
