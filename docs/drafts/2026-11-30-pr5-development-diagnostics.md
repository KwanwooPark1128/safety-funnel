# §9.6 diagnostics from PR #5 development logs

> **Development, not reproducible here.** These are descriptive diagnostics over an archived personal-code run, not team-main results and not report/presentation evidence. No simulation, retuning, or code change was performed. The bundle identifies source commit `d0b9c250bff890d14edfc94dddd99f4d9140639e`, design seeds 1–32, 32 episodes per arm and mode, and latency switched off.

## Inputs inspected

- `results/safety_funnels_abcd_design32_cpu_20261120_131554/REPORT_KO.md`
- `results/safety_funnels_abcd_design32_cpu_20261120_131554/RUN.json`
- `results/safety_funnels_abcd_design32_cpu_20261120_131554/FALLBACK_DIAGNOSTICS.json`
- `results/safety_funnels_abcd_design32_cpu_20261120_131554/seed_*/{reactive,non_reactive}/{A,B,C,D}/RESULT.json`
- `results/safety_funnels_abcd_design32_cpu_20261120_131554/seed_*/{reactive,non_reactive}/{A,B,C,D}/plans.json.gz`

The evidence archive itself was `sf_team_research_evidence_20261125_v2.zip`, SHA-256 `4ae6fced263bc4972cc4b83ac59605be40d7d32c45476348243f740bfd3b88e2`.

## 1. Outcome breakdown per arm and mode

Exclusive `episode.outcome` counts from the 32 archived `RESULT.json` files in each arm/mode:

| Mode | Arm | merged | collision | off_road | stopped |
|---|---:|---:|---:|---:|---:|
| reactive | A | 27 | 0 | 5 | 0 |
| reactive | B | 27 | 0 | 5 | 0 |
| reactive | C | 27 | 0 | 3 | 2 |
| reactive | D | 32 | 0 | 0 | 0 |
| non_reactive | A | 22 | 5 | 5 | 0 |
| non_reactive | B | 22 | 5 | 5 | 0 |
| non_reactive | C | 25 | 3 | 3 | 1 |
| non_reactive | D | 28 | 3 | 1 | 0 |

`void` is separately flagged and may overlap these categories. The archived report’s strict-success count uses additional conditions, so it is not the same as merged count.

## 2. C rejection and fallback evidence

`FALLBACK_DIAGNOSTICS.json` aggregates counters across fallback-plan rows; candidate-rejection totals are repeated checks across planning ticks, not unique candidate scenes.

| Mode | C plan rows | Fallback rows | Fallback rows marked margin out of support | Fallback binding: road / friction / speed | Summed `rej_gap_clearance` |
|---|---:|---:|---:|---:|---:|
| reactive | 4,834 | 1,055 | 1,055 | 910 / 102 / 43 | 8,282 |
| non_reactive | 4,876 | 1,226 | 1,226 | 1,092 / 120 / 14 | 11,286 |

This shows that the logged C fallback is commonly associated with road-bound rejection, while all fallback rows are also flagged outside the configured margin support. It does **not** establish that the margin caused the fallback. The aggregate rejection counters do not identify the first overlap time `τ` or replay the same candidate with B's or zero margin. C plan rows had empty `gap_candidate_events`; the archived outputs do not contain the required per-candidate counterfactual record. Those parts of diagnostic 2 remain unanswerable without a new run, which was not performed.

## 3. D's merged-only trajectories through C's filter

Not recoverable from these files. D's `plans.json.gz` rows preserve solver diagnostics and selected-plan summary fields, but not the full selected trajectory samples required to run C's envelope and margin filter. No stored D-through-C cross-filter result was found. Search-versus-margin attribution for D-only merges must remain **unknown**; it must not be inferred from the A–D success counts.

## 4. C failure timeline

The saved plan rows do retain `t_obs`, fallback flags, selected terminal speed, and margin-support fields, so a limited descriptive timeline is possible:

| Mode | Median first out-of-support time | Median first fallback time | Median fallback calls per episode | Median last fallback time |
|---|---:|---:|---:|---:|
| reactive | 1.55 s | 4.70 s | 5.0 | 14.25 s |
| non_reactive | 1.55 s | 4.65 s | 15.5 | 13.80 s |

These are medians across the 32 episodes in each mode, calculated from archived plan timestamps. The ordering—support flags appearing before the median first fallback—is descriptive only. It does not prove a causal spiral from fallback to speed loss to support exit. The logs lack a recorded counterfactual and do not establish what would have happened under another margin.

## Reproduction commands used

All data reads used Python's standard `json`, `gzip`, `pathlib`, `collections`, and `statistics` modules over the paths above. For example, the outcome table comes from grouping `RESULT.json` by `episode.outcome`; the fallback table comes from the archived `FALLBACK_DIAGNOSTICS.json`; timing comes from sorting each `plans.json.gz` episode's rows by `t_obs` and reading the recorded fields. No planner or simulator code was imported.

## Interpretation boundary

This diagnostic narrows what the stored archive supports: C has many fallback calls, its fallback binding is mostly recorded as road bounds, and its fallback trajectories are marked outside margin support. The files do not identify the first rejected-candidate overlap, the same-candidate B/no-margin outcome, or D's trajectory through C's filter. These logs remain development-only and cannot replace the team's reproducible design-split batch or the §9.5 safety-versus-merge figure.
