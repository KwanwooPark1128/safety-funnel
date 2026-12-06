# Fault diagnosis: `heldout-d-eps0.05`, arm D against D

- commit: `f311d9a71a5b7e8f5fab2d47ddad6d75b0d70308` (uncommitted changes)
- command: `python tools/fault_diagnosis.py --run heldout-d-eps0.05 --arm D --against D --out /mnt/c/Users/pkpp1/projects/safety-funnel/results/reproduce/d-fault-diagnosis.md`
- run file: `results/runs/heldout-d-eps0.05/` at commit `a5957dd`; seeds 1000-1299 (held_out); eps 0.05, latency work, noise large
- human thresholds (config/exid_scenes.yaml, training p95): leader 8.324, follower 12.863, following 6.222

Exploratory diagnostics (DESIGN.md section 9.6), not a result.

## What put the ego at fault

An episode can have more than one cause.

| arm | mode | n | at fault | leader | follower | following | collision |
|---|---|---|---|---|---|---|---|
| D | non_reactive | 300 | 20 | 1 | 9 | 4 | 10 |
| D | reactive | 300 | 22 | 2 | 13 | 4 | 4 |

## D's at-fault episodes, and D on the same seed and mode

| seed | mode | D: causes | u_lead | u_rear | D: outcome | D: at fault | D: u_lead |
|---|---|---|---|---|---|---|---|
| 1001 | non_reactive | follower | 3.073 | 42.615 | merged | follower | 3.073 |
| 1003 | non_reactive | collision | None | None | collision | collision | None |
| 1012 | non_reactive | collision | 0.845 | None | collision | collision | 0.845 |
| 1029 | non_reactive | collision | 1.199 | None | collision | collision | 1.199 |
| 1032 | non_reactive | leader, following | 9.453 | 1.273 | merged | leader, following | 9.453 |
| 1040 | non_reactive | follower | 0.253 | 14.102 | merged | follower | 0.253 |
| 1047 | non_reactive | collision | None | None | collision | collision | None |
| 1049 | non_reactive | collision | 0.636 | None | collision | collision | 0.636 |
| 1055 | non_reactive | collision | None | None | collision | collision | None |
| 1056 | non_reactive | follower | 1.282 | 19.251 | off_road | follower | 1.282 |
| 1058 | non_reactive | follower, collision | 0.527 | 72.575 | collision | follower, collision | 0.527 |
| 1077 | non_reactive | follower | 3.045 | 31.928 | merged | follower | 3.045 |
| 1146 | non_reactive | following | 1.414 | 6.446 | merged | following | 1.414 |
| 1177 | non_reactive | collision | None | None | collision | collision | None |
| 1195 | non_reactive | follower, collision | 0.146 | 120.596 | collision | follower, collision | 0.146 |
| 1230 | non_reactive | following | 4.887 | 7.448 | merged | following | 4.887 |
| 1231 | non_reactive | follower, collision | 0.677 | 13.271 | collision | follower, collision | 0.677 |
| 1233 | non_reactive | follower | 2.517 | 23.366 | merged | follower | 2.517 |
| 1251 | non_reactive | follower | 0.964 | 28.073 | merged | follower | 0.964 |
| 1276 | non_reactive | following | 1.053 | 1.716 | off_road | following | 1.053 |
| 1001 | reactive | follower | 3.073 | 36.004 | merged | follower | 3.073 |
| 1002 | reactive | follower | 0.0 | 31.934 | stopped | follower | 0.0 |
| 1012 | reactive | follower | 0.845 | 23.662 | merged | follower | 0.845 |
| 1017 | reactive | follower | 0.16 | 61.892 | merged | follower | 0.16 |
| 1029 | reactive | follower | 1.199 | 61.814 | merged | follower | 1.199 |
| 1032 | reactive | leader, following | 9.453 | 1.263 | merged | leader, following | 9.453 |
| 1047 | reactive | collision | None | None | collision | collision | None |
| 1055 | reactive | collision | None | None | collision | collision | None |
| 1058 | reactive | follower | 0.527 | 49.893 | off_road | follower | 0.527 |
| 1076 | reactive | follower | 0.019 | 23.95 | merged | follower | 0.019 |
| 1077 | reactive | follower | 3.045 | 21.314 | merged | follower | 3.045 |
| 1094 | reactive | follower | 0.249 | 25.395 | stopped | follower | 0.249 |
| 1143 | reactive | follower | 0.028 | 20.289 | stopped | follower | 0.028 |
| 1145 | reactive | collision | None | None | collision | collision | None |
| 1146 | reactive | following | 1.414 | 5.259 | merged | following | 1.414 |
| 1177 | reactive | follower | 1.307 | 19.607 | off_road | follower | 1.307 |
| 1195 | reactive | follower | 0.146 | 29.034 | off_road | follower | 0.146 |
| 1222 | reactive | collision | None | None | collision | collision | None |
| 1230 | reactive | following | 4.887 | 6.038 | merged | following | 4.887 |
| 1251 | reactive | follower | 0.964 | 15.052 | merged | follower | 0.964 |
| 1276 | reactive | following | 1.053 | 1.712 | off_road | following | 1.053 |
| 1291 | reactive | leader | 16.834 | 1.977 | merged | leader | 16.834 |

D on those episodes: 14 collision at fault, 19 merged at fault, 6 off_road at fault, 3 stopped at fault

## Entry scenes of D (exiD-drawn, medians)

| | lead_gap [m] | lead_dv [m/s] | rear_gap [m] | rear_dv [m/s] |
|---|---|---|---|---|
| at fault | 70.6 (n 41) | 3.9 (n 41) | 25.9 (n 41) | 8.6 (n 41) |
| not at fault | 83.4 (n 537) | 3.5 (n 537) | 42.0 (n 343) | 3.2 (n 343) |

Longitudinal margins at look-ahead 0.5 / 1 / 2 s: D 0.13 / 0.52 / 2.01 m
