# Fault diagnosis: `heldout-abc-eps0.05`, arm C against B

- commit: `f311d9a71a5b7e8f5fab2d47ddad6d75b0d70308` (uncommitted changes)
- command: `python tools/fault_diagnosis.py --run heldout-abc-eps0.05 --arm C --against B --out /mnt/c/Users/pkpp1/projects/safety-funnel/results/reproduce/c-fault-diagnosis.md`
- run file: `results/runs/heldout-abc-eps0.05/` at commit `a5957dd`; seeds 1000-1299 (held_out); eps 0.05, latency work, noise large
- human thresholds (config/exid_scenes.yaml, training p95): leader 8.324, follower 12.863, following 6.222

Exploratory diagnostics (DESIGN.md section 9.6), not a result.

## What put the ego at fault

An episode can have more than one cause.

| arm | mode | n | at fault | leader | follower | following | collision |
|---|---|---|---|---|---|---|---|
| A | non_reactive | 300 | 36 | 20 | 12 | 10 | 13 |
| A | reactive | 300 | 36 | 19 | 5 | 10 | 11 |
| B | non_reactive | 300 | 0 | 0 | 0 | 0 | 0 |
| B | reactive | 300 | 0 | 0 | 0 | 0 | 0 |
| C | non_reactive | 300 | 6 | 3 | 2 | 3 | 0 |
| C | reactive | 300 | 4 | 3 | 0 | 3 | 0 |

## C's at-fault episodes, and B on the same seed and mode

| seed | mode | C: causes | u_lead | u_rear | B: outcome | B: at fault | B: u_lead |
|---|---|---|---|---|---|---|---|
| 1032 | non_reactive | leader, following | 9.705 | 1.254 | merged | no | 3.09 |
| 1040 | non_reactive | follower | 0.274 | 13.81 | merged | no | 0.25 |
| 1088 | non_reactive | following | 8.159 | None | merged | no | 1.409 |
| 1164 | non_reactive | leader, following | 15.043 | 0.763 | merged | no | 1.135 |
| 1169 | non_reactive | leader | 9.58 | None | merged | no | 0.108 |
| 1218 | non_reactive | follower | 0.214 | 14.435 | merged | no | 0.719 |
| 1032 | reactive | leader, following | 9.705 | 1.248 | merged | no | 3.09 |
| 1088 | reactive | following | 8.159 | None | merged | no | 1.409 |
| 1164 | reactive | leader, following | 15.043 | 0.763 | merged | no | 1.135 |
| 1169 | reactive | leader | 9.58 | None | merged | no | 0.108 |

B on those episodes: 10 merged

## Entry scenes of C (exiD-drawn, medians)

| | lead_gap [m] | lead_dv [m/s] | rear_gap [m] | rear_dv [m/s] |
|---|---|---|---|---|
| at fault | 9.5 (n 10) | -0.8 (n 10) | 77.6 (n 8) | 0.7 (n 8) |
| not at fault | 82.8 (n 568) | 3.6 (n 568) | 38.5 (n 376) | 3.4 (n 376) |

Longitudinal margins at look-ahead 0.5 / 1 / 2 s: B 11.47 / 11.47 / 11.47 m; C 0.13 / 0.61 / 2.39 m
