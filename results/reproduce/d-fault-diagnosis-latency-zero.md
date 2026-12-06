# Fault diagnosis: `heldout-d-eps0.05-latency-zero`, arm D against D

- commit: `f311d9a71a5b7e8f5fab2d47ddad6d75b0d70308` (uncommitted changes)
- command: `python tools/fault_diagnosis.py --run heldout-d-eps0.05-latency-zero --arm D --against D --out /mnt/c/Users/pkpp1/projects/safety-funnel/results/reproduce/d-fault-diagnosis-latency-zero.md`
- run file: `results/runs/heldout-d-eps0.05-latency-zero/` at commit `a5957dd`; seeds 1000-1299 (held_out); eps 0.05, latency zero, noise large
- human thresholds (config/exid_scenes.yaml, training p95): leader 8.324, follower 12.863, following 6.222

Exploratory diagnostics (DESIGN.md section 9.6), not a result.

## What put the ego at fault

An episode can have more than one cause.

| arm | mode | n | at fault | leader | follower | following | collision |
|---|---|---|---|---|---|---|---|
| D | non_reactive | 300 | 17 | 3 | 13 | 1 | 2 |
| D | reactive | 300 | 17 | 6 | 11 | 1 | 0 |

## D's at-fault episodes, and D on the same seed and mode

| seed | mode | D: causes | u_lead | u_rear | D: outcome | D: at fault | D: u_lead |
|---|---|---|---|---|---|---|---|
| 1001 | non_reactive | follower | 2.579 | 54.466 | merged | follower | 2.579 |
| 1012 | non_reactive | follower | 0.876 | 166.176 | merged | follower | 0.876 |
| 1029 | non_reactive | follower | 1.416 | 207.968 | merged | follower | 1.416 |
| 1032 | non_reactive | leader, following | 9.391 | 1.277 | merged | leader, following | 9.391 |
| 1040 | non_reactive | follower, collision | 0.26 | 14.54 | collision | follower, collision | 0.26 |
| 1047 | non_reactive | leader | 8.902 | 2.298 | merged | leader | 8.902 |
| 1056 | non_reactive | follower | 1.133 | 22.691 | merged | follower | 1.133 |
| 1058 | non_reactive | follower | 0.51 | 209.175 | merged | follower | 0.51 |
| 1064 | non_reactive | follower | 1.634 | 317.246 | off_road | follower | 1.634 |
| 1077 | non_reactive | follower | 2.362 | 47.765 | merged | follower | 2.362 |
| 1088 | non_reactive | follower | 1.037 | 19.969 | merged | follower | 1.037 |
| 1100 | non_reactive | follower | 0.76 | 302.817 | merged | follower | 0.76 |
| 1163 | non_reactive | follower | 0.691 | 246.284 | merged | follower | 0.691 |
| 1164 | non_reactive | leader | 9.666 | 0.794 | merged | leader | 9.666 |
| 1193 | non_reactive | collision | None | None | collision | collision | None |
| 1233 | non_reactive | follower | 2.609 | 19.52 | off_road | follower | 2.609 |
| 1299 | non_reactive | follower | 1.755 | 41.304 | off_road | follower | 1.755 |
| 1001 | reactive | follower | 2.596 | 32.796 | merged | follower | 2.596 |
| 1012 | reactive | follower | 0.841 | 20.479 | merged | follower | 0.841 |
| 1029 | reactive | follower | 1.416 | 20.676 | merged | follower | 1.416 |
| 1032 | reactive | leader, following | 9.391 | 1.267 | merged | leader, following | 9.391 |
| 1047 | reactive | leader | 17.345 | 2.2 | merged | leader | 17.345 |
| 1058 | reactive | follower | 0.51 | 66.661 | merged | follower | 0.51 |
| 1064 | reactive | follower | 1.558 | 20.917 | merged | follower | 1.558 |
| 1074 | reactive | leader | 9.502 | 1.708 | merged | leader | 9.502 |
| 1077 | reactive | follower | 2.362 | 18.271 | merged | follower | 2.362 |
| 1100 | reactive | follower | 0.744 | 35.427 | merged | follower | 0.744 |
| 1102 | reactive | leader | 8.431 | None | merged | leader | 8.431 |
| 1145 | reactive | leader | 9.938 | 1.708 | merged | leader | 9.938 |
| 1163 | reactive | follower | 0.649 | 21.711 | merged | follower | 0.649 |
| 1164 | reactive | leader | 9.666 | 0.794 | merged | leader | 9.666 |
| 1242 | reactive | follower | 0.385 | 20.677 | timeout | follower | 0.385 |
| 1282 | reactive | follower | 0.311 | 13.367 | merged | follower | 0.311 |
| 1299 | reactive | follower | 0.903 | 38.937 | merged | follower | 0.903 |

D on those episodes: 2 collision at fault, 28 merged at fault, 3 off_road at fault, 1 timeout at fault

## Entry scenes of D (exiD-drawn, medians)

| | lead_gap [m] | lead_dv [m/s] | rear_gap [m] | rear_dv [m/s] |
|---|---|---|---|---|
| at fault | 67.7 (n 34) | 2.0 (n 34) | 7.7 (n 33) | 3.3 (n 33) |
| not at fault | 82.8 (n 544) | 3.6 (n 544) | 40.7 (n 351) | 3.3 (n 351) |

Longitudinal margins at look-ahead 0.5 / 1 / 2 s: D 0.13 / 0.52 / 2.01 m
