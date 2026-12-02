# Fault diagnosis: `design-abc-eps0.05`, arm C against B

- commit: `bd5ca6e74bb090cd85c87fc382e31c45449b5997`
- command: `python tools/fault_diagnosis.py --run design-abc-eps0.05 --replay --jobs 12 --out results/2026-12-02-c-fault-diagnosis.md`
- run file: `results/runs/design-abc-eps0.05/` at commit `216330c`; seeds 0-249 (design); eps 0.05, latency work, noise large
- human thresholds (config/exid_scenes.yaml, training p95): leader 8.324, follower 12.863, following 6.222

Exploratory diagnostics (DESIGN.md section 9.6), not a result.

## What put the ego at fault

An episode can have more than one cause.

| arm | mode | n | at fault | leader | follower | following | collision |
|---|---|---|---|---|---|---|---|
| A | non_reactive | 250 | 37 | 22 | 9 | 16 | 8 |
| A | reactive | 250 | 35 | 20 | 7 | 16 | 6 |
| B | non_reactive | 250 | 0 | 0 | 0 | 0 | 0 |
| B | reactive | 250 | 0 | 0 | 0 | 0 | 0 |
| C | non_reactive | 250 | 10 | 5 | 4 | 3 | 1 |
| C | reactive | 250 | 8 | 5 | 2 | 3 | 0 |

## C's at-fault episodes, and B on the same seed and mode

| seed | mode | C: causes | u_lead | u_rear | B: outcome | B: at fault | B: u_lead |
|---|---|---|---|---|---|---|---|
| 6 | non_reactive | leader, following | 12.744 | 1.818 | merged | no | 1.935 |
| 15 | non_reactive | following | 6.964 | 2.201 | merged | no | 5.129 |
| 43 | non_reactive | leader | 11.819 | 2.722 | merged | no | 1.249 |
| 47 | non_reactive | leader | 9.477 | None | merged | no | 1.447 |
| 63 | non_reactive | leader, following | 21.358 | 1.203 | merged | no | 2.246 |
| 87 | non_reactive | follower | 0.373 | 16.96 | merged | no | 0.443 |
| 115 | non_reactive | follower | 0.387 | 16.011 | merged | no | 0.203 |
| 143 | non_reactive | follower | 1.276 | 19.604 | merged | no | 0.233 |
| 215 | non_reactive | follower, collision | 0.661 | 19.91 | merged | no | 0.28 |
| 232 | non_reactive | leader | 9.502 | 2.344 | merged | no | 1.238 |
| 6 | reactive | leader, following | 12.744 | 1.793 | merged | no | 1.934 |
| 15 | reactive | following | 6.964 | 2.151 | merged | no | 5.129 |
| 43 | reactive | leader | 11.819 | 2.697 | merged | no | 1.249 |
| 47 | reactive | leader | 9.477 | None | merged | no | 1.447 |
| 63 | reactive | leader, following | 21.358 | 1.204 | merged | no | 2.246 |
| 143 | reactive | follower | 1.273 | 19.248 | merged | no | 0.233 |
| 215 | reactive | follower | 0.649 | 13.075 | merged | no | 0.28 |
| 232 | reactive | leader | 9.502 | 2.241 | merged | no | 1.22 |

B on those episodes: 18 merged

## Entry scenes of C (exiD-drawn, medians)

| | lead_gap [m] | lead_dv [m/s] | rear_gap [m] | rear_dv [m/s] |
|---|---|---|---|---|
| at fault | 29.7 (n 18) | -0.5 (n 18) | 15.4 (n 16) | 1.2 (n 16) |
| not at fault | 85.4 (n 460) | 3.3 (n 460) | 48.9 (n 296) | 3.8 (n 296) |

Longitudinal margins at look-ahead 0.5 / 1 / 2 s: B 11.47 / 11.47 / 11.47 m; C 0.13 / 0.61 / 2.39 m

## The lane change in metres (replayed)

At the frame the ego's CoG crosses into lane 0 (where rss.assess and exiD read it). `need` is the RSS safe distance; `need/gap` is u.

| seed | mode | t [s] | ego v | leader gap | leader v | need | need/gap | follower gap | follower v | need | need/gap | replay = run file |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 6 | non_reactive | 3.66 | 22.8 | 5.5 | 25.7 | 69.9 | 12.7 | 106.4 | 28.9 | 193.4 | 1.8 | yes |
| 15 | non_reactive | 2.14 | 22.3 | 10.9 | 22.5 | 75.8 | 7.0 | 63.4 | 23.5 | 139.4 | 2.2 | yes |
| 43 | non_reactive | 3.66 | 20.6 | 4.5 | 25.9 | 53.3 | 11.8 | 46.9 | 21.8 | 127.6 | 2.7 | yes |
| 47 | non_reactive | 3.42 | 17.8 | 5.4 | 20.1 | 50.9 | 9.4 | — | — | — | — | yes |
| 63 | non_reactive | 2.16 | 27.0 | 4.8 | 26.3 | 101.7 | 21.2 | 147.9 | 28.7 | 177.7 | 1.2 | yes |
| 87 | non_reactive | 3.08 | 23.9 | 147.6 | 32.0 | 55.4 | 0.4 | 10.0 | 26.9 | 168.5 | 16.9 | yes |
| 115 | non_reactive | 2.92 | 18.6 | 72.1 | 29.2 | 28.3 | 0.4 | 9.4 | 23.6 | 149.1 | 15.9 | yes |
| 143 | non_reactive | 3.00 | 27.1 | 83.3 | 25.2 | 106.5 | 1.3 | 7.6 | 25.9 | 147.6 | 19.5 | yes |
| 215 | non_reactive | 3.24 | 21.9 | 85.7 | 27.4 | 56.9 | 0.7 | 7.1 | 23.6 | 141.2 | 19.8 | yes |
| 232 | non_reactive | 4.08 | 19.8 | 5.4 | 24.6 | 51.4 | 9.5 | 71.4 | 25.7 | 167.2 | 2.3 | yes |
| 6 | reactive | 3.66 | 22.8 | 5.5 | 25.7 | 69.9 | 12.7 | 106.5 | 28.7 | 190.9 | 1.8 | yes |
| 15 | reactive | 2.14 | 22.3 | 10.9 | 22.5 | 75.8 | 7.0 | 63.5 | 23.2 | 136.4 | 2.1 | yes |
| 43 | reactive | 3.66 | 20.6 | 4.5 | 25.9 | 53.3 | 11.8 | 47.0 | 21.7 | 126.6 | 2.7 | yes |
| 47 | reactive | 3.42 | 17.8 | 5.4 | 20.1 | 50.9 | 9.4 | — | — | — | — | yes |
| 63 | reactive | 2.16 | 27.0 | 4.8 | 26.3 | 101.7 | 21.2 | 147.9 | 28.7 | 177.9 | 1.2 | yes |
| 143 | reactive | 3.00 | 27.1 | 83.3 | 25.2 | 106.2 | 1.3 | 7.7 | 25.7 | 146.5 | 19.1 | yes |
| 215 | reactive | 3.24 | 21.7 | 85.8 | 27.4 | 55.9 | 0.7 | 8.9 | 20.8 | 115.4 | 13.0 | yes |
| 232 | reactive | 4.08 | 19.8 | 5.4 | 24.6 | 51.4 | 9.5 | 71.8 | 25.0 | 160.7 | 2.2 | yes |
