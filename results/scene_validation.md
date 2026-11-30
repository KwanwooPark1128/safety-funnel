# Scene validation: drawn scenes against held-out exiD

- commit: `117eb6d4780ae2aea7fdc7e299985dc033698e40`
- command: `python tools/scene_validation.py --seeds 0-249`
- seeds: 0-249 (250, design split)
- config: `config/exid_scenes.yaml` dc588dca8763, `config/exid_merge.yaml` bfef3cdd310f, `config/idm_params.yaml` 2f8dbb18f5d5

The generator reads the TRAINING recordings; the right-hand column is the 1342 merges and following samples of the held-out recordings it never saw. Columns are p1 / p5 / p25 / p50 / p75 / p95 / p99. Traffic values are drawn within the training recordings' p1-p99, so their own p1 and p99 sit inside those; the tails are where a too-narrow draw shows.

| quantity | drawn scenes | held-out exiD | n drawn | n exiD |
|---|---|---|---|---|
| entry speed [m/s] | 12.16 / 14.31 / 19.18 / 21.54 / 23.23 / 26.61 / 28.59 | 12.64 / 14.21 / 17.76 / 20.97 / 23.20 / 26.32 / 28.98 | 250 | 1342 |
| gap to the target-lane car ahead [m] | 4.0 / 8.3 / 33.6 / 83.5 / 150.1 / 239.2 / 285.8 | 2.6 / 9.4 / 42.9 / 86.3 / 135.8 / 225.3 / 307.5 | 239 | 1282 |
| its speed - ego's [m/s] | -3.82 / -2.03 / 0.64 / 3.17 / 6.59 / 12.56 / 18.02 | -5.22 / -1.99 / 1.68 / 4.33 / 8.07 / 15.85 / 21.93 | 239 | 1282 |
| gap to the target-lane car behind [m] | 2.2 / 4.8 / 20.3 / 48.6 / 94.8 / 153.4 / 192.5 | -0.1 / 2.7 / 17.4 / 38.2 / 75.5 / 161.3 / 197.3 | 156 | 713 |
| its speed - ego's [m/s] | -6.24 / -3.30 / -0.03 / 3.43 / 8.17 / 15.78 / 20.88 | -5.76 / -2.05 / 1.16 / 4.40 / 9.63 / 20.52 / 26.50 | 156 | 713 |
| lane 0 density [veh/km] | 0.0 / 0.0 / 5.0 / 7.5 / 10.0 / 15.0 / 17.5 | 0.0 / 0.0 / 4.4 / 7.1 / 10.0 / 17.5 / 26.7 | 250 | 12451 |
| other lanes' density [veh/km] | 0.0 / 2.5 / 2.5 / 5.0 / 7.5 / 12.5 / 15.0 | 0.6 / 1.6 / 3.2 / 4.4 / 6.3 / 9.3 / 11.5 | 500 | 14289 |
| lane 0, follower - leader speed [m/s] | -9.77 / -6.51 / -1.46 / -0.11 / 1.06 / 5.18 / 8.54 | -11.22 / -6.80 / -1.70 / -0.03 / 1.51 / 6.65 / 11.64 | 732 | 17724 |
| other lanes, follower - leader speed [m/s] | -9.38 / -5.28 / -1.14 / 0.08 / 1.19 / 4.86 / 8.64 | -10.90 / -6.01 / -1.20 / 0.00 / 1.28 / 5.73 / 10.68 | 659 | 113277 |

| presence | drawn scenes | held-out exiD |
|---|---|---|
| a target-lane car ahead | 0.956 | 0.955 |
| a target-lane car behind | 0.624 | 0.531 |

Redraws before acceptance over 250 scenes: crashes 0, infeasible 0, no_room 4. Speeds held inside their lane's p1-p99: 65 of 2275 cars (2.9%).

Density is counted on the 0.4 km stretch, so it moves in steps of 2.5 veh/km.

**The window.** No car enters during a run, so lane 0 reaches back as far as a car closing at the largest speed difference drawn behind a merging car (p99, 24.9 m/s) comes from in t_max = 19.6 s: 489 m. The other lanes keep 200 m each way; a fast arrival from farther back in them is missing, which matters only once the ego is in lane 1 (DESIGN.md section 12).
