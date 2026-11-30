# Scene validation: drawn scenes against held-out exiD

- commit: `f20ee058523856cb1f5c4a695943b29d98c43e17`
- command: `python tools/scene_validation.py --seeds 0-249`
- seeds: 0-249 (250, design split)
- config: `config/exid_scenes.yaml` 2fcc723dc797, `config/exid_merge.yaml` bfef3cdd310f, `config/idm_params.yaml` 2f8dbb18f5d5

The generator reads the TRAINING recordings; the right-hand column is the 1342 merges and following samples of the held-out recordings it never saw. Columns are p5 / p25 / p50 / p75 / p95. Generated values are drawn within p5-p95 by construction, so their own p5 and p95 sit inside exiD's.

| quantity | drawn scenes | held-out exiD | n drawn | n exiD |
|---|---|---|---|---|
| entry speed [m/s] | 15.65 / 19.35 / 21.52 / 23.02 / 25.51 | 14.21 / 17.76 / 20.97 / 23.20 / 26.32 | 250 | 1342 |
| gap to the target-lane car ahead [m] | 13.2 / 39.4 / 83.2 / 134.8 / 199.7 | 9.4 / 42.9 / 86.3 / 135.8 / 225.3 | 239 | 1282 |
| its speed - ego's [m/s] | -1.04 / 1.16 / 3.32 / 6.37 / 10.55 | -1.99 / 1.68 / 4.33 / 8.07 / 15.85 | 239 | 1282 |
| gap to the target-lane car behind [m] | 7.3 / 22.7 / 48.2 / 85.8 / 131.8 | 2.7 / 17.4 / 38.2 / 75.5 / 161.3 | 156 | 713 |
| its speed - ego's [m/s] | -2.06 / 0.44 / 3.40 / 7.77 / 13.49 | -2.05 / 1.16 / 4.40 / 9.63 / 20.52 | 156 | 713 |
| lane 0 density [veh/km] | 2.5 / 5.0 / 7.5 / 10.0 / 15.0 | 0.0 / 4.4 / 7.1 / 10.0 / 17.5 | 250 | 12451 |
| other lanes' density [veh/km] | 2.5 / 2.5 / 5.0 / 7.5 / 10.0 | 1.6 / 3.2 / 4.4 / 6.3 / 9.3 | 500 | 14289 |
| lane 0, follower - leader speed [m/s] | -3.94 / -1.44 / -0.17 / 0.81 / 3.37 | -6.80 / -1.70 / -0.03 / 1.51 / 6.65 | 356 | 17724 |
| other lanes, follower - leader speed [m/s] | -3.24 / -0.96 / -0.00 / 1.01 / 3.25 | -6.01 / -1.20 / 0.00 / 1.28 / 5.73 | 590 | 113277 |

| presence | drawn scenes | held-out exiD |
|---|---|---|
| a target-lane car ahead | 0.956 | 0.955 |
| a target-lane car behind | 0.624 | 0.531 |

Redraws before acceptance over 250 scenes: crashes 0, infeasible 0, no_room 3. Speeds held inside their lane's p5-p95: 78 of 1841 cars (4.2%).

Density is counted on the 0.4 km stretch, so it moves in steps of 2.5 veh/km.

**The window's limit.** A car closing at the measured p95 speed difference behind a merging car (18.3 m/s) covers 358 m in t_max = 19.6 s, against a half-window of 200 m. No car enters the stretch during a run, so late arrivals from beyond it are missing; stated as a limit (DESIGN.md section 12).
