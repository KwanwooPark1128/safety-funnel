# Batch `heldout-abc-eps0.01`

- commit: `a5957dd835f45fc1dc3ed9ec07b0013e333aa4cc`
- command: `python tools/run_batch.py --name heldout-abc-eps0.01 --seeds 1000-1299 --epsilon 0.01 --jobs 30`
- seeds: 1000-1299 (300, split `held_out`)
- epsilon 0.01, latency `work`, noise `large`
- config: `config/exid_merge.yaml` bfef3cdd310f, `config/idm_params.yaml` 2f8dbb18f5d5, `config/margins.yaml` 4ad376c017ed, `config/prediction_error.yaml` 8058fa273214, `config/rss.yaml` fa28254af439, `config/exid_scenes.yaml` dc588dca8763, `config/frozen_v1.yaml` 7644cd530079, `scenarios/manifest.yaml` 1dfda0685960
- started 2026-12-02T06:25:21+00:00, finished 2026-12-02T06:28:12+00:00

Outcomes per arm and traffic mode (DESIGN.md section 9.1). `induced`: traffic-traffic crashes in reactive runs. Fault (eval/rss.py, DESIGN.md section 9.2): `ego at fault` = runs where the ego was less safe than 95% of exiD's drivers in the same role (unsafe cut-in, unsafe following, or a collision that is its fault); `collision, ego at fault` on the same yardstick; `raw RSS` = runs with any danger the ego made on raw RSS, which flags most human merges too.

| arm | mode | n | merged | collision | off_road | stopped | timeout | invalid_scene | induced | ego at fault | collision, ego at fault | raw RSS, runs | void | planner fallbacks, median | planner wall p99, median [ms] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A | reactive | 300 | 280 | 11 | 5 | 3 | 1 | 0 | 0 | 36 | 11 | 202 | 5 | 0 | 26.9 |
| A | non_reactive | 300 | 240 | 51 | 5 | 2 | 2 | 0 | 0 | 36 | 13 | 203 | 4 | 0 | 27.3 |
| B | reactive | 300 | 247 | 0 | 13 | 24 | 16 | 0 | 0 | 0 | 0 | 145 | 54 | 0 | 26.7 |
| B | non_reactive | 300 | 236 | 6 | 13 | 24 | 21 | 0 | 0 | 0 | 0 | 143 | 57 | 0 | 26.8 |
| C | reactive | 300 | 270 | 0 | 10 | 10 | 10 | 0 | 0 | 1 | 0 | 180 | 26 | 0 | 27.0 |
| C | non_reactive | 300 | 261 | 4 | 11 | 11 | 13 | 0 | 0 | 1 | 0 | 179 | 27 | 0 | 26.6 |

Scenes redrawn before acceptance, summed over episodes (sim/scene.py): crashes 0, infeasible 0, no_room 60.

Wall times were taken under parallel load and are indicative only; the loop runs on counted work (src/sim/latency.py).
