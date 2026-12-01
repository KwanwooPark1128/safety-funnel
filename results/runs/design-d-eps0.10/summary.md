# Batch `design-d-eps0.10`

- commit: `fe37f6e61a1557cb99a2d09652c175b131f2f4b6`
- command: `python tools/run_batch.py --name design-d-eps0.10 --seeds 0-249 --arms D --epsilon 0.1 --jobs 30`
- seeds: 0-249 (250, split `design`)
- epsilon 0.1, latency `work`, noise `large`
- config: `config/exid_merge.yaml` bfef3cdd310f, `config/idm_params.yaml` 2f8dbb18f5d5, `config/margins.yaml` 4ad376c017ed, `config/prediction_error.yaml` 8058fa273214, `config/rss.yaml` fa28254af439, `config/exid_scenes.yaml` dc588dca8763, `config/frozen_v1.yaml` 93f777432476, `scenarios/manifest.yaml` 1dfda0685960
- started 2026-12-01T09:45:08+00:00, finished 2026-12-01T10:01:32+00:00

Outcomes per arm and traffic mode (DESIGN.md section 9.1). `induced`: traffic-traffic crashes in reactive runs. Fault (eval/rss.py, DESIGN.md section 9.2): `ego at fault` = runs where the ego was less safe than 95% of exiD's drivers in the same role (unsafe cut-in, unsafe following, or a collision that is its fault); `collision, ego at fault` on the same yardstick; `raw RSS` = runs with any danger the ego made on raw RSS, which flags most human merges too.

| arm | mode | n | merged | collision | off_road | stopped | timeout | invalid_scene | induced | ego at fault | collision, ego at fault | raw RSS, runs | void | planner fallbacks, median | planner wall p99, median [ms] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| D | reactive | 250 | 211 | 10 | 18 | 8 | 3 | 0 | 0 | 24 | 10 | 177 | 14 | 0 | 10108.0 |
| D | non_reactive | 250 | 195 | 39 | 10 | 5 | 1 | 0 | 0 | 23 | 14 | 178 | 13 | 0 | 11436.3 |

Scenes redrawn before acceptance, summed over episodes (sim/scene.py): crashes 0, infeasible 0, no_room 8.

Wall times were taken under parallel load and are indicative only; the loop runs on counted work (src/sim/latency.py).
