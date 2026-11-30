# Batch `check-abc`

- commit: `778f8701eb815bbdb40762415f355386f62a88b0`
- command: `python tools/run_batch.py --name check-abc --seeds 0-9`
- seeds: 0-9 (10, split `design`)
- epsilon 0.05, latency `work`, noise `large`
- config: `config/exid_merge.yaml` bfef3cdd310f, `config/idm_params.yaml` 2f8dbb18f5d5, `config/margins.yaml` 7482a5c9be38, `config/prediction_error.yaml` 8058fa273214, `config/rss.yaml` fa28254af439, `config/exid_scenes.yaml` dc588dca8763, `config/frozen_v1.yaml` 93f777432476, `scenarios/manifest.yaml` 08a2ad920238
- started 2026-11-30T04:40:13+00:00, finished 2026-11-30T04:41:25+00:00

Outcomes per arm and traffic mode (DESIGN.md section 9.1). `induced`: traffic-traffic crashes in reactive runs. Fault (eval/rss.py, DESIGN.md section 9.2): `ego at fault` = runs where the ego was less safe than 95% of exiD's drivers in the same role (unsafe cut-in, unsafe following, or a collision that is its fault); `collision, ego at fault` on the same yardstick; `raw RSS` = runs with any danger the ego made on raw RSS, which flags most human merges too.

| arm | mode | n | merged | collision | off_road | stopped | timeout | invalid_scene | induced | ego at fault | collision, ego at fault | raw RSS, runs | void | planner fallbacks, median | planner wall p99, median [ms] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A | reactive | 10 | 10 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 9 | 0 | 0 | 168.7 |
| A | non_reactive | 10 | 8 | 1 | 1 | 0 | 0 | 0 | 0 | 1 | 0 | 9 | 0 | 0 | 127.8 |
| B | reactive | 10 | 9 | 0 | 0 | 1 | 0 | 0 | 0 | 0 | 0 | 7 | 1 | 0 | 131.4 |
| B | non_reactive | 10 | 8 | 1 | 0 | 1 | 0 | 0 | 0 | 0 | 0 | 7 | 1 | 0 | 178.5 |
| C | reactive | 10 | 10 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 9 | 0 | 0 | 159.9 |
| C | non_reactive | 10 | 9 | 0 | 1 | 0 | 0 | 0 | 0 | 1 | 0 | 8 | 0 | 0 | 156.7 |

Scenes redrawn before acceptance, summed over episodes (sim/scene.py): crashes 0, infeasible 0, no_room 0.

Wall times were taken under parallel load and are indicative only; the loop runs on counted work (src/sim/latency.py).
