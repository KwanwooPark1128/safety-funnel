# Batch `reference-check-abc`

- commit: `7d29e5dc6bfc38e8f57ed70afa14bed7923892b6`
- command: `python tools/run_batch.py --name reference-check-abc --seeds 0-9 --jobs 8`
- seeds: 0-9 (10, split `design`)
- epsilon 0.05, latency `work`, noise `large`
- config: `config/exid_merge.yaml` bfef3cdd310f, `config/idm_params.yaml` 2f8dbb18f5d5, `config/margins.yaml` 7482a5c9be38, `config/prediction_error.yaml` 8058fa273214, `config/rss.yaml` fa28254af439, `config/exid_scenes.yaml` dc588dca8763, `config/frozen_v1.yaml` 93f777432476, `scenarios/manifest.yaml` 08a2ad920238
- started 2026-11-30T04:22:22+00:00, finished 2026-11-30T04:22:54+00:00

Outcomes per arm and traffic mode (DESIGN.md section 9.1). `induced`: traffic-traffic crashes in reactive runs. Fault (eval/rss.py, DESIGN.md section 9.2): `ego at fault` = runs where the ego was less safe than 95% of exiD's drivers in the same role (unsafe cut-in, unsafe following, or a collision that is its fault); `collision, ego at fault` on the same yardstick; `raw RSS` = runs with any danger the ego made on raw RSS, which flags most human merges too.

| arm | mode | n | merged | collision | off_road | stopped | timeout | invalid_scene | induced | ego at fault | collision, ego at fault | raw RSS, runs | void | planner fallbacks, median | planner wall p99, median [ms] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A | reactive | 10 | 10 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 9 | 0 | 0 | 39.6 |
| A | non_reactive | 10 | 8 | 1 | 1 | 0 | 0 | 0 | 0 | 1 | 0 | 9 | 0 | 0 | 44.6 |
| B | reactive | 10 | 9 | 0 | 0 | 1 | 0 | 0 | 0 | 0 | 0 | 7 | 1 | 0 | 41.9 |
| B | non_reactive | 10 | 8 | 1 | 0 | 1 | 0 | 0 | 0 | 0 | 0 | 7 | 1 | 0 | 38.6 |
| C | reactive | 10 | 10 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 9 | 0 | 0 | 41.3 |
| C | non_reactive | 10 | 9 | 0 | 1 | 0 | 0 | 0 | 0 | 1 | 0 | 8 | 0 | 0 | 56.9 |

Scenes redrawn before acceptance, summed over episodes (sim/scene.py): crashes 0, infeasible 0, no_room 0.

Wall times were taken under parallel load and are indicative only; the loop runs on counted work (src/sim/latency.py).
