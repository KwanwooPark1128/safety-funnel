# Batch `reference-check-d`

- commit: `5c67f15888b64eb4fd7b67c2ea80a5584cdd8f44`
- command: `python tools/run_batch.py --name reference-check-d --seeds 0-9 --arms D --jobs 8`
- seeds: 0-9 (10, split `design`)
- epsilon 0.05, latency `work`, noise `large`
- config: `config/exid_merge.yaml` bfef3cdd310f, `config/idm_params.yaml` 2f8dbb18f5d5, `config/margins.yaml` 4ad376c017ed, `config/prediction_error.yaml` 8058fa273214, `config/rss.yaml` fa28254af439, `config/exid_scenes.yaml` dc588dca8763, `config/frozen_v1.yaml` 93f777432476, `scenarios/manifest.yaml` 08a2ad920238
- started 2026-11-30T13:39:08+00:00, finished 2026-11-30T13:41:36+00:00

Outcomes per arm and traffic mode (DESIGN.md section 9.1). `induced`: traffic-traffic crashes in reactive runs. Fault (eval/rss.py, DESIGN.md section 9.2): `ego at fault` = runs where the ego was less safe than 95% of exiD's drivers in the same role (unsafe cut-in, unsafe following, or a collision that is its fault); `collision, ego at fault` on the same yardstick; `raw RSS` = runs with any danger the ego made on raw RSS, which flags most human merges too.

| arm | mode | n | merged | collision | off_road | stopped | timeout | invalid_scene | induced | ego at fault | collision, ego at fault | raw RSS, runs | void | planner fallbacks, median | planner wall p99, median [ms] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| D | reactive | 10 | 8 | 2 | 0 | 0 | 0 | 0 | 0 | 1 | 1 | 9 | 0 | 0 | 8514.0 |
| D | non_reactive | 10 | 7 | 3 | 0 | 0 | 0 | 0 | 0 | 1 | 1 | 9 | 0 | 0 | 7701.8 |

Scenes redrawn before acceptance, summed over episodes (sim/scene.py): crashes 0, infeasible 0, no_room 0.

Wall times were taken under parallel load and are indicative only; the loop runs on counted work (src/sim/latency.py).
