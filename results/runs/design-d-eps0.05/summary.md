# Batch `design-d-eps0.05`

- commit: `216330cd2d0e11b7d2421b51831db7edb0c5ecfa`
- command: `python tools/run_batch.py --name design-d-eps0.05 --seeds 0-249 --arms D --epsilon 0.05 --jobs 6`
- seeds: 0-249 (250, split `design`)
- epsilon 0.05, latency `work`, noise `large`
- config: `config/exid_merge.yaml` bfef3cdd310f, `config/idm_params.yaml` 2f8dbb18f5d5, `config/margins.yaml` 4ad376c017ed, `config/prediction_error.yaml` 8058fa273214, `config/rss.yaml` fa28254af439, `config/exid_scenes.yaml` dc588dca8763, `config/frozen_v1.yaml` 93f777432476, `scenarios/manifest.yaml` 1dfda0685960
- started 2026-12-01T08:38:23+00:00, finished 2026-12-01T08:57:45+00:00

Outcomes per arm and traffic mode (DESIGN.md section 9.1). `induced`: traffic-traffic crashes in reactive runs. Fault (eval/rss.py, DESIGN.md section 9.2): `ego at fault` = runs where the ego was less safe than 95% of exiD's drivers in the same role (unsafe cut-in, unsafe following, or a collision that is its fault); `collision, ego at fault` on the same yardstick; `raw RSS` = runs with any danger the ego made on raw RSS, which flags most human merges too.

| arm | mode | n | merged | collision | off_road | stopped | timeout | invalid_scene | induced | ego at fault | collision, ego at fault | raw RSS, runs | void | planner fallbacks, median | planner wall p99, median [ms] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| D | reactive | 250 | 217 | 8 | 15 | 9 | 1 | 0 | 0 | 18 | 7 | 172 | 19 | 0 | 2710.3 |
| D | non_reactive | 250 | 196 | 37 | 8 | 8 | 1 | 0 | 0 | 16 | 9 | 174 | 16 | 0 | 2776.0 |

Scenes redrawn before acceptance, summed over episodes (sim/scene.py): crashes 0, infeasible 0, no_room 8.

Wall times were taken under parallel load and are indicative only; the loop runs on counted work (src/sim/latency.py).
