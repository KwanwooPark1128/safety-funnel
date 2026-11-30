# Batch `design-abc-eps0.10`

- commit: `778f8701eb815bbdb40762415f355386f62a88b0`
- command: `python tools/run_batch.py --name design-abc-eps0.10 --seeds 0-249 --epsilon 0.1 --jobs 6`
- seeds: 0-249 (250, split `design`)
- epsilon 0.1, latency `work`, noise `large`
- config: `config/exid_merge.yaml` bfef3cdd310f, `config/idm_params.yaml` 2f8dbb18f5d5, `config/margins.yaml` 7482a5c9be38, `config/prediction_error.yaml` 8058fa273214, `config/rss.yaml` fa28254af439, `config/exid_scenes.yaml` dc588dca8763, `config/frozen_v1.yaml` 93f777432476, `scenarios/manifest.yaml` 08a2ad920238
- started 2026-11-30T05:56:57+00:00, finished 2026-11-30T06:34:59+00:00

Outcomes per arm and traffic mode (DESIGN.md section 9.1). `induced`: traffic-traffic crashes in reactive runs. Fault (eval/rss.py, DESIGN.md section 9.2): `ego at fault` = runs where the ego was less safe than 95% of exiD's drivers in the same role (unsafe cut-in, unsafe following, or a collision that is its fault); `collision, ego at fault` on the same yardstick; `raw RSS` = runs with any danger the ego made on raw RSS, which flags most human merges too.

| arm | mode | n | merged | collision | off_road | stopped | timeout | invalid_scene | induced | ego at fault | collision, ego at fault | raw RSS, runs | void | planner fallbacks, median | planner wall p99, median [ms] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A | reactive | 250 | 239 | 6 | 4 | 0 | 1 | 0 | 0 | 35 | 6 | 179 | 0 | 0 | 91.7 |
| A | non_reactive | 250 | 209 | 35 | 5 | 0 | 1 | 0 | 0 | 37 | 8 | 179 | 1 | 0 | 105.2 |
| B | reactive | 250 | 235 | 0 | 6 | 6 | 3 | 0 | 0 | 2 | 0 | 163 | 12 | 0 | 113.0 |
| B | non_reactive | 250 | 216 | 15 | 8 | 6 | 5 | 0 | 0 | 2 | 0 | 161 | 13 | 0 | 110.9 |
| C | reactive | 250 | 242 | 0 | 2 | 3 | 3 | 0 | 0 | 12 | 0 | 175 | 6 | 0 | 114.5 |
| C | non_reactive | 250 | 230 | 10 | 4 | 3 | 3 | 0 | 0 | 15 | 1 | 174 | 6 | 0 | 100.8 |

Scenes redrawn before acceptance, summed over episodes (sim/scene.py): crashes 0, infeasible 0, no_room 24.

Wall times were taken under parallel load and are indicative only; the loop runs on counted work (src/sim/latency.py).
