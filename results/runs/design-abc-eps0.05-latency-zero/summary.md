# Batch `design-abc-eps0.05-latency-zero`

- commit: `778f8701eb815bbdb40762415f355386f62a88b0`
- command: `python tools/run_batch.py --name design-abc-eps0.05-latency-zero --seeds 0-249 --latency zero --jobs 6`
- seeds: 0-249 (250, split `design`)
- epsilon 0.05, latency `zero`, noise `large`
- config: `config/exid_merge.yaml` bfef3cdd310f, `config/idm_params.yaml` 2f8dbb18f5d5, `config/margins.yaml` 7482a5c9be38, `config/prediction_error.yaml` 8058fa273214, `config/rss.yaml` fa28254af439, `config/exid_scenes.yaml` dc588dca8763, `config/frozen_v1.yaml` 93f777432476, `scenarios/manifest.yaml` 08a2ad920238
- started 2026-11-30T07:14:51+00:00, finished 2026-11-30T07:52:16+00:00

Outcomes per arm and traffic mode (DESIGN.md section 9.1). `induced`: traffic-traffic crashes in reactive runs. Fault (eval/rss.py, DESIGN.md section 9.2): `ego at fault` = runs where the ego was less safe than 95% of exiD's drivers in the same role (unsafe cut-in, unsafe following, or a collision that is its fault); `collision, ego at fault` on the same yardstick; `raw RSS` = runs with any danger the ego made on raw RSS, which flags most human merges too.

| arm | mode | n | merged | collision | off_road | stopped | timeout | invalid_scene | induced | ego at fault | collision, ego at fault | raw RSS, runs | void | planner fallbacks, median | planner wall p99, median [ms] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A | reactive | 250 | 239 | 6 | 4 | 0 | 1 | 0 | 0 | 35 | 6 | 179 | 0 | 0 | 103.4 |
| A | non_reactive | 250 | 209 | 35 | 5 | 0 | 1 | 0 | 0 | 37 | 8 | 179 | 1 | 0 | 109.8 |
| B | reactive | 250 | 231 | 0 | 7 | 7 | 5 | 0 | 0 | 0 | 0 | 158 | 15 | 0 | 120.0 |
| B | non_reactive | 250 | 216 | 13 | 7 | 9 | 5 | 0 | 0 | 0 | 0 | 158 | 17 | 0 | 108.1 |
| C | reactive | 250 | 235 | 0 | 5 | 6 | 4 | 0 | 0 | 8 | 0 | 167 | 9 | 0 | 97.7 |
| C | non_reactive | 250 | 224 | 7 | 9 | 6 | 4 | 0 | 0 | 10 | 1 | 166 | 11 | 0 | 100.7 |

Scenes redrawn before acceptance, summed over episodes (sim/scene.py): crashes 0, infeasible 0, no_room 24.

Wall times were taken under parallel load and are indicative only; the loop runs on counted work (src/sim/latency.py).
