# Batch `design-abc-eps0.05-noise-small`

- commit: `216330cd2d0e11b7d2421b51831db7edb0c5ecfa`
- command: `python tools/run_batch.py --name design-abc-eps0.05-noise-small --seeds 0-249 --noise small --jobs 6`
- seeds: 0-249 (250, split `design`)
- epsilon 0.05, latency `work`, noise `small`
- config: `config/exid_merge.yaml` bfef3cdd310f, `config/idm_params.yaml` 2f8dbb18f5d5, `config/margins.yaml` 4ad376c017ed, `config/prediction_error.yaml` 8058fa273214, `config/rss.yaml` fa28254af439, `config/exid_scenes.yaml` dc588dca8763, `config/frozen_v1.yaml` 93f777432476, `scenarios/manifest.yaml` 1dfda0685960
- started 2026-12-01T08:31:20+00:00, finished 2026-12-01T08:37:53+00:00

Outcomes per arm and traffic mode (DESIGN.md section 9.1). `induced`: traffic-traffic crashes in reactive runs. Fault (eval/rss.py, DESIGN.md section 9.2): `ego at fault` = runs where the ego was less safe than 95% of exiD's drivers in the same role (unsafe cut-in, unsafe following, or a collision that is its fault); `collision, ego at fault` on the same yardstick; `raw RSS` = runs with any danger the ego made on raw RSS, which flags most human merges too.

| arm | mode | n | merged | collision | off_road | stopped | timeout | invalid_scene | induced | ego at fault | collision, ego at fault | raw RSS, runs | void | planner fallbacks, median | planner wall p99, median [ms] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A | reactive | 250 | 242 | 4 | 3 | 0 | 1 | 0 | 0 | 31 | 4 | 179 | 0 | 0 | 15.7 |
| A | non_reactive | 250 | 210 | 34 | 5 | 0 | 1 | 0 | 0 | 35 | 7 | 179 | 1 | 0 | 15.6 |
| B | reactive | 250 | 232 | 0 | 6 | 7 | 5 | 0 | 0 | 0 | 0 | 158 | 15 | 0 | 15.4 |
| B | non_reactive | 250 | 216 | 13 | 7 | 9 | 5 | 0 | 0 | 0 | 0 | 159 | 17 | 0 | 15.5 |
| C | reactive | 250 | 237 | 0 | 3 | 6 | 4 | 0 | 0 | 7 | 0 | 168 | 9 | 0 | 15.4 |
| C | non_reactive | 250 | 230 | 3 | 7 | 6 | 4 | 0 | 0 | 10 | 1 | 166 | 11 | 0 | 15.5 |

Scenes redrawn before acceptance, summed over episodes (sim/scene.py): crashes 0, infeasible 0, no_room 24.

Wall times were taken under parallel load and are indicative only; the loop runs on counted work (src/sim/latency.py).
