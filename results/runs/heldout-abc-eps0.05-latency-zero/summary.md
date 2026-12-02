# Batch `heldout-abc-eps0.05-latency-zero`

- commit: `a5957dd835f45fc1dc3ed9ec07b0013e333aa4cc`
- command: `python tools/run_batch.py --name heldout-abc-eps0.05-latency-zero --seeds 1000-1299 --latency zero --jobs 30`
- seeds: 1000-1299 (300, split `held_out`)
- epsilon 0.05, latency `zero`, noise `large`
- config: `config/exid_merge.yaml` bfef3cdd310f, `config/idm_params.yaml` 2f8dbb18f5d5, `config/margins.yaml` 4ad376c017ed, `config/prediction_error.yaml` 8058fa273214, `config/rss.yaml` fa28254af439, `config/exid_scenes.yaml` dc588dca8763, `config/frozen_v1.yaml` 7644cd530079, `scenarios/manifest.yaml` 1dfda0685960
- started 2026-12-02T08:07:51+00:00, finished 2026-12-02T08:10:43+00:00

Outcomes per arm and traffic mode (DESIGN.md section 9.1). `induced`: traffic-traffic crashes in reactive runs. Fault (eval/rss.py, DESIGN.md section 9.2): `ego at fault` = runs where the ego was less safe than 95% of exiD's drivers in the same role (unsafe cut-in, unsafe following, or a collision that is its fault); `collision, ego at fault` on the same yardstick; `raw RSS` = runs with any danger the ego made on raw RSS, which flags most human merges too.

| arm | mode | n | merged | collision | off_road | stopped | timeout | invalid_scene | induced | ego at fault | collision, ego at fault | raw RSS, runs | void | planner fallbacks, median | planner wall p99, median [ms] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A | reactive | 300 | 280 | 11 | 5 | 3 | 1 | 0 | 0 | 36 | 11 | 202 | 5 | 0 | 27.8 |
| A | non_reactive | 300 | 240 | 51 | 5 | 2 | 2 | 0 | 0 | 36 | 13 | 203 | 4 | 0 | 28.3 |
| B | reactive | 300 | 272 | 0 | 10 | 8 | 10 | 0 | 0 | 0 | 0 | 179 | 21 | 0 | 27.8 |
| B | non_reactive | 300 | 246 | 20 | 13 | 9 | 12 | 0 | 0 | 0 | 0 | 177 | 24 | 0 | 27.8 |
| C | reactive | 300 | 278 | 0 | 11 | 6 | 5 | 0 | 0 | 4 | 0 | 191 | 15 | 0 | 28.1 |
| C | non_reactive | 300 | 271 | 6 | 11 | 7 | 5 | 0 | 0 | 6 | 0 | 191 | 16 | 0 | 34.4 |

Scenes redrawn before acceptance, summed over episodes (sim/scene.py): crashes 0, infeasible 0, no_room 60.

Wall times were taken under parallel load and are indicative only; the loop runs on counted work (src/sim/latency.py).
