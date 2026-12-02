# Batch `heldout-abc-eps0.05-noise-small`

- commit: `a5957dd835f45fc1dc3ed9ec07b0013e333aa4cc`
- command: `python tools/run_batch.py --name heldout-abc-eps0.05-noise-small --seeds 1000-1299 --noise small --jobs 30`
- seeds: 1000-1299 (300, split `held_out`)
- epsilon 0.05, latency `work`, noise `small`
- config: `config/exid_merge.yaml` bfef3cdd310f, `config/idm_params.yaml` 2f8dbb18f5d5, `config/margins.yaml` 4ad376c017ed, `config/prediction_error.yaml` 8058fa273214, `config/rss.yaml` fa28254af439, `config/exid_scenes.yaml` dc588dca8763, `config/frozen_v1.yaml` 7644cd530079, `scenarios/manifest.yaml` 1dfda0685960
- started 2026-12-02T07:27:08+00:00, finished 2026-12-02T07:30:24+00:00

Outcomes per arm and traffic mode (DESIGN.md section 9.1). `induced`: traffic-traffic crashes in reactive runs. Fault (eval/rss.py, DESIGN.md section 9.2): `ego at fault` = runs where the ego was less safe than 95% of exiD's drivers in the same role (unsafe cut-in, unsafe following, or a collision that is its fault); `collision, ego at fault` on the same yardstick; `raw RSS` = runs with any danger the ego made on raw RSS, which flags most human merges too.

| arm | mode | n | merged | collision | off_road | stopped | timeout | invalid_scene | induced | ego at fault | collision, ego at fault | raw RSS, runs | void | planner fallbacks, median | planner wall p99, median [ms] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A | reactive | 300 | 278 | 12 | 6 | 3 | 1 | 0 | 0 | 41 | 12 | 203 | 5 | 0 | 46.3 |
| A | non_reactive | 300 | 239 | 50 | 8 | 2 | 1 | 0 | 0 | 35 | 10 | 203 | 4 | 0 | 52.7 |
| B | reactive | 300 | 274 | 0 | 10 | 7 | 9 | 0 | 0 | 0 | 0 | 182 | 18 | 0 | 54.4 |
| B | non_reactive | 300 | 245 | 22 | 13 | 9 | 11 | 0 | 0 | 0 | 0 | 178 | 22 | 0 | 51.6 |
| C | reactive | 300 | 277 | 0 | 11 | 6 | 6 | 0 | 0 | 4 | 0 | 193 | 15 | 0 | 53.8 |
| C | non_reactive | 300 | 270 | 7 | 11 | 6 | 6 | 0 | 0 | 6 | 0 | 193 | 15 | 0 | 52.6 |

Scenes redrawn before acceptance, summed over episodes (sim/scene.py): crashes 0, infeasible 0, no_room 60.

Wall times were taken under parallel load and are indicative only; the loop runs on counted work (src/sim/latency.py).
