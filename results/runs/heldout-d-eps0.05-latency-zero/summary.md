# Batch `heldout-d-eps0.05-latency-zero`

- commit: `a5957dd835f45fc1dc3ed9ec07b0013e333aa4cc`
- command: `python tools/run_batch.py --name heldout-d-eps0.05-latency-zero --seeds 1000-1299 --arms D --latency zero --jobs 30`
- seeds: 1000-1299 (300, split `held_out`)
- epsilon 0.05, latency `zero`, noise `large`
- config: `config/exid_merge.yaml` bfef3cdd310f, `config/idm_params.yaml` 2f8dbb18f5d5, `config/margins.yaml` 4ad376c017ed, `config/prediction_error.yaml` 8058fa273214, `config/rss.yaml` fa28254af439, `config/exid_scenes.yaml` dc588dca8763, `config/frozen_v1.yaml` 7644cd530079, `scenarios/manifest.yaml` 1dfda0685960
- started 2026-12-02T08:10:44+00:00, finished 2026-12-02T12:42:13+00:00

Outcomes per arm and traffic mode (DESIGN.md section 9.1). `induced`: traffic-traffic crashes in reactive runs. Fault (eval/rss.py, DESIGN.md section 9.2): `ego at fault` = runs where the ego was less safe than 95% of exiD's drivers in the same role (unsafe cut-in, unsafe following, or a collision that is its fault); `collision, ego at fault` on the same yardstick; `raw RSS` = runs with any danger the ego made on raw RSS, which flags most human merges too.

| arm | mode | n | merged | collision | off_road | stopped | timeout | invalid_scene | induced | ego at fault | collision, ego at fault | raw RSS, runs | void | planner fallbacks, median | planner wall p99, median [ms] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| D | reactive | 300 | 284 | 0 | 6 | 5 | 5 | 0 | 0 | 17 | 0 | 203 | 10 | 0 | 17949.4 |
| D | non_reactive | 300 | 249 | 33 | 11 | 5 | 2 | 0 | 0 | 17 | 2 | 199 | 15 | 0 | 17986.7 |

Scenes redrawn before acceptance, summed over episodes (sim/scene.py): crashes 0, infeasible 0, no_room 20.

Wall times were taken under parallel load and are indicative only; the loop runs on counted work (src/sim/latency.py).
