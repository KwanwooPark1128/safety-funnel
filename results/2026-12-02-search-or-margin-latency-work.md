# Search or margin: where only D merged (`design-d-eps0.05` against `design-abc-eps0.05`)

- commit: `45dbf4a746b67e68543c962b562723a1a8fdcebc`
- command: `python tools/search_or_margin.py --jobs 12 --out results/2026-12-02-search-or-margin-latency-work.md`
- run files: `design-abc-eps0.05` at `216330c`, `design-d-eps0.05` at `216330c`; seeds 0-249 (design); eps 0.05, D latency work, C latency work, noise large

Exploratory diagnostics (DESIGN.md section 9.6, diagnostic 3), not a result. D's plan in force when the ego crossed into lane 0, put through C's filter at D's state; C's grid asked at the same state.

| seed | mode | C outcome | D crossed at [s] | D plan passes C's filter | cars in conflict under C's margin | binding axis | passes D's own margin | lane-0 grid candidates passing | verdict | replay = run file |
|---|---|---|---|---|---|---|---|---|---|---|
| 3 | non_reactive | off_road | 2.38 | no | [4] | longitudinal | yes | 0 | **margin** | yes |
| 13 | reactive | stopped | 2.34 | no | [3] | longitudinal | yes | 0 | **margin** | yes |
| 105 | reactive | stopped | 2.56 | no | [2] | longitudinal | yes | 6 | **earlier** | yes |
| 113 | non_reactive | off_road | 2.50 | no | [2] | longitudinal | yes | 0 | **margin** | yes |
| 113 | reactive | off_road | 2.50 | no | [2] | longitudinal | yes | 0 | **margin** | yes |
| 130 | non_reactive | stopped | 2.32 | no | [4] | longitudinal | yes | 3 | **earlier** | yes |
| 130 | reactive | stopped | 2.32 | no | [4] | longitudinal | yes | 3 | **earlier** | yes |
| 150 | non_reactive | off_road | 2.34 | yes | — | — | yes | 5 | **earlier** | yes |
| 150 | reactive | off_road | 2.34 | yes | — | — | yes | 5 | **earlier** | yes |
| 162 | non_reactive | collision | 2.42 | no | [3] | longitudinal | yes | 0 | **margin** | yes |
| 182 | reactive | off_road | 2.48 | no | [2] | longitudinal | yes | 2 | **earlier** | yes |
| 198 | non_reactive | timeout | 2.30 | no | [2] | longitudinal | yes | 3 | **earlier** | yes |
| 198 | reactive | timeout | 2.30 | no | [2] | longitudinal | yes | 3 | **earlier** | yes |

Verdicts: earlier 8, margin 5

- **earlier**: at D's state C's grid would merge too; C lost on the way, in another state.
- **search**: D's merge passes C's checks; no lane-0 grid candidate does at that state.
- **margin**: neither D's merge nor any lane-0 grid candidate passes C's checks at that state.
- binding axis: where D's plan fails C's filter, the axis on which C's margin (D's on the other) still stops it.
