# Search or margin: where only D merged (`design-d-eps0.05-latency-zero` against `design-abc-eps0.05-latency-zero`)

- commit: `45dbf4a746b67e68543c962b562723a1a8fdcebc`
- command: `python tools/search_or_margin.py --c-run design-abc-eps0.05-latency-zero --d-run design-d-eps0.05-latency-zero --jobs 13 --out results/2026-12-02-search-or-margin-latency-zero.md`
- run files: `design-abc-eps0.05-latency-zero` at `216330c`, `design-d-eps0.05-latency-zero` at `fe37f6e`; seeds 0-249 (design); eps 0.05, D latency zero, C latency zero, noise large

Exploratory diagnostics (DESIGN.md section 9.6, diagnostic 3), not a result. D's plan in force when the ego crossed into lane 0, put through C's filter at D's state; C's grid asked at the same state.

| seed | mode | C outcome | D crossed at [s] | D plan passes C's filter | cars in conflict under C's margin | binding axis | passes D's own margin | lane-0 grid candidates passing | verdict | replay = run file |
|---|---|---|---|---|---|---|---|---|---|---|
| 56 | reactive | stopped | 2.92 | yes | — | — | yes | 10 | **earlier** | yes |
| 105 | non_reactive | stopped | 3.32 | no | [2] | longitudinal | yes | 0 | **margin** | yes |
| 105 | reactive | stopped | 3.32 | yes | — | — | yes | 8 | **earlier** | yes |
| 113 | non_reactive | off_road | 2.98 | no | [2] | longitudinal | yes | 0 | **margin** | yes |
| 113 | reactive | off_road | 2.98 | yes | — | — | yes | 0 | **search** | yes |
| 130 | reactive | stopped | 2.76 | yes | — | — | yes | 2 | **earlier** | yes |
| 150 | reactive | off_road | 2.36 | yes | — | — | yes | 15 | **earlier** | yes |
| 182 | reactive | off_road | 3.00 | yes | — | — | yes | 0 | **search** | yes |
| 185 | reactive | stopped | 4.86 | yes | — | — | yes | 12 | **earlier** | yes |
| 198 | non_reactive | timeout | 2.74 | no | [2] | longitudinal | yes | 0 | **margin** | yes |
| 198 | reactive | timeout | 2.74 | yes | — | — | yes | 3 | **earlier** | yes |
| 207 | reactive | timeout | 2.64 | no | [4] | longitudinal | yes | 0 | **margin** | yes |
| 215 | non_reactive | collision | 5.24 | yes | — | — | yes | 18 | **earlier** | yes |

Verdicts: earlier 7, search 2, margin 4

- **earlier**: at D's state C's grid would merge too; C lost on the way, in another state.
- **search**: D's merge passes C's checks; no lane-0 grid candidate does at that state.
- **margin**: neither D's merge nor any lane-0 grid candidate passes C's checks at that state.
- binding axis: where D's plan fails C's filter, the axis on which C's margin (D's on the other) still stops it.
