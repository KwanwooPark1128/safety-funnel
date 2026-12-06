# Closed-loop GIFs (design seeds, ε = 0.05, delay on, large noise)

- commit: `f311d9a71a5b7e8f5fab2d47ddad6d75b0d70308`
- command: `python tools/render_gif.py --cases`
- each case is the lowest design seed whose archived rows (results/runs/design-abc-eps0.05, design-d-eps0.05) match its rule; every replay is checked against those rows

Qualitative illustration, not a result: the numbers come from the held-out batches. Header: arm, clock, plan age (time since the observation the followed plan was made from), and the final outcome.

| file | rule | seed | traffic | replay check |
|---|---|---|---|---|
| `typical-seed0-reactive.gif` | all four merge, none at fault, reactive traffic | 0 | reactive | merged (matches the archived row); merged (matches the archived row); merged (matches the archived row); merged (matches the archived row) |
| `a-collides-seed98-reactive.gif` | A collides at fault while B and C merge without fault | 98 | reactive | collision at fault (matches the archived row); merged (matches the archived row); merged (matches the archived row); stopped (matches the archived row) |
| `c-at-fault-seed6-reactive.gif` | C is at fault while B merges without fault | 6 | reactive | merged at fault (matches the archived row); merged (matches the archived row); merged at fault (matches the archived row); merged at fault (matches the archived row) |
| `d-at-fault-seed30-reactive.gif` | D is at fault while C merges without fault | 30 | reactive | merged (matches the archived row); merged (matches the archived row); merged (matches the archived row); merged at fault (matches the archived row) |
