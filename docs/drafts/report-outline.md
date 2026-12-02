# Final report — outline (draft)

Six pages (DESIGN.md section 11.3), plus references. Every number in the
report comes from a file under `results/` or `config/` and is traceable to a
commit (AGENTS.md rule 7). Held-out numbers are filled in when the held-out
runs are merged; until then the places are marked **[held-out]**.

## The spine — the whole report in five sentences

1. **Problem.** Merging from a lane that ends is a decision against a deadline,
   under uncertainty about the other cars and about how well the car follows
   its own plan.
2. **Tension.** A kinematic-bicycle NLP models the car better but plans slowly;
   a point-mass planner is fast, but its plans are not what the car does.
3. **Approach.** Give the cheap planner a margin *measured* from data — its own
   tracking error and the other cars' prediction error, each at a quantile (a
   chance constraint), growing with look-ahead — and compare it fairly with no
   margin, a constant margin and the NLP with its own measured margin, in
   closed loop on exiD-calibrated scenes, compute charged as delay.
4. **Evaluation.** Pass criteria declared before any result, a design/held-out
   split with a freeze, and one figure: safety (at fault against real drivers)
   against merge rate, across the exceedance level ε.
5. **Answer** (design split now, **[held-out]** to confirm). The cheap planner
   matches the NLP at about 1/170 of the compute — fidelity buys 0.1–0.4 m of
   margin. But a margin built from errors is not a courtesy distance: it lets
   the car cut in closer than people do, and where very high safety is asked
   for, a constant margin does as well. That crossing is where the trade
   stops paying.

## Sections

Page budget in brackets. Rubric items: (P) Problem Definition and Objectives,
(M) Technical Design and Methodology, (E) Experimental and Evaluation Plan,
(R) Implementation Plan and Risk Management, (F) Implementation &
Functionality, (D) Technical Approach & Design Decisions.

### Abstract [~150 words] — write last

### 1. Introduction [0.6 p] — (P) — can be written now
- Answers: what is the problem, why is it not trivial, what do we claim?
- The merge as a deadline decision; the fidelity–compute tension; the
  question "does cheap plus a measured margin catch expensive, and where does
  that stop paying?"
- Contributions (3–4 bullets): the measured margin as a chance constraint; a
  four-arm comparison that shares everything but the model and the margin,
  compute included; pre-registered evaluation with a human-calibrated safety
  yardstick; a diagnosis of why each arm loses.

### 2. Related work [0.35 p] — (D) — can be written now
- Frenet-frame candidate planners (Werling et al., ICRA 2010).
- RSS (Shalev-Shwartz et al., 2017) — our safety yardstick.
- Chance constraints / stochastic MPC (lecture, Module 3).
- Fail-safe planning (Magdici & Althoff 2016; Pek & Althoff 2018) — future work.
- NLP planners and homotopy classes (de Groot et al., T-RO 2024) — arm D.
- exiD dataset (Moers et al., IEEE IV 2022); IDM (Treiber et al. 2000).
- The frozen-robot caution: Trautman & Krause (IROS 2010).
- Every citation checked against `docs/sources/`: PR #8
  (`docs/sources/paired-safety-and-failsafe-sources.md`) gives full references
  for Magdici & Althoff, Pek & Althoff, Trautman & Krause and Tango; the
  others still need a source file.

### 3. Problem setup [0.6 p] — (M) — can be written now
- Road and deadline: a lane ending at 260 m, three through lanes.
- Scenes drawn from exiD (p1–p99 of the measured starts), traffic reactive or
  not (fitted IDM, measured yielding).
- Closed loop: plant one rung above every planning model (dynamic bicycle,
  measured steering lag), Stanley + PI, sensor noise at a localisation
  requirement, delay charged by counted compute.
- Outcomes, and safety as "at fault": less safe than 95% of exiD drivers in
  the same role (RSS, calibrated).
- **Fig. 1**: the scene and the loop (one diagram).
- Sources: DESIGN.md sections 4, 7, 8, 9.1–9.2; `config/constants.md`.

### 4. Method [1.2 p] — (M), (D) — can be written now
- 4.1 The grid planner shared by A–C: candidates, envelope, cost, fallback.
- 4.2 The measured margin: two sources, each at 1 − ε/2 (union bound), per
  look-ahead; B the same data pooled. **Fig. 2**: margin against look-ahead
  for B, C, D at ε = 0.05, split into tracking and prediction — answers the
  mid-term question "show the actual margin sizes". Source:
  `results/margin_budget.md`.
- 4.3 Arm D held to the same exam: the same cost, checks and fallback; one
  NLP solve per gap; the 6 s deadline. Why it is not a straw man.
- 4.4 Compute as delay: counted work, measured on one core; D's model error.
- **Table 1**: key decisions and the alternatives rejected (DESIGN.md
  section 3, shortened to 6–8 rows).

### 5. Experimental protocol [0.6 p] — (E) — can be written now
- Arms, conditions (ε sweep, latency on/off, noise levels).
- Splits: design 0–249, held-out 1000–1299 (run once), margin hold-out
  7000–7059; the freeze (tag `frozen-v1`, `config/frozen_v1.yaml`).
- **Table 2**: S1–S8 as declared in v5.0, with what a failure would mean.
- Statistics as declared (DESIGN.md section 9.7): paired by seed (the two
  traffic modes share seeds); exact McNemar tests on binary outcomes (merged,
  at fault) with the discordant-pair counts beside every p-value; Wilcoxon
  signed-rank on per-scenario violation frames; primary judgements only for
  the declared pairs A–B, B–C, C–D, Holm-corrected; everything else
  exploratory. Points in Fig. 3 carry paired bootstrap intervals (section 9.5).
- Reproducibility: one command, checked on a second machine (S7).

### 6. Results [1.4 p] — (E), (F) — **[held-out]**
- 6.1 **Fig. 3**, the conclusion figure: at-fault rate against merge rate,
  each arm a curve over ε, D with and without delay, one panel per traffic
  mode. Where B and C cross.
- 6.2 **Table 3**: S1–S8 verdicts, with intervals; S5 from
  `results/*-s5-margin-exceedance.md`. A failed criterion reported as a result.
- 6.3 Compute: **Fig. 4** (or a side panel) — planning time C against D, and
  the cost of D's delay (D with against without). Answers the mid-term
  question "compare the planners on the same scenarios, with planning time".
- 6.4 Sensitivity: sensor noise none / small / large.

### 7. Diagnosis and discussion [0.7 p] — (E), (D)
- 7.1 Why C is at fault: it cuts in 4.5–5.5 m behind the leader or 7–10 m
  ahead of the follower, where 95% of drivers keep more; its near-term margin
  is 0.13–0.61 m against B's 11.47 m. **Fig. 5**: the cut-in gaps against the
  human threshold. Source: `results/2026-12-02-c-fault-diagnosis.md`
  (design) → **[held-out]** rerun.
- 7.2 Search or margin (diagnostic 3): where only D merged, C mostly lost
  earlier, seldom on search (0 / 2 of 13), sometimes on 0.1–0.4 m of
  longitudinal margin. **Table 4**. Sources:
  `results/2026-12-02-search-or-margin-latency-*.md` → **[held-out]** rerun.
- 7.3 What fidelity buys, in metres and in merges.
- 7.4 What it means: a margin that covers errors is not a courtesy distance;
  a fail-safe check before committing is the natural next step.

### 8. Validity, limitations and risk [0.35 p] — (R)
- Simulator: traffic model, scene generator against held-out exiD
  (`results/scene_validation.md`), one road geometry.
- Measurement: RSS calibration at the human p95; D's delay model tail (in
  D's favour); 60 hold-out trajectories for S5.
- Risks that materialised and how they were caught: the road-end phantom
  collisions, thread contention, unpinned packages, an ill-conditioned NLP —
  found by replays and the second-machine check, fixed before the freeze
  (DESIGN.md section 10). This is the risk-management story.

### 9. Conclusion and future work [0.15 p] — (P)
- The answer in two sentences; the fail-safe check; CARLA/Autoware as a
  demonstration only.

### Appendix (if allowed) — (F), (R)
- Reproduction: commands, commits, tags; the frozen configuration.
- Provenance of every constant (`config/constants.md`, summarised).

## Figures and tables

| | content | from | who | when |
|---|---|---|---|---|
| Fig. 1 | scene and closed loop | DESIGN.md sections 4, 7 | | now |
| Fig. 2 | margin against look-ahead, B/C/D, by source | `results/margin_budget.md` | | now |
| Fig. 3 | at fault against merge rate, over ε, per mode | held-out run files | Seongmin (draft) | **[held-out]** |
| Fig. 4 | planning time; D with and without delay | held-out run files + calibration | | **[held-out]** |
| Fig. 5 | C's cut-in gaps against the human threshold | `tools/fault_diagnosis.py` | Kwanwoo | **[held-out]** |
| Table 1 | design decisions and rejected alternatives | DESIGN.md section 3 | | now |
| Table 2 | S1–S8 as declared | DESIGN.md section 9.4 | | now |
| Table 3 | S1–S8 verdicts | held-out run files, S5 report | Kwanwoo | **[held-out]** |
| Table 4 | search or margin | `tools/search_or_margin.py` | Kwanwoo | **[held-out]** |

## Rules for writing it

- Claims come from the held-out runs; design-split numbers only as
  "development observations".
- Every value cites `config/constants.md` or a results file.
- No "better" without its test: McNemar with discordant pairs for the three
  primary pairs (Holm), intervals on every plotted point; anything else is
  labelled exploratory.
- Failed criteria are reported as results, with what they mean.
- Plain sentences; the same names everywhere (arm A–D, ε, at fault, merge rate).
