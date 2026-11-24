# Personal research evidence: A–D comparison and candidate-learning extension

Status: individual development work for team review; not a team-approved result or a claim that the code in PR #4 implements all work below.

## Research question and design relationship

Can a point-mass planner with measured tracking and traffic-prediction margins (C) approach the closed-loop merge performance of a bicycle-model NLP (D) while requiring less planning computation? A is the no-margin point-mass baseline; B uses a fixed margin. A common scenario, plant, tracker, traffic, inputs and metrics are necessary for a meaningful comparison.

The 2026-11-09 design document calls for a straight 400 m core road with three through lanes and one ending lane, ending at s=260 m. It includes supplied vehicle state, measured margins and exiD-based traffic summaries. The team main repository's DESIGN_NOTES.md additionally specifies a reproducible counted-work latency model. The numerical runs below injected zero latency. They are therefore development evidence, not the final team-protocol comparison. Team review is needed to reconcile the team README/design version and the submitted design document.

Camera perception, flow-matching candidate generation and CARLA/Autoware component integration are separate individual extensions. Their inclusion in the final scope is a team decision. Do not equate an empirical margin with a formally invariant safety funnel.

## Phase 1: matched A–D numerical development run

- Source commit: `d0b9c250bff890d14edfc94dddd99f4d9140639e`.
- Run: `safety_funnels_abcd_design32_cpu_20261120_131554`; source results are `RUN.json`, `REPORT_KO.md` and the `seed_001`–`seed_032` folders.
- Design seeds 1–32 × reactive/non-reactive traffic × A/B/C/D = 256 episodes. All completed; saved task and initial-state hashes matched within 64 seed/mode groups.
- Nominal plant, friction/headway scale 1.0 and small observation noise; offline native Python simulator on CPU. No CARLA/Autoware was run in this comparison.
- Strict success means a non-void merge with no ego collision and a sampled actual-constraint audit of `NO_VIOLATION_OBSERVED`. It is not a safety certificate.

| Arm | Reactive strict /32 | Non-reactive strict /32 | Combined /64 | Fallback selections | Planning calls >100 ms |
|---|---:|---:|---:|---:|---:|
| A | 27 | 22 | 49 | 549 | 0 |
| B | 26 | 21 | 47 | 572 | 0 |
| C | 21 | 18 | 39 | 2,281 | 0 |
| D | 27 | 23 | 50 | 1,220 | 64/1,190 |

C/D paired strict outcomes: both succeeded 35, C alone 4, D alone 15, neither 10. For reactive and non-reactive respectively, the median per-episode planner p95 was 6.5 and 11.8 ms for C, 34.7 and 36.0 ms for D. These are measured wall times; latency was not applied to simulated vehicle motion. The >100 ms counts are planner calls, not episodes.

Observation: on this design set C was faster but did not match D's strict-success count. C fallback plans were flagged outside configured margin support in 1,055/1,055 reactive and 1,226/1,226 non-reactive fallback selections. Candidate gap rejections and lateral/curvature audit violations were frequent, but these records do not establish a unique cause of failure. The C/D margin calibration has stated protocol/plant limits.

## Phase 2: experimental learned candidate proposals

V1 learns from generated planner examples at the initial state, using 16 features and proposing path length and target speed. V2 adds replan/carry context (17 features); its training split contains 20 parent seed groups/240 states, validation 6 groups/64 states, and the exposed development comparison uses seed 27–32. These are generated planner examples, not exiD-trained perception or a vehicle policy trained on exiD.

Proposed candidates are materialized by the existing C generator and evaluated by the same geometry, vehicle envelope, margin and exact gap checks. The learned model does not replace those checks. In the V2 carry test, all 8,934 materialized carry proposals preserved the native carry endpoint; this is interface evidence, not a driving success claim.

Six parent initial seeds × two traffic modes give 12 paired development episodes per arm. The two modes share an initial observation for each seed, so there are six independent initial seed groups. C grid, random K=8, learned V1 K=8 and learned V2 K=8 each produced 7/12 strict successes; D produced 11/12. Only V2's 12 episodes were newly executed for the combined comparison; the other 48 were verified and reused. Data have been previously exposed in development, not held out.

| Arm | Strict /12 | Planner wall p95 ms | Planning calls >100 ms |
|---|---:|---:|---:|
| C grid | 7 | 12.96 | 0/2,077 |
| C + random | 7 | 18.75 | 0/1,966 |
| C + learned V1 | 7 | 13.34 | 0/2,077 |
| C + learned V2 | 7 | 18.52 | 0/2,071 |
| D | 11 | 189.83 | 170/1,563 |

V2 requested 16,568 proposals, materialized 11,211 and had 8,624 accepted by the existing exact filter. Among V2 proposals 5,940 were outside fitted margin support; 4,452 of those passed the existing filter. Separately, 1,514/2,071 V2 plan calls contained features outside training min/max. Neither finding proves the causal reason for failure, and filter acceptance does not certify the margin outside its support. V2 did not raise strict successes over C in these cases.

A train-only delayed-entry probe fixed the canonical path and stop action and varied start time at three already-exposed states: 0/18 additional proposals passed the existing C gap check; all 18 were outside margin support. This does not rule out every possible wait-then-merge strategy. No closed-loop success was demonstrated for this proposal family.

## Earlier candidate-bank finding and physical diagnostics

A fixed two-profile research bank was checked with the unchanged C2 filter on synthetic traffic combinations derived from exiD marginal summaries. In cell_016 and cell_045, a native numerical closed loop completed a merge and a 3-second post-merge observation without recorded collision, road departure or fallback. Existing C timed out in cell_016 while D merged; in cell_045 the recorded existing C and D runs ended in model-domain exit. Cell_045's initially accepted interval-gap lower-bound slack was only 0.02097 m, so the result is fragile. The adjacent cell_018 and cell_036 had 0/6 full-filter survivors each and were not driven in that preflight. These are synthetic, individually selected development cases, not observed joint exiD episodes, a CARLA result, or evidence that C generally beats D. The bank used an external research wrapper and was not merged into team core.

Source: Windows `D:\\Codex\\2026-11-20\\SafetyFunnels_261120-1_Handoff\\03_Evidence\\PREVIOUS_RESULT_REPORT.md`; base research source commit `81802028f0d100ecb7b22ed96e6658e3b4ef9ccc`. That report links the original CPU traces and records the GPU coarse screen, which was only a candidate search and not the full C2 safety check.

The existing team PR #4 reports a ROS freshness audit and actual C/D individual CARLA failures: in that run each arm had 340/340 fresh replies, 68/68 fallback selections, and off-road after 6.8 seconds. Those records must remain failures; freshness alone does not show merge success. The PR contains a standalone summarizer, a new test and a proposal; it does not contain all individual research code and artifacts described here.
## CARLA/Autoware component work and demonstrations

One prototype sends planner trajectories through ROS to the installed Autoware trajectory follower (MPC lateral / PID longitudinal) and applies control to a CARLA vehicle; emergency overrides must be counted separately. This is component integration, not the entire Autoware perception/localization stack.

Two distinct 8-video sets exist:

1. The 2026-11-08 presentation set contains four selected successes and four selected failures. The C-success demonstration uses a wider rear gap than the common nominal scene. The C/D closing-rear failure clips had emergency override throughout, so normal Autoware application was not established in those clips.
2. The 2026-11-21 lane-drop set has four seed-071 success demonstrations and four retrospectively chosen seed-072 failure demonstrations. The seed and source commits differ between success and failure. The report records fresh Autoware output after publication but `request_consumption_confirmed=false`: it does not establish that the submitted trajectory caused the observed controller output. Ground-truth simulator actor states were supplied as inputs.

Neither set is a paired statistical evaluation. Confirm the rendered road and requested/observed map geometry separately before calling a CARLA scene an exact implementation of the design road. Camera-derived observations and the learned C model have not been validated in a CARLA closed loop.

## exiD and sharing boundary

exiD is a source of traffic distributions and prediction/margin calibration in the design; the learned C proposal experiment above used generated planner data. Do not commit raw recordings, tracks, metadata with per-track rows, or recoverable per-track excerpts. Review licence permissions and reconstructability before sharing derived data, statistics or model weights. Dataset access, reserved recording groups and final seed ranges remain protected.

## Remaining work and questions for the team

1. Agree on the authoritative design/version and final metrics, then run the team latency protocol and independently reserved evaluation conditions without tuning on them.
2. Separate candidate availability, margin support, tracker error, gap prediction and fallback execution when interpreting C failures. Decide whether a change to core C logic is justified.
3. If a learning extension remains in scope, improve training coverage and feasible proposal supply, keep constraints fixed, and compare matched C-grid/random/learned/D conditions. Report failures and total planning cycle time.
4. If camera input remains in scope, request model/code/weights and input/output conventions from Zihe. First compare timestamped front/rear estimates to CARLA truth in replay; then hold the planner and test conditions fixed while comparing simulator-state and camera-derived observations. Integration on Ubuntu is Son Seongmin's task. A 2D box alone is not a metric gap or relative velocity.
5. Confirm submitted trajectory consumption and controller actuation before treating a CARLA run as validation of the learned or baseline planner.

## Evidence and provenance

- Main comparison: `/home/brl1/Downloads/sonseongmin/02_results/safety_funnels_abcd_design32_cpu_20261120_131554/REPORT_KO.md` and `RUN.json`.
- V2 comparison: `/home/brl1/Downloads/sonseongmin/02_results/lecture12_cfm_replan_devtest_27_32_20261124T092325Z/COMPARISON_REPORT.md`; actual V2 run code commit `5f9e5d8dcba8b42c87a1f0cc01fc419e7db7efcb`.
- V2 training: `/home/brl1/Downloads/sonseongmin/02_results/lecture12_c_cfm_replan_training_20261124_run01/training_report.json` and `c_cfm_replan_proposal_v2.pt`.
- Delayed-entry probe: `/home/brl1/Downloads/sonseongmin/01_working/sf-lecture12-cfm-prep-20261124/docs/research/evidence/C_REAR_PASS_DELAY_TRAIN_PROBE_20261124_KO.md`, local source commit `66f1b93`.
- Personal detailed basis: `/home/brl1/Downloads/sonseongmin/01_working/sf-lecture12-cfm-replan-compare-20261124/reports/phase2_personal_working_basis_20261124.md`.
- Team references: repository `AGENTS.md`, `DESIGN_NOTES.md`, and user-supplied `GapGuard_Design_Doc.docx`.

These paths are source locations on the project machine, not automatically accessible to the team. A companion package must provide the corresponding permitted files, version pins and commands, and its access must be checked separately.
## Team-accessible review materials

The [private team research release](https://github.com/KwanwooPark1128/safety-funnel/releases/tag/research-evidence-20261125) contains separate code/results and video archives. Refer to each archive's README and manifest for the source commit, scenario, file list, and limitations. The videos are selected demonstrations; their conditions differ. Access requires access to this private team repository.

The release contains:
- sf_team_research_evidence_20261125_v2.zip: five pinned code snapshots, synthetic teacher samples, checkpoints, and numerical run records.
- sf_team_carla_sources_20261125.zip: five demonstration code snapshots, configurations, OpenDRIVE and controller/episode evidence.
- 2026-11-21_lanedrop_compressed.zip and 2026-11-08_town12.zip: eight selected videos per set, with manifests and scenario notes.
- team_design_and_presentation_references_20261125.zip: provided design document and V1/V2 presentation reference files.

The code archives omit config/exid_merge.yaml; the team main copy was checked byte-identical to the five numerical and five CARLA source snapshots (Git blob a9549543852410f551e5aed9458773532da549e2). CARLA, Autoware, ROS and the original environments are not included. Full reproduction from the archives has not been verified.
