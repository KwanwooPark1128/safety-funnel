# Safety funnels research and simulator integration review

<!-- carla-review-update-20261102 -->
## Latest CARLA video update — 2 November 2026

The new [English demo review and all 18 videos](video_update_20261102/REPORT_EN.md) includes an observed success and failure for each arm, simultaneous chase/overhead views, the D feasible-iterate comparison, and the D repeated-run outcome discrepancy. These are synthetic demos and remain outside confirmatory results tables. Earlier videos and prediction results below retain their original source/date.


Prepared by Son Seongmin for team review, 1 November 2026.

I kept the team's central question: how far can lightweight merge planners go when their safety margins account for measured errors and vehicle dynamics? My individual work adds reproducible experiments, learned traffic prediction comparisons, failure diagnostics, and a working connection from the four planners through an Autoware controller to CARLA. The most tangible result is that we can now watch our actual planner outputs drive vehicles in a multi-vehicle merge scene and inspect where they fail.

I propose that we adopt the simulator bridge and experiment reporting first, then decide which model changes deserve a separate code review. This document records favorable and unfavorable results. It does not recommend replacing the team baseline with the entire personal research branch.

## What changed from the team baseline

The comparison anchor is team `main` commit `50e47b81c6e2b72daf963b0d11461049c83f223c`, checked on 1 November. The personal and team repositories are separate repositories with a common history, not a GitHub fork pair. The companion [baseline comparison](BASELINE_DIFF_EN.md) identifies changed source files and inherited functionality. Inherited IDM, exiD calibration and the original margin/arm concepts are credited to the baseline; the personal fleet integration is a separate implementation contribution.

| Area | Individual extension | Why it is useful |
|---|---|---|
| Data and reproducibility | Reproduced the complete exiD extraction; traced missing lanelet values; fixed recording splits, run identities, source hashes and checkpointed execution | Experiments can be compared and resumed without silently changing the data or code |
| Prediction | Linear, MLP, GRU and masked-attention alternatives; own-history versus surrounding-vehicle information; constant-speed and constant-acceleration references | Tests whether learning and interaction inputs earn their extra complexity |
| Interaction research | Observed merge-response audit, continuous response regression and prospective current-state windows | Moves beyond a rare binary braking label and avoids defining every sample using a future observed merge |
| Closed-loop evaluation | Paired A/B/C/D campaigns, reactive/non-reactive traffic, noise and timing/plant stress, separate failure diagnostics | Makes safety, completion, fallback, timing and model-validity tradeoffs visible |
| Simulator bridge | Explicit observation, trajectory and command interfaces; native and Autoware tracking; CARLA physics and camera rendering | Allows each component to be replaced without rewriting the whole demonstration |
| Visual scenarios | Chase/overview views, vehicle identities and interaction indicators, mixed-speed traffic with eight surrounding vehicles | Lets us discuss actual behavior rather than relying on terminal summaries |
| Execution and reporting | Bounded tasks, logs, manifests, private-workspace isolation and shared aggregate review branches | Reduces manual forwarding and preserves unsuccessful runs |

## The four planners and the role of learning

In the current bridge, A uses no added margin, B uses a fixed 0.5 m margin, C uses the personal branch's measured temporal residual margin, and D uses the bicycle NLP planner with its measured tracking/prediction margin. The full source comparison is needed because these personal variants are not all identical to the original team definitions.

The controller receives the trajectory selected by the planner. Autoware's installed `simple_pure_pursuit` controller provides real ROS control feedback; CARLA advances the vehicle physics and renders the scene. This is a connection to a specific Autoware control component, not a claim that the full Autoware perception, localization, behavior-planning and mapping stack has been integrated. No camera perception network is needed for this ground-truth simulation interface.

The learned models predict other vehicles' motion. They currently do not choose the merge or control the car. In the large traffic campaign, A/B/C/D used the common CV traffic forecast and learned alternatives were scored in shadow on the same runs. Keeping this distinction lets us measure a predictor before giving it control authority.

## What the experiments showed

### Prediction and interaction

The initial linear predictor reduced 7 s displacement RMSE from 7.164 m for CV to 2.716 m on 15,717 starts from the 18 reserved recordings. This result came from the one-time final linear evaluation. Those recordings have therefore already been inspected; they must not later be described as an untouched final test set.

Adding surrounding-vehicle information was not automatically helpful. A simple MLP comparison showed a small improvement in one development protocol, but the early temporal model with context was worse than the target-history model. The 107-round recording bootstrap reinforced that negative finding. It was useful evidence against simply increasing model size or repeating more training runs.

Prospective continuous-response prediction was more promising. On 2,506 validation windows, context MLP minus own-state MLP changed recording-macro RMSE by -0.01656 m/s for speed change and -0.00698 m/s² for acceleration change. The reported recording and location resampling intervals were below zero for that comparison. Context MLP was not clearly better than context linear regression: those difference intervals included zero. These are reused development data and predictive associations, not a demonstration of causal yielding.

The larger GPU study has 739 completed fits out of 1,224 planned, including 101 verified fits imported from its parent run. Selection uses inner data; outer results are reported separately. The following 7 s values are recording-macro RMSE, with the learned rows averaged over the three completed selected-final seeds. They come from matching cohorts within each row and must not be pooled with earlier protocols.

| Completed outer fold | CV | CA stop | Target GRU | Context GRU | Masked attention |
|---|---:|---:|---:|---:|---:|
| Development | 7.1079 | 4.4564 | 3.0203 | 3.2350 | 3.1627 |
| Location 0 | 6.5257 | 5.1743 | 3.2754 | 3.9822 | 3.5674 |
| Location 1 | 7.1804 | 6.4269 | 4.5506 | 6.0094 | 5.2984 |
| Location 2 | 8.7178 | 4.2772 | 3.7468 | 4.3090 | 3.9462 |

The target-history GRU is the best of these selected learned alternatives at 7 s in these four completed folds. Context GRU is slightly worse than CA in location 2. Location 3 selection and the remaining locations were incomplete at this checkpoint. These results support further comparison, not a claim that context, attention or a GPU always improves the planner. [Pinned GPU report](https://github.com/GORANRI/safety-funnel-lab/blob/50b52bff114fa8ca56fb2e9d8f5c4a4efd2070b4/docs/research/results/publication/REPORT_KO.md).

### Closed-loop experiments and useful failures

The first traffic campaign completed 7,992 episodes without execution errors. Its paired exploratory comparisons showed that D often increased normal merge completion in non-reactive traffic, while C sometimes reduced contact but also reduced completion. Failure inspection found 140 C episodes marked outside the model's low-speed validity range, all with speed below 5 m/s. These labels are separate from collision. The same campaign's shadow comparison favored CA over the learned response predictors in the tested simulator domain: common-window episode-average RMSE was 0.5573 m for CA, 0.9185 m for own-state and 0.9271 m for context. This is an important domain-transfer result.

The subsequent CPU matrix reported 44,828 completed new tasks. Its source accounts for 9,016 remaining original tasks and 35,812 new variant tasks; the 7,992 parent episodes are referenced separately. This gives 52,820 execution records across the two campaigns if the completion logs are taken together, not 52,820 independent scenarios. The comprehensive statistical interpretation and complete artifact re-verification of that continuation are still pending. The chronological ledger identifies which older figures are preserved user-console evidence and which reports were fetched and checked directly.

### Actual CARLA and Autoware results

The dense scene under review contains eight surrounding vehicles and one ego vehicle, two mainline lanes and an ending lane. Initial speeds of 20–27 m/s and desired speeds of 23–30 m/s are declared synthetic conditions; the remaining IDM terms use the existing exiD summary. This is not a reconstruction of a Korean highway or a claim of measured Korean traffic distributions. Surrounding vehicles react longitudinally; independent NPC lane changes are not part of this scene.

| Mode | A | B | C | D |
|---|---|---|---|---|
| Reactive traffic | Valid merge | Valid merge | Off road | Off road |
| Non-reactive traffic | Valid merge | Valid merge | Off road | Off road |

In the preceding dense-scene receipt, all eight runs completed as software executions, but only four met the valid-merge definition. C and D used fallback on all 68 plans in each run. No ego or NPC contacts were recorded in these eight short runs. The bridge recorded 3,001 processed camera frames and 2,003 ROS control commands. Source identity, result hashes, nine-actor population contracts and the shared declared population hash were checked. These runs expose a planner/feasibility/fallback problem worth diagnosing; they are not evidence that the bridge alone guarantees safe merging. [Pinned dense-scene report](https://github.com/GORANRI/safety-funnel-lab/blob/8b9fc17f27142bf4ad5353c3e83d18521a3cdd38/docs/research/results/masterplan/dense-carla/REPORT_KO.md).

Earlier wide-gap CARLA receipts included successful A/B/C/D runs as well as D off-road failures. Both are retained. We should explain why dense C/D planning falls back before changing the scene to obtain a more attractive video.

## Earlier demonstration videos (historical checkpoint)

Eight actual CARLA camera recordings are now available from source `0080f4af12a665bb463b3d6b4178365db5482f95`, published on 1 November 2026 at 02:13 KST. Each clip uses the Autoware controller, the dense eight-NPC scene and CV prediction. The A/B/C/D initial conditions match within each traffic mode. These are development demonstrations, not independent safety trials.

The files were retrieved and independently checked against the published SHA256 manifest. All eight decoded successfully: 1,920 × 1,080 pixels, 50 frames/s, 3,016 frames in total. Durations follow the simulation clock (6.80–8.50 s each), not computation wall time. Boxes, planner paths and the HUD are simulator-ground-truth overlays, not camera-perception results.

| Planner | Reactive CARLA clip | Non-reactive CARLA clip | Fallback plans: reactive / non-reactive |
|---|---|---|---|
| A | [Valid merge · 8.14 s](https://github.com/GORANRI/safety-funnel-lab/blob/37b025eaadbcab53255884b0145e9b3c7f175d15/docs/research/results/team_review_video/videos/reactive_A.mp4) | [Valid merge · 8.28 s](https://github.com/GORANRI/safety-funnel-lab/blob/37b025eaadbcab53255884b0145e9b3c7f175d15/docs/research/results/team_review_video/videos/non_reactive_A.mp4) | 2/82 · 2/83 |
| B | [Valid merge · 8.14 s](https://github.com/GORANRI/safety-funnel-lab/blob/37b025eaadbcab53255884b0145e9b3c7f175d15/docs/research/results/team_review_video/videos/reactive_B.mp4) | [Valid merge · 8.50 s](https://github.com/GORANRI/safety-funnel-lab/blob/37b025eaadbcab53255884b0145e9b3c7f175d15/docs/research/results/team_review_video/videos/non_reactive_B.mp4) | 2/82 · 2/85 |
| C | [Off road · 6.82 s](https://github.com/GORANRI/safety-funnel-lab/blob/37b025eaadbcab53255884b0145e9b3c7f175d15/docs/research/results/team_review_video/videos/reactive_C.mp4) | [Off road · 6.82 s](https://github.com/GORANRI/safety-funnel-lab/blob/37b025eaadbcab53255884b0145e9b3c7f175d15/docs/research/results/team_review_video/videos/non_reactive_C.mp4) | 68/68 · 68/68 |
| D | [Off road · 6.80 s](https://github.com/GORANRI/safety-funnel-lab/blob/37b025eaadbcab53255884b0145e9b3c7f175d15/docs/research/results/team_review_video/videos/reactive_D.mp4) | [Off road · 6.82 s](https://github.com/GORANRI/safety-funnel-lab/blob/37b025eaadbcab53255884b0145e9b3c7f175d15/docs/research/results/team_review_video/videos/non_reactive_D.mp4) | 68/68 · 68/68 |

The new recordings reproduce the earlier dense-scene outcome pattern: A/B merge, C/D leave the road. The failed clips are included. The chase view shows the ego and nearby traffic; rear vehicles may be outside the camera view. A clearer split overview/chase layout and less obtrusive path overlays remain presentation improvements. [Recording manifest](https://github.com/GORANRI/safety-funnel-lab/blob/37b025eaadbcab53255884b0145e9b3c7f175d15/docs/research/results/team_review_video/VIDEO_MANIFEST.json) · [Recording report](https://github.com/GORANRI/safety-funnel-lab/blob/37b025eaadbcab53255884b0145e9b3c7f175d15/docs/research/results/team_review_video/REPORT_EN.md).

The accompanying offline HTML report plays the eight local MP4 files directly. GitHub links require access to the private personal repository; team members without that access can use the shared ZIP.
## What I recommend adopting

1. Review the bridge interfaces, matched scenario definitions, recording and evidence format first. They make our existing project demonstrable and easier to debug.
2. Inspect the dense-scene C/D candidate rejection and fallback traces. Make one attributable change at a time, then rerun the same matched scene before broadening the scenario set.
3. Finish the already specified GPU comparison when local compute is available. Select on the declared inner protocol and compare against CA as well as CV. Keep learned prediction in shadow until a separately named control-integration experiment is designed.
4. Treat Korean VDS/ETRI/TCS data as optional. Small permitted summaries and a readiness check are preserved. Missing units, sampling time and topology must be resolved before use, and this extension must not delay the simulator demonstration.

For the next team discussion, the decisions are which bridge components to adopt, which C/D failure to fix first, and whether a learned predictor offers enough benefit for a separate integration study. I am asking for review of these choices, not for immediate adoption of the entire research branch.

## Evidence and reproduction

- [Experiment ledger](EXPERIMENT_LEDGER_EN.md) covers the sequence, negative findings, integration fixes and remaining work.
- [Baseline source comparison](BASELINE_DIFF_EN.md) distinguishes inherited code from personal additions and changed core files.
- [Bounded batch plan](https://github.com/GORANRI/safety-funnel-lab/blob/0080f4af12a665bb463b3d6b4178365db5482f95/docs/research/team_review/BATCH_PLAN_KO.md) gives the resource order and checkpoints for the local run started on 1 November at 02:10 KST.
- The original exiD data, row-level caches and model checkpoints stay local. Shared review artifacts contain code, appropriately licensed aggregates and synthetic CARLA evidence.
- This is a review document; no team main branch has been merged or replaced.
