# Baseline, personal implementation, and evidence audit

Audit date: 2026-11-01 (Asia/Seoul). This note records a read-only comparison of the connected GitHub repositories and immutable result publications. It is a review proposal, not a change to the team's accepted model or a claim that every personal branch should be merged.

## 1. Exact baseline and lineage

| Item | Verified reference |
|---|---|
| Team repository / default branch | `KwanwooPark1128/safety-funnel` / `main` |
| Personal repository / default branch | `GORANRI/safety-funnel-lab` / `main` |
| Both current `main` heads at inspection | `50e47b81c6e2b72daf963b0d11461049c83f223c` |
| Both current `main` trees | `63510d44510815889915ebd438f3f8650ac4d4cd` |
| Personal dense-traffic implementation audited | `47312c055f88c394456e2ebca13ac291b34df58d` |
| Personal masterplan head at inspection | `429bd61a8bb3b41b9c72c4be93febc07087345dc` |

Both repositories report `fork: false`; they share Git history but are not a GitHub fork network. A cross-repository PR must therefore not assume the usual fork-based `owner:branch` workflow will work. This audit makes no repository mutation.

The actual shared ancestry is `99aab5573577109ad6f8fd3f96439c1a5dd58858` -> `79b321f8f6904decd5b030a7e227fbb7c27143ae` -> `50e47b81c6e2b72daf963b0d11461049c83f223c`. The first commit introduced the existing closed-loop/exiD baseline; the second stamped generated summaries with their producing commit; the third added team agent rules. In particular, **50e47b is also the team baseline**, not a personal-only research result. [Team head](https://github.com/KwanwooPark1128/safety-funnel/commit/50e47b81c6e2b72daf963b0d11461049c83f223c), [baseline implementation](https://github.com/KwanwooPark1128/safety-funnel/commit/99aab5573577109ad6f8fd3f96439c1a5dd58858).

## 2. What was already the team's work

The team had already defined the research question: test whether a low-order point-mass planner with a measured tracking/prediction margin can provide a useful safety-versus-compute tradeoff against a kinematic-bicycle NLP planner. Its four conceptual arms were already:

| Arm | Planning model | Margin |
|---|---|---|
| A | Point mass | None |
| B | Point mass | Constant |
| C | Point mass | Measured tracking and traffic-prediction error |
| D | Kinematic-bicycle NLP | Measured |

These are inherited definitions, not a new contribution of the personal GPU study. The baseline already contained the candidate/envelope framework, dynamic-bicycle plant, Stanley + PI tracking, lane-drop geometry, latency treatment, exiD extraction and summary calibration, and `idm_accel`. The team's design also already discussed reactive versus ego-invisible traffic as the intended comparison. At that pinned baseline, the inspected loop had no fleet integration and the design still described traffic/gap integration as future work. [Team design](https://github.com/KwanwooPark1128/safety-funnel/blob/50e47b81c6e2b72daf963b0d11461049c83f223c/DESIGN_NOTES.md), [team loop](https://github.com/KwanwooPark1128/safety-funnel/blob/50e47b81c6e2b72daf963b0d11461049c83f223c/src/sim/loop.py).

`src/traffic/idm.py`, `src/planner/envelope.py`, `config/idm_params.yaml`, `config/prediction_error.yaml`, and `DESIGN_NOTES.md` retain identical Git blobs between the shared baseline and the audited dense implementation. Thus the accurate attribution is **implementation, integration, and investigation of inherited ideas**, not invention of IDM, safety margins, or the four-arm concept.

## 3. What the accumulated personal branch changes

The dense implementation is 37 commits ahead of the shared baseline. Exact recursive Git-tree comparison found **285 added files, 18 modified files, and no removed files**. GitHub's compare response stopped at 300 files; this count uses the complete, non-truncated trees instead. It is a scope inventory, not a measure of research quality or a proposed single-PR size.

| Scope | Added | Modified | Examples and review implication |
|---|---:|---:|---|
| `src/` | 42 | 9 | Reactive fleet, gap/interactions, margin policies, NLP/cache, evaluation, and bridge adapters; requires core review |
| `tools/` | 86 | 2 | Training, audits, bounded runners, recovery, provenance publication, simulator setup |
| `tests/` | 79 | 3 | New contracts/regressions plus changes to existing frame/loop/search tests |
| `config/` | 13 | 1 | Research-specific margin and experiment settings; requires provenance review |
| `docs/` | 65 | 0 | Decisions, experiment protocols, results, masterplan, and handoff instructions |
| Other | 0 | 3 | `AGENTS.md`, `README.md`, `scenarios/manifest.yaml` |

The nine modified source files are `src/funnel/__init__.py`, `src/model/frames.py`, `src/planner/__init__.py`, `src/planner/candidates.py`, `src/planner/search.py`, `src/predict/__init__.py`, `src/sim/latency.py`, `src/sim/loop.py`, and `src/traffic/__init__.py`. It would be inaccurate to say the personal work left all core code unchanged. [Pinned comparison](https://github.com/GORANRI/safety-funnel-lab/compare/50e47b81c6e2b72daf963b0d11461049c83f223c...47312c055f88c394456e2ebca13ac291b34df58d).

The personal fleet makes NPCs react to the ego as a leader in reactive mode and excludes that influence in non-reactive mode. Its anticipatory courtesy rule is an explicit simulator assumption, not an exiD-trained causal response model. In the bridge, A uses no margin, B uses 0.5 m, C uses the personal temporal residual-margin configuration, and D uses cached bicycle NLP with the personal measured-margin configuration. These concrete implementations retain the conceptual labels but are not automatically approved team settings. [Fleet](https://github.com/GORANRI/safety-funnel-lab/blob/47312c055f88c394456e2ebca13ac291b34df58d/src/traffic/fleet.py), [bridge planner adapter](https://github.com/GORANRI/safety-funnel-lab/blob/47312c055f88c394456e2ebca13ac291b34df58d/src/bridge/planners.py).

This inventory covers the accumulated audited branch, including imported earlier personal research stages. It does not establish individual authorship of every file or claim that all changes were made in one session. Smaller learning/audit branches not merged into this head need their own provenance entries before inclusion in a complete contribution ledger.

## 4. What the evidence actually establishes

### CUDA learning: useful prediction evidence, partial study

The immutable GPU publication at `50b52bff114fa8ca56fb2e9d8f5c4a4efd2070b4` records **739 completed fits out of the planned 1,224**, including 101 imported completed fits. Frozen training source: `5b10874fcf05d0a86203d34c2ce753ad93e8d519`; run identity: `972d3a0cc2349d2f5862296c9006fa665659d7479536b5519569bcbb9155c96c`. Its checkpoint is partial in location 3, not completion of all seven location evaluations.

The models predict 1-7 s displacement as residuals over `CA_stop`, using the same maximum-5-second-history eligible cohort. Architecture/epochs are selected with inner recordings; fixed-epoch refits are evaluated separately. The following are **7 s macro recording RMSE in metres**, with selected-model results averaged over seeds 0, 1, 2; each row is a matched fold, not a pooled cross-fold result:

| Completed outer group | CV | CA_stop | target GRU | context GRU | masked attention |
|---|---:|---:|---:|---:|---:|
| Development | 7.1079 | 4.4564 | 3.0203 | 3.2350 | 3.1627 |
| Location 0 | 6.5257 | 5.1743 | 3.2754 | 3.9822 | 3.5674 |
| Location 1 | 7.1804 | 6.4269 | 4.5506 | 6.0094 | 5.2984 |
| Location 2 | 8.7178 | 4.2772 | 3.7468 | 4.3090 | 3.9462 |

Target-only history is strongest among the selected learned models in these completed groups. Added context is not consistently beneficial; at location 2 its 7 s error is slightly above CA. Nor does the 7 s table imply improvement at every horizon: all selected models have larger 1 s errors than CA at location 2. This is useful evidence for selecting a cheap, justified predictor and for investigating why additional inputs fail, rather than assuming more GPU computation guarantees better interaction modelling. The outer data are reused development assessments, not a new pristine final test. [GPU report](https://github.com/GORANRI/safety-funnel-lab/blob/50b52bff114fa8ca56fb2e9d8f5c4a4efd2070b4/docs/research/results/publication/REPORT_KO.md).

The exact downloaded report bytes match the publication manifest SHA-256 `f18f05936970ad9f37ac67f5f39ee448911952600b1d68daf2179dbc0a2214a3`. This audit did not reopen model payloads, raw exiD, or the 1.18 MB aggregate JSON; it does not independently repeat the publisher's model-metadata validation.

### CPU campaigns: preserve counting and evidence level

The user supplied completion logs for the original **7,992** episodes and the subsequent **44,828 new tasks**, with zero execution errors in the latter. The checked coordinator separately validates `parent_count == 7992`, skips completed parent tasks, and records `completed_new_tasks`. The new queue consists of 9,016 remaining original-matrix tasks plus 35,812 additional experimental tasks. Therefore these counts describe separate execution rows, potentially 52,820 in total, **not 52,820 independent scenarios**; seeds repeat across arms and conditions. Do not add the parent's 7,992 again to the original 17,008-matrix continuation or combine these rows with GPU fit counts.

The counting semantics are verified from committed source; the completion counts here remain user-provided Ubuntu log evidence, not a fresh audit of every local result artifact. The earlier 7,992-episode audit exposed C's low-speed-void/fallback problems and poor synthetic-traffic shadow performance relative to CA. Failure evidence should remain visible, including cases that later say `merged` but fail the declared valid-merge rule. [Queue protocol](https://github.com/GORANRI/safety-funnel-lab/blob/47312c055f88c394456e2ebca13ac291b34df58d/docs/research/2026-10-30-overnight-through-0900.md), [coordinator](https://github.com/GORANRI/safety-funnel-lab/blob/47312c055f88c394456e2ebca13ac291b34df58d/tools/overnight_research_campaign.py).

### CARLA + Autoware: actual integration, unresolved planner failures

The dense publication `8b9fc17f27142bf4ad5353c3e83d18521a3cdd38` pins source `47312c055f88c394456e2ebca13ac291b34df58d` and completes eight episodes: A/B/C/D x reactive/non-reactive traffic. It records nine physical CARLA actors, 339-424 processed camera frames per episode, actual Autoware-controller commands (2,003 total), and NVIDIA renderer evidence. This is a functioning integration prototype, not merely trajectory replay or a static drawing.

| Dense synthetic demo result | A | B | C | D |
|---|---|---|---|---|
| Reactive | Valid merge | Valid merge | Off-road; 68/68 fallback plans | Off-road; 68/68 fallback plans |
| Non-reactive | Valid merge | Valid merge | Off-road; 68/68 fallback plans | Off-road; 68/68 fallback plans |

No NPC-NPC contact was reported. Reactive A/B used the ego as a leader for 299 steps each; their non-reactive counterparts recorded zero. This demonstrates that the interaction switch is exercised, while C/D's failures make their readiness limits concrete. One declared synthetic scene with two modes cannot establish general safety or a statistically reliable arm ranking. [Dense report](https://github.com/GORANRI/safety-funnel-lab/blob/8b9fc17f27142bf4ad5353c3e83d18521a3cdd38/docs/research/results/masterplan/dense-carla/REPORT_KO.md).

The summary explicitly records `state_source=simulator_ground_truth`, `whole_autoware_stack_started=false`, `active_prediction=CV`, `learned_control_enabled=false`, and `planning_wall_delay_injected=false`. The integration uses the actual Autoware controller, not the complete perception/localization stack. GPU prediction studies have not been connected to these control decisions, and the visual demo does not reproduce planner-delay exposure. NPCs currently have longitudinal IDM responses without autonomous lane changes; declared speed/gap values are synthetic, not a Korean-traffic measurement.

The dense report and summary were independently hashed against the publication manifest: report `889fd171d1bcfe0a606c5d84f6520557dade5655445b083c1d7501fb31d477f9`, summary `73927078216e0bd280976b7e8f04afcb5f8a87ef68f927b2af93e5303125b2ab`. Hash agreement verifies publication integrity, not physical truth beyond the recorded instrumentation.

## 5. Recommended team adoption boundary

1. Review this contribution/evidence record first. Preserve the team's research question and A/B/C/D definitions, and retain failed cases alongside successful demonstrations.
2. Adopt provenance export, resumable bounded execution, diagnostics, and simulator/controller contracts in separately understandable changes. Review core modifications and numerical settings independently; do not replace team `AGENTS.md` with personal permissions.
3. Prioritize C/D fallback, lane-boundary, timing, and controller-contract diagnosis on fixed matched scenes before adding more traffic or inserting a learned predictor. Keep the old scene and evaluation rule frozen; name any changed configuration as a new variant.
4. Treat learned prediction as a separate optional module. Promotion from shadow to control requires consistent gap/margin/NLP integration, matched closed-loop comparison against CV/CA, and error/latency evaluation. Offline RMSE alone is insufficient.
5. Keep raw exiD and reconstructable per-vehicle/window exports local. A later team-approved replication can verify the local campaign manifests and rerun bounded nonreserved scenes before adopting a result.

The team's current rules request owner-reviewed core changes, small single-purpose PRs, and a passing `make test`. A draft documentation/proposal PR is the suitable first vehicle; this read-only audit does not claim a new full-team test run. [Team review rules](https://github.com/KwanwooPark1128/safety-funnel/blob/50e47b81c6e2b72daf963b0d11461049c83f223c/AGENTS.md).
