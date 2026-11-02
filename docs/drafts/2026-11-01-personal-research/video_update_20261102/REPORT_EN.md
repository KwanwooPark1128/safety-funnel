# A/B/C/D CARLA demonstration review — 2 November 2026

Simulation source: `42d4b16f298f334f0a3cb03ad33f86ce3a2bc9d3`. Existing synthetic development recordings only.

These hand-designed scenes are demos, excluded from confirmatory results tables and safety/ranking claims. The gallery contains all 18 clips, including failures; the paired success/failure examples below were selected after observing outcomes for explanation, not for estimating success rates.

Actual CARLA physics/RGB cameras and the installed Autoware controller component were used. Inputs are simulator ground truth; traffic prediction is CV. The full Autoware perception/localization stack and learned forecast control are not integrated. Left chase/gap view and right overhead view were verified by recorded synchronized camera-pair counters. Image occlusion is not certified.

[Offline video gallery](gallery.html) · [Evidence](EVIDENCE.json) · [SHA-256 manifest](SHA256_MANIFEST.json)

## Success and failure examples

|Planner|Observed success|Observed failure|Recorded mechanism / limit|
|---|---|---|---|
|A|[wide_gap: merge](videos/core_wide_gap_A.mp4)|[closing_rear: collision](videos/core_closing_rear_A.mp4)|Contact with rear. Rear-gap constraints and rejected candidates are diagnostic evidence; they do not alone prove the root cause.|
|B|[wide_gap: merge](videos/core_wide_gap_B.mp4)|[closing_rear: collision](videos/core_closing_rear_B.mp4)|Contact with rear. Rear-gap constraints and rejected candidates are diagnostic evidence; they do not alone prove the root cause.|
|C|[wide_gap: merge](videos/core_wide_gap_C.mp4)|[closing_rear: off_road](videos/core_closing_rear_C.mp4)|All or many candidate plans were rejected and fallback was executed; the vehicle crossed the road boundary. Gap, lateral-acceleration and steering-rate rejection counts describe candidates, not episode failure rates.|
|D|[wide_gap: merge](videos/paired_wide_gap_D_nlp_baseline.mp4)|[wide_gap: off_road](videos/core_wide_gap_D.mp4)|NLP failure/invalid-plan rejection led to fallback. Check the recorded solver-status counts; fallback execution later crossed the road boundary. Feasible-iterate recovery did not fix the closing-rear or dense clips in this run.|

## Findings and unresolved issues

- A/B closing-rear failures recorded ego contact with the rear vehicle while road clearance remained positive. Rear-gap constraints dominated many planning calls. Candidate rejection counts do not prove a unique causal fault.
- C succeeds in wide-gap traffic but uses fallback on all 68 plans in the closing-rear and dense demos, then leaves the road. Gap/lateral-acceleration/steering-rate rejection evidence supports investigating feasibility and fallback execution together.
- D wide-gap baseline has both a road-exit recording and a merge recording with matching recorded initial kinematic state (clock removed) and declared traffic hashes. This is a reproducibility limit, not a robust repair. Matching snapshots do not establish matching hidden controller/physics state.
- The supplied trace audit found the first command difference at 0.02 s (acceleration-command difference about 0.585 m/s²), state difference beyond the reporting thresholds at 1.84 s, and the first solver/fallback status difference at plan index 17. One run hit the iteration limit while the other solved. This chronology does not establish the cause; controller scheduling/reply freshness and numerical sensitivity remain hypotheses.
- D validated_feasible_v1 and baseline both merge in the paired wide-gap demo. Fallback counts are 27/62 and 74/94 respectively. In closing-rear and dense demos both variants still use fallback for all 68 plans and exit the road; all recorded NLP statuses are Maximum_Iterations_Exceeded.
- Terminal road clearance is a last-sample value, not a minimum over the full trajectory. No collision in a clip is not a safety guarantee. Planning wall delay is not established as real-time closed-loop exposure.

## Complete demo inventory

|Clip|Variant|Outcome|Fallback/plans|Video|
|---|---|---|---:|---|
|core_wide_gap_A|baseline|merged|2/86|[MP4](videos/core_wide_gap_A.mp4)|
|core_wide_gap_B|baseline|merged|2/83|[MP4](videos/core_wide_gap_B.mp4)|
|core_wide_gap_C|baseline|merged|2/85|[MP4](videos/core_wide_gap_C.mp4)|
|core_wide_gap_D|baseline|off_road|50/68|[MP4](videos/core_wide_gap_D.mp4)|
|core_closing_rear_A|baseline|collision|28/74|[MP4](videos/core_closing_rear_A.mp4)|
|core_closing_rear_B|baseline|collision|29/74|[MP4](videos/core_closing_rear_B.mp4)|
|core_closing_rear_C|baseline|off_road|68/68|[MP4](videos/core_closing_rear_C.mp4)|
|core_closing_rear_D|baseline|off_road|68/68|[MP4](videos/core_closing_rear_D.mp4)|
|core_dense_mixed_8_A|baseline|merged|2/83|[MP4](videos/core_dense_mixed_8_A.mp4)|
|core_dense_mixed_8_B|baseline|merged|2/82|[MP4](videos/core_dense_mixed_8_B.mp4)|
|core_dense_mixed_8_C|baseline|off_road|68/68|[MP4](videos/core_dense_mixed_8_C.mp4)|
|core_dense_mixed_8_D|baseline|off_road|68/68|[MP4](videos/core_dense_mixed_8_D.mp4)|
|paired_wide_gap_D_nlp_baseline|baseline|merged|74/94|[MP4](videos/paired_wide_gap_D_nlp_baseline.mp4)|
|paired_wide_gap_D_nlp_validated_feasible_v1|validated_feasible_v1|merged|27/62|[MP4](videos/paired_wide_gap_D_nlp_validated_feasible_v1.mp4)|
|paired_closing_rear_D_nlp_baseline|baseline|off_road|68/68|[MP4](videos/paired_closing_rear_D_nlp_baseline.mp4)|
|paired_closing_rear_D_nlp_validated_feasible_v1|validated_feasible_v1|off_road|68/68|[MP4](videos/paired_closing_rear_D_nlp_validated_feasible_v1.mp4)|
|paired_dense_mixed_8_D_nlp_baseline|baseline|off_road|68/68|[MP4](videos/paired_dense_mixed_8_D_nlp_baseline.mp4)|
|paired_dense_mixed_8_D_nlp_validated_feasible_v1|validated_feasible_v1|off_road|68/68|[MP4](videos/paired_dense_mixed_8_D_nlp_validated_feasible_v1.mp4)|

## Reproduction and next decision

The evidence file records the source, reconstructed reproduction commands from the supplied terminal commands, input hashes, result/plan hashes, encoder receipts and aggregate diagnostics. Raw TRACE/PLANS and raw exiD remain local. Demo scenes have registered fixed configurations; no reserved simulation seed was run by this publication task.

Prioritize controller command freshness and D repeatability, then fallback road-boundary handling and C candidate rejection. Keep all failure clips. The current recordings support an integration demonstration and targeted debugging; they do not certify deployment safety or justify merging planner changes.

The broader individual contribution and earlier prediction studies remain in [the parent review](https://github.com/KwanwooPark1128/safety-funnel/blob/codex/personal-research-review-20261101/docs/drafts/2026-11-01-personal-research/RESEARCH_REVIEW_EN.md). This update changes documentation and synthetic video artifacts only.
