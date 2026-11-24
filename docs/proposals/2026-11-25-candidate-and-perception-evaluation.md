# Proposal: evaluate C candidate support and camera observations

## Problem

The individual numerical development comparison observed C at 39/64 strict successes and D at 50/64; in a separate exposed 12-episode set, C grid and two learned candidate variants all had 7/12. This does not demonstrate general superiority. The V2 candidate source experienced training-feature and margin-support excursions. In a separate train-only diagnostic, 18/18 delayed-start candidates failed the existing gap check. The associated source reports, exact conditions and constraints are listed in the companion personal research evidence draft.

Current V1 design uses supplied vehicle state; a camera model, if adopted, would add possible missed tracks, distance/velocity estimation error and latency. No camera-derived planner run has been confirmed.

## Proposal

1. Keep C's existing geometry, vehicle envelope, margin and gap checks. First separate candidate coverage, fallback behavior and observation support as failure explanations. Compare one proposed candidate family against the frozen baseline under matched development conditions.
2. Treat learning solely as a proposal source and compare C grid, random proposals, learned proposals and D under matched scenarios, plant, traffic, tracker and evaluation. Record wall time and injected planning latency separately. Accept a negative result if improvement is not observed.
3. Ask Zihe for an available perception model or recommendation, code/weights if shareable, runnable inference, input/output fields and units. Son Seongmin handles Ubuntu/CARLA integration. First score time-aligned front/rear distance and relative speed, missed/stale tracks and age against simulator truth; then compare C with ground-truth-state and camera-derived inputs, changing only the input source.
4. Request owner review before modifying team core code or parameters. Team acceptance of camera and learning as project scope remains open.

## Values and sources

Use team `config/constants.md`, `scenarios/manifest.yaml`, agreed design and frozen evaluation criteria as the only source of team implementation values. Do not infer a new threshold from this proposal. The recorded development measurements and their code/run identities are specified in the companion evidence draft. Estimate perception error distributions from saved replay before proposing any numerical limits. Existing research data may be shared only after licence and reconstruction review.

## How to check

- Freeze source, scenario, seed/mode, plant, tracker, inputs and scoring before comparisons; preserve all failed and infrastructure-invalid episodes.
- Report candidate generation, rejection reasons, margin support, full planner cycle time, simulated latency, fallback, strict merge, collision and road/constraint outcomes.
- For perception, retain sensor timestamps, ego pose, calibration, frame conventions and actor association; report error and missing/stale fraction. A 2D detector alone does not provide metric depth and relative velocity.
- Run reserved final conditions only after the team authorizes and freezes the protocol; previously exposed development seeds are not a pristine holdout.

## Risks

Out-of-support candidate acceptance is not a margin guarantee; filtering and measured tracking may disagree during replanning. Causal blame cannot be assigned from aggregate fallback alone. Camera latency and identity switches can alter decisions. Timings without latency injection cannot demonstrate real-time vehicle performance. Additional model complexity may reduce interpretability or violate the team's controlled-comparison assumptions. Map geometry, CARLA actuation and trajectory consumption remain independent integration gates.
## Evidence access

See the accompanying personal research evidence draft and the [private team research release](https://github.com/KwanwooPark1128/safety-funnel/releases/tag/research-evidence-20261125). They contain evidence and source snapshots for review; these are personal research artifacts, not a patch applied to the team planner.
