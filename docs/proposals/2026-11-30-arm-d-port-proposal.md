# Proposal: port Arm D to the team-main planner

**Proposal only. No core code or configuration is changed here.** Per `AGENTS.md`, the owner reviews changes under `src/`, `config/`, and evaluation logic.

## Problem

`DESIGN.md:735` asks for Arm D in this repository, a D-specific margin, and a latency model that counts solver work while reporting the first compiling call separately. It also says every numeric setting in the PR #1 prototype needs a source or must be removed. Current main has the A/B/C point-mass planner, but no Arm D backend. The PR #1 implementation is reference material only; the repo rules prohibit building on its unmerged branch.

Current integration points:

- `src/sim/loop.py:246,266`: the loop constructs plans through a local `make_plan` call.
- `src/planner/search.py:55,80`: current `Plan` result and `plan(...)` function.
- `src/planner/candidates.py:217`: common `Sampled` trajectory representation.
- `src/sim/latency.py:61`: current deterministic latency model interface; its coefficients were measured for the existing point-mass planner, not an NLP solver.
- `DESIGN.md:287` onward (§6): margin method and evidence requirements.

The [PR #1 `src/planner/nlp.py` at commit `9d0a880`](https://github.com/KwanwooPark1128/safety-funnel/blob/9d0a8801cc9232b9e282f769e77f96d9879a71c6/src/planner/nlp.py) directly imports five support modules absent from current `origin/main`:

| PR #1 dependency | Role in the D prototype | Current-main status / nearest related code |
|---|---|---|
| `src/traffic/actors.py` | NLP traffic-actor records | Absent. Main traffic records and population are structured differently. |
| `src/funnel/margin.py` | `NoMargin` and margin-profile API used by D | Absent. Main has `src/funnel/margins.py` and `src/planner/conflict.py`; APIs are not drop-in equivalents. |
| `src/planner/interactions.py` | Candidate/trajectory traffic clearance checks | Absent. Main uses `src/planner/conflict.py`; semantics and trajectory types need an explicit adapter. |
| `src/planner/gap_events.py` | Candidate gap event extraction | Absent. No direct main equivalent. |
| `src/planner/gap_audit.py` | Actor-level / interval gap audit | Absent. Main's current checks do not expose this PR #1 audit API. |

The D module itself, `src/planner/nlp.py`, is not counted among those five supporting modules. Verify the file comparison with:

```powershell
git diff --name-status origin/main...origin/codex/stage7-team-contribution-20261001 -- src/traffic/actors.py src/funnel/margin.py src/planner/interactions.py src/planner/gap_events.py src/planner/gap_audit.py
git ls-tree -r --name-only origin/main -- src/traffic src/funnel src/planner
```

## Proposal

1. Keep Arm D as a separate planner backend. Do not change A/B/C candidate generation, margins, ranking, or evaluation semantics while adding D.
2. Ask the owner to define a narrow backend contract that can be called from the loop. It should accept the same observed CoG state, road, lane geometry, traffic snapshot, vehicle parameters, horizon, and declared margin policy used by the common planner, and return the common plan representation plus D diagnostics. The current loop is function-oriented, so backend selection/injection belongs in an owner-reviewed integration change; do not silently replace `search.plan`.
3. Adapt the solver output to the common trajectory interface without pretending a bicycle-NLP path is a quintic grid candidate. Preserve body heading and steering state needed for D's footprint checks; retain an explicit planner-family tag.
4. Port only the D behavior that survives numeric provenance review. Reuse main-owned vehicle values through the existing parameter object. Remove code-only D thresholds unless the owner supplies a source or approves a documented measurement protocol before a new declared design-split run.
5. Treat D's own tracking/prediction margin and solver latency as separate measured deliverables. Do not use the point-mass latency coefficient for NLP work. Record graph-build/compilation time, solver time, independent validation time, work units/iterations, and total planner time; report the first compiling call separately as required by §11.3.
6. Keep fail-safe fallback explicit: a solver failure or invalid trajectory must be recorded as a D failure/fallback, never re-labelled as a successful NLP plan or silently replaced by B/C search.

## Numeric settings and provenance audit

`PR #1` values below are inventoried from `src/planner/nlp.py` at commit `9d0a880` and its D-specific config snapshots. A value appearing in the old code is evidence of what that prototype used, not a valid source for current main. This draft is not yet an exhaustive audit of every numeric setting in the five dependent modules; those modules still need an owner-reviewed inventory before any port.

| Setting in PR #1 | Value / scope | Team-main source status | Proposal disposition |
|---|---|---|---|
| NLP node interval | `0.2 s` | None in `config/constants.md`; the main `0.02 s` value is the dense traffic-check interval, not the NLP node spacing. | Do not carry over without a source or declared design-split justification. |
| Solver cap | `max_iter=200`; `max_cpu_time_s=10.0 s` per option | None in team constants. These are prototype resource guards, not the 10 Hz latency model or a measured deadline. | Owner must set/approve; report separately from measured planner latency. |
| Solver tolerance | `tol=1e-6`; independent residual tolerance `2e-5` | None in team constants or cited source found in the inspected tree. | Mark “none” pending owner review; do not claim physical accuracy from solver tolerance alone. |
| D-only road/traffic padding | `safety_padding_m=0.15` | `DESIGN.md:735` names this exact D-only value as needing a source or removal; none found in team main. | Remove unless a defensible source is added to the proposal and approved. |
| NLP speed floor | `1.0 m/s` | None. Main `v_floor=5.0 m/s` (`config/constants.md` §3) has a different purpose and must not be substituted without review. | Treat as unsourced D-specific guard. |
| Heading bound | `±0.5 rad` | None in team constants; PR #1 implementation only. | Requires a cited physical/validity basis or owner-approved measurement. |
| Terminal completion tolerance | `0.1 m` lateral and `0.03 rad` heading in the D prototype's completion check | None in team constants; recorded in the prototype note/code. | Do not treat as a team acceptance criterion without source/approval. |
| Initial-guess sideslip clamp | `beta ∈ [-0.25, 0.25] rad` | None in team constants; it is an NLP initial-guess safeguard. | Remove or source/justify; test that it cannot hide infeasible initial states. |
| D surrogate comfort weights | `0.03` on jerk², `0.4` on normalized lateral acceleration², `0.05` on steering-rate² | None in `config/constants.md`; D-only objective terms in PR #1. | Must be sourced or separately justified and frozen before comparisons. |
| Speed normalization floor / minimum node count | `max(v_ref, 1.0)` and `n >= 2` | The `1.0` normalization value is code-only; `n>=2` is an implementation guard rather than a vehicle parameter. | Keep only as an explicit numerical safeguard with tests; never present as measured behavior. |
| Path-length and curvature denominators | `1e-6` path-length floor and `1e-8` curvature denominator floor | None beyond PR #1 code (`nlp.py` lines 76 and 127). | Classify as numerical guards, justify their units and bounds, and check sensitivity before use. |
| Straight-road guard and time rounding | `max_abs_kappa <= 1e-12`; time rounded to 12 decimal places | None beyond PR #1 code (`nlp.py` lines 118 and 258). | Source or justify the numerical checks; do not claim support for curved roads. |
| Extra friction checks inside each node interval | Relative fractions `0.5` and `1.0` | None beyond PR #1 code (`nlp.py` lines 371–378). | Explain the sampling choice and its limitations; it is not a continuous-time proof. |
| Dropping-lane objective denominator | `road.drop_at / 20` | None beyond PR #1 code (`nlp.py` line 396). | Treat as an unsourced objective regularizer; owner review before comparisons. |
| Before-drop road-edge expression | `-1.5 * road.lane_width` | None beyond PR #1 code (`nlp.py` line 384) for this expression's geometry. | Check against the team road-edge API and lane layout instead of assuming the expression is general. |
| Warm-start elapsed-time speed floor | `max(x0[3], 1.0)` | None beyond PR #1 code (`nlp.py` lines 348 and 355). | Treat as a numerical guard and document any effect near zero speed. |
| Target-lane reach | At most one lane index away | PR #1 code (`nlp.py` line 262); no independent justification identified here. | Compare with the team's lane-change rules before using it in D. |
| Solver error message retention | Last `1000` characters | None beyond PR #1 code (`nlp.py` line 288); this is a diagnostic truncation limit. | Review whether useful error evidence would be lost. |
| Dense validation interval | `0.02 s` | Main collision-check interval is `0.02 s`, labeled CHOSEN in `config/constants.md` §3 and used by current checks. | Reuse only if the owner confirms identical sampling/guarantee scope; this is sampled checking, not a continuous-time proof. |
| Planning horizon | `grid.horizon`, currently `7.0 s` | Team source: `config/constants.md` §3 and `DESIGN.md` §5.1; derived to cover the 6.3 s median maneuver. | Reuse the shared horizon; do not add a D-specific horizon. |
| Vehicle speed/acceleration/steering constraints | `v_max=40 m/s`, `a_min=-8`, `a_max=4 m/s²`, `delta_max=0.55 rad`, `delta_rate_max=0.5 rad/s` | Team values in `src/model/params.py` and `config/constants.md` §1, with REFERENCE/CHOSEN labels and provenance. | Reuse through the main vehicle-parameter object; do not duplicate constants. D's lower speed bound `1 m/s` remains unsourced. |
| Vehicle geometry | `length=4.5 m`, `width=1.8 m`; CoG extents `2.1 m` forward / `2.4 m` aft from the even `0.9 m` overhang split | Main `src/model/params.py:28-51`; length/width are lecture/reference values, while the even overhang split is an explicit neutral choice. | Reuse main frame geometry, retaining its asymmetry and provenance. |
| Friction bound | `|a_lat| ≤ 0.5 μg`; friction ellipse uses `μg` | `config/constants.md` §1 identifies the `0.5 μg` rule as lecture-derived and `μ=0.8` as CHOSEN. | Reuse the common vehicle bound; do not introduce a different D-only friction limit. |
| NLP objective's common weights | `merge=4`, `speed=1`, `comfort=1`, `time=0.5` | Team common cost weights in `src/planner/cost.py:28-34`; documented as design-split tuned in the code/config. | The final candidate comparison must use the common objective. Any D surrogate used during optimization must be shown not to alter the declared score silently. |
| D tracking margin calibration | `epsilon=0.05`, 400 calibration attempts, order statistic 398; values and time knots stored in `config/stage7_D_tracking_d2.yaml` | PR #1 internal calibration artifact; it is not in current main and is not an external source. The file records seed ranges and hashes, but those do not make it a team-approved margin. | Do not port the curve as a fact. Owner must review calibration design, leakage/exposure, and whether it meets §6 before any D comparison. |
| D prediction margin | `config/prediction_cv_stage7.yaml` curve scaled by `1.2727838833756575`, knots from 0–7 s | PR #1 internal artifact; current team prediction margin source is `config/margins.yaml`, calibrated for the A/B/C method. | No D margin until a team-approved measurement and independent validation exist. |
| D latency coefficient | No accepted D coefficient in PR #1; its implementation note says no measured latency calibration | Current `config/constants.md` planner latency is measured for the point-mass work units and cannot transfer to IPOPT. | Measure D on the same reference machine after solver work accounting is fixed; separate first graph build/compilation from warm calls. |

PR #1 source locations and numeric audit command:

```powershell
git show origin/codex/stage7-team-contribution-20261001:src/planner/nlp.py | Select-String -Pattern 'class NlpConfig|node_dt:|max_iter:|max_cpu_time_s:|tolerance:|residual_tolerance:|safety_padding_m:|speed_floor_mps:|bounded\(-\.5|\.03\*jerk|\.4\*|\.05\*U|nlp_first_solver_call_includes_compilation'
git show origin/codex/stage7-team-contribution-20261001:D_NLP_IMPLEMENTATION.txt
```

## How to check a future owner-approved port

- Unit tests: vehicle-frame agreement, CoG bicycle RK4 step, solver constraints, independent trajectory validation, and adapter behavior through the existing loop contract.
- Regression: same seed/mode/task pairing for A/B/C/D; `make test`; then the committed design-seed command only after the owner approves the port and freezes the run settings.
- Latency: same machine and idle policy; time graph build/first compile, warm solver calls, independent checks, and total plan wall time separately. Compare p99 under the §9.2/§9.5 protocol.
- Safety: D's own margin must be independently calibrated and checked under §6/§9.4. Passing the NLP constraints alone does not establish the required closed-loop or margin criteria.

## Risks and criteria touched

- D dynamics, body geometry, independent checks, and D's own margin affect S3 (fidelity), S5 (margin exceedance), and S8 (traffic-mode difference).
- The measured latency model and compilation accounting affect S4 and the latency-on curve in §9.5.
- Different objective surrogates or fallback semantics can change merge selection and therefore S2/S3/S6. Preserve common final scoring and report all D-only rejection/fallback reasons.
- The proposal does not authorize implementing any of these core changes; the owner decides whether the values and interface are acceptable.
