# Fast Vehicle Trajectory Planning with Dynamics-Aware Safety Funnels

Term project, *Introduction to Autonomy Behaviors* (SNU, Fall 2026, Prof. Eunhyek Joa).

**Research question.** Can a measured dynamics margin let a low-order
point-mass planner approach the closed-loop safety of a heavier
kinematic-bicycle planner at lower latency, and where does that trade stop
paying?

The design document (v6.0) carries the four arms, the pass criteria and the
16-week plan. This README covers only how to run the code.

## Stage 7 status (2026-10-01)

The integrated working copy now includes reactive and non-reactive IDM traffic, gap-clearance and interaction logging, A/B/C margin policies, a bicycle-NLP D planner, and reproducible evaluation tools. The complete B sweep covers 1,250 cases; its 0.5 m candidate is provisional under the declared observed-contact/emergency screening rule, not a safety optimum. The saved A/B/C/D comparison covers 96 design cases and does not establish model superiority or an independent held-out result.

C2 and D2 margin checks meet their stated per-axis exceedance targets only within the narrow fixed-plan, exact-initial-state, zero-delay scope. They do not establish safety under noisy closed-loop replanning or real-time execution. See results/stage7-validation-scope-20261001.md and results/stage7-ABCD-comparison-report-20261001.md for counts, conditions, and limits.

## Environment

The intended submission runtime is WSL Ubuntu (Python 3.12); its clean-checkout
gate is still unverified. The current development and integration checks run
in the locked Windows Python 3.12 environment noted below. For WSL, the tree
lives on the Windows filesystem, so the virtualenv is kept outside it — a venv
on `/mnt/c` pays the 9p penalty on every import.

```bash
make venv
```

Creates `~/.venvs/safety-funnel` and installs casadi, numpy, scipy, osqp,
pytest, pyyaml. Verified with casadi 3.8.0 / numpy 2.5.3 / scipy 1.18.1 /
osqp 1.1.3.

## Week 1–2 gate

```bash
make gate
```

The four lecture study tasks, as a test suite (design doc §1.3: *"the lecture
study task is the test suite"*):

| # | Test file | Checks |
|---|---|---|
| 1 | `tests/test_integrator_order.py` | Convergence orders 1 / 2 / 2 / 4 against an **analytic** reference — a kinematic bicycle at constant speed and steer is an SE(2) constant twist, so there is no reference error in the measured order |
| 2 | `tests/test_se2_drift.py` | Euler vs the exact SE(2) exponential map: closed-form polygon radius, outward drift sign, first-order convergence |
| 3 | `tests/test_eigenvalues.py` | `A(V)` structure, the 1/V scaling, closed- and open-loop time constants, Euler/RK4 stability limits |
| 4 | `tests/test_jacobian.py` | Analytic Jacobians vs a 4th-order five-point stencil, to < 1e-10, for all three models |

The 2026-09-29 team brief records 226 passed, 0 skipped for the source snapshot.
Codex working-copy audit (2026-09-30): 246 passed, 0 skipped on Windows / Python 3.12.2 with NumPy 2.5.1, SciPy 1.18.0, CasADi 3.7.2, OSQP 1.1.3, and pytest 9.1.1. The pinned WSL environment and clean-checkout gate remain unverified.
Windows planner-interaction checkpoint (2026-09-30): 258 passed, 0 skipped with the versions in `requirements.lock` in an isolated Python 3.12 environment. The added tests cover constant-velocity actor prediction, target-lane bumper clearance, candidate rejection, safe-lane selection, and unsafe fallback reporting.
Windows A/B/C margin-policy checkpoint (2026-09-30): 285 passed, 0 skipped in the same locked environment. This adds separate longitudinal/lateral profiles, departure- and target-lane occupancy, CoG-referenced asymmetric body extents, time-varying slack diagnostics, reproducible policy metadata, and an explicit traffic-emergency flag for a fallback that also fails predicted clearance.
Windows Stage 3 working-copy audit (2026-09-30): 321 passed, 0 skipped. The provisional design sampler passed a 250-seed preflight, including a 40 s ego-invisible traffic baseline gate. A separate 18-case A/B/C × two-mode, three-seed integration pilot completed; it is not the 250-seed B sweep or held-out evaluation.
The four lecture gate files above account for 39 baseline tests; predictor and gap-clearance tests are outside that gate.

## Closed loop and data

```bash
make tracking        # how far the car ends up from the plan, per noise level
make margin          # margin budget: own tracking + prediction of other cars
make horizon         # what a 4-8 s planning horizon costs and changes
make sweep           # which envelope check rejects, over every scenario state
make latency         # re-measure the planner's delay model (idle machine)
make exid EXID_ROOT=/path/to/exiD        # regenerate config/ from the dataset
make prediction EXID_ROOT=/path/to/exiD  # prediction error, held-out recordings
```

The exiD release is not in the repository and never will be: its licence
forbids redistribution. `tools/exid_extract.py` reads it from wherever it was
unpacked and writes only summary statistics and fitted parameters
(`config/exid_merge.yaml`, `config/idm_params.yaml`). The YAML files are prior outputs only; the
current `make reproduce` target remains a week-8 placeholder and exits with an error.

`src/planner/gap.py` supplies directional bumper-clearance checks when the caller passes observed `TrafficActor` states to `plan()`. The planner predicts each actor at constant velocity and checks every lane overlapped by the ego body, including the departure lane during a lane change. Ego fore/aft reach is measured from the CoG and projected along the lane; lateral margin expands lane occupancy. `src/planner/interactions.py` also rejects candidates whose conservative **between-sample clearance lower bound** fails. Sampled minima and interval lower bounds are logged separately; this numerical CV/Frenet check can over-reject and does not establish real-traffic collision freedom.

The initial runtime A/B/C interface is in src/funnel/margin.py. A adds no uncertainty margin, B requires an explicit positive constant, and C uses measured tracking and prediction error bounds. Stage 7 added temporal C2 calibration and a separate D2 bicycle-model margin path. Fresh C2 and D2 validation results are reported in results/stage7-validation-scope-20261001.md. Those checks use exact initial truth, fixed plans, and zero computation delay; they do not validate noisy closed-loop replanning, multi-actor safety, or a whole-plan guarantee. The configured budgets and run status are logged with each case.

src/traffic/fleet.py runs an independent IDM fleet in reactive or non-reactive mode, and src/sim/loop.py gives the planner current actor snapshots. The loop records observed contact without assigning fault and marks unresolved traffic emergencies when the fallback also fails predicted clearance. Stage 7 completed B selection on 250 design seeds and implemented the D bicycle-NLP planner. The 96-case A/B/C/D report records 80 merges, 16 unresolved emergencies, and zero observed contacts; its seeds overlap the design set, so it is not an independent comparison and does not support a superiority claim.

The provisional design-only sampler and paired runner are in `src/eval/` and `tools/design_batch.py`. They use exiD **marginal summary quantiles**. Accepted gaps from successful merges are placed at a no-traffic reference's lane-boundary crossing and projected back to the initial frame with constant actor speed. Named target-vehicle speeds are conditionally redrawn into the manifest's 20.1–30.6 m/s interval, with rejection counts logged. Actual IDM motion and ego replanning can change those gaps. The 1D mainline includes an explicitly logged upstream segment (`s < 0`) for distant followers. These cases are synthetic, accepted-merge-conditioned approximations, not exiD trajectory replay or a sample of all offered gaps. The initial reference check is open-loop only. For a small Windows integration pilot from the repository root:

```powershell
python tools\design_batch.py --seeds 3 --arms A B C --modes reactive non_reactive --b-margins 2 --c-epsilons 0.05 --t-max 20 --output results\stage3_seed3_pilot.jsonl
```

Before a paired batch, `tools/preflight_design_scenarios.py --output <new-file.json>` audits all 250 design seeds. The sampler rejects traffic fleets that have same-lane body contact during a 40 s, 50 Hz no-ego IDM replay; speed, initial-overlap and baseline rejection counts stay in every scenario row. Reactive traffic-traffic contact and non-reactive invalid background contact are separate loop outcomes. The full predeclared B design sweep requires all 250 design seeds, five margins, reactive mode and the 40 s horizon before `tools/select_arm_b.py` will rank the candidates. It refuses a changed selection-rule SHA or an invalid background scene. Selection remains provisional until ego-at-fault attribution and the C margin holdout are implemented. Neither the 300 held-out scenarios nor `config/frozen_v1.yaml` are touched by this runner. The loop's deterministic latency coefficients come from an earlier no-traffic WSL fit and underpredict the current traffic planner's Windows wall time; `latency_model_status` labels this limit in batch results.

### Recovered lecture parameters

The slides never print the cornering stiffnesses, so `tools/calibrate_lecture.py`
fits them to the open-loop eigenvalue table and then checks them against data
held out of that fit:

```
Cf = 40,000 N/rad   Cr = 50,000 N/rad   (per tyre; axle = 2C)
```

With those values the lecture reproduces exactly — the six open-loop eigenvalue
rows, both `|R_Euler|` / `|R_RK4|` amplification columns at Ts = 0.1 s, the
0.84 m SE(2) drift (ours 0.8415 m) and its 2.5 cm single step, and — never fitted
to — the LQR closed-loop poles −9.92 ± 5.07i, −4.09 ± 5.63i to within 0.004.
Everything is recorded in `config/lecture_targets.yaml`; a target left `null`
there makes its test **skip with a reason** rather than silently pass.

Note the lecture's weights are `Q = diag(1, 0, 1, 0)`, with *zero* on the error
rates.

## Layout

```
DESIGN_NOTES.md  why the code looks the way it does, and what was rejected

config/    lecture_targets.yaml  numbers to reproduce from the course material
           constants.md          where every constant came from
           exid_merge.yaml       GENERATED: merges, gaps, lane changes, traffic
           idm_params.yaml       GENERATED: IDM fits and their held-out check
           prediction_error.yaml GENERATED: how far off predictions of other cars are
           margin_budget.yaml     GENERATED: provisional A/B/C runtime margin table
           frozen_v1.yaml        the freeze record; not frozen yet
scenarios/ manifest.yaml         splits, seeds and traffic modes, fixed early

src/model/    one CasADi expression graph per model; Jacobians, discretisers
              and the simulator are all *derived* from it, never re-implemented
src/road/     reference curve + the lane-drop carriageway
src/planner/  candidates (quintic path x quartic speed), the six-check
              envelope, pairwise gap-clearance primitive, cost, and grid search
src/tracker/  Stanley + PI, and the plan as the tracker reads it
src/sim/      plant (200 Hz + actuator), sensor noise, latency, closed loop
src/traffic/  observed actor snapshots, IDM, fitting, and paired-mode fleet
src/funnel/   characterise.py plus provisional A/B/C margin policies -- fit pending
src/predict/  vectorized constant-velocity rollout, used by actor snapshots
src/eval/     provisional design sampler, paired runner, B-selection rule;
              final safety attribution and comparative statistics pending

tools/     envelope_probe.py     which check rejects, and where (--sweep: all)
           tracking_error_probe.py  how far the car ends up from the plan
           exid_extract.py       exiD -> config/, summary statistics only
           exid_prediction.py    prediction error of target-lane cars, held out
           margin_budget.py      own tracking + prediction, per horizon and epsilon
           horizon_sweep.py      what 4-8 s of horizon cost and change
           latency_calibrate.py  seconds per planner work unit
           tracker_rate_sweep.py the tau(V) curves behind the rate discussion
           calibrate_lecture.py  recovers Cf, Cr from the lecture tables
           design_batch.py      resumable design-only A/B/C traffic runs
           select_arm_b.py      ranks complete reactive B design sweep only
           preflight_design_scenarios.py  audits 250 design scenes and traffic baseline
tests/     the week 1-2 gate (39), planner and road, plant, tracker, loop,
           calibration
```

## Findings worth carrying into the report

Measured, not asserted. The argument behind each — and what it overturned — is in
[DESIGN_NOTES.md](DESIGN_NOTES.md) section 10. The numbers are here.

**`tools/tracker_rate_sweep.py`**, with the recovered stiffnesses and the
lecture's own weights `Q = diag(1,0,1,0)`:

| V [m/s] | 2 | 8 | 10 | 15 | 25 | spread over Q, R |
|---|---|---|---|---|---|---|
| `10/tau_slow` [Hz] (closed-loop dominant) | 10.8 | 37.8 | **41.7** | 40.9 | 32.7 | **3.7x** |
| `tau_ol_fast` [ms] (open-loop fastest) | **12.5** | 61.1 | 76.4 | 114.6 | 191.0 | none |

The 1/V divergence sits in the open-loop *fastest* mode, which constrains the
plant integrator step — not in the closed-loop dominant mode that would set a
tracker rate. By `tau_slow`, low speed is *easier*. And the worst case moves 3.7x
on the LQR weights alone, which is why the tracker is Stanley rather than LQR.

The plant rate is comfortable: at the stiffest speed (2 m/s) the RK4 stability
limit is 34.85 ms, so 200 Hz carries 6.97x margin — consistent with the lecture's
own row showing 0.1 s diverging there.

**`make sweep`**, 364 states (the dropping lane every 10 m, exiD entry speeds
14–27 m/s), 11,016 candidates on the exiD-measured grid and the 7 s horizon:

| Rejected by | Share | Where |
|---|---|---|
| road bounds | **100%** | every speed — the lane ending |
| friction, lateral acceleration, steer rate, curvature, speed | 0% | never |

Among survivors the constraint that would bite first is road bounds (76.7%),
then lateral acceleration (22.8%). 63 states — within 30 m of the lane end at
14–15 m/s — have no drivable candidate; the manifest's feasibility rule keeps
them out of the sampled scenarios. (With the 4 s horizon friction did 30.7% of
the rejecting: stopping in 4 s is harsh, in 7 s it is not. An earlier 12.3%
"reversing" was a floating-point artefact — a stop profile ending at −1e-16 m/s
— now fixed and pinned in `tests/test_envelope.py`.)

This replaces an earlier histogram (936 states, 8–24 m/s, the invented grid)
in which the steering-rate check did 14.7% of the rejecting. All of that came
from 8 m/s, below anything exiD shows merging cars doing. The old numbers were
never regenerable — no tool in the tree produced them — which is why `--sweep`
now exists.

**`make tracking`** — one plan followed over its whole 7 s horizon, no
replanning, with the steering lag measured on a car (0.2 s, Costley et al.
2017) (results/tracking_error_probe.md):

| noise | max lateral, p50 / p95 / max | max longitudinal, p50 / p95 / max |
|---|---|---|
| none | 0.101 / 0.422 / 0.425 m | 0.138 / 0.465 / 0.494 m |
| large (Reid et al. freeway requirement) | 0.116 / 0.420 / 0.464 m | 0.140 / 0.471 / 0.500 m |

Lateral error grows with speed (0.24 m at 14 m/s, 0.43 m at 26 m/s: the plant
understeers and the kinematic feed-forward does not know). Sensor noise barely
moves it, so the ego's own error is the car, not the measurement — and it is
decimetres.

**`make margin`** — the margin also has to cover where the OTHER cars will be.
Prediction error measured on held-out exiD (`make prediction`,
config/prediction_error.yaml), plus the ego's own tracking error, each at half
of ε (results/margin_budget.md). Longitudinal margin at ε = 0.05:

| τ | 1 s | 2 s | 3 s | 4 s | 5 s |
|---|---|---|---|---|---|
| margin | 0.59 m | 2.31 m | 4.70 m | 7.86 m | 11.66 m |

exiD's accepted gaps are 9–11 m at p5 and 21–23 m at p25: over the seconds a
merge takes, the margin is the size of the gaps it decides about. Constant
velocity predicts better than the fitted IDM at every horizon.

**`make horizon`** — 4 to 8 s on the nine exiD-quantile starts: every horizon
merges 9/9 with no fallback; planning time 9.9 → 11.3 ms (results/horizon_sweep.md).
The horizon is 7 s, to cover the 6.3 s median human lane change.

**exiD** (93 recordings, 6,263 merges into lanes that end): acceleration lanes
71–250 m; entry 14.4–26.5 m/s; human lane changes 4.1 / 6.3 / 8.9 s at p5 /
p50 / p95 in quintic-equivalent duration; the target-lane follower braked in
the 3 s before the crossing in only 2.6% of merges (2.0% with its own leader
not braking). Full list in `config/constants.md` §4 and §5b.

`tests/test_eigenvalues.py` and `tests/test_envelope.py` pin the lecture and
envelope findings down; `tests/test_loop.py` pins the loop's.


