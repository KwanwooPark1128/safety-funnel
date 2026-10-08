# Fast Vehicle Trajectory Planning with Dynamics-Aware Safety Funnels

Term project, *Introduction to Autonomy Behaviors* (SNU, Fall 2026, Prof. Eunhyek Joa).

**Research question.** Put a dynamics-aware safety funnel on a low-order
point-mass planner and you get closed-loop safety comparable to a heavy
kinematic-bicycle planner, at a much lower latency — and the interesting part is
*where that trade stops paying*.

The design document (v6.0) carries the four answers, the pass criteria and the
16-week plan. This README covers only how to run the code.

## Environment

The runtime is WSL Ubuntu (Python 3.12). The tree itself lives on the Windows
filesystem, so the virtualenv is deliberately kept outside it — a venv on
`/mnt/c` pays the 9p penalty on every import.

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

Current state: **226 passed, 0 skipped** for the whole suite (about 20 s; the
closed-loop tests are most of it); the four gate files above account for 39 of
them.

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
(`config/exid_merge.yaml`, `config/idm_params.yaml`). Nothing else needs the
data, so `make reproduce` will run without it.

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
           frozen_v1.yaml        the freeze record; not frozen yet
scenarios/ manifest.yaml         splits, seeds and traffic modes, fixed early

src/model/    one CasADi expression graph per model; Jacobians, discretisers
              and the simulator are all *derived* from it, never re-implemented
src/road/     reference curve + the lane-drop carriageway
src/planner/  candidates (quintic path x quartic speed), the six-check
              envelope, the cost, and grid search with a declared fallback
src/tracker/  Stanley + PI, and the plan as the tracker reads it
src/sim/      plant (200 Hz + actuator), sensor noise, latency, closed loop
src/traffic/  IDM, and fitting it to trajectories          -- simulator week 5
src/funnel/   characterise.py: one plan tracked to its end -- fit week 6-7
src/predict/  mainline prediction under perturbed params    -- week 6
src/eval/     RSS, outcomes, interaction metrics, stats     -- week 9-12

tools/     envelope_probe.py     which check rejects, and where (--sweep: all)
           tracking_error_probe.py  how far the car ends up from the plan
           exid_extract.py       exiD -> config/, summary statistics only
           exid_prediction.py    prediction error of target-lane cars, held out
           margin_budget.py      own tracking + prediction, per horizon and epsilon
           horizon_sweep.py      what 4-8 s of horizon cost and change
           latency_calibrate.py  seconds per planner work unit
           tracker_rate_sweep.py the tau(V) curves behind the rate discussion
           calibrate_lecture.py  recovers Cf, Cr from the lecture tables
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
Prediction error measured on the TRAINING exiD recordings (`make prediction`,
config/prediction_error.yaml; the held-out ones are kept to test it), plus the
ego's own tracking error, each at half of ε (results/margin_budget.md,
config/margins.yaml). Longitudinal margin at ε = 0.05:

| τ | 1 s | 2 s | 3 s | 4 s | 5 s | 7 s |
|---|---|---|---|---|---|---|
| arm C | 0.61 m | 2.39 m | 4.81 m | 7.99 m | 11.86 m | 21.55 m |
| arm B (one constant) | 11.47 m | | | | | |

exiD's accepted gaps are 9–11 m at p5 and 21–23 m at p25: over the seconds a
merge takes, the margin is the size of the gaps it decides about. Constant
velocity predicts better than the fitted IDM at every horizon.

**`make horizon`** — 4 to 8 s on the nine exiD-quantile starts: every horizon
merges 9/9 with no fallback; the work per plan doubles from 4 to 8 s but the
planning time barely moves, a fixed cost dominates (results/horizon_sweep.md;
wall time follows the machine's load: 9.9 → 11.3 ms idle on 2026-09-27,
15.5 → 15.7 ms on 2026-10-06 for the same work).
The horizon is 7 s, to cover the 6.3 s median human lane change.

**exiD** (93 recordings, 6,263 merges into lanes that end): acceleration lanes
71–250 m; entry 14.4–26.5 m/s; human lane changes 4.1 / 6.3 / 8.9 s at p5 /
p50 / p95 in quintic-equivalent duration; the target-lane follower braked in
the 3 s before the crossing in only 2.6% of merges (2.0% with its own leader
not braking). Full list in `config/constants.md` §4 and §5b.

`tests/test_eigenvalues.py` and `tests/test_envelope.py` pin the lecture and
envelope findings down; `tests/test_loop.py` pins the loop's.
