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

Current state: **118 passed, 0 skipped** for the whole suite; the four gate
files above account for 39 of them.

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
           frozen_v1.yaml        the freeze record; not frozen yet
scenarios/ manifest.yaml         splits, seeds and traffic modes, fixed early

src/model/    one CasADi expression graph per model; Jacobians, discretisers
              and the simulator are all *derived* from it, never re-implemented
src/road/     reference curve + the lane-drop carriageway
src/planner/  candidates (quintic path x quartic speed), the six-check
              envelope, the cost, and grid search with a declared fallback
src/funnel/   the measured tracking-error margin           -- week 6-7
src/tracker/  Stanley + PI                                 -- week 3
src/sim/      plant, closed loop, latency, batch runner     -- week 3-4
src/traffic/  IDM + anticipatory yielding                   -- week 5
src/predict/  mainline prediction under perturbed params    -- week 6
src/eval/     RSS, outcomes, interaction metrics, stats     -- week 9-12

tools/     envelope_probe.py     which check rejects, and where
           tracker_rate_sweep.py the tau(V) curves behind the rate discussion
           calibrate_lecture.py  recovers Cf, Cr from the lecture tables
tests/     the week 1-2 gate (39) plus the week-3 planner and road tests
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

**`tools/envelope_probe.py`**, sweeping 936 states and 33,635 candidates:

| Rejected by | Share | Where |
|---|---|---|
| road bounds | 57.9% | every speed, growing with it |
| friction | 27.3% | 22–24 m/s only — the stop candidate |
| steer rate | 14.7% | 8 m/s only — short `L = v*T` |
| lateral acceleration | **0%** | never binds |

The lateral bound was predicted to do almost all the rejecting. It does none,
though it stays the tightest check among the candidates that survive.

`tests/test_eigenvalues.py` and `tests/test_envelope.py` pin all of this down.
