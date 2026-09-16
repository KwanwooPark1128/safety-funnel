# Fast Vehicle Trajectory Planning with Dynamics-Aware Safety Funnels

Term project, *Introduction to Autonomy Behaviors* (SNU, Fall 2026, Prof. Eunhyek Joa).

**Research question.** Put a dynamics-aware safety funnel on a low-order
point-mass planner and you get closed-loop safety comparable to a heavy
kinematic-bicycle planner, at a much lower latency — and the interesting part is
*where that trade stops paying*.

The design document (v2.1) carries the four answers, the pass criteria and the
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

Current state: **35 passed, 0 skipped.**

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
config/    lecture_targets.yaml   numbers to reproduce from the course material
src/model/ one CasADi expression graph per model; Jacobians, discretisers and
           the simulator are all *derived* from it, never re-implemented
tools/     tracker_rate_sweep.py  the tau(V) curves behind the rate choice
tests/     the week 1-2 gate
```

## Findings worth carrying into the report

`tools/tracker_rate_sweep.py` corrected the design document twice — including
one of its own corrections.

With the recovered stiffnesses and the lecture's own weights:

| V [m/s] | 2 | 8 | 10 | 15 | 25 | depends on Q, R |
|---|---|---|---|---|---|---|
| `10/tau_slow` [Hz] (closed-loop dominant) | 10.8 | 37.8 | **41.7** | 40.9 | 32.7 | **3.7x** |
| `tau_ol_fast` [ms] (open-loop fastest) | **12.5** | 61.1 | 76.4 | 114.6 | 191.0 | none |

1. **The 1/V divergence sits in the fastest mode, not the dominant one.** By
   `tau_slow`, low speed is *easier* (10.8 Hz at 2 m/s), which is the opposite of
   what the design doc's first draft asserted. Lecture 2's "the car park is the
   stiff case" belongs to `tau_ol_fast`, and it constrains the plant integrator
   step — not the tracker rate.

2. **"V = 15 m/s understates the requirement" was an overstatement.** Under the
   lecture's own `Q = diag(1,0,1,0)`, the worst case (41.7 Hz at V = 10) beats the
   15 m/s figure (40.9 Hz) by only 2.1%. The team note's `tau_slow ~ 0.24 s`
   reproduces exactly (0.2447 s), so v1.0's number was right *for that weighting*.

3. **The real problem is the weighting, not the speed point.** The worst-case
   demand moves between 11.2 Hz (`Q=I`) and 41.7 Hz (lecture `Q`) — 3.7x — on the
   same car at the same speeds. A rate derived from `tau_slow` and reported as a
   property of the vehicle is not defensible; Q and R have to be declared with it.

4. **50 Hz may be too slow.** It leaves only 1.20x over the 41.7 Hz worst case,
   on top of an already-empirical 5–10x rule, before the injected solve latency
   and the 80 ms steering lag are accounted for. 100 Hz (2.4x) is the
   recommendation, and it drags the plant rate into the decision: 50:200 is
   already only 4:1 against a 5–10x cascade separation guideline.

By contrast the plant rate is comfortable: at the stiffest speed (2 m/s) the RK4
stability limit is 34.85 ms, so 200 Hz carries 6.97x margin — consistent with the
lecture's own row showing 0.1 s diverging there.

`tests/test_eigenvalues.py` pins all of this down.
