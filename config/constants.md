# Where every number comes from

The course grades the design on whether choices are defended, so every constant
in this repository is listed here with its provenance. Four categories:

| Tag | Meaning |
|---|---|
| **LECTURE** | Stated in the course slides. Citable, not ours to change. |
| **DERIVED** | Follows by arithmetic from other entries. Not an independent choice. |
| **REFERENCE** | Standard engineering value, defensible against the literature. |
| **CHOSEN** | We picked it. Needs a reason, a measurement, or a sweep. |

A **CHOSEN** entry is not automatically wrong — but it is automatically
something an examiner can ask about, and "it seemed reasonable" is not an
answer. The last column says what turns each one into evidence.

---

## 1. Vehicle — `src/model/params.py`

| Constant | Value | Tag | Provenance | To harden |
|---|---|---|---|---|
| `m` | 1500 kg | LECTURE | Course reference car | — |
| `Iz` | 2400 kg·m² | LECTURE | Course reference car | — |
| `lf`, `lr`, `L` | 1.2, 1.5, 2.7 m | LECTURE | Course reference car | — |
| `Cf`, `Cr` | 40000, 50000 N/rad | LECTURE (recovered) | Not printed in the slides. Fitted to the open-loop eigenvalue table of "A Failure You Will Meet" in `tools/calibrate_lecture.py`, then validated on data held out of that fit: LQR poles at V=15 reproduce to 0.004, and both amplification columns of the stability table reproduce exactly | — |
| `length` | 4.5 m | LECTURE | Lecture 2/3, integrator-convergence slide: "The vehicle is 4.5 m long" | — |
| `mu` | 0.8 | **CHOSEN** | The lecture's validity-envelope slide uses μ = 0.9, giving 4.4 m/s². We run 0.8 (wet-inclusive), giving 3.92. Deliberate and stated, but it is our number, and it scales every lateral limit in the project | Report the μ = 0.9 column alongside; the ordering of arms must not depend on it |
| `delta_max` | 0.55 rad (31.5°) | REFERENCE | Passenger-car road-wheel steer limit is typically 30–35° | Cite Rajamani Ch. 2 in the report |
| `a_max` | 4.0 m/s² | REFERENCE | Comfortable maximum acceleration | Cite; check against exiD accelerations |
| `a_min` | −8.0 m/s² | REFERENCE | Emergency braking on dry tarmac, consistent with μg = 7.85 | — |
| `tau_steer` | 0.08 s | REFERENCE | First-order steering actuator lag, in the usual 50–150 ms band | Cite; it sets the tracking error the margin measures, so it matters |
| `width` | 1.8 m | REFERENCE | Passenger-car width | — |
| `v_max_abs` | 30 m/s | **CHOSEN** | A guard, not a physical limit. Scenario speeds top out at 24 | Harmless: it never binds. Keep as a guard and say so |
| `delta_rate_max` | 0.5 rad/s | **CHOSEN** | Derived from a steering-wheel rate of 400–600 °/s through a ~16:1 ratio, which lands at 0.44–0.65 rad/s. The midpoint is ours | Sweep it once; it currently rejects almost nothing |
| `v_eps` | 0.5 m/s | **CHOSEN** | Numerical floor inside 1/v terms | Never reached: operating range starts at 8 m/s |
| `a_lat_max` | 3.92 m/s² | DERIVED | 0.5·μ·g. The 0.5μg *rule* is LECTURE ("A Practical Validity Envelope", after Polack et al. IEEE IV 2017); the μ in it is ours | — |
| `kappa_max` | 0.227 1/m | DERIVED | tan(`delta_max`)/`L` | — |
| `kappa_rate_max` | 0.185 1/(m·s) | DERIVED | `delta_rate_max`/`L`, evaluated at δ = 0 because sec²δ ≥ 1 makes that the conservative end | — |
| `v_crossover` | 4.16 m/s | DERIVED | √(`a_lat_max`/`kappa_max`). Below it the steering stop binds before the lateral bound | — |

## 2. Road — `src/road/`, `scenarios/manifest.yaml`

| Constant | Value | Tag | Provenance | To harden |
|---|---|---|---|---|
| `ds` sampling | 0.25 m | **CHOSEN**, justified | Accuracy against the true arc is the chord sagitta ds²/(8R) = 5×10⁻⁵ m at R = 150 m — three orders below anything measured | Adequate; the justification is in the docstring |
| `OFFSET_REGULARITY_FLOOR` | 0.7 | **CHOSEN** | A build-time guard on 1 − κd. The value is arbitrary; only its existence matters | Never binds on a straight road. Keep as a tripwire |
| road shape | straight | CHOSEN, corrected | Was a 150 m bend, removed: not highway geometry (0.33 g) and it made some states infeasible. Curvature is opt-in at R ≥ 400 m | If a bend is ever added, cite highway design minimum radius |
| `lane_width` | 3.5 m | REFERENCE | Standard highway lane | Verify against the exiD maps |
| `n_through` | 3 | **CHOSEN** | Needs to be ≥ 2 so a lane-1 vehicle cannot courtesy-shift left, which is what makes longitudinal-only IDM honest. 3 is not derived | Costs nothing now that candidates are adjacent-only. State the reason for ≥ 2 |
| road `length` | 400 m | **CHOSEN** | Long enough to contain the merge plus run-out | Harmless |
| `drop_at` | 260 m | **CHOSEN** | **Sets the difficulty of the whole scenario.** Not derived from anything | Measure real acceleration-lane lengths from exiD and use that distribution |

## 3. Planner grid — `src/planner/candidates.py`

| Constant | Value | Tag | Provenance | To harden |
|---|---|---|---|---|
| `transition_times[0]` | 2.5 s | DERIVED (loosely) | The minimum feasible duration is T_min = √((10/√3)·w/a_lat_max) = **2.27 s** — exact given the quintic, the lane width and the lateral bound. 2.5 s is that floor plus margin | Sound. State T_min in the report |
| `transition_times[1:]` | 3.5, 5.0 s | **CHOSEN** | "Ordinary" and "relaxed". No basis | **Measure real lane-change durations in exiD** and place the rungs on that distribution |
| `speed_offsets` | −4, −2, 0, +2 m/s | **CHOSEN** | No basis at all | Derive from the exiD speed-difference distribution at merges |
| `horizon` | 4.0 s | LECTURE | Lecture 1 slide 16 states the reference formulation as "discretized at 10 Hz over a 4 s horizon" | Cite the slide; a sweep is still worth one figure |
| `v_floor` | 5.0 m/s | **CHOSEN** | Keeps L = v·T from collapsing at a crawl | Below the 8 m/s operating range, so it never binds |
| collision-check `dt` | 0.02 s | **CHOSEN** | Finer than the 0.1 s planning grid, per the lecture's "constraints hold at the nodes" remedy. The factor of 5 is ours | Report the residual inter-sample gap in metres and fold it into the tightening δ |

## 4. Scenario sampling — `scenarios/manifest.yaml`

Every range here is **CHOSEN** and every one of them shapes how hard the task is.
This is the weakest block in the repository.

| Range | Value | To harden |
|---|---|---|
| `ego_initial_speed` | 8–20 m/s | Measure from exiD acceleration-lane entries |
| `mainline_speed` | 14–24 m/s | Measure from exiD mainline traffic |
| `mainline_count` | 4–8 | Derive from the measured density |
| `lane_remaining_at_start` | 120–260 m | Measure real acceleration-lane geometry |
| `lane2_density` | 0.3–0.9 | Measure |
| `gap_distribution` | "fitted from exiD" | Already the plan — this one is right |

## 5. Rates and splits

| Constant | Value | Tag | Provenance |
|---|---|---|---|
| plant 200 Hz | 5 ms | DERIVED | RK4 stability limit is 2.785/79.9 = 34.85 ms at V = 2 m/s from the lecture's eigenvalue table; 5 ms is 6.97× margin |
| planner 10 Hz | 0.1 s | LECTURE | Lecture 1 slide 16, and inside Lecture 2/3's stated 10–20 Hz band for behaviour and motion planning |
| tracker 50 Hz | 20 ms | LECTURE (band) | Inside Lecture 2/3's stated 50–100 Hz band. The exact value is confirmed by a measured rate sweep |
| held-out `n` | 300 | **CHOSEN**, justified | At a 2% collision rate the standard error is √(0.02·0.98/300) = 0.81%, giving ±1.6 pp at 95%. That is the calculation behind not judging on collision rate alone |
| design `n` | 250 | **CHOSEN** | No basis |
| funnel hold-out `n` | 60 | **CHOSEN** | No basis |

---

## What this audit concludes

**The vehicle is well grounded.** Almost every parameter is from the lecture,
recovered from the lecture, or a standard reference value.

**The scenario is not.** Entry speeds, traffic speeds, counts, remaining lane
distance and densities are all invented. So are two of the three lane-change
durations and all four speed offsets.

Those are exactly the quantities **exiD can replace with measurements**, which
is a second reason the dataset request is urgent: it is not only about
calibrating IDM, it is about removing the largest block of unjustified numbers
in the project. Until then they stay declared as assumptions rather than
presented as design.

**Two numbers deserve a sweep regardless**, because results could plausibly turn
on them:

- `mu` = 0.8 — scales every lateral limit. Report the μ = 0.9 column too; the
  ordering of the arms must not depend on which one we use.
- `tau_steer` = 0.08 s — sets the tracking error the margin is measured from,
  which is the contribution itself.

**One correction already made.** The candidate grid was `(40, 60, 80)` m, chosen
by eye. Fixing a distance was wrong: the constraint is a duration, and a distance
grid was dead at one end of the speed range and absurd at the other. It also
produced a misleading statistic — the lateral bound appeared to cause 70% of
rejections when it was measuring the grid's own misplacement, and with the grid
in seconds it causes none.
