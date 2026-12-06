# Safety Funnels at the Merge — design document

Team GapGuard: Kwanwoo Park, Seongmin Son, Zihe Wang.
*Introduction to Autonomy Behaviors*, SNU, Fall 2026 (Prof. Eunhyek Joa).

**Version 7.0, 2026-11-27. This is the only design document.** It replaces the
v5.0 plan (2026-09-18), the v5.2 team decisions (2026-09-21), the v6.0 notes
(`DESIGN_NOTES.md`) and the 2026-11-09 design review. The pass criteria S1–S8
are carried over from v5.0 word for word (§9.4). The git history keeps the old
files.

- Plain-language Korean guide: [docs/overview-ko.md](docs/overview-ko.md)
- Where every number comes from: [config/constants.md](config/constants.md)
- Rules for AI coding agents: [AGENTS.md](AGENTS.md)
- What to do next: §11

---

## 1. The question

> A point-mass planner knows nothing about steering or slip. Measure how far
> its plans actually miss — and how far our predictions of the other cars
> miss — and hand that back as a margin. Does the cheap planner then reach an
> expensive kinematic-bicycle planner, at a fraction of the compute? And
> **where does that trade stop paying?**

**What is not the claim.** Within one arm, a bigger margin is safer and merges
less often. That is expected and proves nothing.

**What is the claim.** The arms are compared **at equal safety**:

- **B vs C:** does it matter *where* the margin is spent — a constant, or one
  that grows with look-ahead as measured?
- **C vs D:** does a cheap model plus a measured margin reach the frontier of a
  higher-fidelity model?
- **Latency:** what does a slower planner pay in closed loop?

All three are read off one figure (§9.5).

**Why latency is in the loop.** At 20 m/s a 0.2 s solve means the plan is
already 4 m stale when it is issued. A slow planner is not merely slow; it acts
on the past. So the loop **applies** the delay instead of only logging it (§7).

**Scope.** One adjacent-lane merge from a lane that ends, on a straight road.
The planner reads ground-truth ego and traffic states. Intersections,
pedestrians, perception, route choice and real vehicles are out of scope.
Extensions come only after the main conclusion (§11.4).

---

## 2. The four arms

| Arm | Planning model | Margin | Question it answers |
|---|---|---|---|
| **A** | point mass | none | Is a margin needed at all? |
| **B** | point mass | one constant | The honest cheap baseline |
| **C** | point mass | **measured**, growing with look-ahead (§6) | Our proposal: does cheap catch expensive? |
| **D** | kinematic bicycle, NLP through IPOPT | measured, its own (§6) | What does model fidelity buy, at what compute? |

**What is shared.** All arms use the same scenarios, plant, tracker, traffic,
prediction and evaluation. A–C also share one search: closed-form candidates
and a grid.

**What is not shared.** D replaces that search with a nonlinear program. So
C vs D mixes two things: model fidelity and search. §9.6 (diagnostic 3)
separates them; without it, C losing to D cannot be blamed on the point mass.

**How D is held to the same exam** (`src/planner/nlp.py`). Per lane option —
the same options as the grid — IPOPT optimises the repository's kinematic
bicycle (acceleration and steering integrated from jerk and steering rate) on
nodes one planning period apart. Its objective is the grid's cost with the
grid's weights; the envelope and the traffic check with the arm's margin are
its constraints. What it returns must then pass the very `Envelope.check` and
`conflicts()` a grid candidate passes, is ranked by the same `cost.evaluate`,
and falls back the same way. On the probe states D's cost is never above the
grid's (`tests/test_nlp.py`): a continuous optimum over a superset of the
grid's lane changes.

**One solve per gap.** A local optimiser cannot choose which end of a car to
keep to: on the wrong side it neither converges nor proves the problem
infeasible, and runs to IPOPT's limit (3000 iterations, about 14 s). Handed
the choice, 16 of the starts of design seeds 0–39 (with arm C's margin) stalled
on some option and
4 found no plan at all. So D solves once per gap of the target lane (behind
all its cars, between two neighbours, ahead of all) and keeps the cheapest
survivor — the local planners per homotopy class of de Groot et al., *IEEE
T-RO* 2024. A gap the end of the horizon cannot reach on the NLP's own
constraints (friction, top speed, the margin) is not solved. On the same 40
starts no plan was lost and a lane change was found wherever one was open;
a gap open at the end but not on the way still stalled in 24 of them, which
the deadline below cuts.

**D's deadline.** A plan that arrives more than `horizon − min_horizon_left`
= 6 s late has less than 1 s left and is replaced by the fallback on arrival
(§7): computing past that is wasted by the loop's own rule. The solves of one
plan share those 6 s equally, each stopped when its share of counted delay is
spent (`sim/loop.py`, `arm_d_planner`). Derived, not chosen; counted, not timed,
so D plans the same with latency on and off, and only the delay differs.

**Why all three comparisons stay.** Reporting only C vs D hides a failure mode.
If C matches D but B also matches C, then a constant margin was enough and the
measurement work was unnecessary. Only B vs C distinguishes those cases.

**D's compute.** D calls a stock solver and is not held to a real-time budget,
only to the deadline after which its answer is of no use. Its compute cost
is a measured outcome. Its timing is not a claim about
optimised C++ MPC.

---

## 3. Decisions, and what was rejected

| Decision | Rejected alternative | Why |
|---|---|---|
| Closed-form candidates, no solver (A–C) | SCP/QP with trust regions | Beyond what this team implements well. A badly converging baseline makes the comparison meaningless. |
| Arm D = stock IPOPT NLP | Hand-written RTI-SQP | Same reason. A baseline that converges badly flatters our method. |
| D minimises the grid's own cost | A cost written for D | A different objective would compare objectives, not models. The one term with a step in it (time to complete the lane change) becomes twice the normalised time away from the target lane, held while any of the move to the centre is left (as every grid path finishes at its `s_complete`) and measured in lane widths — a part-done lane change is charged its remaining fraction where the grid charges its remaining time; dividing by the remainder itself made the NLP ill-conditioned: equal for a whole quintic lane change at constant speed, about 0.01 off when speed changes (0.362 against 0.374 on one rung). |
| D solves once per gap | One NLP per lane that chooses the gap itself | Measured: handed the choice, IPOPT stalled at its limit on 16 of 40 starts and found no plan on 4. A local optimiser keeps to the side it starts on (de Groot et al., *IEEE T-RO* 2024). |
| IPOPT at its documented defaults; a plan's solves share the loop's deadline, 6 s | No limit; or the 0.1 s planning period | No limit: a stalled gap costs 14 s, and latency-on D would measure that, not the model. 0.1 s: about 40 iterations at 2.4 ms for all of a plan's solves together, where one solve takes 30–200; D would hardly ever converge. The 6 s are derived from the deadline-miss policy (§7), not chosen. |
| D's nodes one planning period (0.1 s) apart | Finer nodes | The plan is replaced every period, so its inputs need change no more often. The checks still read it every 0.02 s. |
| Straight road | 150 m bend through the merge | 0.33 g is not highway geometry. The bend ended where the lane did, leaving states with no feasible candidate. The lateral demand comes from the lane change anyway (§4). |
| Lane-change grid in **seconds** | Fixed distances (40/60/80 m) | Lateral demand depends on duration, not distance (§5.1). A distance grid was dead at one end of the speed range and absurd at the other. |
| Adjacent lanes only | Any lane | Two lanes over is two manoeuvres with two gaps. |
| Stanley + PI tracker | LQR | LQR's `Q` and `R` are a design choice. The worst-case tracker rate they imply moves 3.7× across reasonable weightings. Stanley has a sign convention and a gain, both testable. |
| Non-reactive traffic computed live, ego invisible | A log pre-recorded from arm B | A log would carry B's fingerprint: its gaps were opened for B. With the ego invisible, traffic evolves exactly as with no ego at all. |
| Say "measured margin" | Call it a "funnel" | A funnel is an invariant set **with a proof**. Ours is an empirical quantile with no guarantee. The directory keeps the short name because it is a path, not a claim. |
| Latency from counted work | Raw wall clock | Reproducible on another machine. Wall clock under load was 2.3× the idle cost. Raw timings are still logged; **p99** is reported. |
| Trajectory stitching | Replan from the measured state | Replanning from the lagging car's curvature made the planner infeasible at low speed and reset the tracking error every 0.1 s (§7). |
| Finish a started lane change, or abandon it | Offer fresh lane changes every cycle | Fresh durations counted from "now" are time-inconsistent. The lane change restarts forever and runs off exiD's shortest lanes (§7). |
| 7 s horizon | 4 s | The horizon must cover the manoeuvre (Lecture 2/3 p.30). The median human lane change is 6.3 s. |
| Steering lag 0.2 s, measured on a car | An uncited 80 ms; sweeping until results look right | Costley et al. 2017, Ford Focus Electric. |
| Sensor noise from a requirement | No noise; an invented σ | Reid et al. 2019 freeway localisation requirement ÷ 1.96. None / half / full are all reported. |
| Every coordinate is the **CoG** | Rear axle; leaving it implicit | The plant is CoG-native. Leaving it implicit cost 0.22 m (§7). |
| Ego predicts at constant velocity | IDM prediction | Measured: constant velocity is better at every horizon on exiD (§8). |
| One conclusion figure across ε (§9.5) | A single operating point | A single point cannot say *where* the trade stops paying. |

---

## 4. Scenario and road

A straight carriageway: three 3.5 m through lanes plus a lane that ends
at **s = 260 m**. It runs 1044 m, as far as the ego can get in a run (260 m + 40 m/s × 19.6 s);
the traffic is drawn over the 0.4 km around the ego. The ego starts in the ending lane. The deadline is what makes
this a **decision** problem — which gap, when, at what speed — rather than a
waiting game.

**The deadline is geometry, not a rule.** `MergeRoad.right_edge_at(s)` steps
3.5 m left at s = 260. A candidate that loiters in the ending lane is off the
road, and the envelope rejects it.

**One reference curve.** Every lane is a constant lateral offset of a single
curve, so `s` means the same in every lane and a lane change is a move in `d`.

**Why the bend was removed.**
- R = 150 m at 22 m/s costs 3.23 m/s², about 0.33 g. Highway geometry wants
  R ≥ 400–500 m.
- A 2.5 s lane change already costs 3.23 m/s² at every speed, so the bend added
  nothing the manoeuvre did not.

Curvature stays an opt-in parameter (R ≥ 400 m).

**Ranges come from exiD** ([scenarios/manifest.yaml](scenarios/manifest.yaml)):
p1–p99 of the training recordings for traffic, and p5–p95 for the lane
length, which comes from only 17 lanes.

| Quantity | Range |
|---|---|
| Ego entry speed | 12.0–29.5 m/s |
| Speeds of placed cars, target lane / other lanes | 11.6–36.1 / 3.1–41.6 m/s |
| Lane remaining at start | 71–250 m |
| Density, target lane / other lanes | 0–26.7 / 1.0–16.8 veh/km/lane |

**Why the tails were widened.** Until 2026-11-30 every range was p5–p95.
The scene check then showed what that cost: the hardest tenth of each margin
never appeared. No follower closed faster than about 13 m/s, though 5% of
held-out merges had one above 20 m/s. The ranges were widened before any
design-split result, and the old values are kept in the manifest.

**One seed, one scene** (`src/sim/scene.py`). The same seed gives the same
scene to every arm and both traffic modes. The statistics come from exiD's
**training** recordings (`config/exid_scenes.yaml`, `tools/exid_scene_stats.py`).
The held-out recordings check the result (`results/scene_validation.md`).

Each exiD statistic is used only for what it measures without bias:

| What | How it is drawn |
|---|---|
| The ego and its two neighbours | Measured once per merge, where a merging car first appears: entry speed, and the target-lane car ahead and behind (gap, speed difference). Drawn **jointly** with their rank correlations; each neighbour is present with exiD's share, and nobody is placed where exiD saw nobody |
| How many other cars | The lane's **time-weighted** density: round(density × stretch) on each stretch still open |
| Where they are | No closer to their leader than their own IDM desired gap (s0 + v·T); otherwise uniform |
| How fast | Their neighbour's speed plus a measured consecutive-car speed difference, kept inside the lane's measured range |
| Planner reference speed | The target-lane leader's: the grid's speed offsets are measured against it |
| Courtesy | Lane-0 drivers yield with exiD's net 1.5% |

- **Why not chain exiD's consecutive gaps.** exiD records a gap only where a
  leader is in view, and counts by vehicle rather than by time. Chaining those
  gaps packed lanes two to three times too densely, so density sets the count
  instead.
- **Why not exiD's accepted gaps.** They are the gaps drivers *chose*, so they
  describe the decision, not the traffic. They are what outcomes are compared
  against.
- **How values are drawn.** A Gaussian copula carries the measured
  correlations. Each value is read off its quantile function, uniformly in
  probability over p1–p99.
- **Where the cars are.** The 0.4 km stretch is centred on the ego, so there
  is traffic behind it as well as ahead. No car enters during a run, so lane 0
  reaches farther back: as far as the fastest drawn follower comes from within
  `t_max` (exiD p99, 24.9 m/s × 19.6 s = 489 m).
- **The measured neighbours** are placed where they were measured, inside the
  stretch or not.

**Against held-out exiD** (drawn vs held-out):

| Quantity | Median, drawn | Median, held-out | p95, drawn | p95, held-out |
|---|---|---|---|---|
| Entry speed | 21.6 m/s | 21.0 m/s | 26.6 | 26.3 |
| Gap to the car ahead | 82 m | 86 m | 239 | 225 |
| Gap to the car behind | 49 m | 38 m | 153 | 161 |
| How much faster the car behind is | 3.4 m/s | 4.4 m/s | 15.3 | 20.5 |
| Lane-0 density | 7.5 veh/km | 7.1 veh/km | 15.0 | 17.5 |
| A car ahead is present | 0.956 | 0.955 | | |

The full table is in `results/scene_validation.md`.

A scene is redrawn — and the reason counted — when:
- no candidate into lane 0 passes the envelope from the start (common grid,
  no traffic, so no arm is favoured);
- a stretch's cars do not fit at their desired gaps;
- the traffic, run alone, crashes within `t_max`.

Every rule and its tag is in [config/constants.md](config/constants.md) §4a.

---

## 5. The cheap planner

```
generate candidates -> envelope filter -> traffic check (margin) -> cost -> argmin
                                                           |
                                                           +-- nothing survived -> fallback
```

No solver, no iteration, nothing to converge. Arm A runs the same path with the
margin switched off — never the envelope.

| Question | Answered by |
|---|---|
| Is it geometrically available? | `src/planner/candidates.py` |
| Can the car physically do it? | `src/planner/envelope.py` |
| Is it clear of traffic, margin included? | `src/planner/conflict.py` |

### 5.1 Candidates — path × speed

The path `d(s)` is a quintic to a lane centre. The speed `s(t)` is a quartic to
a target speed with a free end position. This is the path–speed decomposition
production stacks use (Apollo EM planner).

**Durations, not distances.** For a quintic lane change of width `w` over
duration `T`, the peak lateral acceleration is `a_lat = 5.7735·w/T²` — speed
cancels. A 3.5 m change costs 3.23 m/s² at T = 2.5 s whether the car does 8 or
24 m/s. Under 0.5·μg the shortest feasible change is 2.27 s at every speed.

**For the report, quote the comparison, not the constant.** A smooth lane
change needs 44% more cornering than an abrupt one (5.77 against 4.00), or 20%
more time (2.27 s against 1.89 s). `10/√3 = 5.7735` goes in a footnote.

**The grid is measured from exiD.**
- Lane-change durations: 2.5 s (the 2.27 s floor plus margin), 4.1 s (human
  p5) and 6.3 s (human median).
- Speed offsets: −7.2, −2.7, −0.8, +0.9, +3.7 m/s (exiD p5–p95 of ego minus
  leader).

**A lane change in progress is finished or abandoned**, never restarted (§7).

### 5.2 Envelope — the physics the point mass threw away

| Check | What it represents |
|---|---|
| `curvature` | the steering stop |
| `lateral_accel` | the kinematic model's domain of validity (0.5·μg) |
| `friction` | one tyre patch, two jobs |
| `steer_rate` | the rack's slew rate |
| `speed_range` | no reversing, no absurd speed |
| `road_bounds` | the carriageway edges, which **move at the drop**; checked with the real 4.5 × 1.8 m body |

**The envelope is not the margin.** The envelope asks "can the car do this at
all?" and rejects. The margin asks "how far off the plan will the car be?" and
inflates the footprint.

**What actually rejects**, measured with `make sweep`: 364 states, 11,016
candidates, 7 s horizon.
- `road_bounds` does **100%** of the rejecting. The other five checks reject
  nothing at exiD speeds.
- Among survivors, the tightest check is road bounds (76.7%), then lateral
  acceleration (22.8%).
- 63 states have no drivable candidate: within 30 m of the lane end at
  14–15 m/s. The scenario generator must keep them out.
- An earlier histogram, with an invented speed range down to 8 m/s, credited
  the steering-rate check with 14.7% of the rejecting. All of it came from
  8 m/s, a speed exiD never shows (§10).

### 5.3 Cost, search and fallback

The cost has four terms, each normalised to about [0, 1] **before** weighting:

| Term | Penalises |
|---|---|
| merge | staying in the ending lane, more as it runs out |
| speed | end speed far from target |
| comfort | RMS jerk and peak lateral demand |
| time | how long the manoeuvre takes |

**Weights.** merge 4, speed 1, comfort 1, time 0.5. They are tagged CHOSEN:
tuned on the design split only, frozen before held-out.

**The fallback is declared in advance:** hold the lateral position and shed
speed. Its rate is measured, never tuned away. A fallback that never fires
usually means the envelope is too loose.

**CEM** (`method="cem"`) can replace the grid at equal budget. One iteration
reproduces the grid exactly.

---

## 6. The measured margin — the contribution

The plant tracks a library of plans; we record how far it ends up from them.
exiD tells us how far constant-velocity prediction ends up from where the
other cars really go. Each source is taken at its `1 − ε/2` quantile and the two
are added, so the sum is exceeded with probability at most ε (union bound).
Taking a quantile is a **chance constraint**, in the course's Module 3
vocabulary. ε is a swept axis — {0.20, 0.10, 0.05, 0.01} — and is reported,
not assumed.

**The margins.** Generated by `make margin`
([config/margins.yaml](config/margins.yaml), [results/margin_budget.md](results/margin_budget.md)),
from the TRAINING exiD recordings. Longitudinal margin at ε = 0.05:

| look-ahead τ | 1 s | 2 s | 3 s | 4 s | 5 s | 7 s |
|---|---|---|---|---|---|---|
| **C** | 0.61 m | 2.39 m | 4.81 m | 7.99 m | 11.86 m | 21.55 m |
| of which own tracking | 0.09 | 0.39 | 0.46 | 0.48 | 0.47 | 0.41 |
| **B** (one constant, pooled over 7 s) | 11.47 m | | | | | |
| **D** | 0.52 m | 2.01 m | 4.36 m | 7.53 m | 11.43 m | 21.16 m |
| of which D's own tracking | 0.00 | 0.01 | 0.02 | 0.03 | 0.03 | 0.03 |

- **Lateral margin.** Own tracking only (traffic keeps its lane), shared by B
  and C. So B vs C asks exactly one question: a constant longitudinal margin
  against one that grows with look-ahead.
- **D's margin.** D is not identical to the plant either, so its margin is
  measured by the same procedure: its own plans, from the same speeds, offsets,
  noise levels and seeds, followed by the same plant and tracker; the
  prediction part is C's. The difference between C's and D's maps is itself a
  result, the model error in metres: the plant follows D's plans to 0.03 m
  longitudinally against C's 0.4–0.5 m, and laterally to 0.12 against 0.44 m
  at 1 s. Yet D's margin is only 0.1–0.4 m smaller, because the prediction of
  other cars is most of it. One caveat: D plans its own one lane change, the
  grid also brisk 2.5 s rungs, so the gap mixes the model with the manoeuvres
  each arm chooses.
- **What it mostly measures.** Beyond 3 s, more than 90% of the margin is the
  prediction of other cars, not the ego's own dynamics. The ego's own error is
  decimetres (§10).
- **A known risk.** At τ = 7 s, C's margin (21.55 m) is larger than a quarter
  of the gaps real drivers accepted (lead-gap p25 = 20.9 m). Yet a plan is
  replanned every 0.1 s, long before its 7 s point is driven. C may therefore
  be over-cautious far ahead — the "frozen robot" effect. §9.6 tests this;
  §12 lists the decision it would force.

**Testing the margin (S5).** Exceedance is tested once, after the freeze:
prediction on the held-out exiD recordings, tracking on the reserved
trajectories (seeds 7000–7059). How, declared before the run
(`tools/margin_exceedance.py`): each source against its own part of the margin;
for each hold-out seed the arm's planner plans from an exiD-drawn start and the
plant follows it with noise `large`; at every look-ahead the longitudinal
exceedance is bounded by tracking + prediction (union bound), the lateral one
is the tracking exceedance; S5 passes at ε = 0.05 if the worst look-ahead stays
at or below 5% on both.

---

## 7. Closed loop

```
predict (10 Hz) -> plan (10 Hz) -> LATENCY -> track (50 Hz) -> plant (200 Hz)
     ^                                                              |
     +--------------- new state, every 0.1 s ----------------------+
```

| Piece | What it is |
|---|---|
| plant | Dynamic bicycle, RK4 at 200 Hz, tanh tyre saturation with combined slip. Steering through a 0.2 s first-order lag (Costley et al. 2017) with the rack's slew limit. Cornering stiffness `Cf = 40,000`, `Cr = 50,000` N/rad per tyre, recovered from the lecture tables (§10). |
| sensor | Pose noise at none / half / Reid et al. 2019 freeway requirement (σ = 0.102 m lateral, 0.245 m longitudinal, 0.26° heading) |
| tracker | Stanley about the front axle with curvature feed-forward, `k = 1.0`; PI on speed with acceleration fed forward |
| latency | `3.786 ms + work × 0.382 µs + traffic-check work × 0.056 µs`, rounded up to 5 ms ticks, counted from the observation. "Latency off" (`zero`) takes a plan up at the next 5 ms tick. Measured idle on the reference machine with and without traffic (2026-11-30). Arm D: `2.419 ms per IPOPT iteration + 0.137 ms per iteration per car in the NLP`, measured the same way, fitted on relative error (median 8.8%, p95 49.5%) |
| compute | One planner, one core, every arm: OpenBLAS threading pinned to one thread. Threaded, arm D took 2.5 s on 13.5 cores for a plan it makes in 0.7 s on one, and its iteration counts need not repeat (`config/constants.md` §5b) |

**The plant is one rung above every planning model,** D included. A baseline
whose planning model equals the plant is sitting an exam it wrote itself. The
plant understeers: its steady yaw rate is 0.60 of the kinematic model's at
22 m/s. That gap is the model error the experiment measures, and
`tests/test_frames.py` asserts it so nobody "fixes" it away.

**Deadline-miss policy, declared in advance:** hold the previous plan; switch
to the fallback if less than 1 s of it remains.

**Stitching.** A new plan starts from the **active plan's** state while the car
is within 0.5 m laterally and 2.5 m longitudinally of it (Apollo defaults),
and from the measurement only beyond that.
- Restarting from the measured state every cycle made the planner fall back
  12–58 times per run at low speed.
- It would also reset the tracking error to zero each cycle, leaving the
  "measured margin" nothing but sensor noise.

**Finish what was started.** A lane change in progress is offered only as its
own remainder (or abandoned), never as a fresh one from "now". On the nine
exiD-quantile starts this took merges from 7/9 to 9/9 and fallbacks from 56
to 0.

**Coordinate contract.** Every `(x, y)` and `(s, d)` is the centre of gravity;
`src/model/frames.py` holds the only conversions. The kinematic bicycle
naturally lives at the rear axle, and mixing the two silently cost 0.22 m
laterally at 18 m/s and 1.5 m longitudinally.

**Actuator caution.** The other cited actuator — Autoware's simulator default,
0.27 s lag plus 0.24 s dead time — makes Stanley unstable at 16–24 m/s for
every gain tried. Supporting it would need a delay-compensated tracker.

---

## 8. Traffic and prediction

**All three through lanes are occupied.** Traffic is longitudinal-only IDM.
A lane-1 car cannot courtesy-shift left when lane 2 is full, so the absence of
lane changes (MOBIL) is a property of the situation, and its size is stated:
in up to 13.8% of exiD merges the car beside-and-behind changed lane.

**IDM fitted to exiD** (15,924 following segments, [config/idm_params.yaml](config/idm_params.yaml)):
- Median T 0.76 s, a 0.70 m/s², b 2.29 m/s². v0 comes from free driving;
  s0 is held at the literature value.
- On held-out recordings the fitted population halves the literature
  default's error: ADE 7.07 → 3.32 m.
- A car's desired speed is drawn above its starting speed.

**Yielding is calibrated, not assumed.** In exiD the target-lane follower
braked in the 3 s before the crossing in 2.0% of merges while its own leader
did not. Background speed wobble accounts for 0.5%, so **1.5%** of cars yield.
A courteous car eases off at 0.61 m/s² while the ego is at most 101.9 m ahead
and within 0.64 m of the line. Courtesy is hidden from the ego.

**Two modes, same seed, same scene at t = 0.**

| Mode | Traffic sees the ego? | Collisions with the ego |
|---|---|---|
| reactive | yes, once the ego's body reaches into its lane | fault attributed by RSS longitudinal; a traffic–traffic crash counts against the ego ("induced") |
| non-reactive | no — the ego is invisible | traffic can drive into the ego; logged, **not** ego at fault; a traffic–traffic crash marks the scene invalid |

**How the planner uses traffic** (`src/planner/conflict.py`):
- It takes the cars as they are and predicts them at **constant velocity**,
  which beats the fitted IDM at every horizon on exiD (95th percentile at 5 s:
  8.6 m against 11.9 m), as Bhattacharyya et al. 2020 found on highD.
- A candidate is rejected if the ego's body, grown by `lon(τ)` front and back
  and `lat(τ)` at the sides, overlaps a car at any 0.02 s sample of the 7 s
  horizon.
- Responsibility follows RSS: a car already behind the ego in the lane the
  ego's whole body occupies keeps its own distance and is not checked.

---

## 9. Evaluation

### 9.1 Outcomes

A run ends on what happened, never on what was predicted (`src/sim/loop.py`):

| Outcome | Meaning |
|---|---|
| `merged` | whole body inside a through lane, still there 7 s later |
| `collision` | true bodies overlap (50 Hz) |
| `off_road` | body crosses a road edge, the lane end included |
| `stopped` | below 0.5 m/s: safe, but the merge failed |
| `timeout` | 19.6 s: exiD's p99 merge time (12.6 s) plus the 7 s observation |
| `invalid_scene` | traffic–traffic crash in non-reactive mode |

A run below 5 m/s is flagged **void**: the plant's tyre model is not valid there.

### 9.2 Metrics

| Axis | Reported |
|---|---|
| Safety | ego-at-fault collisions; ego-at-fault RSS-longitudinal violation frames ("violation rate"); minimum clearance; road departures |
| Completion | merge rate before the lane end; time to merge; where it merged; fallback frequency |
| Efficiency | p99 and max planning time, deadline misses, D's solver iterations — all on the same machine |
| Margin usefulness | actual tracking and prediction error against the margin (exceedance); feasible merge options lost to the margin |
| Interaction | deceleration induced in mainline traffic; gaps taken that a driver opened against gaps already there; accepted against available gap sizes |

Stopping is not an improvement. All axes are read together.

**How fault is judged** (`src/eval/rss.py`, parameters in `config/rss.yaml`).
The judge uses RSS longitudinal (Shalev-Shwartz et al. 2017):
- **Safe distance:** Lemma 2.
- **Dangerous:** both the longitudinal and the lateral distance are unsafe.
  "Lateral" here means the bodies overlap across the road.
- **Who made it** (Defs. 3, 9, 10): danger that began laterally belongs to the
  car that moved across, which is always the ego. Danger that began
  longitudinally belongs to the rear car.
- **Proper response is not checked**, as declared above.

The parameters are ad-rss-lib's documented "conservative starting point":

| Parameter | Value |
|---|---|
| response time, ego | 1 s |
| response time, other cars | 2 s |
| acceleration during response | 3.5 m/s² |
| braking, at least | 4 m/s² |
| braking, at most | 8 m/s² |

The judge reads only the true states the run logged; no planner sees it. Each
episode row carries the ego-made dangerous frames and events, the frames other
cars made, the deepest deficit in metres, and whose fault a collision was.

**What a first check found (2026-11-30, before any result).** With these
values a human follower at an equal 25 m/s needs about 150 m behind the car
that cuts in. Real drivers merge with a median 50 m to the target-lane
follower (exiD, `accepted_gap.rear_gap_m`). In 120 development episodes
(seeds 0–19, uncommitted code, not a result), 14–17 of 20 runs of *every* arm
had ego-made danger; the median deficit was 77–146 m.

So on this scale almost any merge in traffic is the ego's fault, a human's
included, and the measure barely separates the arms. exiD confirms it: real
drivers are inside the raw safe distance in a large share of moments
(`config/exid_scenes.yaml`, `rss_human`, training):

| Moment | Share inside the raw safe distance |
|---|---|
| cutting in ahead of the target-lane follower | 87% |
| cutting in behind the leader | 78% |
| following in the target lane | 70% |

**The verdict the comparison uses** (decided 2026-11-30, before any
design-split result). RSS stays the scale and real drivers are the yardstick.
Per moment, "unsafety" is RSS safe distance ÷ actual gap. The ego is **at
fault** where its unsafety exceeds the **95th percentile of exiD's drivers in
the same role**:

| Moment | Read where | Human p95 |
|---|---|---|
| Cut-in, against the follower | the frame its CoG crosses into lane 0 (the frame exiD marks as the lane change) | 12.86 |
| Cut-in, against the leader | same frame | 8.32 |
| Following | any frame its body is inside a through lane behind a car | 6.22 |

- **Collisions.** A collision is the ego's fault unless it ended danger the
  ego made by cutting in ahead of a car, and that cut-in was within what
  humans do.
- **Raw RSS is still reported** in every row (§9.8).
- **Sanity check.** The training and held-out human thresholds agree:
  12.86 vs 11.86, 8.32 vs 7.47, 6.22 vs 5.69.

### 9.3 Splits and freeze

| Split | Seeds | Use |
|---|---|---|
| design | 0–249 | every tuning and development run; nothing else |
| held-out | 1000–1299 | run **once**, after `config/frozen_v1.yaml` is committed and tagged; S1–S8 are judged here |
| margin hold-out | 7000–7059 | open-loop trajectories for the exceedance test (S5) |

If anything changes after the held-out run, the report says so and the seeds
are regenerated.

### 9.4 Pass criteria S1–S8

Declared in v5.0 (2026-09-18), before any result, and **unchanged**. They are
judged on the held-out split at:
- **ε = 0.05**, the operating point `src/funnel/margins.py` has used since
  2026-10-08;
- **sensor noise `large`** (declared 2026-11-30): a localiser exactly at
  Reid et al.'s freeway requirement. It is the realistic condition, and noise
  barely moves the ego's tracking error (§10).

`none` and `small` are reported at ε = 0.05 as sensitivity runs.

| ID | Criterion | Type | If it fails |
|---|---|---|---|
| S1 | A has a higher violation rate than B | hard | margin has no effect |
| S2 | C merges more often than B, with violations ≤ B | hard | main hypothesis rejected |
| S3 | C's collision rate within D + 1.0 pp, success ≥ 95% of D's | hard | fidelity is really needed |
| S4 | C's p99 planning time ≤ 1/5 of D's | hard | premise of the comparison fails |
| S5 | Margin exceedance ≤ 5% on the hold-out trajectories | hard | refit at a higher quantile |
| S6 | Every arm merges ≥ 90% of the time in reactive traffic | hard | planner does not work |
| S7 | Same result from a clean checkout, one command, another machine | hard | software score |
| S8 | Report whether C–D differs between reactive and non-reactive traffic | soft | equal is still a result |

A failed criterion is a result and is reported as one. "If it fails" names
what the failure *means*. A remedy such as S5's refit would be a new, declared
version tested on fresh seeds — never a quiet re-run.

### 9.5 The conclusion figure

Declared now, before any result from this repository's code.

```
 violation rate
 (ego at fault)
      ^
 worse|   A *
      |        \  B (ε = 0.01 ... 0.20)
      |   C o---o---o---o
      |          D, latency on  x---x---x---x
      |       D, latency off  +---+---+---+
 better
      +------------------------------------------>  merge rate
                                             better
```

**What is plotted.**
- x axis: merge rate. y axis: share of runs with the ego at fault, against real drivers (§9.2).
- Each arm is one curve through ε = 0.20, 0.10, 0.05, 0.01. A is a single point
  (no margin).
- D is drawn twice: latency off and latency on. The shift between the two is
  the price of slow compute.
- Points carry 95% confidence intervals from a paired bootstrap over seeds.
- A side panel gives each arm's p99 planning time.

**How it is read.**
- One curve lying below and to the right of another means **more merges at
  equal safety**.
- Where C's curve crosses B's or D's — the ε, and C's 7 s margin in metres at
  that ε — is **where the trade stops paying**.
- Crossings are claimed only where the intervals separate; otherwise the arms
  are reported as indistinguishable.
- Reported per traffic mode, and separately for dense traffic so that the
  safety axis has signal.

### 9.6 Diagnostics — why an arm loses

Exploratory, labelled as such.

1. **Outcome breakdown** per arm and mode (§9.1). Separates "unsafe" from
   "too cautious".
2. **C's rejections.** For each cycle where C fell back: did the envelope or
   the traffic check reject; at which τ did the first overlap occur; would the
   same candidate have passed with B's margin, or with none?
3. **D's plan through C's filter.** In runs only D merged: does D's chosen
   trajectory pass C's envelope and margin? If yes, C lost on **search**. If
   no, C lost on the **margin**. This separates the two things C vs D mixes (§2).
4. **Timeline of C's failures.** Speed, fallback and margin-support exits
   over time. Is there a spiral of "fall back → slow down → leave the speed
   range the margin was fitted on → fall back again"?

### 9.7 Statistics

- Paired by seed. The two modes share seeds, so they are not independent
  samples.
- Wilcoxon signed-rank on per-scenario violation frames; exact sign
  (McNemar) tests on binary outcomes. Discordant-pair counts are reported
  beside every p-value.
- Primary judgements: the three declared pairs A–B, B–C, C–D, with Holm
  correction. Everything else is exploratory.

### 9.8 Run files — what the analysis reads

One command makes one run (`make batch`, `tools/run_batch.py`). The seeds are
checked against the manifest:
- design seeds always run;
- held-out seeds run only once `config/frozen_v1.yaml` is frozen;
- the margin hold-out never runs closed-loop.

A tree with uncommitted changes refuses to run. With `--allow-dirty` it runs
anyway and every file is stamped NOT REPORTABLE.

The run is written to `results/runs/<name>/`:

| File | Content |
|---|---|
| `run.json` | commit, whether reportable, exact command, seeds and split, arms, modes, ε, latency (`work` or `zero`), noise, SHA-256 of every config file, Python/NumPy/CasADi versions, BLAS threads (one), start and finish times |
| `episodes.jsonl` | one JSON row per episode, in (arm, mode, seed) order: the episode's settings; `scene` (start, the drawn neighbours' gaps and speed differences, lane densities, cars per lane, speeds held in range, redraws); everything in `LoopLog.summary()` (outcome, void, collision with `induced` and `ego_part`, `s_merged`, `t_merged`, fallbacks, tracking errors); `rss` — raw (ego-made dangerous frames, time and events, frames other cars made, deepest deficit in m, whose fault a collision was) and `calibrated` (the cut-in's unsafety against the follower and the leader, unsafe cut-in, unsafe following frames, frames at fault, collision fault, ego at fault — §9.2); `planner` (wall p50/p99/max in ms, work units, rejections by traffic; for arm D also the solves IPOPT did not finish and the seconds spent building solvers, kept out of the wall time) |
| `summary.md` | the same provenance, then outcome counts per arm and mode |

**What is kept.** Per-frame logs are not kept. A metric that needs frames —
the RSS judgement of §9.2, for instance — is computed inside the episode and
added to its row.

**What is committed.** All three files of a run are committed. They hold no
frames and no exiD rows, since the scenes are drawn, not recorded. Figures are
drawn from them.

**Pairing.** The scene and the sensor-noise stream both come from the seed, so
rows pair by `seed` across arms and modes.

---

## 10. Measurements that corrected the design

The tools exist to overturn assertions, and they have.

| Claim | What the measurement said | Tool |
|---|---|---|
| "The 1/V divergence makes low speed the stiff case for the tracker" | Wrong mode. By the closed-loop dominant mode, low speed is easier (10.8 Hz at 2 m/s against 41.7 Hz at 10 m/s). The 1/V term sits in the open-loop fastest mode, which constrains the plant integrator, not the tracker. | `tracker_rate_sweep.py` |
| "A tracker rate can be derived from the poles" | The worst case moves 3.7× (11.2–41.7 Hz) on LQR weights alone. Hence Stanley. | `tracker_rate_sweep.py` |
| "400 m of road is long enough, harmless" (`config/constants.md`) | It was not. Past the end a position projects onto the last point: the ego seemed to stop at 400 m and the car behind ran into it. Found tracing an arm-D "collision" whose follower was really 35 m behind. In the A–C design batch at ε = 0.05: 87 of 1,500 runs reached the end, 5 of the 61 collisions were of this kind, 3 of them among C's 7. The road is now 1044 m, derived, and a run that reached the end would stop with an error; the scenes are unchanged. | per-frame trace; `tests/test_scene.py` |
| "The lateral bound does a third of the rejecting" | Zero. Road bounds do it all at exiD speeds. | `envelope_probe.py --sweep` |
| "The steering-rate limit rejects 14.7%" | Only at 8 m/s, below anything exiD shows (p5 entry 14.4 m/s). | `envelope_probe.py --sweep` |
| "Replanning from the measured state is the honest choice" | It breaks the planner at low speed. Stitching fixed it. | `test_loop.py` |
| "A lane change can be replanned from scratch each cycle" | Time-inconsistent: restarted forever. Finish-or-abandon: 7/9 → 9/9. | `test_loop.py` |
| "Longitudinal tracking error integrates to metres" | Decimetres for the ego (≤ 0.5 m over 7 s). Metres come from predicting others: 0.39 / 3.24 / 8.56 m at 1 / 3 / 5 s (95%). | `tracking_error_probe.py`, `exid_prediction.py` |
| "IDM is the natural predictor" | Constant velocity predicts better at every horizon. | `exid_prediction.py` |
| "The week-3 path code is correct" | `slope_of` returned 0 at the path's first point: invisible from rest, fatal when resuming a plan. | `test_candidates.py` |
| "exiD's latVelocity is lateral speed across the lane" | It is body-frame (≈ 0 through lane changes). Durations are timed from position instead. | `exid_extract.py` |
| "IDM's five parameters can be fitted per vehicle" | Not from steady highway following: 84% of fits hit the search box. | `idm_params.yaml` |
| "The plant and the linear lateral model are the same car" | They were not: the plant used per-tyre stiffness where the model used axle stiffness. 118 tests passed against it. **A model is only pinned where two independently written expressions of it must agree.** | `test_plant_linearisation.py` |

**The lecture reproduces exactly.** The four lecture study tasks are the test
suite (`make gate`). With the recovered stiffnesses the tests match:
- the six open-loop eigenvalue rows and both amplification columns;
- the 0.84 m SE(2) drift (ours 0.8415 m);
- never fitted to, the LQR closed-loop poles −9.92 ± 5.07i and
  −4.09 ± 5.63i, to within 0.004.

The plant's RK4 step has 6.97× stability margin at its stiffest speed.

---

## 11. Status and remaining work

### 11.1 What this repository has

**Built and tested** (319 tests):
- models, road
- candidates, envelope, cost, grid search with fallback
- the traffic check with the A/B/C margins
- Stanley + PI tracker
- plant, sensor, latency, closed loop with stitching
- traffic from exiD with yielding, contact and outcomes
- exiD extraction, prediction error, margin budget
- the scene generator (§4) and the batch runner with its run files (§9.8)
- the RSS fault judge against real drivers, computed inside every episode (§9.2)
- the scene statistics from exiD (`tools/exid_scene_stats.py`) and their check against held-out recordings (`tools/scene_validation.py`)
- arm D: the kinematic-bicycle NLP solved once per gap (§2), its deadline, its measured delay (§7) and its own margin (§6)

**Missing**, in the order needed:
1. ~~Arm D, its own margin and its latency model~~ — done (§2, §6, §7)
2. ~~How the safety axis is scored~~ — decided: RSS against real drivers (§9.2)
3. Statistics and figures

**The base is this repository's `main`.** Development code outside it —
personal repositories, and PR #1, which is on hold — is reference only.
Results come only from code committed here (AGENTS.md rule 7).

### 11.2 Results so far

**Reproducible from this repository** ([results/](results/), [config/](config/)):

| What | Result |
|---|---|
| Ego tracking error over a whole 7 s plan, 95% | 0.42 m lateral, 0.47 m longitudinal |
| Prediction error, 95% | 0.39 / 3.24 / 8.56 m at 1 / 3 / 5 s |
| Margins | table in §6 |
| Horizon | 4–8 s all merge 9/9 with no fallback, about 15 ms per plan → 7 s |
| Envelope | road bounds do all the rejecting (§5.2) |

**Development numbers — not reproducible from this repository.** They come
from personal code (PR #5): latency switched off, a metric that merges
outcomes, design seeds 1–32 in both modes.

| | A | B | C | D |
|---|---|---|---|---|
| strict success /64 | 49 | 47 | 39 | 50 |
| planner p95 | — | — | 6.5–11.8 ms | 34.7–36.0 ms |

Learned candidate proposals for C did not change C's success (7/12 for grid,
random and learned; D 11/12). These numbers are **not results** and appear in
no results table.

If they held, S2, S3 and S6 would fail. That is why §9.5 and §9.6 matter: they
turn a list of failures into an answer to *where* the trade stops paying.

Questions the development run must answer before any of it is reused:
1. Were its B/C margins those of `config/margins.yaml`?
2. Why about 19 D calls per run instead of about 170 at 10 Hz?
3. Are its 64 slow D calls the first, compiling call of each of the 64 runs?
4. Why is D's p95 35 ms there and 190 ms in the later run?
5. How do the failures split by outcome (§9.1)?
6. What did the learned proposals learn from: the grid, or D?

### 11.3 Remaining work, in order

| # | Task | Who |
|---|---|---|
| 1 | ~~Scene generator~~ — done (§4, `src/sim/scene.py`) | owner |
| 2 | ~~Batch runner + run files~~ — done (§9.8, `make batch`) | owner |
| 3 | ~~Arm D in this repository, its own margin and a latency model that counts solver work~~ — done: `src/planner/nlp.py`, written anew rather than ported; no PR #1 setting carried over (its D-only `safety_padding` is gone). Solver building is logged apart from planning time (§9.8) | owner |
| 3a | ~~RSS fault judge, scored against real drivers~~ — done (§9.2) | owner |
| 4 | Design seeds 0–249 × 2 modes: A/B/C run (PR #6, at 778f870) but to be rerun — the 400 m road made phantom collisions (§10); then D (`--arms D`); the 14 batches and their checks: `docs/tasks/2026-12-01-design-batches.md`; diagnostics §9.6 | contributors (committed commands) |
| 5 | ε sweep × latency off/on → the §9.5 figure | contributors |
| 6 | ~~Decide whether C's method changes~~ — decided 2026-12-02: **no change.** The design runs pointed to S2 failing (C at fault in 3.6% of runs, B in 0.0%); C is tested as declared, and the fail-safe check (§12) is future work, not a new version | owner |
| 7 | Freeze — done 2026-12-02, tag `frozen-v1` (`config/frozen_v1.yaml`, `tests/test_frozen.py`) → held-out once — done 2026-12-02 (PR #11, PR #12; `docs/tasks/2026-12-02-held-out-batches.md`) → S1–S8 judged 2026-12-03 (`results/2026-12-03-pass-criteria.md`, `tools/pass_criteria.py`): S1, S3, S4, S7 pass (S7: seeds 0–9 on a second machine, 60/60 + 20/20 outcomes match, `results/2026-12-05-s7-reproduction.md`, PR #15); **S2 fails** (C at fault 1.7% against B 0.0%); **S6 fails** for D (82.3% in reactive traffic); S8 reported; **S5 fails** on the lateral tracking part (15.0% at τ = 5 s; the longitudinal bound holds at ≤ 2.4%; `results/2026-12-03-s5-margin-exceedance.md`, PR #13) | owner; runs by contributors |
| 8 | 6-page report, 5-minute video, presentation | all |

**Open to contributors and AI agents now** (no core changes; AGENTS.md):
- **T1.** Answer the six questions of §11.2 in PR #5, with file paths and
  commands.
- **T2.** Run diagnostics §9.6 on the existing development logs only. Label
  the output "development, not reproducible here" (`docs/drafts/`).
- **T3.** Gather sources in `docs/sources/`:
  - planners that freeze when uncertainty grows with the horizon
    (Trautman & Krause, IROS 2010);
  - fail-safe planning that only checks an escape is always available
    (Magdici & Althoff, ITSC 2016; Pek & Althoff, ITSC 2018);
  - paired non-inferiority tests for binary outcomes (Tango,
    *Stat. Med.* 1998).
- ~~**T4.** A proposal for porting arm D~~ — no longer needed: arm D was
  written in this repository (§2).

### 11.4 Later — only after the main conclusion

These stay out of every results table until §9.5 is answered.

| Extension | Condition |
|---|---|
| CARLA / Autoware (PRs #2–#4) | Trajectory consumption is unconfirmed (`request_consumption_confirmed=false`). Labelled demonstration only. |
| Learned candidate proposals | Worth it only if §9.6 diagnostic 3 shows a **search** problem. CEM comes first. Needs a random-proposal control, equal compute and enough seeds — 12 runs cannot show an improvement even in the best case. |
| Camera perception | Only as a **measured third margin term** (perception error), in keeping with the method. A 2D box gives neither range nor range rate. |

---

## 12. Open items

| Item | Status |
|---|---|
| Margin applied over the whole 7 s horizon although the plan is replanned every 0.1 s | Possible over-caution far ahead (§6). Test with §9.6; if confirmed, decide before the freeze whether the margin applies only up to the point a plan can no longer be abandoned (fail-safe planning, T3). |
| Margin outside the speeds it was fitted on (fallback braking) | Declare a policy before the freeze. |
| D's latency model and D's margin | **Closed (2026-11-30):** measured (§6, §7). |
| D's delay model has a tail | On the calibration states: relative error median 8.8%, p95 49.5% (§7). In the closed loop it is heavier: design seeds 0–9, latency on, one process on AC power (2026-12-01), real time over counted delay median 0.95, p95 3.6, and 11% of plans took more than twice what was charged — an iteration costs more on some states than the fit says. The error is in D's favour: its slowest plans are undercharged, so a conclusion against D is conservative. With 8 runs in parallel the ratio is 2.2 at the median (contention, for every arm alike), so batch wall times are indicative only. Every plan's wall time is logged; report its p99 beside the counted delay. |
| D's gaps that stall | A gap open at the end of the horizon but not on the way still spends its share of the 6 s deadline (24 of 40 design starts had one, §2). That is D's compute, charged when latency is on. A tighter necessary condition — the lane-change time the lateral limit allows — could screen more; not built. |
| D's approximations | The time term is exact for a quintic at constant speed and about 0.01 off otherwise; the gap screen's braking side ignores the lane change's heading (decimetres). Both stated in `src/planner/nlp.py`. |
| Latency of the traffic check | **Closed (2026-11-30):** the delay now counts it (`traffic_work`, its own measured factor). Idle, planning with traffic takes 10.9 ms median, 16.8 ms p99. The 73 ms median seen in a development batch was the machine's load, not the planner; the old fit left out about 4 ms a plan. |
| Scene generator must keep the ego-free world crash-free | **Closed:** every scene is run without the ego for `t_max` and redrawn if it crashes (§4). |
| Sensor noise level for the main comparison | **Closed:** `large`, declared 2026-11-30 (§9.4); the runner's default. |
| Safety axis: raw RSS saturates | **Closed (2026-11-30):** scored against real drivers — at fault where less safe than 95% of exiD's drivers in the same role (§9.2). Raw RSS still reported. |
| Drawn tails are thinner than exiD's | **Closed (2026-11-30):** traffic ranges widened to p1–p99, before any design-split result (§4). The follower closing speed at p95 is now 15.3 m/s drawn vs 20.5 held-out, where it was 13.5 before. The remaining gap is the training/held-out location mix: training's own p95 is 18.3. |
| Non-reactive collisions | A non-reactive follower cannot see the ego, and once the ego has merged the planner leaves it to that car (RSS). A faster follower then nearly always hits it, so the collision count says little about the planner. Report non-reactive safety only through fault. Note: "hit from behind" is **not** automatically "not the ego's fault" — RSS blames a cut-in made inside the follower's safe distance. |
| No inflow at the upstream end | The cars of a scene are all there at t = 0; none enter later. Lane 0 therefore reaches back 489 m: as far as the fastest drawn follower (exiD p99, 24.9 m/s) comes from within `t_max`. The other lanes keep 200 m each way, so a fast arrival in lane 1 from farther back is missing. That matters only once the ego is in lane 1; stated as a limit. |
| Interaction regimes (cooperative / uncooperative / dense / sparse) | Boundaries must come from exiD quantiles, or the split is dropped. No hand-made situations. |
| `a_max` / `a_min` | Bounded only through the friction circle; decide whether to add a check. |
| μ = 0.8 | Report the μ = 0.9 column too. |
| Lane width | exiD 3.80 m against our 3.5 m: keep and say so, or move to 3.75 m (T_min 2.27 → 2.37 s). |
| Planner and tracker rates | 10 Hz and 50 Hz sit inside the lecture's bands. Back them with the 5/10/20/40 Hz and 20/50/100 Hz sweeps. |
| Sensor error correlation | White noise for now; `Sensor(tau_corr=...)` needs a sourced number. |
| Delay-compensated tracker | Needed only to support Autoware's actuator (§7). |
