# Design notes

The code files say **what** each piece does. This file says **why**, and what was
rejected on the way there.

- Every constant's provenance is in [`config/constants.md`](config/constants.md).
- Every measurement names the tool that produced it.
- Scenario seeds, splits and traffic semantics are fixed in
  [`scenarios/manifest.yaml`](scenarios/manifest.yaml) before any result exists.

## Stage 7 status update (2026-10-01)

The status statements in the design-history sections below record earlier checkpoints. The latest B selection and A/B/C/D aggregate, plus the scoped C2/D2 validation and its limits, are summarized in results/stage7-validation-scope-20261001.md and results/stage7-ABCD-comparison-report-20261001.md. The full 1,250-case B sweep and 96-case comparison are complete, but B=0.5 m remains provisional, the comparison is not independent held-out evidence, and it does not establish model superiority. The final 300-seed holdout, noisy closed-loop margin validation, host timing calibration, and laptop/Linux/CARLA execution remain future work.
---

## 1. The question

Can a **measured** dynamics margin let a low-order point-mass planner approach
the closed-loop safety of a heavy kinematic-bicycle planner at lower latency,
and where does that trade stop paying? This is the hypothesis the four-arm
experiment must test, not a result already established.

Latency is not a beauty contest. At 20 m/s a 0.2 s solve means the plan is
already 4 m stale when it is issued, so a slow planner is not merely slow: it is
acting on the past. That is why the loop **applies** the measured latency instead
of only logging it.

## 2. The four arms

| Arm | Planning model | Margin | Role |
|---|---|---|---|
| **A** | point mass | none | lower bound — shows the margin matters |
| **B** | point mass | one constant | the honest cheap baseline |
| **C** | point mass | **measured** (own tracking + prediction of the others, §6) | our proposal |
| **D** | kinematic bicycle NLP (IPOPT) | measured | higher-fidelity upper bound |

They differ in the planning model and the margin, **and in nothing else**. Same
candidate generator, same envelope, same cost, same tracker, same plant, same
scenarios. Otherwise the experiment compares harnesses rather than formulations.

Arm D calls a stock solver and is **not** held to a real-time budget; its compute
cost is a measured outcome, and the report states that its timing is not a claim
about optimised C++ MPC.

---

## 3. Decisions, and what was rejected

| Decision | Rejected alternative | Why |
|---|---|---|
| Closed-form candidates, no solver | SCP / QP with trust regions, virtual control, ratio test | Beyond what this team implements well, and a badly converging baseline makes the comparison meaningless. **There is no `scp.py` and there will not be one.** |
| Arm D = stock IPOPT NLP | Hand-written RTI-SQP | Same reason. A baseline that converges badly flatters our method. |
| Straight road | 150 m bend through the merge | 0.33 g is not highway geometry, the bend ended exactly where the lane did (leaving states with no feasible candidate), and the lateral demand comes from the lane change anyway — see §4. |
| Lane-change grid in **seconds** | Fixed distances (40/60/80 m) | Lateral demand depends on duration, not distance — see §5.1. A distance grid was dead at one end of the speed range and absurd at the other. |
| Adjacent lanes only | Any lane | Two lanes over is two manoeuvres with two gaps, not one path. No driver and no production planner does it in one go. |
| Stanley + PI tracker | LQR | LQR's `Q` and `R` are a design choice, not a property of the car: the worst-case rate they imply moves **3.7x** across reasonable weightings. Every number derived from them needs that caveat. Stanley has a sign convention and a gain, both statable and testable. |
| Non-reactive traffic computed live | Pre-recorded log from arm B | The recording would carry B's fingerprint — the gaps in it were opened *for B* — so B would be tested in a world its own driving shaped. With the ego invisible, traffic evolves exactly as it would with no ego present, which is what the recording would have contained. We compute it instead of storing it. |
| Margin = empirical quantile | Calling it a "funnel" | In the control literature a funnel is an invariant set **with a proof**. We have an empirical bound with no guarantee. Documents and slides say **measured tracking-error margin**; the directory keeps the short name because it is a path, not a claim. |
| Latency from counted work | Raw wall-clock | Reproducibility on another machine. The planner counts its own work; `delay = 2.689 ms + work × 0.49 µs`, fitted once on an idle reference machine and frozen (`src/sim/latency.py`). Measuring per run would not even be stable on one machine: a first probe under load gave 2.3× the idle cost. Raw timings are still logged, and **p99**, not the mean, is the reported figure — real time is decided by the tail. |
| Trajectory stitching | Replan from the measured state every cycle | Measured, §7. Restarting from the lagging car's curvature made the planner infeasible at low speed, and it would have reset the tracking error to zero every 0.1 s. |
| A started lane change is finished on schedule or abandoned | Offer fresh lane changes from "now" every cycle | Measured, §7. Durations counted from now make replanning time-inconsistent (Bellman): a fresh 2.5 s lane change always looks gentler than the rest of one begun 0.2 s ago, so it is restarted forever. On exiD's shortest acceleration lanes that ran every start off the end. |
| 7 s horizon | 4 s | Lecture 2/3 p.30: the horizon must cover the manoeuvre, and the median human lane change is 6.3 s. 4 s rested on a slide example the same lecture says is not a justification. 4–8 s change nothing else in the loop; the work grows linearly and the planning time stays ~11 ms (§7). |
| Steering lag measured on a car (0.2 s) | An uncited 80 ms; or sweeping values until results look right | Costley et al. 2017, first-order fit on a Ford Focus Electric. The only other sourced value, Autoware's simulator default, is reported, not averaged in (§7). |
| Sensor noise from a requirement | No noise; or invented σ | Without noise every run of a plan deviates identically and the margin's quantile has no distribution. σ is Reid et al. 2019's freeway localisation requirement ÷ 1.96, and none / half / full are all reported. |
| Every coordinate is the **CoG** | Rear axle; or leaving it implicit | The plant is CoG-native, so the 200 Hz loop needs no conversion and the funnel reads deviation straight off the plant state. Leaving it implicit was already costing 0.22 m — see §7. |

---

## 4. Scenario and road

A three-lane carriageway plus a lane that ends at **260 m** of a 400 m straight.
The ego starts in the dying lane. The deadline is what makes this a **decision**
problem rather than a waiting game.

### One reference curve, not a Frenet frame per lane

Every lane is a constant lateral offset of a single reference curve, so `s` means
the same thing in every lane and a lane change is a move in `d` at constant `s`.
That removes per-lane arc length reconciliation and any runtime coordinate
singularity. What remains is a **build-time** check that the road is wide and
gentle enough for the offset to stay well defined — not a per-cycle guard.

### The deadline is geometry, not a rule

`MergeRoad.right_edge_at(s)` steps 3.5 m left at `s = 260`. A candidate that
loiters in the dying lane is therefore **off the road**, and the envelope's road
check rejects it. The deadline is never written down as a rule anywhere; it falls
out of the shape of the carriageway.

### Why the bend was removed

An earlier version put a 150 m arc through the merge so the lateral bound would
"actually bite". That was wrong twice:

1. **R = 150 m is not a highway curve.** At 22 m/s it costs 3.23 m/s^2 (about
   0.33 g); highway geometry at this speed wants R >= 400-500 m and roughly a
   tenth of that cost. Nobody sites a lane drop on such a bend.
2. **The bound never needed the help.** Lateral demand here comes from the lane
   change, not the road: a 2.5 s lane change costs 3.23 m/s^2 at *every* speed,
   while an R = 400 m bend at 22 m/s costs 1.0. The manoeuvre dominates the road
   by 3x even where a legal bend is opted in.

Worse, the arc ended exactly where the lane did, so the whole merge had to happen
on the bend and some initial states had no feasible candidate at all.

Curvature remains a parameter — `MergeRoad(segments=[...])`, keeping R >= 400 m —
but it is opt-in, not the default.

---

## 5. The cheap planner

```
generate  ->  envelope filter  ->  cost  ->  argmin
                    |
                    +-- nothing survived --> fallback
```

No solver, no iteration, no convergence to diagnose. That is the point of the
cheap side of the comparison, and it is why arm A can run this same code path:
only the margin is switched off, never the envelope — a planner with no envelope
is not a baseline, it is a bug.

Three questions are kept **separate** on purpose:

| Question | Answered by |
|---|---|
| Is it geometrically available? | `candidates.generate` |
| Can the car physically do it? | `envelope.Envelope.check` |
| Is it safe against traffic? | gap check (week 6) |

### 5.1 Candidates — path x speed

Following the industry decomposition (Fan et al., Apollo EM planner):

| | | |
|---|---|---|
| **path** | `d(s)` | lateral offset vs arc length. A quintic to a lane centre. Geometry only — no time in it. |
| **speed** | `s(t)` | arc length vs time. A quartic to a target speed. The end **position** is free. |

The end position is deliberately unconstrained: on a merge what matters is the
speed you arrive at, not where you land.

Coefficients come out of 3x3 and 2x2 linear systems — one `numpy.linalg.solve`
each, no iteration and no convergence to diagnose.

#### Durations, not distances

For a quintic lane change of width `w` over distance `L`, the peak demand is
`5.7735*w/L^2`; with `L = v*T` the speed cancels:

```
a_lat = 5.7735 * w / T^2
```

A 3.5 m change costs **3.23 m/s^2 at T = 2.5 s whether the car is doing 8 or
24 m/s**, and the minimum feasible duration under 0.5*mu*g is **2.27 s at every
speed**.

Fixing distances instead put the grid in the wrong place at both ends: a
(40, 60, 80) m grid offered a 10-second lane change at 8 m/s — consuming the whole
remaining lane — while at 24 m/s the 40 m rung was 1.67 s and could never pass the
envelope. **A third of the candidate budget was spent on trajectories guaranteed
to be rejected.**

The three rungs mean the same thing at every speed, and since exiD they are
measured rather than named: **2.5 s** (the physical floor, 2.27 s, plus margin),
**4.1 s** (p5 of how long real drivers take) and **6.3 s** (their median).
"How long a driver took" needs care, because measured lateral speed never
reaches zero: the tool times the stretch where lateral speed stays above 10% of
its peak and divides by 0.8269, the fraction of a quintic that same window
covers (`src/traffic/calibrate.py`; the fraction is derived there and checked
numerically in `tests/test_calibration.py`).

Two things the data said that the design had not planned for. Real lane changes
are slower than the old rungs (3.5 and 5.0 s) assumed. And the median, 6.3 s, is
longer than the old 4 s horizon — so the horizon is now **7 s**, which covers
the longest rung, as Lecture 2/3 p.30 asks. `make horizon` measures what 4–8 s
cost (`results/horizon_sweep.md`): on the nine exiD-quantile starts every
horizon merges 9/9 with no fallback, the work grows linearly (10,854 → 18,954
units from 4 to 7 s) and the planning time barely moves (9.9 → 10.9 ms, a
fixed cost dominates) — far inside the 100 ms cycle.

#### Where 5.7735 comes from, and how to say it out loud

The lateral profile is forced, not chosen: six boundary conditions (position,
rate and curvature at each end) require six coefficients, i.e. a quintic. Its
second derivative factors as `u(1-u)(1-2u)` — one root per physical requirement:
wheel straight at the start, wheel straight at the end, and the switch from
turning one way to turning back. The extremum gives `10/sqrt(3) = 5.7735`.

Compare it to the abrupt alternative — steering hard one way then hard the other —
which needs only `4*w/L^2` because it uses maximum turn for the *whole* manoeuvre:

| | abrupt | smooth | cost of smoothness |
|---|---|---|---|
| peak demand, same duration | 4.00 | **5.77** | **+44%** |
| duration at the same limit (3.92 m/s^2, 3.5 m) | 1.89 s | **2.27 s** | **+20%** |

**For the report and the presentation, quote the comparison, not the constant:**
a smooth lane change needs 44% more cornering than an abrupt one, or 20% more
time. Put `10/sqrt(3)` in a footnote. `T_min = 2.27 s` is therefore not a
statement about what the car can do — the car could manage 1.89 s if the steering
could snap between its limits instantly, which is exactly the dynamics the
point-mass planner leaves out.

### 5.2 Envelope — the physics the point mass threw away

A double integrator will happily turn 90 degrees in a metre. Each check is a
statement about the vehicle or road that the planning model cannot make for
itself:

| Check | What it represents |
|---|---|
| `curvature` | the steering stop exists |
| `lateral_accel` | the kinematic model has a domain of validity (0.5*mu*g) |
| `friction` | one tyre patch, two jobs |
| `steer_rate` | the rack has a slew rate |
| `speed_range` | no reversing, no absurd speed |
| `road_bounds` | the carriageway has edges — **and they move at the drop** |

**This is not the margin.** The envelope asks *can the car do this at all* and
**rejects** candidates. The margin asks *how far off the plan does the car end up*
and **inflates the footprint**. Arm A turns the margin off, never the envelope.

Every check reports a normalised margin, `1 - peak/limit`, so the six are
comparable and the report can answer "which constraint did the work?" rather than
guessing.

#### What actually rejects — measured, not predicted

**Current numbers** (`make sweep`: 364 states over exiD's entry speeds 14–27 m/s,
11,016 candidates, the measured grid, the 7 s horizon):

| Check | Share of rejections | Where |
|---|---|---|
| `road_bounds` | **100%** | every speed — the lane ending |
| every other check | 0% | never |

Among survivors, `lateral_accel` is the tightest 22.8% of the time. At the old
4 s horizon `friction` did 30.7% of the rejecting (stopping inside 4 s is
harsh; inside 7 s it is not). A 12.3% share of "reversing" that appeared with
the longer horizon was a floating-point artefact — a stop profile ending at
−1e-16 m/s — fixed with a 1 mm/s tolerance and pinned in `tests/test_envelope.py`.

The steering-rate result below does not survive real speeds: all of its 14.7%
came from 8 m/s, and exiD shows no merging car entering that slowly (p5 is
14.4 m/s). The history is kept because it is the record of a prediction the
measurement overturned.

**Earlier numbers** (936 states, 33,635 candidates, 8–24 m/s, the invented grid
of 3.5 / 5.0 s and −4…+2 m/s; not regenerable — no tool produced them, which is
why `--sweep` exists):

| Check | Share of rejections | Where |
|---|---|---|
| `road_bounds` | **57.9%** | every speed, growing with it |
| `friction` | **27.3%** | only at 22-24 m/s — the stop candidate demands 8.25-9.00 m/s^2 against a 7.85 limit |
| `steer_rate` | **14.7%** | only at 8 m/s — `L = v*T` is short, so curvature rate is highest |
| `lateral_accel` | **0%** | violated by 153 candidates, by 0.02%, never the worst one |
| `curvature`, `speed_range` | 0% | never approached |

This **overturned the prediction** that used to stand in `envelope.py`: that the
lateral bound would do almost all the rejecting and the friction circle almost
none. Both halves were wrong, in opposite directions. The friction arithmetic was
right as far as it went — with `|a_y|` capped at 3.92 the circle needs
`|a_x| > 6.80` — but it never considered that the decelerate-to-zero candidate
demands exactly that at the top of the speed range.

The lateral bound is still the **tightest** check among survivors (17.8% of the
time). It is not decorative; it simply never crosses.

> **Reading note.** The histogram counts the **worst** constraint per candidate,
> not every violated one. "`lateral_accel` causes 0% of rejections" and "153
> candidates violated it" are both true: in every one of those 153, something
> else was already worse.

#### The body has a length, and it changes nothing here

`road_bounds` used to treat the car as a point with width. It now uses the real
4.5 × 1.8 m rectangle, whose reach across the lane grows with heading (§7). The
histogram above is **unchanged by that**, and the reason is worth stating rather
than leaving as a happy coincidence:

| | |
|---|---|
| candidates compared | 33,635 |
| verdicts that flipped | **0** |
| largest margin loss | 0.20, i.e. 0.70 m, at 8 m/s |
| `road_bounds` is the tightest check for | 41.3% → 42.4% of candidates |

**The car is closest to an edge where it is not slewed, and is slewed where it
has metres of room.** The binding moment is sitting in the dying lane or running
past the drop, both of which happen with the body square to the lane; peak slew
happens mid-lane-change, in the middle of a 14 m carriageway.

That is a property of a wide straight road, not of the check, and it stops
holding as soon as the body is checked against **other vehicles** instead of
kerbs — which is what week 6's gap acceptance does. The measurement is recorded
here so that when the numbers do move, it is clear what changed.

### 5.3 Cost and search

Four terms, each normalised to roughly [0, 1] **before** weighting:

| Term | What it penalises |
|---|---|
| `merge` | still in the lane that ends; amplified as it runs out |
| `speed` | distance of the end speed from target |
| `comfort` | RMS longitudinal jerk plus peak lateral demand |
| `time` | how long the manoeuvre occupies |

Normalising first is what makes the weights mean anything. Raw terms carry
different units and wildly different magnitudes — squared jerk in m^2/s^6 against
a lane index — so a weight tuned against raw values encodes the unit choice as
much as the preference. After normalisation, `w_merge = 4 * w_comfort` says
exactly what it looks like.

**The weights are not derived.** They are tuned on the design split and nowhere
else, then frozen before held-out runs. `config/constants.md` records them as
CHOSEN.

A gap/risk term joins in week 6 once traffic exists. It is deliberately **absent
rather than stubbed**: a zero-weight term nobody has exercised is a place for a
bug to hide.

**The fallback is declared in advance**, not invented when it first fires: hold
the current lateral position and shed speed. Decelerating buys time and shrinks
every limit proportional to `v^2`, which is the fastest route back to feasibility.
Not "keep the previous plan" — if no candidate is drivable then the previous plan
is stale too. Its rate is a pre-declared pass criterion, so it must be measured,
not tuned away: **a fallback that never fires usually means the envelope is too
loose, not that the planner is good.**

CEM slots in at `method="cem"` in week 7 and is compared at equal budget — one
iteration reproduces the grid exactly, so the change is reversible by
configuration. It is **not** expected to plan much better: with two continuous
knobs a grid covers the space well, and that is worth saying plainly rather than
overselling. It earns its place because the feasible region gets narrow once
traffic and gap checking are in (probe state 4 already leaves 3 of 15, and cannot
draw a lane change at all), and a fixed grid can miss a narrow band entirely and
fall back when a plan existed.

---

## 6. The measured tracking-error margin — the contribution

The point-mass planner proposes trajectories it has no way of knowing the car
cannot follow. **We do not argue about how far off it will be — we measure it.**

The plant tracks a library of plans, we record the deviation, fit a bound at a
pre-declared quantile, and inflate the ego footprint by that bound when judging
whether a gap is acceptable.

```
r(t) = bound on deviation from the plan,   r = f(v, a_y_peak, a_y_rate, a_x)
```

fitted **separately** for lateral and longitudinal. A gentle plan earns a small
margin, an aggressive lane change a large one: the discarded dynamics come back
as a situation-dependent margin rather than as extra states.

**A chance-constraint budget, not a tuned number.** Taking a quantile of a
measured error distribution gives a probabilistic allowance. The current table
supports that interpretation pointwise for one prediction time and one
ego-actor pair; it is not yet a simultaneous whole-plan or multi-actor safety
guarantee. Framing it this way puts the budget in the course's own Module 3
vocabulary and turns an arbitrary choice into a swept axis: `epsilon` in
{0.20, 0.10, 0.05, 0.01} is reported, not assumed.

**The expectation, and what the first measurement said.** The expectation was
that the longitudinal component would dominate: lateral deviation centimetres,
speed-tracking error under delay integrating to metres over 4 s. It was measured
the day the tracker and plant landed (`make tracking`,
`results/tracking_error_probe.md`), one plan followed to the end of its horizon:

| | lateral, max over the plan | longitudinal, max over the plan |
|---|---|---|
| median case | 0.06 m | 0.13 m |
| worst case | 0.31 m (brisk lane change at 26 m/s) | 0.38 m |

Half right. Longitudinal is larger in the typical case, but it is decimetres,
not metres — with a feed-forward the speed loop barely falls behind. Lateral
grows with speed, as the understeer below says it must (0.10 m at 14 m/s,
0.31 m at 26). Sensor noise at the full freeway requirement adds under a
centimetre to either: the error is the car, not the measurement.

**This was the risk the team named.** Accepted gaps in exiD are 9–11 m at p5; a
margin of decimetres would decide almost nothing. Two things changed that,
both from sources rather than tuning:

1. The steering lag is now the one measured on a car (0.2 s, not an uncited
   80 ms). Over a whole 7 s plan the ego ends up at most 0.43–0.46 m off
   laterally and 0.49–0.50 m longitudinally (`results/tracking_error_probe.md`)
   — larger, and still decimetres.
2. **The margin now also covers where the other cars will be.** The gap check
   needs the other car's position, and that is a prediction. Measured on
   held-out exiD (`config/prediction_error.yaml`, 15,717 predictions of
   target-lane vehicles), constant velocity is off by 0.39 / 3.24 / 8.56 m at
   the 95th percentile after 1 / 3 / 5 s. The literature brackets it (RMSE at
   5 s: highD 2.42 m, Bhattacharyya et al. 2020; NGSIM 6.68 m, Deo & Trivedi
   2018; ours 3.86 m).

The resulting budget (`make margin`, `results/margin_budget.md`) gives each of
three error sources a nominal pointwise exceedance allocation ε/2. The two
longitudinal sources have nominal union budget ε, but including lateral
tracking gives a joint longitudinal-lateral union budget 1.5ε. This
construction is fitted to empirical distributions; out-of-sample coverage
remains unvalidated:

| τ | 1 s | 2 s | 3 s | 4 s | 5 s |
|---|---|---|---|---|---|
| margin, ε = 0.05 | 0.59 m | 2.31 m | 4.70 m | 7.86 m | 11.66 m |
| of which own tracking | 0.09 | 0.39 | 0.46 | 0.48 | 0.47 |

**Runtime checkpoint (2026-09-30).** `src/funnel/margin.py` now exposes A with
zero added uncertainty, B with one mandatory caller-supplied constant, and C
with an explicit epsilon row from `config/margin_budget.yaml`. The planner
applies longitudinal margin to directional bumper clearance and lateral margin
to lane occupancy. Time interpolation is allowed; epsilon interpolation and
horizon extrapolation are rejected. This is an integration checkpoint: C is
still the pooled time-indexed table above, B has no selected project value, and
the promised `f(v, a_y_peak, a_y_rate, a_x)` fit and 60-scenario holdout remain
open.

Against real accepted gaps (p5 9–11 m, p25 21–23 m) this is no longer
negligible: over the seconds a merge takes, the margin is the size of the gaps
it decides about. What it means for the arms: the ego's own dynamics are the
small part; **most of what a measured margin measures is prediction**, which
grows with the horizon. B (one constant) against C (measured, growing with τ)
is therefore a real difference in which gaps are taken.

**Decided (2026-09-27): the contribution is stated as a measured margin of the
ego's own tracking error PLUS the prediction error of the other cars**, both
measured, both at the declared ε — not tracking alone.

**Both sides get one.** Arm D is not identical to the plant either, so its margin
is measured by the same procedure. The **difference** between the two maps is
itself a result — the model-error term of the comparison, in metres.

---

## 7. Closed loop

```
predict (10 Hz) -> plan (10 Hz) -> LATENCY -> track (50 Hz) -> plant (200 Hz)
     ^                                                              |
     +--------------- new state, every 0.1 s ----------------------+
```

The plant is the **dynamic bicycle**, one rung above the most detailed *planning*
model. Every arm therefore faces model error, D included: a baseline whose
planning model equals the plant is sitting an exam it wrote itself.

Operating speed follows exiD (entry 14.4–26.5 m/s, target lane 20.1–30.6 m/s),
so the low-speed regime where the linear tyre model stops being valid is never
entered. A run that drops below 5 m/s is logged and **voided**, not silently
trusted.

Built (`src/sim/`, `src/tracker/`), one integer clock of 5 ms plant ticks:

| Piece | What it is |
|---|---|
| plant | dynamic bicycle, RK4 at 200 Hz, tanh tyre saturation with friction-circle combined slip; steering through an exact first-order lag of 0.2 s (measured on a Ford Focus Electric, Costley et al. 2017), optional dead time, the rack's slew limit and the stop |
| sensor | pose noise at none / half / the Reid et al. freeway requirement; speed and yaw rate exact |
| tracker | Stanley about the front axle with kinematic curvature feed-forward, `k = 1.0` by a stated rule (2.0 under the old 80 ms lag: a slower actuator tolerates less gain); PI on speed with the plan's acceleration fed forward |
| latency | 2.689 ms + counted work × 0.49 µs, rounded up to ticks, counted from the observation (affine: the fixed cost dominates; a 7 s plan measures ~11 ms) |

**The steering actuator, and the one that breaks the tracker.** The lag is the
one number the tracking error depends on most, so it is taken from a
measurement on a car rather than chosen: τ = 0.2 s. The only other value found
with a source, Autoware's simulator default (0.27 s lag plus 0.24 s dead time,
no vehicle stated), was run too and is reported, not averaged in: with it the
Stanley tracker is **unstable** at 16–24 m/s for every gain from 0.25 to 1.5.
Half a second of combined delay needs a delay-compensated tracker (§12).

**A bug the loop found in week-3 code.** `PathCandidate.slope_of` and
`curvature_rate_of` returned zero at the path's own first point (`u > 0` where
it must be `u >= 0`). A lane change from rest starts at zero anyway, so nothing
showed until plans were resumed mid-lane-change: the first sample then showed a
curvature step that is not there, and the steering-rate check rejected the very
lane change it had accepted 0.1 s earlier. Pinned in `tests/test_candidates.py`.

Deadline-miss policy, declared in advance and now tested: hold the previous
plan; switch to the fallback if less than 1 s of horizon remains.

**Stitching — where a new plan starts.** Measured before it was designed. Each
plan used to start from the measured state. But the car lags its plan by the
actuator, so a quintic restarted from the car's *actual* curvature has to bend
back hard in its first metres; at low speed nothing then passes the envelope,
the planner falls back and brakes. Restarted every cycle (7 s horizon, 0.2 s
actuator), a 10 m/s start fell back 12 times and an 8 m/s one 58. Now each
plan starts from the **active plan's** state at this instant — evaluated
exactly from its polynomials — while the car is within 0.5 m laterally and
2.5 m longitudinally of it (Apollo's own defaults), and from the measurement
only beyond that. Stitched: none (`tests/test_loop.py`).

It matters for the contribution too. Restarted from the car every 0.1 s, the
deviation from the plan resets to zero every cycle and the "measured margin"
would be nothing but sensor noise. And under noise, stitching halves the
deviation (lateral p95 0.19 → 0.10 m, longitudinal 0.45 → 0.13 m at 21 m/s),
because a plan no longer jumps with every noisy measurement.

**Finish what was started.** Stitching alone was not enough. The rungs are
durations counted from *now*, so a 2.5 s lane change begun 0.2 s ago competes
every cycle with a fresh 2.5 s one from here, which always looks gentler — and
wins. The lane change is restarted every 0.1 s and never finished; on exiD's
shortest acceleration lanes (71 m, p5) every start ran off the end. That is
time-inconsistency in the sense of Bellman's principle (Module 0): the rest of
the plan being executed must still be on offer. So, stitched onto a lane change
in progress, the planner is offered finishing it at the same end point —
exactly the rest of the old quintic, which six boundary conditions fix — in
place of fresh rungs toward that lane; abandoning it (rungs back) stays open.
On the nine exiD-quantile starts (entry speed × lane length, p5/p50/p95):

| | merged | fallbacks | merge point on the 71 m lanes |
|---|---|---|---|
| no "finish" candidate | 7/9 | 56 | 2 of 3 ran off the end |
| "finish" added alongside fresh rungs | 9/9 | 0 | 237–240 m (still procrastinating) |
| "finish" replaces rungs toward that lane (kept) | 9/9 | 0 | 228–239 m |

### The coordinate contract

**Every `(x, y)` and every `(s, d)` in this project is the centre of gravity.**
`src/model/frames.py` states it and holds the only conversions.

This needed saying because the tree already mixed two reference points. The
kinematic bicycle integrates `X_dot = v*cos(psi)` with no slip term, which is the
**rear axle**; the dynamic bicycle balances moments about `lf`/`lr` and carries
`vy*r`, which is the **CoG**. They are `lr` = 1.5 m apart.

| Where it shows up | Cost of leaving it implicit |
|---|---|
| Lane change at 18 m/s, T = 2.5 s | **0.22 m** lateral |
| Same at 10 m/s | **0.38 m** lateral |
| Everywhere, always | **1.50 m** longitudinal |
| Steady turn radius | 8–42 mm — not the problem |

The margin this project measures is expected to be **centimetres** laterally, so
an undeclared frame would have been five to fifteen times the signal, and it
would have read as vehicle behaviour rather than as a bug.

**Reconciling the frames does not make the two models agree, and must not.** The
dynamic bicycle understeers and the kinematic one cannot: steady yaw rate is
`L/(L + K*v^2)` of the kinematic value, which is 0.88 at 10 m/s and **0.60 at
22 m/s**. The plant turns 40% less than arm D's planning model for the same
steer. That gap is the model error the experiment exists to measure, so
`tests/test_frames.py` asserts it — otherwise someone "fixes" it later by moving
a reference point and quietly destroys the contribution.

**The body now has a length.** `params.py` declared `length = 4.5 m` and nothing
used it; the road check treated the car as a point with width. A rectangle
slewed by 8.3 degrees reaches **0.34 m** further across the lane than its half
width, because the CoG sits nearer the front axle and the rear corner swings
wider. `frames.lateral_half_extent` computes it, `envelope._road_margin` uses
it, and `Sampled` carries `psi_rel` so the extent is known per sample.

Splitting `length` into overhangs is our own assumption: 4.5 − 2.7 = 1.8 m has to
go somewhere and the slides do not say, so it is split evenly. The consequence is
a body that is **asymmetric about the reference point** — 2.1 m forward, 2.4 m
back — so the rear corner is the one that swings wide. The road check uses the
longer end for both sides, which is conservative.

It changed no verdict in the current scenario; the measurement is in §5.2.

**Carry the lateral state back, not just the position.** The planner builds a
quintic that starts with zero lateral slope, so replanning from `d` alone restarts
the S-curve every cycle: the ego executes only the flat opening of one, drifts
sideways at a fraction of the intended rate, and can run the lane out while every
individual plan was valid. The loop must return `d`, its slope and its second
derivative. `tests/test_search.py` pins this.

---

## 8. Traffic and prediction

Vehicles can be placed in **any of the three** through lanes. A given scene may
leave one or more lanes empty. Longitudinal IDM cannot represent a courtesy lane
change into an open adjacent lane; the absence of MOBIL is therefore a model
limitation. The design-scene count includes CV-back-projected target actors in
the explicitly modelled upstream 1D segment, so not every initial actor is
inside the rendered road segment.

**Two layers, and the second is the one that matters.**

| Layer | Behaviour |
|---|---|
| IDM | **reflexive.** A vehicle decelerates because something appeared in front of it — it does not know whether that is a merging car or a cardboard box. |
| yield intent | **anticipatory.** Before the ego is physically a leader, a driver decides whether to open a gap, based on the ego's lateral drift, its indicator, and how little lane it has left. |

Without the second layer this project has *reaction* but not *negotiation*, and
reaction is the thin kind — an obstacle-avoidance reflex does not answer the
objection that surrounding-vehicle **behaviour** was missing. With it, the sequence
a real merge follows becomes available:

```
ego drifts and signals -> driver reads the intent and eases off
                       -> a gap opens -> ego commits
```

and the ego's margin decides which of those gaps it is willing to take. **That is
where B vs C becomes an interaction result rather than an ego-internal one.**

**What exiD says about that sequence** (6,263 merges, `config/exid_merge.yaml`):
it is rarer than the design assumed. The follower in the target lane braked in
the 3 s before the merging car crossed in **2.6%** of merges, and in **2.0%**
while its own leader did not. This observational condition alone does not
identify the cause of braking or an individual driver's cooperative intent.
Moving over a lane is commoner: the car beside-and-behind the merger changed
lane around the merge in up to **13.8%** (an upper bound; some were overtaking
anyway). These are source-config summaries, not a remeasurement in Stage 6.
The current yielding layer is a provisional proxy: a 0.02 Bernoulli courtesy
prior, a 3 s lane-end window and 0.5 m/s² deceleration. The conditional trigger
and magnitude have not been fitted or independently validated. Stage 6 logs
which gates block a response and distinguishes anticipatory from reflexive
braking. Absence of MOBIL remains a limitation.

**The IDM fit** (`config/idm_params.yaml`, 15,924 following segments). The v5.0
plan declared a five-parameter fit on acceleration. It does not identify: 84% of
vehicles ended with `s0` on the search box, 77% with `b`. So the fit was changed,
and the change is recorded rather than hidden:

- **v0** comes from free driving (no leader within 5 s), 19.7–39.8 m/s. A
  follower's own v0 is unobservable, so it gets the median free speed among
  drivers faster than it went — otherwise IDM brakes it and the fit buys the
  speed back with an absurd headway (the first attempt produced T = 0.35 s).
- **s0** is held at the literature value: it acts only near standstill, and
  exiD's mainline hardly stops.
- **T, a, b** are fitted on spacing (Punzo et al. 2021) with a weak prior on
  the literature value, so a stretch that never brakes leaves b where it was
  instead of on the search box. Median T 0.76 s, a 0.70 m/s², b 2.29 m/s².
- **Held-out check** (every fifth recording, never fitted): replaying the
  follower behind its recorded leader, the fitted population halves the
  literature default's error — median ADE 7.07 → 3.32 m, FDE 14.6 → 7.2 m.

Each vehicle's courtesy is a **hidden** parameter. The ego observes behaviour, not
intent, which is what forces the margin to absorb intent uncertainty. Whether and
when drivers open gaps is measurable in exiD: did a mainline vehicle decelerate
*before* the merging vehicle entered its lane?

### Prediction: measured before chosen

On held-out exiD, the fitted IDM predicts target-lane vehicles **worse** than
constant velocity at every horizon (95th percentile at 5 s: 11.9 m against
8.6 m; `config/prediction_error.yaml`). Bhattacharyya et al. (2020) found the
same on highD (RMSE at 5 s: 8.02 m against 2.42 m). A good car-following model
is not automatically a good short-horizon predictor: steady highway traffic is
close to constant velocity, and IDM adds its own dynamics on top.

**Decided (2026-09-27): the ego predicts at constant velocity**; IDM stays as
the model that drives the traffic. The plan below was written before this was
measured and is kept as the record of why prediction must not be perfect —
which constant velocity guarantees by construction, since the ego never uses
the traffic's parameters at all.

### Prediction: the perfect-information cheat is removed

The planned traffic simulator drives surrounding vehicles with calibrated IDM,
while the ego planner predicts observed actor snapshots with constant velocity.
The ego therefore has no access to each driver's IDM parameters or future
inputs. `src/traffic/actors.py` and `src/predict/rollout.py` implement that
snapshot prediction path. `src/traffic/fleet.py` now advances independent IDM
traffic in reactive and non-reactive modes; the ego receives snapshots only.

Its held-out exiD prediction error is already folded into provisional C as the
second longitudinal source in `config/margin_budget.yaml`. That table is
pointwise and time-indexed. The reactive-traffic loop is integrated provisionally;
the situation-conditioned fit, fault attribution, and final holdout validation
are not complete.

---

## 9. Evaluation

**Safety is judged ego-at-fault only.** In non-reactive mode traffic can drive
into the ego because it cannot see it; those collisions are logged and excluded
from the primary metric. RSS longitudinal is the single rule — lateral RSS, proper
response and counterfactual avoidability are all cut.

**Progress was originally framed as a three-way outcome**: merged / stopped at
the lane end / collided. The provisional traffic loop also records timeout,
off-road, unresolved traffic fallback, and traffic-traffic contact explicitly.
These categories are retained for diagnosis rather than folded into a success
or collision count. Ego-at-fault attribution is still open.

**Interaction is a result, not a setting.** The claim that this project accounts
for surrounding-vehicle behaviour has to be visible in a table, not argued in
prose. Per arm:

- total deceleration the ego **induced** in mainline traffic
- gaps taken that a driver opened, versus gaps that were already there
- negotiation success rate: signalled intent followed by an opened gap
- gap sizes accepted and rejected, against the sizes available

Stage 6 implements these descriptive measurements in
`src/eval/interaction_events.py`. `tools/design_batch.py --interaction-trace`
records raw traffic, same-initial-state no-ego shadow and checker-derived gap
events; `tools/audit_stage6.py` recomputes the summaries. Finite sampled pairs
and provably stable interval pairs are counted separately from one-sided and
ambiguous intervals. An interval-bound rejection is not a measured collision.
Released selected lane-change pairs exclude computed-but-unreleased plans.
Snapshot available-gap sizes and candidate-occupancy minimum gap sizes have
different time bases and repeated-observation denominators.

**Four interaction regimes**, reported per regime rather than averaged into a
number that hides the cases that matter: cooperative / uncooperative / dense /
sparse.

These regime boundaries remain unspecified; Stage 6 does not fabricate them
or report a regime-level performance result.

**Statistics.** Paired by seed, Wilcoxon signed-rank on per-scenario violation
frame counts. Discordant-pair counts are reported alongside every p-value — ties
are dropped by the test, so the effective n can be far below 300. Primary
judgements are the three pre-declared pairs (A-B, B-C, C-D) with Holm correction;
everything else is exploratory and labelled as such.

---

## 10. Measurements that corrected the design

The tools exist to overturn assertions, and they have.

| Claim | What the measurement said | Tool |
|---|---|---|
| "The 1/V divergence makes low speed the stiff case for the tracker" | **Wrong mode.** By closed-loop `tau_slow`, low speed is *easier* (10.8 Hz at 2 m/s vs 41.7 Hz at 10 m/s). The 1/V divergence sits in the **open-loop fastest** mode, which constrains the *plant* integrator step, not the tracker rate. | `tracker_rate_sweep.py` |
| "V = 15 m/s understates the requirement" | **Overstatement.** Under the lecture's own `Q`, the worst case (41.7 Hz at V = 10) beats the 15 m/s figure (40.9 Hz) by only 2.1%. | `tracker_rate_sweep.py` |
| — | **The real problem is the weighting.** Worst-case demand moves between 11.2 Hz (`Q=I`) and 41.7 Hz (lecture `Q`) — **3.7x** — on the same car at the same speeds. A rate derived from `tau_slow` and reported as a vehicle property is not defensible. **This is why the tracker is Stanley.** | `tracker_rate_sweep.py` |
| "The lateral bound causes a third of rejections" | **Zero.** It never binds. Road bounds, friction and steer rate do all the rejecting — see §5.2. | `envelope_probe.py` |
| "The steering-rate limit rejects almost nothing" | **14.7%**, and it is the *only* check that rejects at 8 m/s. | `envelope_probe.py` |
| "The steering-rate limit rejects 14.7%" | **Only below real speeds.** All of it came from 8 m/s. Over exiD's entry speeds (14–27 m/s) it rejects nothing. | `envelope_probe.py --sweep` |
| "Replanning from the measured state is the honest choice" | **It breaks the planner.** The lagging car's curvature makes restarted quintics infeasible at low speed; fallbacks brake the car. Stitching fixed it. | `test_loop.py` |
| "Longitudinal error integrates to metres" | **Decimetres, for the ego.** ≤ 0.5 m over a whole 7 s plan with the measured actuator. **Metres come from predicting the others**: 8.6 m at 5 s (95th pct). | `tracking_error_probe.py`, `exid_prediction.py` |
| "IDM is the natural predictor" | **Constant velocity predicts better** at every horizon on exiD, as on highD in the literature. | `exid_prediction.py` |
| "A lane change can be replanned from scratch each cycle" | **Time-inconsistent**: it is restarted forever and runs off exiD's shortest lanes. Finish-or-abandon fixed it (7/9 → 9/9). | `test_loop.py` |
| "The week-3 path code is correct" | `slope_of`/`curvature_rate_of` returned 0 at the path's first point; invisible from rest, fatal when resuming. | `test_candidates.py` |
| "Any cited steering actuator will do" | Autoware's (0.27 s + 0.24 s dead time) makes Stanley **unstable** at highway speed for every gain tried. | `margin_budget.py` notes |
| "exiD's latVelocity is lateral speed across the lane" | **It is body-frame** (≈ 0 through lane changes). Lane-change durations are timed from position relative to the line being crossed. | `exid_extract.py` |
| "IDM's five parameters can be fitted per vehicle" | **Not from steady highway following.** v0 trades against T, s0 is invisible; 84% of fits hit the box. | `idm_params.yaml` |
| The plant and the linear lateral model are the same vehicle | **They were not.** The plant built tyre forces from the per-tyre stiffness (`Cf*alpha`) while `lateral.py` used the axle stiffness (`2*Cf*alpha`), so the plant ran at half its cornering stiffness: poles at −4.36 ± 3.20i instead of the lecture's −8.73 ± 4.29i. A margin measured off that plant would have been fitted to a vehicle that does not exist. | `test_plant_linearisation.py` |

The stiffness bug is worth dwelling on, because of how it survived. Each module
was internally consistent, and the analytic-vs-finite-difference check in
`test_jacobian.py` compares the same wrong model with itself — so 118 tests
passed against it. Reverting the fix today still leaves all 118 green while 16 of
the 19 new tests fail. **A model is only pinned where two independently written
expressions of it are forced to agree**, which is what `test_plant_linearisation.py`
now does for the plant and `lateral.py`.

The plant rate, by contrast, is comfortable: at the stiffest speed (2 m/s) the RK4
stability limit is 34.85 ms, so 200 Hz carries **6.97x** margin — consistent with
the lecture's own row showing 0.1 s diverging there.

---

## 11. Roadmap

What each package will hold, and when. The code files carry only a one-line
pointer back here, so this table is the single place the plan lives.

| Package | Module | Week | What it does |
|---|---|---|---|
| `planner` | `candidates.py` | **done** | quintic path d(s) x quartic speed s(t) |
| | `envelope.py` | **done** | six feasibility checks with per-check margins |
| | `cost.py` | **done** | merge, speed, comfort, time |
| | `search.py` | **done** | grid search, selection, fallback |
| | `gap.py` / `interactions.py` | **done (sampled)** | directional CoG bumper clearance and departure/target-lane occupancy; inter-sample proof remains open |
| | `nlp.py` | 9 | arm D: direct multiple shooting through IPOPT |
| `tracker` | `stanley.py` | **done** | lateral, front axle, kinematic feed-forward, `k` by a stated rule |
| | `speed.py` | **done** | feed-forward + PI, conditional anti-windup |
| | `reference.py` | **done** | the plan as the tracker reads it: lateral by s, longitudinal by t |
| `sim` | `plant.py` | **done** | dynamic bicycle 200 Hz, 0.2 s measured steering lag, optional dead time, slew limit, saturation, combined slip |
| | `sensor.py` | **done** | pose noise: none / half / the freeway requirement |
| | `latency.py` | **done** | counted work → delay, deterministic |
| | `loop.py` | **done** | the closed loop, latency, stitching, deadline policy |
| | `runlog.py` | 4 | per-frame CSV with config and git hash per row (`LoopLog` holds the data already) |
| | `batch.py` | 4 | parallel scenario runner, built early on purpose |
| `traffic` | `idm.py` | **done** (model) | the one IDM; the provisional fleet now uses it |
| | `actors.py`, `fleet.py`, `population.py` | **provisional** | observed CV snapshots and paired-mode IDM traffic; yielding parameters need validation |
| | `calibrate.py` | **done** | spacing fit, follower replay, lane-change duration |
| | courtesy rule in `fleet.py` | **provisional** | anticipatory response and blocker logs; conditional exiD calibration remains open |
| | `spawn.py` | 5 | initial placement across the three lanes, exiD ranges |
| `funnel` | `library.py` | 6 | the plan library to track |
| | `characterise.py` | **done** | one plan tracked to its end, deviation recorded |
| | `margin.py` | **provisional** | runtime A/B/C policies using the time-indexed budget; B selection and final C fit remain open |
| | `fit.py` | 7 | quantile fit -> `funnel_map.yaml`, frozen |
| | `apply.py` | **integrated provisionally** | longitudinal/lateral inflation is wired into sampled gap checking |
| | `validate.py` | 7 | exceedance rate on held-out trajectories |
| `predict` | `rollout.py` | **done (snapshot)** | constant-velocity rollout used by observed mainline actors |
| | `error.py` | **measured** | prediction error by horizon on exiD (`tools/exid_prediction.py`) |
| `eval` | `rss.py` | 9 | safety distance and at-fault attribution |
| | `outcomes.py` | 9 | the three-way outcome and the four regimes |
| | `interaction_events.py`, `gap_audit.py` | **Stage 6 implemented** | paired shadow take classification, actual checker pair/actor logs, released selections, induced response and independent log recomputation |
| | `stats.py` | 12 | paired tests, Holm correction, effect sizes |
| | `figures.py` | 12 | the report's plots |

---

## 12. Open items

| Item | Status |
|---|---|
| Design-doc section numbers in code comments | Version tags unified to v6.0. Pre-v5 section numbers were **dropped, not guessed**: the old scheme (`Section 4` = week 1-2 gate) conflicts with the current one (`Sections 4-5` = evaluation). Re-add them from the v6.0 outline. |
| Pass-criterion numbers | The code used to cite them (`S4`, `S5`, `S6`/`S7`) and two files disagreed on which number meant reproducibility. The numbers are now **out of the code entirely** — each place states the requirement instead. Numbering is the design doc's business. |
| `a_max` / `a_min` are never checked | The envelope bounds acceleration only through the friction circle (7.85 m/s^2). A candidate accelerating at 5 m/s^2 passes despite `a_max = 4.0`. Decide whether to add a check. |
| Scenario ranges | **Closed.** Every range is now exiD p5–p95 (`scenarios/manifest.yaml`, `config/constants.md` §4). |
| `mu = 0.8` | Scales every lateral limit. Report the μ = 0.9 column too. |
| `tau_steer` | **Closed:** 0.2 s, measured on a car (Costley et al. 2017). |
| Delay-compensated tracker | With Autoware's actuator (0.24 s dead time) Stanley is unstable at highway speed. Needed only if that actuator is to be supported; standard remedy is to predict the state ahead by the known delay. |
| Horizon vs lane-change duration | **Closed:** 7 s, covering the 6.3 s median lane change; 4–8 s measured. |
| Which predictor the ego uses | **Decided:** constant velocity, measured better than IDM on exiD (§8). |
| Margin = tracking + prediction | **Decided:** the contribution is stated as a measured margin of both (§6). Budget implemented (`make margin`); the week-7 fit fits both terms, prediction as a function of τ. |
| A/B/C runtime policy | **Integrated provisionally:** A/B/C share the same planner and gap checker. B has no selected constant; C is time-indexed and pointwise until the design fit and holdout are complete. |
| Traffic-coupled stitching | Replans start from the current observation even when the ego-only `stitch` option is enabled, so a nominal-state residual is not silently omitted from the gap check. This may increase fallback frequency; the traffic-scenario effect needs measuring. |
| Provisional scenario generator | exiD successful-merge marginals are set at a no-traffic reference crossing and CV-back-projected to t=0. Named target speeds are conditionally redrawn into the manifest's 20.1–30.6 m/s interval, and this rejection count is logged. Paired traffic modes share that scene; actual IDM gaps can differ. This is accepted-merge-conditioned synthetic sampling, not an exiD replay or an all-offered-gaps population. Upstream through-lane actors are logged. |
| Mainline fleet validity | Same-lane traffic contact is a logged outcome, and the design sampler accepts only a 40 s no-ego, 50 Hz contact-free IDM baseline. The 250-seed preflight rejected three first traffic draws; this conditioning and any distribution bias must be reported. Reactive traffic contact is a separate observed outcome, without fault attribution. |
| Crossing anchor for final comparison | The provisional sampler locates exiD crossing gaps on a no-traffic point-mass reference. This supplies paired scenes but may favour that planner family. Before final A/B/C/D inference, use an arm-independent crossing anchor or show a sensitivity analysis. |
| Unsafe traffic fallback | The loop now terminates as `unresolved_traffic_emergency` before executing a fallback that fails predicted clearance; forced deadline fallback is gap-checked too. A safe emergency trajectory/actuation contract remains open. |
| Inter-sample traffic-gap checking | Candidate sample checks are augmented by a conservative interval clearance lower bound from analytic polynomial rate enclosures, CV relative motion, body projections, lane occupancy and the maximum applied margin in each interval. Sampled minima and interval lower bounds have separate logs. The numerical enclosure is conditional on this CV/Frenet model and may reject a truly safe candidate; it is not a formal or real-traffic collision-free guarantee. The actual plant/contact outcome remains sampled at 50 Hz. |
| Traffic-planner latency | The deterministic delay constants were calibrated on no-traffic WSL plans. A Windows Stage 3 versus Stage 4 paired probe found the constants underpredict traffic-plan wall time and new interval overhead. Closed-loop latency and performance comparisons remain provisional until a traffic-aware work model is fitted and validated; forced deadline fallback still acts immediately and now logs its wall time and unmodelled-delay status. |
| Interaction regimes | The manifest's four regimes are labels without data-defined boundaries. Define them from exiD quantiles or drop them; no hand-made situations. |
| Lane width | exiD lanes are 3.80 m (median); the road uses 3.5 m. Keep and say so, or move to 3.75 m and re-derive T_min (2.27 → 2.37 s). |
| Tracker rate | The 50 Hz argument rests on LQR poles; the tracker is Stanley. Recompute with Stanley, or sweep 20/50/100 Hz in the loop. |
| Planner rate | 10 Hz still rests on a slide the same lecture says is not a justification. The 5/10/20/40 Hz sweep is now runnable. |
| Sensor error correlation | White noise at 50 Hz is the kind the actuator filters out best; a localiser's error is correlated. `Sensor(tau_corr=...)` exists; it needs a number. |
