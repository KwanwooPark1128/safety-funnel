# Design notes

The code files say **what** each piece does. This file says **why**, and what was
rejected on the way there.

- Every constant's provenance is in [`config/constants.md`](config/constants.md).
- Every measurement names the tool that produced it.
- Scenario seeds, splits and traffic semantics are fixed in
  [`scenarios/manifest.yaml`](scenarios/manifest.yaml) before any result exists.

---

## 1. The question

Put a **measured** dynamics margin on a low-order point-mass planner, and you get
closed-loop safety comparable to a heavy kinematic-bicycle planner at much lower
latency — and the interesting part is *where that trade stops paying*.

Latency is not a beauty contest. At 20 m/s a 0.2 s solve means the plan is
already 4 m stale when it is issued, so a slow planner is not merely slow: it is
acting on the past. That is why the loop **applies** the measured latency instead
of only logging it.

## 2. The four arms

| Arm | Planning model | Margin | Role |
|---|---|---|---|
| **A** | point mass | none | lower bound — shows the margin matters |
| **B** | point mass | one constant | the honest cheap baseline |
| **C** | point mass | **measured** | our proposal |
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
| Quantised latency | Raw wall-clock | Reproducibility on another machine. Raw timings are still logged and reported separately, and **p99**, not the mean, is the reported figure — real time is decided by the tail. |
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

The three rungs are *brisk / ordinary / relaxed*, and they mean the same thing at
every speed.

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

Sweeping the grid across the scenario (936 states, 33,635 candidates,
`tools/envelope_probe.py`):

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

**A chance constraint, not a tuned number.** Taking a quantile of a measured error
distribution *is* a probabilistic constraint — the plan must be safe with
confidence `1 - epsilon`. Framing it that way puts it in the course's own Module 3
vocabulary and turns an arbitrary choice into a swept axis:
`epsilon` in {0.20, 0.10, 0.05, 0.01} is reported, not assumed.

**Expected to be dominated by the longitudinal component**: lateral deviation on a
smooth lane change is centimetres, while speed-tracking error under delay
integrates to metres over a 4 s horizon — and gap decisions live at the metre
scale. If that expectation is wrong the experiment may have no signal, so the
magnitudes get measured as soon as the tracker and plant land (week 4), not at
week 7.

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

Operating speed stays in 8-24 m/s, so the low-speed regime where the linear tyre
model stops being valid is never entered. A run that drops below 5 m/s is logged
and **voided**, not silently trusted.

Deadline-miss policy, declared in advance: hold the previous plan; switch to the
fallback deceleration if less than 1 s of horizon remains.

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

Vehicles occupy **all three** through lanes. That is what makes longitudinal-only
IDM honest rather than a limitation: a lane-1 vehicle cannot courtesy-shift left
when lane 2 is occupied, so the absence of MOBIL is a property of the situation.
Lane-2 density is a parameter, so "could have moved over" and "could not" are both
reachable.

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

Each vehicle's courtesy is a **hidden** parameter. The ego observes behaviour, not
intent, which is what forces the margin to absorb intent uncertainty. Whether and
when drivers open gaps is measurable in exiD: did a mainline vehicle decelerate
*before* the merging vehicle entered its lane?

### Prediction: the perfect-information cheat is removed

The planner rolls other vehicles forward under IDM — the same model the simulator
uses to drive them. If it used the traffic's own parameters it would know the
future exactly, which no real system does and which an examiner notices
immediately. The ego is given **perturbed** parameters: it knows drivers follow
something like IDM, but not each driver's headway, comfortable deceleration or
courtesy. The perturbation width is the fitted spread in exiD — the ego's
uncertainty about a driver is the population spread of real drivers.

Folding the resulting prediction error into the margin as a second source is the
natural next step and is **not** committed: it needs the predictor and traffic to
exist first. What is committed now is removing the cheat.

---

## 9. Evaluation

**Safety is judged ego-at-fault only.** In non-reactive mode traffic can drive
into the ego because it cannot see it; those collisions are logged and excluded
from the primary metric. RSS longitudinal is the single rule — lateral RSS, proper
response and counterfactual avoidability are all cut.

**Progress is a three-way outcome**, which a lane drop makes unambiguous:
merged / stopped at the lane end / collided.

**Interaction is a result, not a setting.** The claim that this project accounts
for surrounding-vehicle behaviour has to be visible in a table, not argued in
prose. Per arm:

- total deceleration the ego **induced** in mainline traffic
- gaps taken that a driver opened, versus gaps that were already there
- negotiation success rate: signalled intent followed by an opened gap
- gap sizes accepted and rejected, against the sizes available

**Four interaction regimes**, reported per regime rather than averaged into a
number that hides the cases that matter: cooperative / uncooperative / dense /
sparse.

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
| | `gap.py` | 6 | gap acceptance, inflated by the margin |
| | `nlp.py` | 9 | arm D: direct multiple shooting through IPOPT |
| `tracker` | `stanley.py` | 3 | lateral, with the speed-dependent softening term |
| | `speed.py` | 3 | longitudinal PI, limits from `model/params.py` |
| `sim` | `plant.py` | 3 | dynamic bicycle, 80 ms steering lag, noise, saturation |
| | `loop.py` | 3 | the closed loop itself, and the latency stage |
| | `logging.py` | 4 | per-frame CSV with config and git hash per row |
| | `batch.py` | 4 | parallel scenario runner, built early on purpose |
| `traffic` | `idm.py` | 5 | car following, parameters fitted from exiD |
| | `yield.py` | 5 | anticipatory gap opening, courtesy per vehicle |
| | `spawn.py` | 5 | initial placement across the three lanes |
| `funnel` | `library.py` | 6 | the plan library to track |
| | `characterise.py` | 6 | open-loop tracking, collect deviation |
| | `fit.py` | 7 | quantile fit -> `funnel_map.yaml`, frozen |
| | `apply.py` | 7 | inflate the ego footprint during gap checking |
| | `validate.py` | 7 | exceedance rate on held-out trajectories |
| `predict` | `rollout.py` | 6 | IDM forward simulation under perturbed parameters |
| | `error.py` | 7 | measured prediction error by horizon |
| `eval` | `rss.py` | 9 | safety distance and at-fault attribution |
| | `outcomes.py` | 9 | the three-way outcome and the four regimes |
| | `interaction.py` | 10 | induced behaviour and negotiation statistics |
| | `stats.py` | 12 | paired tests, Holm correction, effect sizes |
| | `figures.py` | 12 | the report's plots |

---

## 12. Open items

| Item | Status |
|---|---|
| Design-doc section numbers in code comments | Version tags unified to v6.0. Pre-v5 section numbers were **dropped, not guessed**: the old scheme (`Section 4` = week 1-2 gate) conflicts with the current one (`Sections 4-5` = evaluation). Re-add them from the v6.0 outline. |
| Pass-criterion numbers | The code used to cite them (`S4`, `S5`, `S6`/`S7`) and two files disagreed on which number meant reproducibility. The numbers are now **out of the code entirely** — each place states the requirement instead. Numbering is the design doc's business. |
| `a_max` / `a_min` are never checked | The envelope bounds acceleration only through the friction circle (7.85 m/s^2). A candidate accelerating at 5 m/s^2 passes despite `a_max = 4.0`. Decide whether to add a check. |
| Scenario ranges | Entry speeds, traffic speeds, counts, remaining distance and densities are all invented. exiD replaces them — this is the largest block of unjustified numbers in the project. |
| `mu = 0.8` and `tau_steer = 0.08 s` | Both deserve a sweep: `mu` scales every lateral limit, and `tau_steer` sets the tracking error the margin is measured from — the contribution itself. |
