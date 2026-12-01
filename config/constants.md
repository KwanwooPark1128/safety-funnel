# Where every number comes from

The course grades the design on whether choices are defended, so every constant
in this repository is listed here with its provenance. Four categories:

| Tag | Meaning |
|---|---|
| **LECTURE** | Stated in the course slides. Citable, not ours to change. |
| **DERIVED** | Follows by arithmetic from other entries. Not an independent choice. |
| **REFERENCE** | Standard engineering value, defensible against the literature. |
| **MEASURED** | Taken from data: exiD (`config/exid_merge.yaml`, `config/idm_params.yaml`, both written by `tools/exid_extract.py`) or a timing run. |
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
| `a_max` | 4.0 m/s² | REFERENCE | Comfortable maximum acceleration | **Checked against exiD:** merging cars in the acceleration lane reach 1.29 m/s² at p95 and 1.72 at p99; the mainline 0.55 at p95. 4.0 is a limit nobody on these roads approaches, so it constrains nothing; the planner's own target speeds do. Still cite it |
| `a_min` | −8.0 m/s² | REFERENCE | Emergency braking on dry tarmac, consistent with μg = 7.85 | — |
| `tau_steer` | 0.2 s | **MEASURED** (literature) | Was an uncited 0.08 s. Costley, Kunz, Gerdes & Sharma, arXiv:1708.07771 (2017): a production 2013 Ford Focus Electric, step inputs at 5–25 mph fitted with a first-order model, τ = 0.2 s chosen for typical operation | The only other value found with a source is Autoware's simulator default (0.27 s lag + 0.24 s dead time, `steer_time_constant` / `steer_time_delay`; no vehicle stated). It is run **alongside** as the second cited setting (`STEERING_AUTOWARE_SIM`), not swept over invented values |
| `steer_dead_time` | 0 s | from the same source | Costley 2017 fits no dead time | Autoware's 0.24 s is the reported alternative |
| `width` | 1.8 m | REFERENCE | Passenger-car width | — |
| `v_max_abs` | 40 m/s | **CHOSEN**, informed | A guard, not a physical limit. Was 30; exiD's mainline runs at 37.7 m/s at p95, so 30 would have rejected real traffic speeds | Keep as a guard and say so |
| `delta_rate_max` | 0.5 rad/s | **CHOSEN** | Derived from a steering-wheel rate of 400–600 °/s through a ~16:1 ratio, which lands at 0.44–0.65 rad/s. The midpoint is ours | Measured: it causes 14.7% of all rejections and is the *only* check that rejects at 8 m/s, where L = v·T is short and the curvature rate is highest. Not a spare constraint. Sweep it |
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
| `lane_width` | 3.5 m | REFERENCE | Standard highway lane | **Checked against exiD: it is narrower than measured.** Mainline lanes are 3.80 m at the median (p5–p95 3.43–4.14). A 3.8 m lane change needs 3.8/3.5 = 1.09× the cornering, so T_min rises from 2.27 to 2.37 s — still under the 2.5 s rung. Open decision: keep 3.5 (and say the scenario is slightly easier than exiD) or move to 3.75 and re-derive the §6 numbers |
| `n_through` | 3 | **CHOSEN** | Needs to be ≥ 2 so a lane-1 vehicle cannot courtesy-shift left, which is what makes longitudinal-only IDM honest. 3 is not derived | Costs nothing now that candidates are adjacent-only. State the reason for ≥ 2 |
| road `length` | 1044 m | DERIVED, corrected 2026-12-01 | `drop_at + v_max_abs × t_max` = 260 + 40 × 19.6: the ego starts before the drop and cannot get further within a run (`tests/test_scene.py`). Was 400 m, CHOSEN as "long enough" and called harmless: it was not. Past the end a position projects onto the last point, so the ego seemed to stand at 400 m and the car behind "hit" it. In the A–C design batch at ε = 0.05, 87 of 1,500 runs reached it and 5 of the 61 collisions were of this kind (A 1, B 1, C 3 of C's 7). `src/sim/loop.py` now stops with an error should a run reach the end | — |
| `drop_at` | 260 m | CHOSEN, **now covered by data** | Sets the difficulty of the whole scenario. exiD acceleration lanes that end are 71–250 m long (p5–p95, 17 lanes, 6 locations), so the difficulty now comes from where the ego STARTS (`lane_remaining_at_start`, sampled from that distribution) and 260 m only has to exceed the p95 | — |

## 3. Planner grid — `src/planner/candidates.py`

| Constant | Value | Tag | Provenance | To harden |
|---|---|---|---|---|
| `transition_times[0]` | 2.5 s | DERIVED (loosely) | The minimum feasible duration is T_min = √((10/√3)·w/a_lat_max) = **2.27 s** — exact given the quintic, the lane width and the lateral bound. 2.5 s is that floor plus margin | Sound. State T_min in the report |
| `transition_times[1:]` | 4.1, 6.3 s | **MEASURED** | Was 3.5, 5.0 (no basis). Now the p5 and p50 of exiD's quintic-equivalent lane-change duration over 2,253 active merges: the measured 10%-of-peak window divided by 0.8269, the same window's fraction of a quintic (`src/traffic/calibrate.py`). The p95, 8.9 s, is left out | — |
| `speed_offsets` | −7.2, −2.7, −0.8, +0.9, +3.7 m/s | **MEASURED** | Was −4, −2, 0, +2 (no basis). Now the p5 / p25 / p50 / p75 / p95 of (ego − target-lane leader) speed at the crossing, exiD. Five rungs instead of four | — |
| `horizon` | 7.0 s | DERIVED from a measurement | Was 4.0 s, whose only basis was a slide example. Lecture 2/3 p.30: "the horizon must cover the manoeuvre"; the longest manoeuvre on the grid is exiD's median lane change, 6.3 s, so 7 s covers it. Cost and effect over 4–8 s: `results/horizon_sweep.md` | — |
| `v_floor` | 5.0 m/s | **CHOSEN** | Keeps L = v·T from collapsing at a crawl | Below the 8 m/s operating range, so it never binds |
| collision-check `dt` | 0.02 s | **CHOSEN** | Finer than the 0.1 s planning grid, per the lecture's "constraints hold at the nodes" remedy. The factor of 5 is ours | Report the residual inter-sample gap in metres and fold it into the tightening δ |

## 4. Scenario sampling — `scenarios/manifest.yaml`

This used to be the weakest block in the repository: every range was invented.
Every one is now **MEASURED** from exiD. On 2026-09-27 they became p5–p95 of
`config/exid_merge.yaml` (6,263 merges into lanes that end, 93 recordings). On
2026-11-30, before any design-split result, the traffic ranges were widened to
p1–p99 of the TRAINING recordings (`config/exid_scenes.yaml`): within p5–p95
the hardest tenth of each margin never appeared. The lane length, from 17
lanes, keeps p5–p95.

| Range | Was (invented) | Then (p5–p95) | Now | What was measured |
|---|---|---|---|---|
| `ego_initial_speed` | 8–20 m/s | 14.4–26.5 m/s | **12.0–29.5 m/s** (p1–p99) | speed where a merging car first appears near the start of its acceleration lane |
| `mainline_speed` → `target_lane_speed`, `other_lanes_speed` | 14–24 m/s | 20.1–30.6 m/s | **11.6–36.1 / 3.1–41.6 m/s** (p1–p99) | speeds of the cars the generator places, per lane class |
| `mainline_count` | 4–8 | 3–13 | from the density | round(density × stretch) per open stretch |
| `lane_remaining_at_start` | 120–260 m | **71–250 m** | 71–250 m (p5–p95) | length of the 17 acceleration lanes that end |
| `lane_density_veh_per_km` | 0.3–0.9 (no unit) | 2.2–10.7 | **0–26.7 / 1.0–16.8** (p1–p99, target / other lanes) | time-weighted, per lane class |
| `gap_distribution` | "fitted from exiD" | accepted gaps | the ego's neighbours at entry | accepted gaps describe the decision, not the traffic: kept for comparing outcomes |

What this changes. The old speed range (8–20) sat mostly BELOW real merges,
and 8 m/s was the only place the steering-rate check ever rejected anything
(14.7% of all rejections). Over the measured range it rejects none — see the
sweep in `DESIGN.md` section 5.2.

### 4a. The scene generator — `src/sim/scene.py`

No new numbers: each rule below turns exiD summaries into one scene. The scene
statistics are in `config/exid_scenes.yaml` (`tools/exid_scene_stats.py`,
TRAINING recordings; the held-out ones check the result,
`results/scene_validation.md`).

| Rule | Value | Tag | Provenance |
|---|---|---|---|
| drawing from a quantile summary | uniform in probability over p1–p99, linear between p1/p5/p10/p25/p50/p75/p90/p95/p99 (the lane length: p5–p95) | **CHOSEN** (method) | Between recorded quantiles linear is the least assumption; outside them there is nothing to interpolate. Widened from p5–p95 on 2026-11-30, before any design-split result, because the hardest tenth of each margin never appeared (`results/scene_validation.md`) |
| the ego's neighbours | entry speed, and the target-lane car ahead and behind (gap, speed difference), jointly | **MEASURED** | exiD at the moment a merging car first appears (`leftLeadId` / `leftRearId`), 4,355 training merges; Spearman correlations carried by a Gaussian copula (Pearson 2·sin(π·ρ/6)); present with exiD's share (ahead 0.968, behind 0.633), and nobody placed where exiD saw nobody |
| how many other cars | round(density × stretch) per open stretch | DERIVED from a measurement | exiD's time-weighted density per lane class (target lane / other lanes). Chaining exiD's consecutive gaps instead packed lanes 2–3× too densely: those gaps exist only where a leader is in view, weighted by vehicles |
| where they are | no closer to the leader than the car's own IDM desired gap s0 + v·T, otherwise uniform | DERIVED | From the car's own driver: closer, IDM brakes at t = 0, a transient no real road shows (same reason as the v0 rule in §5b) |
| their speeds | the neighbour's plus a measured consecutive-vehicle speed difference, held inside the lane class's p1–p99 | **MEASURED** | exiD follower − leader speed; its Spearman with the gap is ~0 (−0.02 / 0.00), so the in-view bias of the gaps does not reach it. Held inside the range in 2.9% of cars |
| where the stretch is | the 0.4 km, centred on the ego; lane 0 reaches back `t_max` × the p99 follower closing speed (489 m) | **CHOSEN**, then DERIVED | Was the road's length; kept at 0.4 km when the road was lengthened, so every scene is as drawn before (`src/sim/scene.py`, `STRETCH`). On [0, 400 m] the ego (10–190 m in) would have almost nobody behind it. No car enters during a run, so lane 0 reaches back as far as the fastest drawn follower comes from within `t_max`. The measured neighbours sit where they were measured |
| traffic car size | 4.5 × 1.8 m, the reference car | **CHOSEN**, a stated limitation | exiD vehicle sizes are not in the summary; no trucks |
| planner reference speed | the target-lane leader's; else the follower's; else the ego's | DERIVED | The grid's speed offsets are exiD's (ego − target-lane leader) speeds (§3) |
| scene rejected when | no drivable lane change into lane 0 (common grid + envelope, no traffic); a stretch's cars do not fit; the traffic alone crashes within `t_max` | **DECIDED** 2026-11-30 | `scenarios/manifest.yaml`, `feasibility_coupling`. Arm-independent; every rejection is counted with the scene |
| `MAX_DRAWS` | 1000 | guard | Not a model value: raises instead of looping if a bug makes every draw invalid |
| fault yardstick | the ego is at fault where its RSS safe-distance-over-gap exceeds the 95th percentile of exiD's drivers in the same role | **DECIDED** 2026-11-30, values **MEASURED** | `src/eval/rss.py`, `config/exid_scenes.yaml` `rss_human` (training): cut-in ahead of a follower 12.86, behind a leader 8.32, following 6.22. Raw RSS (ad-rss-lib values) puts real drivers inside the safe distance at 87% / 78% / 70% of the same moments |

## 5. Rates and splits

| Constant | Value | Tag | Provenance |
|---|---|---|---|
| plant 200 Hz | 5 ms | DERIVED | RK4 stability limit is 2.785/79.9 = 34.85 ms at V = 2 m/s from the lecture's eigenvalue table; 5 ms is 6.97× margin |
| planner 10 Hz | 0.1 s | LECTURE, **weak** | Lecture 1 slide 16 (an example problem, "10 Hz over a 4 s horizon") and inside Lecture 2/3's 10–20 Hz band. The same slide (p.30) says "10 Hz because the last paper used 10 Hz is not a justification": the 5/10/20/40 Hz sweep, now runnable in the loop, is still owed |
| tracker 50 Hz | 20 ms | LECTURE (band) | Inside Lecture 2/3's stated 50–100 Hz band. `tools/tracker_rate_sweep.py` puts the worst need at 41.7 Hz — but for LQR closed-loop poles, and the tracker is Stanley. Redo with Stanley's poles or a 20/50/100 Hz loop sweep |
| held-out `n` | 300 | **CHOSEN**, justified | At a 2% collision rate the standard error is √(0.02·0.98/300) = 0.81%, giving ±1.6 pp at 95%. That is the calculation behind not judging on collision rate alone |
| design `n` | 250 | **CHOSEN** | No basis |
| funnel hold-out `n` | 60 | **CHOSEN** | No basis |

## 5b. Closed loop, sensor, latency, traffic — `src/sim/`, `src/tracker/`, `src/traffic/`

| Constant | Value | Tag | Provenance | To harden |
|---|---|---|---|---|
| Stanley `k` | 1.0 | **CHOSEN** by a stated rule | Largest on {0.5, 1, 1.5, 2, 2.25, 2.5, 3} whose recovery from a 1 m offset overshoots ≤ 5% at 8, 16 and 24 m/s through the plant. With the measured 0.2 s actuator 1.0 gives 0.1%, 1.5 gives 6.0% (with the old 80 ms the rule gave 2.0). Pinned in `tests/test_tracker.py` | The 5% is ours |
| Stanley `k_soft` | 1.0 m/s | **CHOSEN** | Keeps the gain finite at low speed (Thrun et al. 2006). Irrelevant above 14 m/s | — |
| speed PI `kp`, `ki` | 1.0 /s, 0.2 /s² | **CHOSEN** | ~1 s speed time constant; the feed-forward carries the plan | Sweep if the longitudinal margin turns out to dominate |
| stitch thresholds | 0.5 m lateral, 2.5 m longitudinal | REFERENCE | Apollo `planning_gflags.cc`: `replan_lateral_distance_threshold`, `replan_longitudinal_distance_threshold` | — |
| `min_horizon_left` | 1.0 s | **CHOSEN** | Deadline-miss policy declared in advance: fall back when the held plan has less than this left | — |
| how a run ends | merged / collision / off_road / stopped / timeout / invalid_scene | **DECIDED** 2026-10-05, collisions 2026-10-06 | By what happened to the true car, never by a predicted conflict and never by a planner failure (the fallback drives on). A run cut short on a prediction cannot show the collision it feared, so the safety comparison would have nothing to measure | — |
| `observe_after_merge` | 7.0 s | DERIVED | Merged = whole body inside a through lane, still there this long after. Equal to the planning horizon, i.e. what one merge decision commits the car to; long enough to see the follower run into a car that cut in | — |
| `t_max` | 19.6 s | **MEASURED** + DERIVED | exiD p99 from entering the acceleration lane to the end of the lane change, 12.6 s (median 5.7 s, max 22.0 s, n = 5,697), plus `observe_after_merge`. A run still going is slower than 99% of human merges | — |
| `v_stopped` | 0.5 m/s | **CHOSEN** | Only names the outcome. In exiD no merging car dropped below it (0 of 6,263) | — |
| `v_void` | 5.0 m/s | LECTURE | Below it the linear tyre model is outside its validity (Lecture 2/3 p.79); the run is flagged, not ended. In exiD about 0.1% of merging cars dropped below it, 3 of them tracking artefacts with a negative speed | — |
| sensor noise, "large" | σ 0.102 m lat, 0.245 m lon, 0.26° | REFERENCE | Reid et al., SAE Int. J. CAV 2019: freeway 95% bounds 0.20 m / 0.48 m / 0.51°, divided by 1.96. A localiser exactly at the requirement | Pose only, white. Correlation time is an open item |
| sensor noise, "small" | half of "large" | **CHOSEN** | The midpoint between none and the requirement | — |
| sensor noise for S1–S8 | "large" | **DECLARED** 2026-11-30 | The realistic condition: a localiser exactly at the requirement. Declared before any design-split result; none and small reported as sensitivity (`DESIGN.md` §9.4) | — |
| RSS response time | ego 1 s, other cars 2 s | REFERENCE | Intel ad-rss-lib, Appendix "Parameter Discussion": "the initial value for the ego vehicle response time will be assumed as 1 second"; "a common sense value for human drivers is about 2 seconds" (`config/rss.yaml`) | Judge only; no planner uses it |
| RSS accelerations | 3.5 m/s² during the response; braking ≥ 4, ≤ 8 m/s² | REFERENCE | Same appendix, its "conservative starting point"; 4 and 8 m/s² from a German driving-school rule of thumb. Formula: Shalev-Shwartz et al. 2017, Lemma 2 | With these values raw RSS flags most merges in traffic, a human's included: how the safety axis is scored is open (`DESIGN.md` §12) |
| combined slip split | longitudinal force shared in proportion to static axle load | **CHOSEN** | The slides do not model drive layout; this gives both axles the same friction-circle reduction `sqrt(1 − (a/μg)²)` | — |
| latency model | 3.786 ms + 0.3824 µs per work unit + 0.0557 µs per traffic unit | **MEASURED** | `tools/latency_calibrate.py`, reference machine idle, 2026-11-30: least squares over 120 plans without traffic and 80 with (starts of design seeds 0–39), each at the 4 s and 7 s horizons. Residual p95 2.55 ms without traffic, 2.28 ms with. Planning takes 7.3 / 10.9 ms median and 14.2 / 16.8 ms p99, without / with traffic. The first fit (2026-09-27, 2.689 ms + 0.4905 µs, no traffic) left the traffic check out: about 4 ms a plan at a typical 76,000 traffic units | Re-measure if the planner's inner loop changes |
| threads per planner | 1 (`OPENBLAS_NUM_THREADS`, `OMP_NUM_THREADS`) | **MEASURED** + DECIDED 2026-11-30 | One planner, one core, every arm. OpenBLAS, bundled by NumPy, SciPy and CasADi, otherwise starts a thread per core on larger factorisations: the start of design seed 4 took arm D 2,520 ms wall and 34,037 ms CPU threaded, 708 ms on one thread; the grid's plans took the same either way (7–18 ms), so A–C's latency factors stand. Threaded sums need not repeat bit for bit, and D's delay is its iteration count. Set in the `Makefile` and in the tools before NumPy loads; recorded in `run.json` | — |
| arm D latency model | 2.419 ms per IPOPT iteration + 0.137 ms per iteration per car in the NLP, no fixed term | **MEASURED** | `make latency ARGS="--arm D --repeats 3 --scenes 40"` at 11d370b, reference machine idle, one thread, 2026-11-30: 32 states without traffic and the starts of design seeds 0–39, IPOPT to its own limit (31–9,044 iterations, 0.08–31 s a plan). Least squares on relative error: plans span 400×, and on seconds the fit missed the common ones by half (median 57%). Outside its solves a plan costs about 2 ms; a fixed or per-solve term fitted alongside came out negative. Error median 8.8%, p95 49.5%, max 87.8% | The tail: plans whose iterations cost unusually much; why is not measured |
| IDM `v0` | per vehicle | **MEASURED** | Free-driving speed (no leader within 5 s): exiD p5–p95 19.7–39.8 m/s. A follower gets the median of the free speeds above its own maximum. In simulation a car's v0 is drawn from that log-normal truncated at its own starting speed (`src/traffic/population.py`), the same rule; drawn independently, ~1 car in 10 braked hard at t = 0 on an empty road | — |
| traffic check in the planner | every candidate sample (0.02 s) over the 7 s horizon; others at constant velocity | **DECIDED** 2026-10-07 | `src/planner/conflict.py`. The ego body grown by the margin must not overlap a car's body; a car that is already behind the ego in the lane its whole body occupies is that car's responsibility (RSS, Shalev-Shwartz et al. 2017), any other car is the ego's | — |
| arm C margin | per τ on a 0.5 s grid: own tracking + constant-velocity prediction, each at 1 − ε/2 | **MEASURED** | `config/margins.yaml` (`tools/margin_budget.py`). Prediction from the 75 TRAINING exiD recordings (51,667 starts); the held-out ones are kept to test it. ε = 0.05: 0.61 / 2.39 / 4.81 / 7.99 / 11.86 m at 1–5 s | — |
| arm B margin | one longitudinal constant, the same two sources each pooled over the 7 s horizon at 1 − ε/2 | **MEASURED** | Same data and ε as C, blind only to look-ahead: 11.47 m at ε = 0.05. Not chosen from outcomes | — |
| arm D margin | C's rule with D's own tracking error; the prediction part is C's | **MEASURED** | `config/margins.yaml` (`make margin` at 1663a4a): arm D's plans from the same starts as the grid's, followed by the same plant and tracker. ε = 0.05: 0.52 / 2.01 / 4.36 / 7.53 / 11.43 m at 1–5 s, 21.16 m at 7 s; D's own tracking 0.00–0.03 m longitudinal, 0.05–0.16 m lateral. B and C came out byte for byte as before | — |
| ε | 0.05 tested by the pass criterion; 0.20 / 0.10 / 0.01 reported | DECLARED | `config/frozen_v1.yaml`: a swept axis, not a tuned number | — |
| margin directions | `lon(τ)` front and back, `lat(τ)` each side | **DECIDED** 2026-10-07 | `lat` is own tracking error only (traffic keeps its lane); B and C share the measured `lat` and differ only in `lon`: one constant against a measured, τ-growing profile | — |
| perception of other cars | exact position, speed and size, whole road | **CHOSEN**, a stated limitation | Sensing error of other cars is centimetres, prediction error metres, and the latter is in the margin | — |
| traffic update and contact check | 50 Hz | DERIVED | The tracker clock. In 0.02 s two cars close by at most ~0.2 m at merge closing speeds, far less than a body | — |
| traffic braking cap | μg = 7.85 m/s² | DERIVED | The friction limit the ego lives under (`mu` above). IDM alone asks for more when a gap collapses | — |
| traffic reacts to the ego | once the ego's body reaches into its lane, ego ahead | **DECIDED** 2026-10-06 | Reactive mode only. Geometry, no number: the reflex the exiD-fitted IDM describes. Non-reactive traffic never sees the ego | — |
| yielding drivers | 1.5% of target-lane cars | **MEASURED** | exiD: the follower braked (< −0.5 m/s²) while its own leader did not in 2.0% of 3,584 merges; the same test on 28,426 windows of cars in the same lanes with nobody beside them gives 0.5%. IDM has no such wobble, so the difference is added | — |
| yielding: how hard, when | ease off at 0.61 m/s² while the ego is ≤ 101.9 m ahead and its body ≤ 0.64 m from the line | **MEASURED** | The 71 exiD yielders at the moment they started braking: median deepest deceleration, p95 gap to the merging car, median body-to-line distance (`config/exid_merge.yaml`, `yielding.yielders`) | Over half were already braking when the 3 s window opened: exiD cannot say how early yielding starts |
| IDM `T`, `a`, `b` | median 0.76 s, 0.70 m/s², 2.29 m/s² | **MEASURED** | 15,924 following segments, spacing objective, weak prior on Treiber 2000. 15/12/21% of fits end on the search box. On 4,043 held-out segments the fit halves the literature default's replay error (median ADE 7.07 → 3.32 m) | T = 0.76 s is short; it is what exiD drivers do |
| IDM `s0` | 2.0 m | REFERENCE | Treiber 2000. Not identifiable: exiD's mainline hardly stops | — |
| prediction error of other cars | 95th pct, constant velocity: 0.39 / 3.24 / 8.56 / 16.11 m at 1 / 3 / 5 / 7 s | **MEASURED** | `tools/exid_prediction.py`: 15,717 prediction starts on target-lane vehicles, held-out recordings only (`config/prediction_error.yaml`). The fitted IDM predicts WORSE at every horizon (11.93 m at 5 s), as Bhattacharyya et al. 2020 also found on highD (RMSE at 5 s: constant speed 2.42 m, IDM 8.02 m). Our constant-velocity RMSE at 5 s, 3.86 m, sits between highD's 2.42 and NGSIM's 6.68 (Deo & Trivedi 2018) | **Decided:** the ego predicts at constant velocity; IDM only drives the traffic |

## 5c. Arm D — `src/planner/nlp.py`

Everything else D uses — the vehicle, the envelope's limits, the cost and its
weights, the margin rule — is the entry above that A–C use.

| Constant | Value | Tag | Provenance | To harden |
|---|---|---|---|---|
| node spacing | 0.1 s (70 nodes over 7 s) | DERIVED | The planning period: the plan is replaced every period, so its inputs need change no more often. The checks read the result every 0.02 s, as for the grid | — |
| integrator | RK4, one step per node; 5 sub-steps per node for the checks | DERIVED | The repository's own discretiser (`src/model/base.py`); 0.1 s / 0.02 s = 5 | — |
| IPOPT options | the documented defaults (`tol` 1e-8, `max_iter` 3000, `constr_viol_tol` 1e-4, `bound_relax_factor` 1e-8) | REFERENCE | IPOPT options reference, <https://coin-or.github.io/Ipopt/OPTIONS.html>. Output silenced only | — |
| inequality tightening | 1e-4 inside every bound | DERIVED | IPOPT's `constr_viol_tol`: a converged solution may still violate a constraint by this much, so it is held this far inside, and the exact checks after the solve see what the solver promised | — |
| one solve per gap | behind all cars of the target lane, between two neighbours, ahead of all | **DECIDED** 2026-11-30 | A local optimiser keeps to the side of a car it starts on (de Groot et al., *IEEE T-RO* 2024). Measured, handed the choice: 16 of 40 design starts stalled at `max_iter`, 4 found no plan | — |
| gaps not solved | those the end of the horizon cannot reach | DERIVED | From the NLP's own constraints: friction `μg`, top speed, the margin at 7 s, body extents. Braking-side distance counted along the path (decimetres off over a lane change) | — |
| staying in the lane that ends, not solved | when braking at `μg` cannot stop before the drop | DERIVED | `v0² / (2μg) > drop − s0`: infeasible on the NLP's own constraints | — |
| deadline of one plan | 6 s of counted delay, shared equally by its solves | DERIVED | `horizon − min_horizon_left` = 7 − 1 s: a later plan has less than 1 s left on arrival and the deadline-miss policy replaces it by the fallback (`src/sim/loop.py`, `arm_d_planner`) | Inherits `min_horizon_left`, a CHOSEN value |

---

## 6. The one constant that needs explaining out loud

`5.7735` appears wherever a lane change is costed, and it is the number an
examiner is most likely to stop on. "It is a mathematical constant" is not an
answer anyone can use. It has a physical meaning: **it is the price of
smoothness.**

### What it multiplies

For a lane change of width `w` completed over distance `L`, the hardest moment
of the manoeuvre demands a curvature of

    kappa_peak = 5.7735 * w / L^2

and with `L = v*T` the speed cancels, leaving `a_lat = 5.7735 * w / T^2`.

### Where the shape comes from

The lateral profile is forced, not chosen. Six boundary conditions — position,
lateral rate and lateral curvature, at each end — require six coefficients,
which is a quintic. Its second derivative factors as

    d'' ∝ u * (1 - u) * (1 - 2u)
          ↑     ↑        ↑
       wheel  wheel   the switch from turning one way
      straight straight   to turning back, at halfway
      at start  at end

Each of the three physical requirements contributes one root. At the extremum,
`u(1-u) = 1/6` and `(1-2u) = 1/sqrt(3)`, so the peak is `60 * 1/6 * 1/sqrt(3)`
= `10/sqrt(3)` = 5.7735. The `sqrt(3)` enters because the peak sits at
`u = (1 - 1/sqrt(3))/2`, about **21%** of the way through rather than at a
quarter — the turn builds more gently than it unwinds.

### The physical reading: compare it to the abrupt alternative

Steering hard one way for the first half and hard the other way for the second —
bang-bang — covers the same lane change with a peak of only

    kappa_peak = 4 * w / L^2

because it uses the maximum turn for the *whole* manoeuvre. A smooth profile
cannot: it must start and end with the wheel straight, so it gives up both ends
and has to climb higher in the middle to cover the same ground.

| | abrupt | smooth | cost of smoothness |
|---|---|---|---|
| peak demand, same duration | 4.00 | **5.77** | **+44%** |
| duration at the same limit (3.92 m/s², 3.5 m lane) | 1.89 s | **2.27 s** | **+20%** |

That is where `T_min = 2.27 s` comes from, and why it is not a statement about
what the car can do. The car could manage the lane change in 1.89 s if the
steering could snap between its limits instantly — which it cannot, and which is
exactly the dynamics the point-mass planner leaves out.

**For the report and the presentation**, quote the comparison, not the constant:
a smooth lane change needs 44% more cornering than an abrupt one, or 20% more
time. Put `10/sqrt(3)` in a footnote.

---

## What this audit concludes

**The vehicle is well grounded.** Almost every parameter is from the lecture,
recovered from the lecture, or a standard reference value.

**The scenario now is too.** Until 2026-09-27 the entry speeds, traffic speeds,
counts, remaining lane distance and densities were invented, as were two of the
three lane-change durations and all four speed offsets. All of them are now
exiD measurements (§3, §4), and so is the traffic model (§5b).

**What the data changed, beyond the numbers:**

- The old speed range sat mostly below real merges. 8 m/s was the only place
  the steering-rate check ever rejected anything; over exiD's range it rejects
  nothing.
- Real drivers take 6.3 s (median) to change lane, longer than the old 4 s
  horizon — which is why the horizon is now 7 s.
- The other cars' positions are the big uncertainty: constant velocity is off
  by 8.6 m at the 95th percentile after 5 s, the ego's own tracking by under
  0.5 m. And constant velocity beats the fitted IDM as a predictor.
- Anticipatory braking for a merging car is rare (2.0% of merges); moving over
  a lane is commoner (≤ 13.8%). The yielding layer must be calibrated to that.
- exiD lanes are 3.8 m, not 3.5 m (§2, open decision).

**One number still deserves a sweep**, because results could plausibly turn on
it: `mu` = 0.8 scales every lateral limit. Report the μ = 0.9 column too; the
ordering of the arms must not depend on which one we use.

`tau_steer` no longer needs one: it is now a measurement on a car (0.2 s),
and the only other sourced value is reported, not interpolated between (§1).

**One correction already made.** The candidate grid was `(40, 60, 80)` m, chosen
by eye. Fixing a distance was wrong: the constraint is a duration, and a distance
grid was dead at one end of the speed range and absurd at the other. It also
produced a misleading statistic — the lateral bound appeared to cause 70% of
rejections when it was measuring the grid's own misplacement, and with the grid
in seconds it causes none.
