"""Closed loop, plant, and batch runner.

Design doc v6.0 Sections 3.2c and 3.2f. Week 3-4, modules 6 and 7.

    predict (10 Hz) -> plan (10 Hz) -> LATENCY -> track (50 Hz) -> plant (200 Hz)
         ^                                                              |
         +--------------- new state, every 0.1 s ----------------------+

The latency stage is not plumbing; it is where part of the hypothesis lives.
An arm that plans slowly acts on older information, and that only shows up in
closed loop. v1.0 logged solve times without ever applying them, which would
have made the whole thing an offline benchmark. The plan is applied d_k ticks
late,

    d_k = ceil(t_plan / dt_plan)

QUANTISED, not raw wall-clock: S7 requires the same result on another machine,
and wall-clock cannot give that. Raw timings are still logged and reported
separately, and p99 -- not the mean -- is the reported figure, because real time
is decided by the tail.

Deadline-miss policy is declared in advance: hold the previous plan; switch to
the fallback deceleration if less than 1 s of horizon remains.

The plant is the dynamic bicycle -- one rung above the most detailed PLANNING
model (D's kinematic bicycle), so every arm faces model error, including D. A
baseline whose planning model equals the plant would be sitting an exam it wrote
itself. Operating speed stays in 8-24 m/s, so the low-speed regime where the
linear tyre model stops being valid is never entered; a run that drops below
5 m/s is logged and voided rather than silently trusted.

Traffic lives in src/traffic/, not here. The reactive / non-reactive switch is a
property of the traffic model (whether the ego is visible to it), not of the
loop -- see scenarios/manifest.yaml.

CARRY THE LATERAL STATE BACK, not just the position. The planner builds a
quintic that starts with zero lateral slope, so replanning from d alone restarts
the S-curve every cycle: the ego executes only the flat opening of one, drifts
sideways at a fraction of the intended rate, and can run the lane out while
every individual plan was valid. The loop must return d, its slope and its
second derivative. tests/test_search.py pins this.

Planned contents:
    plant.py     week 3   dynamic bicycle at 200 Hz + 80 ms steering lag +
                          measurement noise + tyre saturation. Wraps
                          src/model/dynamic_bicycle.py; the model already exists
    loop.py      week 3   the closed loop itself, and the latency stage
    logging.py   week 4   per-frame CSV, plus config hash and git hash per row
    batch.py     week 4   parallel scenario runner. Built early on purpose:
                          held-out 300 x 8 configurations is thousands of runs,
                          and bolting parallelism on at week 12 is how that week
                          gets lost.
"""
