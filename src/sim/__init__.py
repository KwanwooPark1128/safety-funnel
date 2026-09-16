"""Closed loop, plant and batch runner. Design doc v2.1 Sections 1.4a, 2.1, 2.2.

    planner (10 Hz) -> LATENCY -> tracker (>=50 Hz) -> plant (200 Hz) -> planner

The latency stage is not plumbing; it is where the hypothesis lives. eps_lat only
exists in the closed loop, and v1.0 logged solve times without ever applying
them -- which would have made the whole experiment an offline benchmark. The plan
is applied d_k ticks late, with

    d_k = ceil((t_assemble + t_solve) / dt_plan)

QUANTISED, not raw wall-clock: S6 requires the same result on another machine,
and wall-clock timing cannot give that. Raw timings are still logged and reported
separately. Deadline-miss policy is declared in advance (hold the previous plan;
switch to a deceleration profile if less than 1 s of horizon remains).

The plant is a dynamic bicycle -- one rung above the most detailed planner model,
so BOTH arms face model error. A baseline whose planning model equals the plant
sits an exam it wrote itself (Section 2.2).

Planned contents:
    plant.py     week 1-2  dynamic bicycle at 200 Hz + 80 ms steering lag +
                           measurement noise + tyre saturation
    latency.py   week 3    the quantised delay stage and the miss policy
    loop.py      week 3    the closed loop itself
    logging.py   week 3    per-frame CSV; t_assemble and t_solve SEPARATE, plus
                           config hash and git hash on every row
    batch.py     week 1-2  parallel scenario runner. Built early on purpose:
                           held-out 300 x 5 arms plus the sweeps is thousands of
                           runs, and bolting parallelism on at week 9 is how that
                           week gets lost.
"""
