"""Trajectory tracker. Design doc v2.1 Sections 1.2e, 2.1.

Shared by every comparison arm. If the arms used different trackers the
experiment would compare trackers, not planners.

Two decisions are still open and both are recorded in config/frozen_v1.yaml:

  * LQR or Stanley. The linear single-track error model is singular as V -> 0
    (tests/test_eigenvalues.py pins that down), so whichever is chosen needs a
    declared low-speed policy below ~5 m/s -- and Section 2.4 makes low speed the
    most important regime in the project.

  * 50 Hz or 100 Hz. Measured, the worst-case demand over v in [2, 25] is
    41.7 Hz at V = 10 under the lecture's own Q = diag(1,0,1,0), R = 1. 50 Hz
    leaves 1.20x, which is thin once the injected solve latency and the 80 ms
    steering lag are in the loop; 100 Hz leaves 2.4x but makes the plant ratio
    only 2:1. See tools/tracker_rate_sweep.py.

Whatever is chosen, Q and R go in the report with it: the worst-case rate they
imply moves 3.7x across reasonable weightings, so a rate derived from tau_slow
and presented as a property of the vehicle is not defensible.

Planned contents:
    lqr.py       week 3   gain-scheduled on speed, from src/model/lateral.py
    stanley.py   week 3   geometric alternative
"""
