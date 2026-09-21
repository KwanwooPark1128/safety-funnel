"""Trajectory tracker -- turns a chosen plan into steering and acceleration.

Design doc v6.0 Section 3.2e. Week 3, module 5 of the closed loop.

SHARED BY EVERY ARM. A, B, C and D differ only in how they plan; they hand the
same kind of trajectory to the same tracker. If the arms used different trackers
the experiment would be comparing trackers, not planners.

Stanley (lateral) + PI (longitudinal), confirmed.
v2.1 left "LQR or Stanley" open. Stanley wins on defensibility, not on
performance: LQR's Q and R are a design choice, not a property of the car, and
the worst-case rate they imply moves 3.7x across reasonable weightings
(tools/tracker_rate_sweep.py). Every number derived from them would have needed
that caveat attached. Stanley has a sign convention and a gain, both of which we
can state and test. The LQR eigenvalue reproduction stays as a lecture study-task
test (tests/test_eigenvalues.py), not as the tracker.

50 Hz, inside the lecture's stated band for trajectory tracking (50-100 Hz), and
confirmed by a measured rate sweep rather than asserted.

The tracker is also what MAKES the measured margin in src/funnel/: the deviation
we fit is the deviation this tracker leaves when the plant follows a plan. A
different tracker would produce a different margin, so the tracker is frozen
before the margin is characterised, and both arms use it.

Planned contents:
    stanley.py   week 3   lateral: steer toward the path with an explicit sign
                          convention, plus the speed-dependent softening term
    speed.py     week 3   longitudinal: PI on the speed profile, with the
                          acceleration limits from src/model/params.py
"""
