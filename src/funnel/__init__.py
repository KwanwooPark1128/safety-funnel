"""Measured tracking-error margin -- the contribution.

Design doc v5.2 Section 2. Weeks 6-7.

NAMING. In the control literature a "funnel" is an invariant set with a proof
attached. What we build is an empirical quantile bound with no guarantee, so
every document and the presentation say MEASURED TRACKING-ERROR MARGIN. This
directory keeps the short name because it is a path, not a claim.

WHAT IT IS. The point-mass planner proposes trajectories it has no way of
knowing the car cannot follow exactly. We do not argue about how far off it
will be -- we measure it. The plant (dynamic bicycle, 80 ms steering lag, tyre
saturation) tracks a library of plans, we record the deviation, fit a bound at a
pre-declared quantile, and inflate the ego footprint by that bound when judging
whether a gap is acceptable.

    r(t) = bound on deviation from the plan,  r = f(v, a_y_peak, a_y_rate, a_x)

fitted SEPARATELY for the lateral and longitudinal components. The longitudinal
one is expected to dominate: lateral deviation on a smooth lane change is
centimetres, while speed-tracking error under delay integrates to metres over a
4 s horizon -- and gap decisions live at the metre scale. If that expectation is
wrong the experiment may have no signal, so the magnitudes get measured as soon
as modules 5-6 land (week 4), not at week 7.

A gentle plan therefore earns a small margin and an aggressive lane change earns
a large one. That is the whole idea: the dynamics the point mass discarded come
back as a situation-dependent margin rather than as extra states.

NOT AN OPTIMISER CONSTRAINT SET. Earlier designs (v2.1, v3.0) built the funnel as
seven linear rows assembled into a QP and solved with SCP -- trust regions,
virtual control, a ratio test. That whole approach was abandoned: it was beyond
what this team can implement well, and a badly converging baseline makes the
comparison meaningless. If you are looking for scp.py, it is not coming.

DISTINCT FROM src/planner/envelope.py. The envelope asks whether the car CAN do
a manoeuvre at all (steering stop, tyre limits, road edges) and rejects
candidates. The margin asks how far off the plan the car ENDS UP, and inflates
the footprint instead. Arm A turns the margin off; it does not turn the envelope
off, because a planner with no envelope is not a baseline, it is a bug.

BOTH SIDES GET ONE. The kinematic bicycle NLP (arm D) is not identical to the
plant either, so its margin is measured by exactly the same procedure. The
DIFFERENCE between the two maps is itself a result -- the model-error term of the
comparison, in metres.

Planned contents:
    library.py       week 6   generate the plan library: v x lateral offset x
                              transition time x longitudinal acceleration
    characterise.py  week 6   open-loop tracking of the library, collect deviation
    fit.py           week 7   quantile fit + monotone envelope -> funnel_map.yaml,
                              frozen before any closed-loop result is looked at
    apply.py         week 7   inflate the ego footprint during gap checking
    validate.py      week 7   S5: exceedance rate on 60 held-out trajectories,
                              which must stay at or below 5%
"""
