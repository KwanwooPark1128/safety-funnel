"""Planners. Design doc v6.0 Section 3.2.

Every arm exposes the SAME interface, so the closed loop can swap them without
knowing which is in place -- otherwise the comparison measures two harnesses
rather than two formulations.

    plan(state, world) -> (trajectory, diagnostics)

`diagnostics` carries, per call: candidate count, survivors, the rejection
histogram, the chosen cost, whether the fallback fired, and the timing split
kept separate for prediction and planning.

Four arms, differing ONLY in the planning model and the margin:

    A   point mass, no margin              lower bound: shows the margin matters
    B   point mass, one constant margin    the honest cheap baseline
    C   point mass, measured margin        our proposal
    D   kinematic bicycle NLP (IPOPT)      higher-fidelity upper bound

Arm D calls a stock solver. We do NOT implement an SQP or a real-time iteration
scheme: an earlier design did, and a badly converging baseline makes the whole
comparison meaningless. D is not held to a real-time budget -- its compute cost
is a measured outcome, not a constraint -- and the report states that its timing
is not a claim about optimised C++ MPC.

CANDIDATE SEARCH. A/B/C generate candidates over three knobs: the target lane
(adjacent only), the lane-change duration, and the target speed. Two search
strategies over the same knobs, compared at equal budget:

    grid   fixed rungs, one pass                    -- the current behaviour
    cem    sample, keep the best few, move the
           sampling distribution there, repeat      -- Lecture 1 slide 22

CEM is not expected to plan much better: with two continuous knobs a grid covers
the space well, and that is worth saying plainly rather than overselling. It
earns its place for two other reasons. The feasible region gets narrow once
traffic and gap checking are in (probe state 4 already leaves 3 of 20), and a
fixed grid can miss a narrow band entirely and fall back when a plan existed --
which S4 (fallback <= 3%) scores directly. And it gives a free comparison at
equal compute. Setting the iteration count to 1 reproduces the grid exactly, so
the change is reversible by configuration.

Planned contents:
    candidates.py   DONE     path d(s) quintic x speed s(t) quartic, adjacent lanes
    envelope.py     DONE     six feasibility checks with per-check margins
    cost.py         week 3   lane keeping, target speed, jerk, time to merge
    search.py       week 3   grid; week 7 CEM. Selection and fallback policy
    gap.py          week 6   gap acceptance against predicted occupancy,
                             inflated by the margin from src/funnel/
    nlp.py          week 9   arm D: kinematic bicycle, direct multiple shooting
"""
