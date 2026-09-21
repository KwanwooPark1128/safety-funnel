"""Mainline traffic. Design doc v6.0 Section 3.1.

Vehicles occupy ALL THREE through lanes. That is what makes longitudinal-only
IDM honest rather than a limitation: a lane-1 vehicle cannot courtesy-shift left
when lane 2 is occupied, so the absence of MOBIL is a property of the situation.
Lane-2 density is a scenario parameter, so "could have moved over" and "could
not" are both reachable.

TWO LAYERS, and the second is the one that matters.

    IDM           reflexive following. A vehicle decelerates because something
                  appeared in front of it -- it does not know or care whether
                  that something is a merging car or a cardboard box.

    yield intent  ANTICIPATORY. Before the ego is physically a leader, a
                  mainline driver decides whether to open a gap for it, based on
                  what it can observe: the ego's lateral drift toward the lane,
                  its indicator, and how little lane it has left.

Without the second layer this project has reaction but not negotiation, and
reaction is the thin kind: the professor's objection was that surrounding
vehicle BEHAVIOUR was missing, and an obstacle-avoidance reflex does not answer
it. With it, the sequence a real merge actually follows becomes available --

    ego drifts and signals  ->  mainline driver reads the intent and eases off
                            ->  a gap opens  ->  ego commits

-- and the ego's margin now decides which of those gaps it is willing to take.
That is where B vs C becomes an interaction result rather than an ego-internal
one.

WHAT THE EGO CANNOT SEE. Each vehicle's courtesy is a hidden parameter. The ego
observes behaviour, not intent, so a plan that assumes everyone yields is a
different plan from one that assumes nobody does. We do not add an inference
arm for this -- that would need the negotiation model to exist first, and
committing to it now would be planning on sand -- but the hidden parameter is
what makes the margin have to absorb intent uncertainty.

CALIBRATION. Whether and when mainline drivers open gaps is measurable in exiD:
did a mainline vehicle decelerate BEFORE the merging vehicle entered its lane?
That observation sets both the courtesy distribution and its dependence on the
merging vehicle's remaining distance.

EGO VISIBILITY is the reactive / non-reactive switch. In non-reactive mode the
ego is invisible here: vehicles still follow each other under IDM, they simply
never see it. No recording, therefore no generator and no generator bias. See
scenarios/manifest.yaml.

Planned contents:
    idm.py       week 5   car following, parameters fitted from exiD
    yield.py     week 5   anticipatory gap opening, courtesy per vehicle
    spawn.py     week 5   initial placement across the three lanes
