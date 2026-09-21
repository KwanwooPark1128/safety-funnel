"""Metrics, fault attribution and analysis. Design doc v6.0 Sections 4 and 5.

SAFETY is judged ego-at-fault only. In non-reactive mode traffic can drive into
the ego because it cannot see it; those collisions are logged and excluded from
the primary metric. RSS longitudinal is the single rule -- lateral RSS, proper
response and counterfactual avoidability are all cut.

PROGRESS is a three-way outcome, which a lane drop makes unambiguous:
merged / stopped at the lane end / collided.

INTERACTION IS A RESULT, NOT A SETTING. The claim that this project accounts for
surrounding-vehicle behaviour has to be visible in a table, not argued in prose.
Per arm, report:

    - total deceleration the ego INDUCED in mainline traffic
    - gaps taken that a driver opened, versus gaps that were already there
    - negotiation success rate: signalled intent followed by an opened gap
    - gap sizes accepted and rejected, against the sizes available

The margin decides which gaps the ego accepts, so these numbers are where B and
C actually differ in their treatment of other vehicles.

FOUR INTERACTION REGIMES. One scenario, stratified by what the traffic does, so
results are reported per regime rather than averaged into a single number that
hides the cases that matter:

    cooperative     someone opens a gap
    uncooperative   nobody yields; a natural gap must be found
    dense           force in or stop
    sparse          easy

STATISTICS. Paired by seed, Wilcoxon signed-rank on per-scenario violation
frame counts. Discordant-pair counts are reported alongside every p-value --
ties are dropped by the test, so the effective n can be far below 300. Primary
judgements are the three pre-declared pairs (A-B, B-C, C-D) with Holm
correction; everything else is exploratory and labelled as such.

Planned contents:
    rss.py          week 9   longitudinal safety distance and at-fault attribution
    outcomes.py     week 9   the three-way merge outcome and the regimes
    interaction.py  week 10  induced behaviour and negotiation statistics
    stats.py        week 12  paired tests, Holm correction, effect sizes
    figures.py      week 12  the report's plots
