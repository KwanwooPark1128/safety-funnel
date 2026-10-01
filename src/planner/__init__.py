"""Planners. Four arms differing ONLY in planning model and margin:

    A   point mass, no margin              lower bound
    B   point mass, one constant margin    cheap baseline
    C   point mass, measured margin        our proposal
    D   kinematic bicycle NLP (IPOPT)      higher-fidelity upper bound

All expose plan(...) -> Plan and carry diagnostics on every call.
DESIGN_NOTES.md sections 2, 3, 5 and 12.
"""
from .gap import (
    GapClearance,
    PairwiseClearance,
    check_directional_clearance,
    check_gap_clearance,
    check_pairwise_clearance,
)

__all__ = [
    "GapClearance",
    "PairwiseClearance",
    "check_gap_clearance",
    "check_pairwise_clearance",
    "check_directional_clearance",
]
