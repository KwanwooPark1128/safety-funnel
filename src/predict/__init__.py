"""Closed loop, plant, and batch runner.

    predict (10 Hz) -> plan (10 Hz) -> LATENCY -> track (50 Hz) -> plant (200 Hz)
         ^                                                              |
         +--------------- new state, every 0.1 s -----------------------+

The loop must return the lateral slope and curvature, not just d
(tests/test_search.py). Weeks 3-4; DESIGN_NOTES.md sections 7 and 12.
"""

from .rollout import rollout_constant_velocity

__all__ = ["rollout_constant_velocity"]

