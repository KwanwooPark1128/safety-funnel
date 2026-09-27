"""Trajectory tracker: plan -> steering and acceleration. Stanley + PI at 50 Hz.

Shared unchanged by every arm. DESIGN_NOTES.md sections 3 and 7.
"""
from .reference import Reference
from .speed import SpeedController, SpeedGains
from .stanley import LateralOutput, StanleyGains, stanley

__all__ = ["Reference", "SpeedController", "SpeedGains", "LateralOutput", "StanleyGains",
           "stanley"]
