"""Measured tracking-error margin: how far the plant ends up from the plan.

A quantile of measured deviation, used to inflate the ego footprint during gap
checking. Weeks 6-7; DESIGN_NOTES.md sections 6 and 12.
"""

from .margin import (
    ConstantMargin,
    MarginPolicy,
    MarginProfile,
    MeasuredMargin,
    NoMargin,
    policy_for_arm,
)

__all__ = [
    "MarginPolicy",
    "MarginProfile",
    "NoMargin",
    "ConstantMargin",
    "MeasuredMargin",
    "policy_for_arm",
]
