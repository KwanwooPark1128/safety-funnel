"""Prediction of mainline vehicles: constant velocity.

Chosen by measurement, not by preference: on held-out exiD it beats the fitted
IDM at every horizon (config/prediction_error.yaml). Its measured error enters
the margin (tools/margin_budget.py). The ego never uses the traffic's own
parameters, so there is no perfect-information shortcut. Week 6;
DESIGN_NOTES.md sections 6, 8 and 12.
"""
