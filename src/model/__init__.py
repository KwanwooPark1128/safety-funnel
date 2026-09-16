"""Vehicle models. One CasADi expression graph each; everything else derives."""

from .base import INTEGRATOR_ORDERS, VehicleModel
from .dynamic_bicycle import DynamicBicycle
from .kinematic_bicycle import KinematicBicycle
from .params import REFERENCE_CAR, VehicleParams
from .point_mass import PointMass

__all__ = [
    "INTEGRATOR_ORDERS",
    "VehicleModel",
    "PointMass",
    "KinematicBicycle",
    "DynamicBicycle",
    "VehicleParams",
    "REFERENCE_CAR",
    "build_all",
]


def build_all(params=REFERENCE_CAR):
    """The three models of the experiment (design doc v2.0 Section 2.2)."""
    return {
        "point_mass": PointMass(params),
        "kinematic_bicycle": KinematicBicycle(params),
        "dynamic_bicycle": DynamicBicycle(params),
    }
