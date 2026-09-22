"""Unit test #2 -- SE(2) constant-twist drift, Euler vs the exact exponential map.

Week 1-2 gate (design doc v6.0; DESIGN_NOTES.md).

Two layers:
  1. Properties that are provable from the geometry, checked unconditionally.
     Euler chords every arc from the outside, so its vertices sit on a circle of
     radius (v h / 2) / sin(omega h / 2) > v / omega. We check the closed form
     against the simulated polygon, and that the drift is first order in h.
  2. The lecture's reported ~0.84 m figure, checked only once the twist it was
     produced with is filled into config/lecture_targets.yaml. Until then the
     test SKIPS with a reason -- it never silently passes.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
import yaml

from src.model.se2 import (
    euler_drift,
    euler_radius_inflation,
    se2_euler,
    se2_exact,
)

TARGETS = Path(__file__).resolve().parents[1] / "config" / "lecture_targets.yaml"


@pytest.fixture(scope="module")
def targets():
    return yaml.safe_load(TARGETS.read_text(encoding="utf-8"))


# --------------------------------------------------------------------------- #
# Layer 1: provable properties
# --------------------------------------------------------------------------- #
def test_exact_reduces_to_straight_line_at_zero_yaw_rate():
    p, theta = se2_exact([0.0, 0.0], 0.3, v=12.0, omega=0.0, t=1.5)
    expected = 12.0 * 1.5 * np.array([np.cos(0.3), np.sin(0.3)])
    assert p == pytest.approx(expected, abs=1e-12)
    assert theta == pytest.approx(0.3)


def test_exact_closes_the_circle():
    """A full revolution must return to the start, exactly."""
    v, omega = 10.0, 0.75
    p, theta = se2_exact([0.0, 0.0], 0.0, v, omega, t=2 * np.pi / omega)
    assert p == pytest.approx([0.0, 0.0], abs=1e-9)
    assert theta == pytest.approx(2 * np.pi)


def test_euler_polygon_matches_closed_form_radius():
    """The simulated Euler vertices lie on the circle the closed form predicts."""
    v, omega, h = 10.0, 0.75, 0.1

    pts = [np.zeros(2)]
    p, theta = np.zeros(2), 0.0
    for _ in range(3):
        p = p + h * v * np.array([np.cos(theta), np.sin(theta)])
        theta += h * omega
        pts.append(p.copy())

    # circumradius of the first three vertices
    a, b, c = pts[0], pts[1], pts[2]
    ab, bc, ca_ = np.linalg.norm(a - b), np.linalg.norm(b - c), np.linalg.norm(c - a)
    # 2-D scalar cross product; np.cross dropped 2-vector support in numpy 2.0
    u, w = b - a, c - a
    area = abs(u[0] * w[1] - u[1] * w[0]) / 2.0
    circumradius = ab * bc * ca_ / (4.0 * area)

    predicted = v / omega + euler_radius_inflation(v, omega, h)
    assert circumradius == pytest.approx(predicted, rel=1e-10)


def test_euler_drifts_outward():
    """Sign matters: Euler's arc is too wide, never too tight."""
    assert euler_radius_inflation(v=10.0, omega=0.75, h=0.1) > 0


def test_euler_drift_is_first_order_in_h():
    v, omega, t_end = 10.0, 0.75, 2.0
    steps = [0.2, 0.1, 0.05, 0.025]
    errs = np.array([euler_drift(v, omega, t_end, h) for h in steps])

    assert np.all(np.diff(errs) < 0)
    slope = np.polyfit(np.log(steps), np.log(errs), 1)[0]
    assert slope == pytest.approx(1.0, abs=0.1), f"measured order {slope:.3f}"


def test_euler_and_exact_agree_as_h_shrinks():
    v, omega, t_end = 10.0, 0.75, 2.0
    p_e, th_e = se2_euler([0.0, 0.0], 0.0, v, omega, t_end, 1e-4)
    p_x, th_x = se2_exact([0.0, 0.0], 0.0, v, omega, t_end)
    assert p_e == pytest.approx(p_x, abs=1e-3)
    assert th_e == pytest.approx(th_x, abs=1e-12)


# --------------------------------------------------------------------------- #
# Layer 2: the lecture's reported number
# --------------------------------------------------------------------------- #
def test_reproduces_lecture_drift(targets):
    cfg = targets["se2_drift"]
    missing = [k for k in ("v", "omega", "t_end", "h") if cfg.get(k) is None]
    if missing:
        pytest.skip(
            "config/lecture_targets.yaml: se2_drift "
            f"{missing} not filled in yet -- read the twist and step size off "
            "Lecture 2/3 (slide ~78). Target drift is recorded as "
            f"{cfg['expected_drift_m']} m."
        )

    drift = euler_drift(cfg["v"], cfg["omega"], cfg["t_end"], cfg["h"])
    assert drift == pytest.approx(cfg["expected_drift_m"], abs=cfg["tol_m"]), (
        f"drift {drift:.4f} m vs lecture {cfg['expected_drift_m']} m"
    )
