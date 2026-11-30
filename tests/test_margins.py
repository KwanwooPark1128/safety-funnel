"""The arms' margins: built from the training data, B and C differ only in lon."""
from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
import yaml

from src.funnel.margins import epsilons, margin

REPO = Path(__file__).resolve().parents[1]


def test_the_declared_epsilons_are_all_there():
    assert set(epsilons()) == {0.20, 0.10, 0.05, 0.01}


def test_a_is_zero():
    lon, lat = margin("A").at(np.linspace(0.0, 7.0, 15))
    assert not lon.any() and not lat.any()


@pytest.mark.parametrize("eps", [0.20, 0.10, 0.05, 0.01])
def test_b_and_c_share_the_lateral_margin_and_b_is_constant(eps):
    t = np.linspace(0.0, 7.0, 141)
    b_lon, b_lat = margin("B", eps).at(t)
    c_lon, c_lat = margin("C", eps).at(t)
    np.testing.assert_array_equal(b_lat, c_lat)
    assert np.ptp(b_lon) == 0.0
    # C grows with look-ahead: small now, past B by the end of the horizon.
    assert c_lon[0] == 0.0 and c_lon[-1] > b_lon[-1] > c_lon[20]


def test_smaller_epsilon_means_larger_margins():
    t = np.linspace(0.5, 7.0, 14)
    for arm in ("B", "C"):
        lons = [margin(arm, e).at(t)[0] for e in (0.20, 0.10, 0.05, 0.01)]
        for wide, narrow in zip(lons[1:], lons):
            assert np.all(wide >= narrow)


def test_the_margins_are_built_from_training_recordings_only():
    """The held-out recordings must stay free to test the margin on."""
    pred = yaml.safe_load((REPO / "config" / "prediction_error.yaml").read_text())
    margins = yaml.safe_load((REPO / "config" / "margins.yaml").read_text())
    assert "training" in pred["calibration"]["recordings"]
    assert "training" in margins["sources"]["prediction"]


def test_an_undeclared_epsilon_or_arm_is_refused():
    with pytest.raises(ValueError):
        margin("C", 0.07)
    with pytest.raises(ValueError):
        margin("E")
