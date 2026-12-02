"""tools/margin_exceedance.py (S5): the arithmetic of the test, and that a
trajectory is measured on the margin's grid. Only design seeds here: the
hold-out seeds 7000-7059 are for the one S5 run."""
from __future__ import annotations

import importlib.util
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]


def _tool():
    spec = importlib.util.spec_from_file_location("margin_exceedance",
                                                  REPO / "tools" / "margin_exceedance.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_exceedance_counts_errors_above_the_bound_per_tau():
    me = _tool()
    errors = np.array([[0.1, -3.0], [0.5, 1.0], [-0.2, 2.5], [0.05, 0.5]])
    np.testing.assert_allclose(me.exceedance(errors, [0.15, 2.0]), [0.5, 0.5])
    np.testing.assert_allclose(me.exceedance(errors, 1.0), [0.0, 0.5])


def test_the_interval_brackets_the_share_and_the_verdict_takes_the_worst_tau():
    me = _tool()
    lo, hi = me.interval(1, 60)
    assert lo < 1 / 60 < hi and hi < 0.1
    assert me.interval(0, 60)[0] == 0.0
    assert me.verdict(np.array([0.01, 0.05]), np.array([0.02, 0.0]), 0.05)
    assert not me.verdict(np.array([0.01, 0.06]), np.array([0.02, 0.0]), 0.05)
    assert not me.verdict(np.array([0.01, 0.02]), np.array([0.07, 0.0]), 0.05)


@pytest.mark.parametrize("arm", ["C", "D"])
def test_a_trajectory_is_measured_on_the_margins_grid(arm):
    me = _tool()
    out = me.tracking_errors((0, arm, "large"))
    assert out is not None
    lon, lat = out
    assert lon.shape == lat.shape == (len(me.CAL_TAUS),)
    assert np.all(np.isfinite(lon)) and np.all(lon >= 0.0) and np.all(lat >= 0.0)


def test_it_runs_once_and_only_with_the_data(tmp_path):
    me = _tool()
    with pytest.raises(SystemExit, match="EXID_ROOT|--root"):
        me.main(["--root", ""])
    done = tmp_path / "s5.md"
    done.write_text("already run")
    with pytest.raises(SystemExit, match="run once"):
        me.main(["--root", str(tmp_path), "--out", str(done)])


def test_the_report_is_written_from_synthetic_errors():
    """Every branch of the report, before the one real run: all eps, both arms,
    B pooled, and the S5 line -- on made-up errors, so nothing is peeked at."""
    import yaml
    me = _tool()
    margins = yaml.safe_load((REPO / "config" / "margins.yaml").read_text())
    rng = np.random.default_rng(0)
    n_tau = len(me.CAL_TAUS)
    pred = np.abs(rng.normal(0.0, 2.0, (400, n_tau)))
    trk = {arm: (np.abs(rng.normal(0.0, 0.2, (60, n_tau))), np.abs(rng.normal(0.0, 0.1, (60, n_tau))), 0)
           for arm in ("C", "D")}
    text = me.report(["--root", "x"], margins, pred, [4, 9], trk)
    assert text.count("## eps = ") == len(margins["epsilon"]) and "(judged)" in text
    assert "B (one constant" in text and ("S5 (arm C, eps = 0.05): PASS" in text
                                          or "S5 (arm C, eps = 0.05): FAIL" in text)
