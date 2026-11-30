"""How big must the margin be? Own tracking error plus other cars' prediction error.

    r_lon(tau) = q(|ego tracking error, longitudinal|, tau) + q(|prediction error|, tau)
    r_lat(tau) = q(|ego tracking error, lateral|, tau)

at the exceedance levels the design fixed in advance, epsilon in {0.20, 0.10,
0.05, 0.01} (DESIGN.md section 6). The two sources are not assumed
independent: each gets epsilon/2 (union bound), so the sum is exceeded with
probability at most epsilon.

  tracking    one plan followed over its whole horizon (src/funnel/characterise.py)
              from exiD's entry speeds p5/p50/p95, every lane-change rung, the
              p25/p50/p75 speed offsets, noise none/small/large, with the
              steering actuator measured on a car (Costley et al. 2017).

              The other cited setting, Autoware's simulator default (0.27 s lag
              + 0.24 s dead time), is NOT in the table: with it the Stanley
              tracker is unstable at 16-24 m/s for every gain tried (k = 0.25 to
              1.5), so what it would contribute is divergence, not a margin. That
              actuator needs a delay-compensated tracker; recorded as an open
              item, not averaged in.
  prediction  config/prediction_error.yaml: target-lane vehicles, constant
              velocity. The margins use the TRAINING recordings (`calibration`);
              the held-out ones appear only for comparison, and to test the
              margin once its method is frozen.

Writes config/margins.yaml: arms B, C and D at every epsilon (src/funnel/margins.py).

Compared with what real drivers accepted: config/exid_merge.yaml, accepted_gap.

    python tools/margin_budget.py      -> results/margin_budget.md
"""
from __future__ import annotations

import datetime as dt
import os
import sys
from dataclasses import replace
from multiprocessing import Pool
from pathlib import Path

# One planner, one core, as every run (tools/run_batch.py): set before NumPy,
# SciPy or CasADi load OpenBLAS (config/constants.md, section 5b).
os.environ["OPENBLAS_NUM_THREADS"] = os.environ["OMP_NUM_THREADS"] = "1"

import numpy as np  # noqa: E402
import yaml  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from exid_extract import git_head  # noqa: E402

from src.funnel.characterise import track_plan  # noqa: E402
from src.model.params import REFERENCE_CAR  # noqa: E402
from src.planner.candidates import Candidate, CandidateGrid, make_path, make_speed  # noqa: E402
from src.sim.loop import LoopConfig, arm_d_planner  # noqa: E402
from src.road import MergeRoad  # noqa: E402
from src.sim.plant import STEERING_COSTLEY_2017  # noqa: E402
from src.sim.sensor import NOISE_LEVELS  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
TAUS = (1, 2, 3, 4, 5, 6, 7)               # rows of the report table
CAL_TAUS = tuple(0.5 * k for k in range(1, 15))   # the margin's look-ahead grid
EPSILONS = (0.20, 0.10, 0.05, 0.01)
SPEEDS = (14.4, 21.3, 26.5)            # exiD entry speed p5 / p50 / p95
OFFSETS = (-2.7, -0.8, 0.9)            # exiD (ego - leader) speed p25 / p50 / p75
SEEDS = 5
ACTUATORS = {"Costley 2017 (measured)": STEERING_COSTLEY_2017}


def one(args):
    actuator, v, T, dv, noise, seed = args
    road = MergeRoad()
    grid = CandidateGrid()
    p = replace(REFERENCE_CAR, **actuator)
    cand = Candidate(make_path(road, road.through[0], 40.0, road.dropping.d_center, 0.0, 0.0,
                               v * T),
                     make_speed(40.0, v, 0.0, v + dv, grid.horizon))
    dev = track_plan(road, cand.sample(road, dt=0.02, T=grid.horizon), NOISE_LEVELS[noise],
                     seed, p=p)
    idx = [int(np.argmin(np.abs(dev.t - tau))) for tau in CAL_TAUS]
    return np.abs(dev.e_lon[idx]), np.abs(dev.e_lat[idx])


def tracking(actuator: dict, pool: Pool) -> tuple[np.ndarray, np.ndarray]:
    jobs = []
    for noise, level in NOISE_LEVELS.items():
        for seed in (range(1) if level.is_zero else range(SEEDS)):
            for v in SPEEDS:
                for T in CandidateGrid().transition_times:
                    for dv in OFFSETS:
                        jobs.append((actuator, v, T, dv, noise, seed))
    out = pool.map(one, jobs)
    return np.array([o[0] for o in out]), np.array([o[1] for o in out])


def one_d(args):
    """Arm D's own plan from the same start, followed to its end the same way.

    D chooses its lane change itself, so where the grid contributes one plan
    per rung, D contributes the one it would drive."""
    actuator, v, dv, noise, seed = args
    road = MergeRoad()
    p = replace(REFERENCE_CAR, **actuator)
    pl = arm_d_planner(LoopConfig()).plan(
        road, s0=40.0, d0=road.dropping.d_center, v0=v, acc0=0.0, v_ref=v + dv)
    if pl.is_fallback:
        raise RuntimeError(f"arm D found no plan from {v} m/s, offset {dv}")
    dev = track_plan(road, pl.trajectory, NOISE_LEVELS[noise], seed, p=p)
    idx = [int(np.argmin(np.abs(dev.t - tau))) for tau in CAL_TAUS]
    return np.abs(dev.e_lon[idx]), np.abs(dev.e_lat[idx])


def tracking_d(actuator: dict, pool: Pool) -> tuple[np.ndarray, np.ndarray]:
    jobs = [(actuator, v, dv, noise, seed)
            for noise, level in NOISE_LEVELS.items()
            for seed in (range(1) if level.is_zero else range(SEEDS))
            for v in SPEEDS for dv in OFFSETS]
    out = pool.map(one_d, jobs)
    return np.array([o[0] for o in out]), np.array([o[1] for o in out])


def margins(lon_trk: np.ndarray, lat_trk: np.ndarray, cal: dict,
            lon_d: np.ndarray, lat_d: np.ndarray) -> dict:
    """Arms B, C and D at every epsilon, on the 0.5 s look-ahead grid.

    C: at each tau, each source at its 1 - eps/2 quantile, summed (lon) or alone (lat).
    B: the same, but each source pooled over the whole horizon -- one number
       with the same data and the same eps, blind only to look-ahead. Its lat
       is C's: B and C differ in the longitudinal margin and nowhere else.
    D: C's rule with D's own tracking error, its plans followed by the same
       plant and tracker (DESIGN.md section 6: both sides get one). The
       prediction part is the same; the difference between C's and D's
       tracking parts is the model error, in metres.
    tau = 0 is a knot at zero: a plan starts where the car is, and a car's
    position now is not a prediction.
    """
    out = {}
    for eps in EPSILONS:
        q = 100.0 * (1.0 - eps / 2.0)
        key = f"p{q:g}"
        pred_tau = np.asarray(cal["abs_error_quantiles_m"][key], dtype=float)
        trk_lon = np.percentile(lon_trk, q, axis=0)
        c_lon = trk_lon + pred_tau
        lat = np.percentile(lat_trk, q, axis=0)
        trk_pooled = float(np.percentile(lon_trk, q))
        pred_pooled = float(cal["pooled_over_tau"][key])
        d_trk_lon = np.percentile(lon_d, q, axis=0)
        d_lat = np.percentile(lat_d, q, axis=0)

        def r(xs):
            return [0.0] + [round(float(x), 3) for x in xs]

        out[eps] = {
            "C": {"lon": r(c_lon), "lat": r(lat)},
            "B": {"lon": round(trk_pooled + pred_pooled, 3), "lat": r(lat)},
            "D": {"lon": r(d_trk_lon + pred_tau), "lat": r(d_lat)},
            # Each source on its own, for testing each against held-out data.
            "parts": {"tracking_lon": r(trk_lon), "prediction": r(pred_tau),
                      "tracking_lat": r(lat), "tracking_lon_pooled": round(trk_pooled, 3),
                      "prediction_pooled": round(pred_pooled, 3),
                      "tracking_lon_d": r(d_trk_lon), "tracking_lat_d": r(d_lat)},
        }
    return out


def main() -> int:
    pred = yaml.safe_load((REPO / "config" / "prediction_error.yaml").read_text())
    cal = pred["calibration"]
    if [float(t) for t in cal["tau_s"]] != list(CAL_TAUS):
        sys.exit("config/prediction_error.yaml calibration grid differs; rerun exid_prediction.py")
    gaps = yaml.safe_load((REPO / "config" / "exid_merge.yaml").read_text())["accepted_gap"]
    lines = ["# Margin budget: own tracking error + prediction of other cars", "",
             f"- commit: `{git_head()}`",
             "- command: `make margin` (`python tools/margin_budget.py`)",
             f"- seeds: sensor-noise seeds 0-{SEEDS - 1} per noisy level; no scenario seeds",
             "- config: `config/prediction_error.yaml`, `config/exid_merge.yaml`, "
             "`src/model/params.py`", "",
             "Generated by `tools/margin_budget.py`. Metres. Each source is given half the "
             "exceedance budget (union bound), so the total is exceeded with probability "
             "at most epsilon. The arms' margins are built from the TRAINING exiD "
             "recordings and written to `config/margins.yaml`; the held-out columns are "
             "for comparison (and chose the predictor).", ""]

    with Pool(6) as pool:
        track = {name: tracking(act, pool) for name, act in ACTUATORS.items()}
        track_d = {name: tracking_d(act, pool) for name, act in ACTUATORS.items()}
    lon_trk, lat_trk = track[next(iter(ACTUATORS))]
    lon_d, lat_d = track_d[next(iter(ACTUATORS))]
    arms = margins(lon_trk, lat_trk, cal, lon_d, lat_d)

    def held_out(name, tau, eps):
        return pred["error_quantiles_m"][name][f"{tau}s"][f"p{100 - 50 * eps:g}"]

    for eps in EPSILONS:
        q = 100.0 * (1.0 - eps / 2.0)
        lines += [f"## epsilon = {eps} (each source at its {q:g}th percentile)", "",
                  f"Arm B, one constant: **{arms[eps]['B']['lon']:.2f} m** longitudinal "
                  "(both sources pooled over the 7 s horizon), lateral as C.", "",
                  "| tau [s] | tracking lon / lat | prediction CV, training | "
                  "prediction CV / IDM, held-out | **C lon** | **C = B lat** "
                  "| D's tracking lon / lat | **D lon** | **D lat** |",
                  "|---|---|---|---|---|---|---|---|---|"]
        for tau in TAUS:
            i = CAL_TAUS.index(float(tau))
            t_lon = float(np.percentile(lon_trk[:, i], q))
            t_lat = float(np.percentile(lat_trk[:, i], q))
            d_lon = float(np.percentile(lon_d[:, i], q))
            d_lat = float(np.percentile(lat_d[:, i], q))
            cv_cal = cal["abs_error_quantiles_m"][f"p{q:g}"][i]
            lines.append(f"| {tau} | {t_lon:.2f} / {t_lat:.2f} | {cv_cal:.2f} | "
                         f"{held_out('cv', tau, eps):.2f} / {held_out('idm', tau, eps):.2f} | "
                         f"**{arms[eps]['C']['lon'][i + 1]:.2f}** | "
                         f"**{arms[eps]['C']['lat'][i + 1]:.2f}** | "
                         f"{d_lon:.2f} / {d_lat:.2f} | **{arms[eps]['D']['lon'][i + 1]:.2f}** | "
                         f"**{arms[eps]['D']['lat'][i + 1]:.2f}** |")
        lines.append("")

    doc = {
        "generated_by": "tools/margin_budget.py",
        "generated_on": dt.date.today().isoformat(),
        "code_commit": git_head(),
        "rule": "each source at its 1 - eps/2 quantile (union bound); lon = own tracking "
                "+ constant-velocity prediction of other cars, lat = own tracking; "
                "C per look-ahead tau, B pooled over the horizon (lat as C); A is zero; "
                "D as C with arm D's own tracking error",
        "sources": {
            "tracking": "plans followed to their end (src/funnel/characterise.py): exiD entry "
                        "speed p5/p50/p95 x every lane-change rung x speed offset p25/p50/p75 x "
                        f"noise none/small/large ({SEEDS} seeds), steering actuator Costley 2017",
            "tracking_d": "arm D's own plan (src/planner/nlp.py) from each of the same starts, "
                          "followed the same way: entry speed p5/p50/p95 x reference speed "
                          "offset p25/p50/p75 x the same noise levels and seeds",
            "prediction": "config/prediction_error.yaml, calibration: training recordings",
        },
        "tau_s": [0.0] + list(CAL_TAUS),
        "epsilon": {float(e): v for e, v in arms.items()},
    }
    (REPO / "config" / "margins.yaml").write_text(
        "# GENERATED by tools/margin_budget.py -- do not edit.\n"
        + yaml.safe_dump(doc, sort_keys=False))

    lines += ["## What real drivers accepted (exiD, at the crossing, bumper to bumper)", "",
              "| | p5 | p25 | p50 |", "|---|---|---|---|",
              f"| gap to the new leader | {gaps['lead_gap_m']['p5']} | "
              f"{gaps['lead_gap_m']['p25']} | {gaps['lead_gap_m']['p50']} |",
              f"| gap to the new follower | {gaps['rear_gap_m']['p5']} | "
              f"{gaps['rear_gap_m']['p25']} | {gaps['rear_gap_m']['p50']} |", "",
              "Prediction errors are for target-lane vehicles (config/prediction_error.yaml); "
              "tracking from the ego plan tracked to its end.",
              "",
              "Not in the table: Autoware's simulator actuator (0.27 s lag + 0.24 s dead time). "
              "With it the Stanley tracker is unstable at 16-24 m/s for every gain from 0.25 "
              "to 1.5 -- divergence, not a margin. It needs a delay-compensated tracker."]
    out = REPO / "results" / "margin_budget.md"
    out.write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
