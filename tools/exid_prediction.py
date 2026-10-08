"""How far off is a prediction of where a mainline car will be? Measured on exiD.

The margin so far covered only the ego's own tracking error (decimetres). The
gap decision also depends on where the OTHER cars will be, and that is a
prediction. This measures its error on the vehicles a merging car actually has
to predict -- those in the target lane, beside an acceleration lane -- on the
held-out recordings (every fifth, never used by any fit). The margin itself is
built from the same measurement on the TRAINING recordings (`calibration`),
every 0.5 s, so the held-out ones can test it.

Predictors, both along the lane (longitudinal displacement):
  cv    constant velocity from the current speed
  idm   the fitted population IDM (config/idm_params.yaml) behind its current
        leader, the leader itself at constant velocity; v0 by the same rule the
        fit used, from the fitted free-speed log-normal

Error e(tau) = true displacement - predicted, at tau = 1..7 s, from a start every
1 s while the car is in a target-lane lanelet and its track lasts 7 s more.

Literature for scale (RMSE, not quantiles; different data):
  Deo & Trivedi, CVPRW 2018, NGSIM US-101/I-80, 1..5 s
      constant velocity  0.73 1.78 3.13 4.78 6.68 m
      CS-LSTM            0.61 1.27 2.09 3.10 4.37 m
  Bhattacharyya et al., arXiv:2005.02597 (2020), highD, position RMSE at 5 s
      constant speed 2.42 m, their online-fitted IDM 8.02 m, default IDM 18.30 m

    python tools/exid_prediction.py --root /path/to/exiD   -> config/prediction_error.yaml
"""
from __future__ import annotations

import argparse
import datetime as dt
import os
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import yaml
from scipy.stats import norm

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

from exid_extract import Rows, git_head, is_held_out, load, read_map  # noqa: E402
from src.traffic.calibrate import simulate_follower  # noqa: E402
from src.traffic.idm import IDMParams  # noqa: E402

REPO = HERE.parent
TAUS = (1, 2, 3, 4, 5, 6, 7)
# The margin's look-ahead grid: every 0.5 s to the 7 s horizon.
CAL_TAUS = tuple(0.5 * k for k in range(1, 15))
STRIDE_S = 1.0
# 97.5 and 99.5 so a margin can give each of two error sources half of an
# exceedance budget of 0.05 or 0.01 (union bound, tools/margin_budget.py).
QS = (50, 80, 90, 95, 97.5, 99, 99.5)

LITERATURE = {
    "deo_trivedi_2018": {
        "source": "Deo & Trivedi, Convolutional Social Pooling for Vehicle Trajectory "
                  "Prediction, CVPR Workshops 2018 (arXiv:1805.06771), Table 1",
        "data": "NGSIM US-101 and I-80, mild to congested traffic",
        "metric": "RMSE of x-y position [m] at 1-5 s",
        "constant_velocity": [0.73, 1.78, 3.13, 4.78, 6.68],
        "cs_lstm": [0.61, 1.27, 2.09, 3.10, 4.37],
    },
    "bhattacharyya_2020": {
        "source": "Bhattacharyya, Senanayake, Brown & Kochenderfer, Online Parameter "
                  "Estimation for Human Driver Behavior Prediction, arXiv:2005.02597 (2020), "
                  "Table I",
        "data": "highD, 15 scenarios x 20 vehicles",
        "metric": "position RMSE [m] at 5 s",
        "constant_speed": 2.42, "idm_online": 8.02, "idm_default": 18.30,
    },
}


def target_lanelets(root: Path, location: int) -> set[int]:
    """Mainline lanelets that border an acceleration lane: where merges land."""
    import xml.etree.ElementTree as ET
    import glob
    osm = glob.glob(str(root / "maps" / "lanelet2" / f"{location}_*" / "*.osm"))[0]
    mp = read_map(root, location)
    xml = ET.parse(osm).getroot()
    right_of, left_of = {}, {}
    for rel in xml.findall("relation"):
        mem = {m.get("role"): int(m.get("ref")) for m in rel.findall("member")
               if m.get("type") == "way"}
        if "left" in mem:
            left_of[int(rel.get("id"))] = mem["left"]
            right_of[int(rel.get("id"))] = mem["right"]
    accel_left = {left_of[a] for a in mp["accel"]}
    return {lid for lid, k in mp["kind"].items()
            if k == "mainline" and right_of.get(lid) in accel_left}


def v0_for(v_now: float, log_mean: float, log_std: float) -> float:
    """Median of the fitted free-speed log-normal above the current speed."""
    F = norm.cdf((np.log(max(v_now, 0.1)) - log_mean) / log_std)
    return float(np.exp(log_mean + log_std * norm.ppf(0.5 * (1.0 + F))))


def process(args) -> dict:
    root, rec, pop = args
    c, meta = load(root, rec)
    fps = meta["fps"]
    targets = target_lanelets(root, meta["location"])
    rows = Rows(c["trackId"], c["frame"])
    tid = c["trackId"]
    horizon = int(round(max(TAUS) * fps))
    step = int(round(STRIDE_S * fps))
    idm_dt = 0.2
    sub = int(round(idm_dt * fps))

    err = {"cv": {t: [] for t in TAUS}, "idm": {t: [] for t in TAUS}}
    n_starts = 0
    for veh, r0 in rows.start.items():
        r1 = rows.end[veh]
        for i in range(r0, r1 - horizon + 1, step):
            if int(c["laneletId"][i]) not in targets:
                continue
            v_now = float(c["lonVelocity"][i])
            if not np.isfinite(v_now) or v_now < 1.0:
                continue
            n_starts += 1
            d0 = float(c["traveledDistance"][i])
            true = {t: float(c["traveledDistance"][i + int(round(t * fps))]) - d0 for t in TAUS}

            for t in TAUS:
                err["cv"][t].append(true[t] - v_now * t)

            # IDM behind the current leader, the leader at constant velocity.
            p = IDMParams(v0=v0_for(v_now, pop["v0_log_mean"], pop["v0_log_std"]),
                          T=pop["T"], s0=pop["s0"], a=pop["a"], b=pop["b"])
            n = int(round(max(TAUS) / idm_dt)) + 1
            lead = int(c["leadId"][i])
            j = rows.row(lead, int(c["frame"][i])) if lead >= 0 else None
            if j is not None and np.isfinite(c["leadDHW"][i]) and c["leadDHW"][i] > 0:
                v_lead = float(c["lonVelocity"][j])
                lead_pos = float(c["leadDHW"][i]) + v_lead * idm_dt * np.arange(n)
                lead_v = np.full(n, v_lead)
            else:
                lead_pos = np.full(n, 1e9)
                lead_v = np.full(n, v_now)
            pos, _ = simulate_follower(idm_dt, lead_pos, lead_v, 0.0, v_now, p)
            for t in TAUS:
                err["idm"][t].append(true[t] - float(pos[int(round(t / idm_dt))]))
    return {"rec": rec, "err": err, "n_starts": n_starts}


def process_cv(args) -> dict:
    """Constant-velocity error at CAL_TAUS from the same starts as `process`.

    For the margin (src/funnel/margins.py): calibrated on the TRAINING
    recordings, so the held-out ones stay free to test it on.
    """
    root, rec = args
    c, meta = load(root, rec)
    fps = meta["fps"]
    targets = target_lanelets(root, meta["location"])
    rows = Rows(c["trackId"], c["frame"])
    horizon = int(round(max(CAL_TAUS) * fps))
    step = int(round(STRIDE_S * fps))
    err = {t: [] for t in CAL_TAUS}
    for veh, r0 in rows.start.items():
        for i in range(r0, rows.end[veh] - horizon + 1, step):
            if int(c["laneletId"][i]) not in targets:
                continue
            v_now = float(c["lonVelocity"][i])
            if not np.isfinite(v_now) or v_now < 1.0:
                continue
            d0 = float(c["traveledDistance"][i])
            for t in CAL_TAUS:
                # At 25 fps half a second is 12.5 frames: predict over the time
                # that actually elapsed, not the nominal tau (that mismatch alone
                # is v * 0.02 s, ~0.5 m).
                k = int(round(t * fps))
                err[t].append(float(c["traveledDistance"][i + k]) - d0 - v_now * k / fps)
    return {"rec": rec, "err": err}


def summarise(e: list[float]) -> dict:
    a = np.abs(np.asarray(e))
    out = {f"p{q}": round(float(np.percentile(a, q)), 2) for q in QS}
    out["rmse"] = round(float(np.sqrt(np.mean(np.square(e)))), 2)
    out["bias"] = round(float(np.mean(e)), 2)
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--root", default=os.environ.get("EXID_ROOT"))
    ap.add_argument("--workers", type=int, default=6)
    a = ap.parse_args()
    if not a.root:
        sys.exit("give --root or set EXID_ROOT")
    root = Path(a.root)

    idm = yaml.safe_load((REPO / "config" / "idm_params.yaml").read_text())
    pop = {"T": idm["population_median"]["T"], "a": idm["population_median"]["a"],
           "b": idm["population_median"]["b"], "s0": idm["population_median"]["s0"],
           "v0_log_mean": idm["distribution"]["v0"]["log_mean"],
           "v0_log_std": idm["distribution"]["v0"]["log_std"]}

    every = sorted(int(p.name[:2]) for p in (root / "data").glob("*_tracks.csv"))
    recs = [r for r in every if is_held_out(r)]
    training = [r for r in every if not is_held_out(r)]
    with Pool(a.workers) as pool:
        res = pool.map(process, [(root, r, pop) for r in recs])
        cal = pool.map(process_cv, [(root, r) for r in training])

    # The margin's calibration: constant velocity on the training recordings,
    # every 0.5 s, and pooled over the whole horizon (arm B's one number).
    cal_abs = {t: np.abs([x for r in cal for x in r["err"][t]]) for t in CAL_TAUS}
    pooled = np.concatenate([cal_abs[t] for t in CAL_TAUS])
    calibration = {
        "recordings": "training: every recording that is not held out",
        "n_recordings": len(training),
        "starts": len(cal_abs[CAL_TAUS[0]]),
        "predictor": "cv",
        "tau_s": list(CAL_TAUS),
        "abs_error_quantiles_m": {f"p{q:g}": [round(float(np.percentile(cal_abs[t], q)), 3)
                                              for t in CAL_TAUS] for q in QS},
        "pooled_over_tau": {f"p{q:g}": round(float(np.percentile(pooled, q)), 3) for q in QS},
    }

    n_starts = sum(r["n_starts"] for r in res)
    table = {}
    for name in ("cv", "idm"):
        table[name] = {f"{t}s": summarise([x for r in res for x in r["err"][name][t]])
                       for t in TAUS}
    out = {
        "generated_by": "tools/exid_prediction.py",
        "generated_on": dt.date.today().isoformat(),
        "code_commit": git_head(),
        "what": "longitudinal displacement error |true - predicted| [m] of target-lane "
                "vehicles (mainline lanelets bordering an acceleration lane). "
                "error_quantiles_m: held-out recordings (choosing the predictor, testing "
                "the margin); calibration: training recordings (building the margin)",
        "starts": n_starts,
        "held_out_recordings": recs,
        "predictors": {
            "cv": "constant velocity from the current speed",
            "idm": "population IDM (config/idm_params.yaml) behind the current leader; "
                   "leader at constant velocity; v0 = median free speed above the current "
                   "speed",
        },
        "error_quantiles_m": table,
        "calibration": calibration,
        "literature": LITERATURE,
        "note": "quantiles are of |error|; rmse and bias of the signed error. The "
                "literature reports RMSE of 2-D position on other roads and is here "
                "for scale only.",
    }
    header = ("# GENERATED by tools/exid_prediction.py from the exiD release -- do not edit.\n"
              "# Summary statistics only (dataset licence: no redistribution of tracks).\n")
    (REPO / "config" / "prediction_error.yaml").write_text(
        header + yaml.safe_dump(out, sort_keys=False, allow_unicode=True))
    for name in ("cv", "idm"):
        print(name, {k: (v["p50"], v["p95"], v["rmse"]) for k, v in table[name].items()})
    print(f"{n_starts} starts; wrote config/prediction_error.yaml")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
