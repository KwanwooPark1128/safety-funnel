"""S5: does the measured margin hold on data it was not fitted on? Run once, after the freeze.

The margin (config/margins.yaml, tools/margin_budget.py) adds two sources, each
at its 1 - eps/2 quantile, so that by the union bound the whole is exceeded
with probability at most eps. Each source is tested on its own held-out data,
against its own part of the margin (`parts` in config/margins.yaml):

  prediction  constant-velocity error of target-lane cars on the exiD
              recordings held out of every fit (every fifth; exid_extract.py,
              is_held_out), measured exactly as the margin's calibration
              measured the training ones (exid_prediction.py, process_cv)
  tracking    the margin hold-out, seeds 7000-7059 (scenarios/manifest.yaml):
              for each, the scene generator draws an exiD start; the arm's own
              planner plans from it without traffic (C the grid, D the NLP);
              the plant follows the plan with sensor noise `large`, seeded by
              the seed, and |error| is read on the margin's look-ahead grid

Declared before running (DESIGN.md section 9.4, S5 "margin exceedance <= 5% on
the hold-out trajectories"): at each look-ahead tau the longitudinal
exceedance is bounded by tracking + prediction exceedance (union bound) and
the lateral one is the tracking exceedance; S5 passes at eps 0.05 if the
worst tau stays at or below 5% on both. 95% Clopper-Pearson intervals are
given; with 60 trajectories one exceedance is 1.7%. B's one constant is
tested the same way, pooled over tau. Every eps of the margin is reported.

    python tools/margin_exceedance.py --root /path/to/exiD [--workers N]
        [--out results/<date>-s5-margin-exceedance.md]
"""
from __future__ import annotations

import argparse
import os
import platform
import shlex
import subprocess
import sys
from multiprocessing import Pool
from pathlib import Path

# One planner, one core, as every run (tools/run_batch.py).
os.environ["OPENBLAS_NUM_THREADS"] = os.environ["OMP_NUM_THREADS"] = "1"

import casadi  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from scipy.stats import beta  # noqa: E402

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(HERE))

from src.funnel.characterise import track_plan  # noqa: E402
from src.planner.search import plan as grid_plan  # noqa: E402
from src.road import MergeRoad  # noqa: E402
from src.sim.batch import split_of  # noqa: E402
from src.sim.loop import LoopConfig, arm_d_planner  # noqa: E402
from src.sim.scene import generate  # noqa: E402
from src.sim.sensor import NOISE_LEVELS  # noqa: E402

CAL_TAUS = tuple(0.5 * k for k in range(1, 15))   # the margin's look-ahead grid (tau > 0)
HOLDOUT = tuple(range(7000, 7060))
JUDGED_EPS = 0.05


def exceedance(errors: np.ndarray, bound) -> np.ndarray:
    """Share of |error| above the bound, per column (tau); `bound` per column or one number."""
    e = np.abs(np.asarray(errors, dtype=float))
    return np.mean(e > np.asarray(bound, dtype=float), axis=0)


def interval(k: int, n: int) -> tuple[float, float]:
    """95% Clopper-Pearson interval of k exceedances out of n."""
    lo = 0.0 if k == 0 else float(beta.ppf(0.025, k, n - k + 1))
    hi = 1.0 if k == n else float(beta.ppf(0.975, k + 1, n - k))
    return lo, hi


def verdict(lon_bound_by_tau: np.ndarray, lat_by_tau: np.ndarray, eps: float) -> bool:
    """S5 at this eps: the worst tau, longitudinal (tracking + prediction) and lateral."""
    return bool(np.max(lon_bound_by_tau) <= eps and np.max(lat_by_tau) <= eps)


def tracking_errors(job: tuple) -> tuple[np.ndarray, np.ndarray] | None:
    """One hold-out trajectory: (|e_lon|, |e_lat|) on CAL_TAUS, or None if the
    arm's planner found no plan from this start (it then falls back)."""
    seed, arm, noise = job
    road = MergeRoad()
    st = generate(seed, road).start
    kw = dict(s0=st.s0, d0=st.d0, v0=st.v0, acc0=0.0, v_ref=st.v_ref)
    pl = arm_d_planner(LoopConfig()).plan(road, **kw) if arm == "D" else grid_plan(road, **kw)
    if pl.is_fallback:
        return None
    dev = track_plan(road, pl.trajectory, NOISE_LEVELS[noise], seed)
    idx = [int(np.argmin(np.abs(dev.t - tau))) for tau in CAL_TAUS]
    return np.abs(dev.e_lon[idx]), np.abs(dev.e_lat[idx])


def prediction_errors(root: Path, workers: int) -> tuple[np.ndarray, list[int]]:
    """|CV error| on CAL_TAUS, every start of every held-out exiD recording."""
    from exid_extract import is_held_out
    from exid_prediction import process_cv
    recs = sorted(r for r in (int(p.name[:2]) for p in (root / "data").glob("*_tracks.csv"))
                  if is_held_out(r))
    if not recs:
        sys.exit(f"no held-out exiD recordings under {root / 'data'}")
    with Pool(workers) as pool:
        res = pool.map(process_cv, [(root, r) for r in recs])
    return np.abs(np.array([[e for r in res for e in r["err"][t]] for t in CAL_TAUS]).T), recs


def _git(*a: str) -> str:
    return subprocess.run(["git", *a], cwd=REPO, capture_output=True, text=True).stdout.strip()


def report(argv, margins: dict, pred: np.ndarray, recs: list[int], trk: dict) -> str:
    dirty = bool(_git("status", "--porcelain", "--untracked-files=no"))
    L = ["# S5: margin exceedance on held-out data", "",
         f"- commit: `{_git('rev-parse', 'HEAD')}`{' (UNCOMMITTED CHANGES: not reportable)' if dirty else ''}",
         f"- command: `python tools/margin_exceedance.py {shlex.join(argv)}`",
         f"- seeds: margin hold-out {HOLDOUT[0]}-{HOLDOUT[-1]} ({len(HOLDOUT)} trajectories per arm, "
         "sensor noise `large`)",
         f"- exiD held-out recordings: {recs} ({pred.shape[0]} prediction starts)",
         f"- margins: `config/margins.yaml` (code_commit {margins.get('code_commit')})",
         f"- machine: {platform.platform()}; python {platform.python_version()}, numpy "
         f"{np.__version__}, casadi {casadi.__version__} (pinned: numpy 2.5.3, casadi 3.8.0)", "",
         "Run once, after the freeze (DESIGN.md section 9.3). Exceedance in % of samples; "
         "brackets are 95% Clopper-Pearson intervals.", ""]
    for arm in ("C", "D"):
        lon_t, lat_t, n_fb = trk[arm]
        L.append(f"Arm {arm}: {lon_t.shape[0]} trajectories, {n_fb} starts where the planner "
                 "found no plan (left out).")
    taus = np.array(CAL_TAUS)
    for eps in sorted(margins["epsilon"], reverse=True):
        parts = margins["epsilon"][eps]["parts"]
        pred_ex = exceedance(pred, parts["prediction"][1:])
        L += ["", f"## eps = {eps}" + ("  (judged)" if float(eps) == JUDGED_EPS else ""), "",
              "| tau [s] | prediction | C tracking lon | C lon bound | C tracking lat | "
              "D tracking lon | D lon bound | D tracking lat |", "|---|---|---|---|---|---|---|---|"]
        res = {}
        for arm, lon_key, lat_key in (("C", "tracking_lon", "tracking_lat"),
                                      ("D", "tracking_lon_d", "tracking_lat_d")):
            lon_t, lat_t, _ = trk[arm]
            lon_ex = exceedance(lon_t, parts[lon_key][1:])
            lat_ex = exceedance(lat_t, parts[lat_key][1:])
            res[arm] = (lon_ex, lon_ex + pred_ex, lat_ex, lon_t.shape[0])
        for i, tau in enumerate(taus):
            def pct(x, n):
                k = int(round(x * n))
                lo, hi = interval(k, n)
                return f"{100 * x:.1f} [{100 * lo:.1f}, {100 * hi:.1f}]"
            row = [f"{tau:.1f}", pct(pred_ex[i], pred.shape[0])]
            for arm in ("C", "D"):
                lon_ex, bound, lat_ex, n = res[arm]
                row += [pct(lon_ex[i], n), f"{100 * bound[i]:.1f}", pct(lat_ex[i], n)]
            L.append("| " + " | ".join(row) + " |")
        for arm in ("C", "D"):
            lon_ex, bound, lat_ex, _ = res[arm]
            ok = verdict(bound, lat_ex, float(eps))
            L.append(f"\n{arm}: worst longitudinal bound {100 * bound.max():.1f}% at tau "
                     f"{taus[int(np.argmax(bound))]:.1f} s, worst lateral {100 * lat_ex.max():.1f}% "
                     f"-> {'within' if ok else 'ABOVE'} eps = {100 * float(eps):g}%")
        lon_t = trk["C"][0]
        b_trk = float(np.mean(lon_t > parts["tracking_lon_pooled"]))
        b_pred = float(np.mean(pred > parts["prediction_pooled"]))
        L.append(f"B (one constant, pooled over tau): tracking {100 * b_trk:.1f}% + prediction "
                 f"{100 * b_pred:.1f}% = {100 * (b_trk + b_pred):.1f}%")
    parts = margins["epsilon"][JUDGED_EPS]["parts"]
    pred_ex = exceedance(pred, parts["prediction"][1:])
    lon_ex = exceedance(trk["C"][0], parts["tracking_lon"][1:])
    lat_ex = exceedance(trk["C"][1], parts["tracking_lat"][1:])
    s5 = verdict(lon_ex + pred_ex, lat_ex, JUDGED_EPS)
    L += ["", f"**S5 (arm C, eps = {JUDGED_EPS}): {'PASS' if s5 else 'FAIL'}.**", ""]
    return "\n".join(L) + "\n"


def main(argv: list[str] | None = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--root", default=os.environ.get("EXID_ROOT"), help="the exiD dataset root")
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument("--out", default=None, help="write the report here (default: print)")
    a = ap.parse_args(argv)
    if not a.root:
        sys.exit("give --root or set EXID_ROOT")
    if a.out and Path(a.out).exists():
        sys.exit(f"{a.out} exists: S5 is run once; not overwriting it")
    if {split_of(s) for s in HOLDOUT} != {"funnel_holdout"}:
        sys.exit("seeds 7000-7059 are not the margin hold-out in scenarios/manifest.yaml")
    frozen = yaml.safe_load((REPO / "config" / "frozen_v1.yaml").read_text())
    if not frozen.get("frozen"):
        sys.exit("S5 runs after the freeze (config/frozen_v1.yaml)")
    margins = yaml.safe_load((REPO / "config" / "margins.yaml").read_text())

    pred, recs = prediction_errors(Path(a.root), a.workers)
    trk = {}
    with Pool(a.workers) as pool:
        for arm in ("C", "D"):
            out = pool.map(tracking_errors, [(s, arm, "large") for s in HOLDOUT])
            kept = [o for o in out if o is not None]
            trk[arm] = (np.array([o[0] for o in kept]), np.array([o[1] for o in kept]),
                        len(out) - len(kept))
    text = report(argv, margins, pred, recs, trk)
    if a.out:
        Path(a.out).write_text(text)
        print(f"wrote {a.out}")
    else:
        print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
