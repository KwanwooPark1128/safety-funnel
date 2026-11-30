"""exiD -> what a merging driver meets, and how close real drivers cut it.

Writes config/exid_scenes.yaml, summary statistics only (the licence forbids
anything the tracks could be recovered from):

  entry      the moment a merging car first appears near the start of an
             acceleration lane that ends: its speed, and the target-lane
             vehicle just ahead of it and just behind it (gap, speed
             difference), with their rank correlations -- what the scene
             generator draws the ego's neighbours from (src/sim/scene.py)
  following  consecutive vehicles in one mainline lane, sampled at 1 Hz: gap,
             speed difference and speed, for the target lane (the one merges
             enter) and for the other lanes -- how the rest of each lane is built
  rss_human  the same RSS quantity the judge applies to the ego (src/eval/rss.py,
             config/rss.yaml), measured on real drivers: at every crossing into
             the target lane, how far inside the follower's and the leader's
             safe distance the merging car was; and the same for following.
             The judge calls the ego at fault only where it is less safe than
             95% of these.

Fitted on the TRAINING recordings; the held-out ones (id % 5 == 4, the split
tools/exid_extract.py uses) get the same statistics, for validation only.

Distances are bumper to bumper ALONG the vehicle's heading (the projection the
yielding statistics use), so a car in the next lane is not made farther away by
the lane between them. Speeds are exiD's lonVelocity.

    python tools/exid_scene_stats.py --root "/path/to/exiD"     (or EXID_ROOT=...)
"""
from __future__ import annotations

import argparse
import datetime as dt
import glob
import os
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import yaml
from scipy.stats import spearmanr

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import exid_extract as ex  # noqa: E402
from src.eval.rss import RSSParams, safe_distance  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
# Finer than exid_extract's p5..p95, because the scene generator reads the
# quantile function between them, and out to p1 and p99: drawn only within
# p5-p95, the hardest tenth of each margin -- a follower closing at 20 m/s --
# never appeared (decided 2026-11-30, results/scene_validation.md).
QUANTILES = (1, 5, 10, 25, 50, 75, 90, 95, 99)
ENTRY_VARS = ("v_entry", "lead_gap", "lead_dv", "rear_gap", "rear_dv")


def ahead(c: dict, i: int, j: int) -> float:
    """Signed distance of j's centre ahead of i's, along i's heading."""
    h = np.radians(float(c["heading"][i]))
    return float((c["xCenter"][j] - c["xCenter"][i]) * np.cos(h)
                 + (c["yCenter"][j] - c["yCenter"][i]) * np.sin(h))


def gap(c: dict, i: int, j: int) -> float:
    """Bumper-to-bumper distance between i and j along i's heading."""
    return abs(ahead(c, i, j)) - 0.5 * float(c["length"][i] + c["length"][j])


def process(args) -> dict:
    root, rec = args
    c, meta = ex.load(root, rec)
    fps = meta["fps"]
    mp = ex.read_map(root, meta["location"])
    kind, accel = mp["kind"], set(mp["accel"])
    rows = ex.Rows(c["trackId"], c["frame"])
    geo = ex.chain_geometry(c, accel)
    tid, ll, lc, v = c["trackId"], c["laneletId"], c["laneChange"], c["lonVelocity"]
    mainline = np.array([kind.get(x, "none") == "mainline" for x in ll.tolist()])
    in_accel = np.isin(ll, list(accel))

    # The same crossings, and the same "lane that ends" test, as exid_extract.
    cross = np.nonzero((lc == 1) & np.r_[False, tid[1:] == tid[:-1]])[0]
    cross = cross[in_accel[cross - 1] & mainline[cross]]
    ends = {}
    for ch in ex.chains_summary(geo, ex._count(ll[cross - 1])):
        for m in ch["lanelets"]:
            ends[m] = ch["ends"]

    merges = []
    for i in cross.tolist():
        src = int(ll[i - 1])
        if src not in geo["length"] or not ends.get(src, False):
            continue
        ego = int(tid[i])
        m = {"v": float(v[i])}
        # At the crossing the car is in the target lane: lead/rear are its
        # new leader and follower.
        for role, other in (("lead", int(c["leadId"][i])), ("rear", int(c["rearId"][i]))):
            j = rows.row(other, int(c["frame"][i]))
            if j is not None:
                m[f"x_{role}_gap"], m[f"x_{role}_v"] = gap(c, i, j), float(v[j])
        # At entry, near the start of the lane: the target lane is its left.
        own = np.arange(rows.start[ego], i)
        own = own[in_accel[own]]
        if own.size:
            j0 = int(own[0])
            lid = int(ll[j0])
            if lid in geo["before"] and geo["before"][lid] + c["lonLaneletPos"][j0] < ex.ENTRY_NEAR_START_M:
                m["v_entry"] = float(v[j0])
                for role, other in (("lead", int(c["leftLeadId"][j0])),
                                    ("rear", int(c["leftRearId"][j0]))):
                    j = rows.row(other, int(c["frame"][j0]))
                    if j is not None:
                        m[f"{role}_gap"] = gap(c, j0, j)
                        m[f"{role}_dv"] = float(v[j]) - float(v[j0])
                m["entry_lead_seen"] = int(c["leftLeadId"][j0]) >= 0
                m["entry_rear_seen"] = int(c["leftRearId"][j0]) >= 0
        merges.append(m)

    # Density per lane class, time-weighted (every 1 Hz frame, empty ones too),
    # the way exid_extract measures the mainline's: a following sample is
    # vehicle-weighted and exists only where a leader is in view, so chaining
    # its gaps would pack a lane two to three times too densely.
    target = set(np.unique(ll[cross]).tolist())
    every = int(round(fps))
    frames_s = np.unique(c["frame"][c["frame"] % every == 0])
    density = {}
    for cls, members in (("target", target),
                         ("other", set(np.unique(ll[mainline]).tolist()) - target)):
        km = sum(float(np.median(c["laneletLength"][ll == x])) for x in members) / 1000.0
        rows_cls = np.nonzero(np.isin(ll, list(members)) & (c["frame"] % every == 0))[0]
        counts = np.bincount(np.searchsorted(frames_s, c["frame"][rows_cls]),
                             minlength=frames_s.size)
        density[cls] = counts / km if km > 0 else np.array([])

    # Following, 1 Hz, mainline, no lane change in progress.
    pick = np.nonzero(mainline & (c["frame"] % int(round(fps)) == 0) & (lc == 0)
                      & (c["leadId"] >= 0))[0]
    follow = {"target": [], "other": []}
    for r in pick.tolist():
        j = rows.row(int(c["leadId"][r]), int(c["frame"][r]))
        if j is None or not np.isfinite(v[r]) or not np.isfinite(v[j]):
            continue
        follow["target" if int(ll[r]) in target else "other"].append(
            (gap(c, r, j), float(v[r]) - float(v[j]), float(v[r]), float(v[j])))
    return {"rec": rec, "merges": merges, "density": density,
            "follow": {k: np.array(x).reshape(-1, 4) for k, x in follow.items()}}


def qs(x, digits: int = 2) -> dict:
    x = np.asarray([a for a in x if a is not None and np.isfinite(a)], dtype=float)
    if x.size == 0:
        return {"n": 0}
    return {**{f"p{p}": round(float(np.percentile(x, p)), digits) for p in QUANTILES},
            "n": int(x.size)}


def rho_s(cols: list[np.ndarray]) -> list[list[float]]:
    """Spearman rank correlation matrix; spearmanr returns a scalar for two columns."""
    m = np.asarray(spearmanr(np.column_stack(cols)).statistic, dtype=float)
    if m.ndim == 0:
        m = np.array([[1.0, float(m)], [float(m), 1.0]])
    return [[round(float(a), 3) for a in row] for row in m]


def unsafety(gaps, v_rear, v_front, rho, prm) -> np.ndarray:
    """RSS safe distance over the actual gap: above 1 is inside the safe distance."""
    g = np.asarray(gaps, dtype=float)
    need = safe_distance(v_rear, v_front, rho, prm)
    return np.where(g > 0.0, need / np.maximum(g, 1e-9), np.inf)


def summarise(results: list[dict], prm: RSSParams) -> dict:
    ms = [m for r in results for m in r["merges"]]
    entry = [m for m in ms if "v_entry" in m]
    both = [m for m in entry if all(k in m for k in ENTRY_VARS)]
    out = {"entry": {
        "n": len(entry),
        "v_entry_mps": qs([m["v_entry"] for m in entry]),
        "lead_present": round(float(np.mean([m["entry_lead_seen"] for m in entry])), 3),
        "rear_present": round(float(np.mean([m["entry_rear_seen"] for m in entry])), 3),
        "lead_gap_m": qs([m.get("lead_gap") for m in entry], 1),
        "lead_dv_mps": qs([m.get("lead_dv") for m in entry]),
        "rear_gap_m": qs([m.get("rear_gap") for m in entry], 1),
        "rear_dv_mps": qs([m.get("rear_dv") for m in entry]),
        "spearman": {"order": list(ENTRY_VARS), "n": len(both),
                     "matrix": rho_s([np.array([m[k] for m in both]) for k in ENTRY_VARS])},
    }}
    out["following"] = {}
    for cls, name in (("target", "target_lane"), ("other", "other_lanes")):
        f = np.concatenate([r["follow"][cls] for r in results])
        out["following"][name] = {"n": int(f.shape[0]), "gap_m": qs(f[:, 0], 1),
                                  "dv_mps": qs(f[:, 1]), "speed_mps": qs(f[:, 2]),
                                  "spearman_gap_dv": rho_s([f[:, 0], f[:, 1]])[0][1],
                                  "density_veh_per_km_per_lane": qs(np.concatenate(
                                      [r["density"][cls] for r in results]), 1)}

    # The judge's quantity on real drivers, with the judge's roles: the follower
    # (a traffic car) answers with the other-car response time, the merging car
    # (the ego's role) with the ego's.
    xr = [m for m in ms if "x_rear_gap" in m]
    xl = [m for m in ms if "x_lead_gap" in m]
    u_rear = unsafety([m["x_rear_gap"] for m in xr], [m["x_rear_v"] for m in xr],
                      [m["v"] for m in xr], prm.rho_other, prm)
    u_lead = unsafety([m["x_lead_gap"] for m in xl], [m["v"] for m in xl],
                      [m["x_lead_v"] for m in xl], prm.rho_ego, prm)
    ft = np.concatenate([r["follow"]["target"] for r in results])
    u_follow = unsafety(ft[:, 0], ft[:, 2], ft[:, 3], prm.rho_ego, prm)
    out["rss_human"] = {
        name: {"unsafety": qs(u, 3), "inside_safe_distance": round(float(np.mean(u > 1.0)), 3)}
        for name, u in (("crossing_follower", u_rear), ("crossing_leader", u_lead),
                        ("following_target_lane", u_follow))}
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--root", default=os.environ.get("EXID_ROOT"))
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--recordings", default=None, help="e.g. 0-5 (default: all)")
    ap.add_argument("--dry-run", action="store_true", help="print, do not write config/")
    a = ap.parse_args()
    if not a.root:
        sys.exit("give --root or set EXID_ROOT to the unpacked exiD release")
    root = Path(a.root)
    recs = sorted(int(Path(p).name[:2]) for p in glob.glob(str(root / "data" / "*_tracks.csv")))
    if a.recordings:
        lo, hi = (int(x) for x in a.recordings.split("-"))
        recs = [r for r in recs if lo <= r <= hi]
    version = (root / "changelog.txt").read_text().splitlines()[0].strip()
    with Pool(a.workers) as pool:
        results = []
        for k, r in enumerate(pool.imap_unordered(process, [(root, x) for x in recs])):
            results.append(r)
            print(f"  [{k + 1:2d}/{len(recs)}] recording {r['rec']:02d}: {len(r['merges'])} merges",
                  flush=True)
    prm = RSSParams.from_config()
    train = [r for r in results if not ex.is_held_out(r["rec"])]
    held = [r for r in results if ex.is_held_out(r["rec"])]
    doc = {
        "generated_by": "tools/exid_scene_stats.py",
        "generated_on": dt.date.today().isoformat(),
        "code_commit": ex.git_head(),
        "source": {"dataset": "exiD", "release": version, "recordings": len(recs),
                   "training": len(train), "held_out": len(held),
                   "licence_note": "summary statistics only; no tracks are stored"},
        "definitions": {
            "split": "recordings with id % 5 == 4 are held out (as tools/exid_extract.py); "
                     "the generator and the judge read `training` only",
            "merges": "crossings from an acceleration lane that ends into the mainline "
                      "(exid_extract's definition)",
            "entry": f"first frame within {ex.ENTRY_NEAR_START_M:g} m of the lane start; lead/"
                     "rear are exiD's leftLeadId/leftRearId there; *_present is whether one was "
                     "seen at all; dv = neighbour speed - merging car speed",
            "gap": "bumper to bumper along the vehicle's heading",
            "following": "1 Hz mainline frames with a leader and no lane change; dv = "
                         "follower speed - leader speed; target_lane = lanelets merges enter. "
                         "gap is vehicle-weighted and only where a leader is in view; "
                         "density is time-weighted over every 1 Hz frame, empty ones too",
            "unsafety": "RSS safe distance (config/rss.yaml, Lemma 2) divided by the gap; "
                        "above 1 is inside the safe distance. Roles as in src/eval/rss.py: "
                        "a follower behind the merging car uses the other-car response "
                        "time, the merging car (the ego's role) the ego's",
            "rss_parameters": {"response_time_ego_s": prm.rho_ego,
                               "response_time_other_s": prm.rho_other,
                               "accel_max_mps2": prm.accel_max,
                               "brake_min_mps2": prm.brake_min,
                               "brake_max_mps2": prm.brake_max},
        },
        "training": summarise(train, prm),
        "held_out": summarise(held, prm),
    }
    text = yaml.safe_dump(doc, sort_keys=False, allow_unicode=True)
    print(text)
    if a.dry_run:
        return
    header = ("# GENERATED by tools/exid_scene_stats.py from the exiD release -- do not edit.\n"
              "# Summary statistics only (dataset licence: no redistribution of tracks).\n")
    (REPO / "config" / "exid_scenes.yaml").write_text(header + text)
    print("wrote config/exid_scenes.yaml")


if __name__ == "__main__":
    main()
