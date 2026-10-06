"""exiD -> the numbers this project used to invent.

Reads the raw exiD release from OUTSIDE the repository and writes only summary
statistics into it:

    config/exid_merge.yaml    acceleration lanes, merges, gaps, lane-change
                              durations, mainline speed and density, yielding
    config/idm_params.yaml    per-vehicle IDM fits, their population, and a
                              held-out check against the literature default

The dataset licence forbids redistributing the data or anything the data could
be recovered from. Quantiles, fitted parameters and counts are abstract; the
tracks are not. Nothing under data/ is ever committed (.gitignore).

    python tools/exid_extract.py --root "/path/to/exiD"     (or EXID_ROOT=...)

Definitions that decide the numbers are stated where they are used, and repeated
in the YAML so the output can be read without this file.
"""
from __future__ import annotations

import argparse
import datetime as dt
import glob
import io
import os
import subprocess
import sys
import xml.etree.ElementTree as ET
from collections import defaultdict
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.traffic.calibrate import (  # noqa: E402
    FIT_LOWER,
    FIT_UPPER,
    QUINTIC_WINDOW_FRACTION,
    fit_idm,
    fit_idm_spacing,
    lane_change_window,
    quintic_equivalent_T,
    simulate_follower,
)
from src.sim.loop import LoopConfig  # noqa: E402
from src.traffic.idm import FIT_NAMES, TREIBER_2000, IDMParams  # noqa: E402

REPO = Path(__file__).resolve().parents[1]

# Columns read from XX_tracks.csv. The two *AlongsideId columns are skipped: they
# can hold several ids separated by ';' and nothing here needs them.
COLS = ("recordingId trackId frame xCenter yCenter heading width length "
        "lonVelocity latVelocity lonAcceleration traveledDistance "
        "latLaneCenterOffset laneWidth laneletId laneChange lonLaneletPos "
        "laneletLength leadDHW leadDV leadId rearId leftLeadId leftRearId "
        "rightLeadId rightRearId").split()

# Held-out recordings for the IDM check: every fifth, so each location is in it.
def is_held_out(rec: int) -> bool:
    return rec % 5 == 4


# Car-following segments for the IDM fit.
FOLLOW_MIN_S = 10.0     # shorter stretches barely excite the model
FOLLOW_MAX_THW_S = 3.0  # median time headway; beyond it the leader hardly matters
FREE_THW_S = 5.0        # "free driving": no leader, or one more than this far ahead
FREE_MIN_S = 3.0        # free-driving time a vehicle needs to count toward v0
# Fitted from following; v0 and s0 are fixed because following cannot identify
# them (calibrate.fit_idm_spacing).
FIT_FREE = ("T", "a", "b")
# Weak prior toward the literature values, in log space: a factor of e^0.5 = 1.65
# is one standard deviation. Spacing errors are in units of GAP_SIGMA.
PRIOR_SIGMA = 0.5
GAP_SIGMA = 1.0         # m
FREE_MIN_SPEED = 5.0    # m/s; "free" below this is a queue the tracker lost the leader in
FIT_HZ = 5.0            # 25 Hz is heavily smoothed already; 5 Hz keeps samples less correlated
YIELD_WINDOW_S = 3.0    # how long before the crossing a yielding driver would act
# An ACTIVE lane change: a real sideways pulse that carries the car across a
# good part of a lane. Anything less is a car the taper squeezed over the line.
LC_MIN_PEAK = 0.3       # m/s
LC_MIN_SHIFT = 1.5      # m, lateral travel inside the 10%-of-peak window
BRAKE = -0.5            # m/s^2: "braked"
LEADER_QUIET = -0.3     # m/s^2: the follower's own leader "did not brake"
ENTRY_NEAR_START_M = 20.0
QUANTILES = (5, 25, 50, 75, 95)


# =========================================================================== #
# Map
# =========================================================================== #
def read_map(root: Path, location: int) -> dict:
    """Lanelet kinds and the shared-boundary adjacency, from the Lanelet2 map.

    Only topology is taken from the map. Lengths, widths and order come from the
    tracks, which carry the dataset's own laneletLength and laneWidth.
    """
    osm = glob.glob(str(root / "maps" / "lanelet2" / f"{location}_*" / "*.osm"))[0]
    xml = ET.parse(osm).getroot()

    way_tags = {}
    for w in xml.findall("way"):
        way_tags[int(w.get("id"))] = {t.get("k"): t.get("v") for t in w.findall("tag")}

    kind, left, right = {}, {}, {}
    for rel in xml.findall("relation"):
        tags = {t.get("k"): t.get("v") for t in rel.findall("tag")}
        if tags.get("type") != "lanelet":
            continue
        lid = int(rel.get("id"))
        mem = {m.get("role"): int(m.get("ref")) for m in rel.findall("member")
               if m.get("type") == "way"}
        left[lid], right[lid] = mem["left"], mem["right"]
        if tags.get("onramp") == "yes":
            kind[lid] = "onramp"
        elif tags.get("offramp") == "yes":
            kind[lid] = "offramp"
        elif tags.get("subtype") == "highway":
            kind[lid] = "mainline"
        else:
            kind[lid] = tags.get("subtype", "other")

    by_right = defaultdict(list)
    for lid, w in right.items():
        by_right[w].append(lid)

    # An ACCELERATION lanelet is an on-ramp lanelet whose left boundary is the
    # right boundary of a mainline lanelet: the ramp is now alongside the
    # carriageway, and the line between them is the one a merge crosses.
    accel = {}
    for lid, k in kind.items():
        if k != "onramp":
            continue
        neighbours = [n for n in by_right[left[lid]] if kind.get(n) == "mainline"]
        if neighbours:
            accel[lid] = way_tags.get(left[lid], {}).get("subtype", "?")
    return {"kind": kind, "accel": accel}


# =========================================================================== #
# One recording
# =========================================================================== #
def load(root: Path, rec: int) -> tuple[dict, dict]:
    path = root / "data" / f"{rec:02d}_tracks.csv"
    text = path.read_text()
    header = text[:text.index("\n")].strip().split(",")
    idx = [header.index(c) for c in COLS]
    # A few rows leave a numeric field empty (e.g. laneWidth off the lane
    # network). Twice, because ",,," needs two passes.
    text = text.replace(",,", ",nan,").replace(",,", ",nan,")
    arr = np.loadtxt(io.StringIO(text), delimiter=",", skiprows=1, usecols=idx)
    cols = {c: arr[:, i] for i, c in enumerate(COLS)}
    for c in ("trackId", "frame", "laneletId", "laneChange", "leadId", "rearId",
              "leftLeadId", "leftRearId", "rightLeadId", "rightRearId"):
        cols[c] = cols[c].astype(np.int64)

    meta_lines = (root / "data" / f"{rec:02d}_recordingMeta.csv").read_text().splitlines()
    meta = dict(zip(meta_lines[0].split(","), meta_lines[1].split(",")))
    return cols, {"location": int(meta["locationId"]), "fps": float(meta["frameRate"])}


class Rows:
    """(trackId, frame) -> row index. Rows are sorted by track, then frame."""

    def __init__(self, tid: np.ndarray, frame: np.ndarray):
        first = np.nonzero(np.r_[True, tid[1:] != tid[:-1]])[0]
        last = np.r_[first[1:], tid.size] - 1
        self.start = dict(zip(tid[first].tolist(), first.tolist()))
        self.f0 = dict(zip(tid[first].tolist(), frame[first].tolist()))
        self.end = dict(zip(tid[first].tolist(), last.tolist()))

    def row(self, track: int, frame: int) -> int | None:
        if track < 0 or track not in self.start:
            return None
        r = self.start[track] + frame - self.f0[track]
        return r if self.start[track] <= r <= self.end[track] else None


def chain_geometry(c: dict, accel: set) -> dict:
    """Order and length of every acceleration lane, read off the tracks.

    A longitudinal step (laneChange == 0) from lanelet a to lanelet b is an edge
    a -> b. Along acceleration lanelets these edges give the chain; the lengths
    are the dataset's own laneletLength. A chain whose last lanelet nobody drives
    out of longitudinally is a lane that ENDS -- a forced merge, the scenario
    this project models. One that carries on into the mainline is a lane gain.
    """
    tid, ll, lc = c["trackId"], c["laneletId"], c["laneChange"]
    same = tid[1:] == tid[:-1]
    step = same & (ll[1:] != ll[:-1]) & (lc[1:] == 0)
    a, b = ll[:-1][step], ll[1:][step]

    succ = defaultdict(set)
    exits = defaultdict(int)
    for x, y in zip(a.tolist(), b.tolist()):
        if x in accel:
            if y in accel:
                succ[x].add(y)
            else:
                exits[x] += 1

    length = {}
    for lid in accel:
        m = ll == lid
        if m.any():
            length[lid] = float(np.median(c["laneletLength"][m]))

    pred = defaultdict(set)
    for x, ys in succ.items():
        for y in ys:
            pred[y].add(x)

    def longest(lid, nbrs, seen):
        best = 0.0
        for n in nbrs[lid]:
            if n in length and n not in seen:
                best = max(best, length[n] + longest(n, nbrs, seen | {n}))
        return best

    before = {lid: longest(lid, pred, {lid}) for lid in length}
    after = {lid: longest(lid, succ, {lid}) for lid in length}
    return {"length": length, "before": before, "after": after,
            "succ": succ, "exits": exits}


def chains_summary(geo: dict, crossings_from: dict) -> list[dict]:
    """One entry per acceleration lane: total length and whether it ends."""
    out = []
    for lid in geo["length"]:
        if geo["before"][lid] > 0.0:       # not a chain start
            continue
        total, cur, forced = geo["length"][lid], lid, True
        members = [lid]
        while geo["succ"].get(cur):
            nxt = max(geo["succ"][cur], key=lambda n: geo["after"].get(n, 0.0))
            if nxt not in geo["length"] or nxt in members:
                break
            members.append(nxt)
            total += geo["length"][nxt]
            cur = nxt
        # Lane gain if the last lanelet is left longitudinally by more vehicles
        # than leave it by changing lane.
        n_long = geo["exits"].get(cur, 0)
        n_lat = crossings_from.get(cur, 0)
        forced = n_long < max(3, 0.2 * n_lat)
        out.append({"lanelets": members, "length_m": round(total, 1),
                    "ends": bool(forced), "merges": int(sum(crossings_from.get(m, 0)
                                                           for m in members))})
    return out


def process(args) -> dict:
    root, rec = args
    c, meta = load(root, rec)
    fps = meta["fps"]
    mp = read_map(root, meta["location"])
    kind, accel = mp["kind"], set(mp["accel"])
    rows = Rows(c["trackId"], c["frame"])
    geo = chain_geometry(c, accel)

    tid, ll, lc = c["trackId"], c["laneletId"], c["laneChange"]
    lanelet_kind = np.array([kind.get(x, "none") for x in ll.tolist()])
    mainline = lanelet_kind == "mainline"
    in_accel = np.isin(ll, list(accel))

    # ------------------------------------------------------------------ #
    # Merges: a lane change from an acceleration lanelet into the mainline.
    # ------------------------------------------------------------------ #
    cross = np.nonzero((lc == 1) & np.r_[False, tid[1:] == tid[:-1]])[0]
    cross = cross[in_accel[cross - 1] & mainline[cross]]

    chain_len = {lid: geo["before"][lid] + geo["length"][lid] + geo["after"][lid]
                 for lid in geo["length"]}
    chains = chains_summary(geo, _count(ll[cross - 1]))
    ends_lane = {}
    for ch in chains:
        for m in ch["lanelets"]:
            ends_lane[m] = ch["ends"]

    t = c["frame"] / fps
    events = []
    for i in cross.tolist():
        src = int(ll[i - 1])
        if src not in geo["length"]:
            continue
        ego = int(tid[i])
        L_ego = float(c["length"][i])
        pos = geo["before"][src] + float(c["lonLaneletPos"][i - 1])
        remaining = chain_len[src] - pos
        ev = {"rec": rec, "loc": meta["location"], "ends": bool(ends_lane.get(src, False)),
              "v": float(c["lonVelocity"][i]), "pos": pos, "remaining": remaining,
              "chain": chain_len[src], "L": L_ego,
              "width_at_cross": float(c["laneWidth"][i - 1])}

        # Speed where the ego first appears near the start of its chain.
        r0 = rows.start[ego]
        own = np.arange(r0, i)
        own_acc = own[in_accel[own]]
        t_entry = None
        if own_acc.size:
            j = int(own_acc[0])
            lid = int(ll[j])
            if lid in geo["before"] and geo["before"][lid] + c["lonLaneletPos"][j] < ENTRY_NEAR_START_M:
                ev["v_entry"] = float(c["lonVelocity"][j])
                t_entry = float(t[j])
                ev["t_in_lane"] = float(t[i]) - t_entry
            # Did anyone come close to stopping before merging?
            ev["v_min_lane"] = float(np.min(c["lonVelocity"][own_acc]))

        # Gaps in the target lane at the crossing frame, bumper to bumper.
        for role, other_id in (("lead", int(c["leadId"][i])), ("rear", int(c["rearId"][i]))):
            j = rows.row(other_id, int(c["frame"][i]))
            if j is None:
                continue
            centre = float(np.hypot(c["xCenter"][j] - c["xCenter"][i],
                                    c["yCenter"][j] - c["yCenter"][i]))
            ev[f"{role}_gap"] = centre - 0.5 * (L_ego + float(c["length"][j]))
            ev[f"{role}_v"] = float(c["lonVelocity"][j])
            ev[f"{role}_len"] = float(c["length"][j])

        # Lane-change duration from the lateral-speed pulse through the crossing.
        # exiD's latVelocity is in the BODY frame (it is ~0 through lane changes),
        # so lateral speed is taken from the position relative to the line being
        # crossed: offset - w/2 while in the acceleration lane, offset + w/2 once
        # in the mainline. That line is fixed; a taper moves the OTHER edge, so
        # this does not mistake a narrowing lane for a lateral manoeuvre.
        lc_end = None
        lo = i - 1
        while lo > r0 and in_accel[lo - 1] and lc[lo] == 0:
            lo -= 1
        hi = i
        while hi < rows.end[ego] and mainline[hi + 1] and lc[hi + 1] == 0:
            hi += 1
        span = np.arange(lo, hi + 1)
        if span.size >= 5:
            side = np.where(span < i, -1.0, 1.0)
            y = c["latLaneCenterOffset"][span] + side * 0.5 * c["laneWidth"][span]
            v_lat = np.gradient(y, t[span])
            win = lane_change_window(t[span], v_lat, i - lo)
            if win is not None:
                inside = (t[span] >= win[0]) & (t[span] <= win[1])
                shift = float(np.ptp(y[inside]))
                if win[2] >= LC_MIN_PEAK and shift >= LC_MIN_SHIFT:
                    ev["lc_window"] = win[1] - win[0]
                    ev["lc_peak"] = win[2]
                    ev["lc_shift"] = shift
                    lc_end = win[1]
        # Entry until the lane change is over: the end of the lateral pulse, or
        # the crossing for a car the taper carried across. The loop's time limit
        # is built from this (src/sim/loop.py).
        if t_entry is not None:
            ev["t_entry_to_lc_end"] = (lc_end if lc_end is not None else float(t[i])) - t_entry

        # Did the target-lane follower act before the ego entered its lane?
        f = int(c["rearId"][i])
        k_back = int(round(YIELD_WINDOW_S * fps))
        if f >= 0:
            frames = np.arange(int(c["frame"][i]) - k_back, int(c["frame"][i]) + 1)
            fr = [rows.row(f, int(q)) for q in frames]
            fr = [q for q in fr if q is not None]
            if len(fr) > 0.8 * frames.size:
                fr = np.array(fr)
                ev["f_min_acc"] = float(np.min(c["lonAcceleration"][fr]))
                lead_of_f = c["leadId"][fr]
                lr = [rows.row(int(a), int(q)) for a, q in zip(lead_of_f, c["frame"][fr])
                      if a >= 0 and a != ego]
                lr = [q for q in lr if q is not None]
                ev["f_leader_min_acc"] = (float(np.min(c["lonAcceleration"][lr]))
                                          if lr else None)
                # When it started braking, and what it could see at that moment:
                # how far ahead the merging car was and how close to the line.
                # The simulated yielding driver is triggered from these.
                acc_f = c["lonAcceleration"][fr]
                if np.any(acc_f < BRAKE):
                    k_on = int(fr[int(np.argmax(acc_f < BRAKE))])
                    ev["f_onset_rel_s"] = float(t[k_on] - t[i])
                    je = rows.row(ego, int(c["frame"][k_on]))
                    if je is not None:
                        # Signed along the follower's heading: the merging car
                        # may still be beside or behind it when it starts.
                        h = np.radians(float(c["heading"][k_on]))
                        ahead = float((c["xCenter"][je] - c["xCenter"][k_on]) * np.cos(h)
                                      + (c["yCenter"][je] - c["yCenter"][k_on]) * np.sin(h))
                        ev["f_onset_gap_m"] = ahead - 0.5 * (L_ego + float(c["length"][k_on]))
                        if in_accel[je]:
                            # latLaneCenterOffset is positive toward the left,
                            # the target lane; the body edge is half a width out.
                            ev["f_onset_ego_to_line_m"] = (0.5 * float(c["laneWidth"][je])
                                                           - float(c["latLaneCenterOffset"][je])
                                                           - 0.5 * float(c["width"][je]))
        # The mainline vehicle beside-and-behind the ego a little earlier: did it
        # move left out of the way (a courtesy lane change our traffic cannot do)?
        k_early = int(round(4.0 * fps))
        j = rows.row(ego, int(c["frame"][i]) - k_early)
        if j is not None and c["leftRearId"][j] >= 0:
            cand = int(c["leftRearId"][j])
            rr = [rows.row(cand, int(c["frame"][i]) + q)
                  for q in range(-k_early, int(fps) + 1)]
            rr = [q for q in rr if q is not None]
            if rr:
                ev["courtesy_lc"] = bool(np.any(lc[rr] == 1))
        events.append(ev)

    # ------------------------------------------------------------------ #
    # Background for the yielding rate: the same test ("braked while its own
    # leader did not", over YIELD_WINDOW_S) on cars in the same target lanelets
    # with NOBODY in the lane to their right for the whole window -- no merging
    # car to yield to. If this rate matches the followers', exiD shows no
    # yielding beyond ordinary speed wobble. Sampled at 1 Hz.
    # ------------------------------------------------------------------ #
    k_back = int(round(YIELD_WINDOW_S * fps))
    targets = np.isin(ll, np.unique(ll[cross])) & (c["frame"] % int(round(fps)) == 0)
    bg_windows = bg_braked = 0
    for r in np.nonzero(targets)[0].tolist():
        k = int(tid[r])
        if r - k_back < rows.start[k]:
            continue
        w = slice(r - k_back, r + 1)
        if np.any(c["rightLeadId"][w] >= 0) or np.any(c["rightRearId"][w] >= 0):
            continue
        bg_windows += 1
        if np.min(c["lonAcceleration"][w]) >= BRAKE:
            continue
        lr = [rows.row(int(a), int(q)) for a, q in zip(c["leadId"][w], c["frame"][w]) if a >= 0]
        lr = [q for q in lr if q is not None]
        if not lr or np.min(c["lonAcceleration"][lr]) > LEADER_QUIET:
            bg_braked += 1

    # ------------------------------------------------------------------ #
    # Mainline: speed, density, lane width, accelerations. Sampled at 1 Hz.
    # ------------------------------------------------------------------ #
    every = int(round(fps))
    sample = (c["frame"] % every == 0)
    ml = mainline & sample
    ml_lanelets = np.unique(ll[mainline])
    ml_length_km = sum(float(np.median(c["laneletLength"][ll == x])) for x in ml_lanelets) / 1000.0
    frames_s = np.unique(c["frame"][sample])   # empty frames count as zero density
    counts = np.bincount(np.searchsorted(frames_s, c["frame"][ml]), minlength=frames_s.size)
    density = counts / ml_length_km if ml_length_km > 0 else np.array([])

    merging_rows = in_accel & sample

    # ------------------------------------------------------------------ #
    # Car following: longest same-leader mainline stretch per vehicle.
    # ------------------------------------------------------------------ #
    step = max(1, int(round(fps / FIT_HZ)))
    fits, validation = [], []
    starts = np.nonzero(np.r_[True, (tid[1:] != tid[:-1]) | (c["leadId"][1:] != c["leadId"][:-1])
                              | (mainline[1:] != mainline[:-1]) | (lc[1:] == 1)])[0]
    ends = np.r_[starts[1:], tid.size]
    best = {}
    for s, e in zip(starts.tolist(), ends.tolist()):
        if not mainline[s] or c["leadId"][s] < 0 or (e - s) < FOLLOW_MIN_S * fps:
            continue
        if e - s > best.get(int(tid[s]), (0, 0))[1] - best.get(int(tid[s]), (0, 0))[0]:
            best[int(tid[s])] = (s, e)

    for veh, (s, e) in best.items():
        idx = np.arange(s, e, step)
        leader = int(c["leadId"][s])
        lr = np.array([rows.row(leader, int(q)) for q in c["frame"][idx]], dtype=object)
        if any(q is None for q in lr):
            continue
        lr = lr.astype(np.int64)
        v = c["lonVelocity"][idx]
        gap = c["leadDHW"][idx]
        dv = c["leadDV"][idx]
        acc = c["lonAcceleration"][idx]
        if not np.all(np.isfinite(np.r_[v, gap, dv, acc])):
            continue
        if np.any(gap <= 0) or np.min(v) < 1.0:
            continue
        # Only stretches where the leader is close enough to matter. Beyond a
        # few seconds of headway IDM's interaction term is negligible and T, s0
        # and b cannot be identified from the data at all.
        if np.median(gap / v) > FOLLOW_MAX_THW_S:
            continue
        seg = {
            "dt": step / fps,
            "leader_pos": gap[0] + (c["traveledDistance"][lr] - c["traveledDistance"][lr[0]]),
            "leader_v": c["lonVelocity"][lr],
            "pos": c["traveledDistance"][idx] - c["traveledDistance"][idx[0]],
            "v": v,
        }
        if is_held_out(rec):
            validation.append(seg)
        else:
            # The five-parameter acceleration fit the v5.0 plan declared, kept
            # only as evidence for why it was replaced.
            seg["acc_at_bound"] = list(fit_idm(v, gap, dv, acc).at_bound)
            fits.append(seg)

    # Desired speed is what a driver does with nobody in the way: per vehicle,
    # the median speed over its free-driving mainline frames.
    free = mainline & ((c["leadId"] < 0)
                       | (c["leadDHW"] > FREE_THW_S * np.maximum(c["lonVelocity"], 0.1)))
    n_free = np.bincount(tid[free])
    free_speeds = [float(np.median(c["lonVelocity"][free & (tid == k)]))
                   for k in np.nonzero(n_free >= FREE_MIN_S * fps)[0]]
    free_speeds = [s for s in free_speeds if s > FREE_MIN_SPEED]

    return {
        "rec": rec, "loc": meta["location"], "events": events, "chains": chains,
        "bg_windows": bg_windows, "bg_braked": bg_braked,
        "ml_speed": c["lonVelocity"][ml], "ml_width": c["laneWidth"][ml],
        "ml_acc": c["lonAcceleration"][ml], "merge_acc": c["lonAcceleration"][merging_rows],
        "density": density, "segments": fits, "validation": validation,
        "free_speeds": free_speeds,
    }


def desired_speed_for(v_max: float, free_speeds: np.ndarray) -> float:
    """v0 for a follower: median free-driving speed among drivers faster than it went.

    A following driver's own v0 is not observable, but it cannot sensibly be
    below the speed it chose to sustain; a population v0 under that makes IDM
    brake the car and the fit then buys the speed back with an absurd headway.
    """
    faster = free_speeds[free_speeds > v_max]
    return float(np.median(faster)) if faster.size else float(v_max)


def fit_segment(args) -> dict:
    seg, x0 = args
    fit = fit_idm_spacing(seg["dt"], seg["leader_pos"], seg["leader_v"], seg["pos"],
                          seg["v"], x0=x0, free=FIT_FREE, prior_sigma=PRIOR_SIGMA,
                          gap_sigma=GAP_SIGMA)
    return {"params": [getattr(fit.params, k) for k in FIT_NAMES], "rms": fit.rms,
            "at_bound": list(fit.at_bound), "acc_at_bound": seg["acc_at_bound"]}


def _count(ids) -> dict:
    out = defaultdict(int)
    for x in np.asarray(ids).tolist():
        out[int(x)] += 1
    return out


# =========================================================================== #
# Aggregation
# =========================================================================== #
def q(x, digits: int = 2) -> dict:
    x = np.asarray([v for v in x if v is not None and np.isfinite(v)], dtype=float)
    if x.size == 0:
        return {"n": 0}
    out = {f"p{p}": round(float(np.percentile(x, p)), digits) for p in QUANTILES}
    out["mean"] = round(float(np.mean(x)), digits)
    out["n"] = int(x.size)
    return out


def frac(flags) -> dict:
    flags = [bool(f) for f in flags if f is not None]
    return {"fraction": round(float(np.mean(flags)), 3) if flags else None, "n": len(flags)}


def git_head() -> str:
    try:
        # --dirty: an uncommitted tool is not the commit it claims to be.
        return subprocess.check_output(["git", "describe", "--always", "--dirty"], cwd=REPO,
                                       text=True).strip()
    except Exception:  # pragma: no cover
        return "unknown"


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--root", default=os.environ.get("EXID_ROOT"),
                    help="exiD release folder (contains data/ and maps/)")
    ap.add_argument("--recordings", default=None, help="e.g. 0-5 (default: all)")
    ap.add_argument("--workers", type=int, default=4)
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
            print(f"  [{k + 1:2d}/{len(recs)}] recording {r['rec']:02d}: "
                  f"{len(r['events'])} merges, {len(r['segments'])} following segments",
                  flush=True)
        results.sort(key=lambda r: r["rec"])

        # Second pass: v0 from free driving on the TRAINING recordings, then the
        # following fits with v0 and s0 held.
        free_train = np.array([s for r in results if not is_held_out(r["rec"])
                               for s in r["free_speeds"]])
        segments = [s for r in results for s in r["segments"]]
        jobs = []
        for s in segments:
            v0 = desired_speed_for(float(np.max(s["v"])), free_train)
            jobs.append((s, IDMParams(v0=v0, T=TREIBER_2000.T, s0=TREIBER_2000.s0,
                                      a=TREIBER_2000.a, b=TREIBER_2000.b)))
        print(f"  fitting {len(segments)} following segments "
              f"(v0 from {free_train.size} free-driving vehicles)", flush=True)
        fits = pool.map(fit_segment, jobs, chunksize=16)

    ev = [e for r in results for e in r["events"]]
    forced = [e for e in ev if e["ends"]]

    # Acceleration lanes: one entry per (location, chain), longest observation wins.
    lanes = {}
    for r in results:
        for ch in r["chains"]:
            key = (r["loc"], tuple(ch["lanelets"]))
            if key not in lanes or ch["length_m"] > lanes[key]["length_m"]:
                lanes[key] = {**ch, "location": r["loc"]}
    lanes_ending = [v for v in lanes.values() if v["ends"]]

    lc = [e for e in forced if "lc_window" in e]
    T_eq = [quintic_equivalent_T(e["lc_window"]) for e in lc]

    both = [e for e in forced if "lead_gap" in e and "rear_gap" in e]
    # Leader's rear bumper to follower's front bumper: the space the ego fitted into.
    total_gap = [e["lead_gap"] + e["L"] + e["rear_gap"] for e in both]

    with_f = [e for e in forced if "f_min_acc" in e]
    braked = [e["f_min_acc"] < BRAKE for e in with_f]
    unexplained = [e["f_min_acc"] < BRAKE and (e["f_leader_min_acc"] is None
                                               or e["f_leader_min_acc"] > LEADER_QUIET)
                   for e in with_f]

    # The loop's time limit needs the slow tail, not just p95.
    t_lane = np.array([e["t_in_lane"] for e in forced if "t_in_lane" in e])
    t_done = np.array([e["t_entry_to_lc_end"] for e in forced if "t_entry_to_lc_end" in e])
    v_min = np.array([e["v_min_lane"] for e in forced if "v_min_lane" in e])
    loop_cfg = LoopConfig()

    ml_speed = np.concatenate([r["ml_speed"] for r in results])
    density = np.concatenate([r["density"] for r in results])

    merge = {
        "generated_by": "tools/exid_extract.py",
        "generated_on": dt.date.today().isoformat(),
        "code_commit": git_head(),
        "source": {"dataset": "exiD", "release": version, "recordings": len(recs),
                   "locations": sorted({r["loc"] for r in results}),
                   "licence_note": "summary statistics only; no tracks are stored"},
        "definitions": {
            "acceleration_lane": "on-ramp lanelet whose left boundary is a mainline "
                                 "lanelet's right boundary (Lanelet2 map)",
            "lane_ends": "nobody leaves the last acceleration lanelet longitudinally: "
                         "a forced merge, the scenario modelled here",
            "merge": "laneChange==1 from an acceleration lanelet into a mainline lanelet",
            "gap": "bumper to bumper, target lane, at the crossing frame",
            "time_in_lane": f"first frame within {ENTRY_NEAR_START_M:g} m of the lane start "
                            "to the crossing frame",
            "time_entry_to_lane_change_end": "same start, to the end of the lane-change "
                                             "window (the crossing if the taper carried the car)",
            "min_speed_in_lane": "lowest longitudinal speed in the acceleration lane "
                                 "before the crossing",
            "lane_change_window": f"lateral speed above {int(100 * 0.1)}% of its peak, "
                                  "pulse through the crossing, peak >= 0.3 m/s",
            "quintic_T": f"window / {QUINTIC_WINDOW_FRACTION:.4f} -- the quintic "
                         "duration with the same 10%-of-peak window",
            "yield_window_s": YIELD_WINDOW_S,
            "braked": f"min longitudinal acceleration < {BRAKE} m/s^2",
            "leader_did_not_brake": f"follower's own leader stayed above {LEADER_QUIET} m/s^2",
        },
        "acceleration_lanes": {
            "count": len(lanes), "ending": len(lanes_ending),
            "length_m_ending": q([v["length_m"] for v in lanes_ending], 1),
            "per_location": {int(loc): sorted(round(v["length_m"], 1) for v in lanes.values()
                                              if v["location"] == loc and v["ends"])
                             for loc in sorted({v["location"] for v in lanes.values()})},
        },
        "merges": {
            "all": len(ev), "into_ending_lanes": len(forced),
            "per_location": {int(k): int(v) for k, v in sorted(_count([e["loc"] for e in forced]).items())},
            "entry_speed_mps": q([e.get("v_entry") for e in forced]),
            "merge_speed_mps": q([e["v"] for e in forced]),
            "remaining_at_merge_m": q([e["remaining"] for e in forced], 1),
            "time_in_lane_s": {**q(t_lane, 1),
                               "p99": round(float(np.percentile(t_lane, 99)), 1),
                               "max": round(float(np.max(t_lane)), 1)},
            "time_entry_to_lane_change_end_s": {**q(t_done, 1),
                                                "p99": round(float(np.percentile(t_done, 99)), 1),
                                                "max": round(float(np.max(t_done)), 1)},
            "min_speed_in_lane_mps": {
                **q(v_min),
                "p1": round(float(np.percentile(v_min, 1)), 2),
                "min": round(float(np.min(v_min)), 2),
                # A negative longitudinal speed is a tracking artefact, not a car
                # reversing on a motorway ramp; counted so it is not mistaken for one.
                "negative_artefacts": int(np.sum(v_min < 0.0)),
                f"below_v_void_{loop_cfg.v_void:g}": frac(v_min < loop_cfg.v_void),
                f"below_v_stopped_{loop_cfg.v_stopped:g}": frac(v_min < loop_cfg.v_stopped)},
            "fraction_of_lane_used": q([e["pos"] / e["chain"] for e in forced if e["chain"] > 0]),
            "lane_width_at_crossing_m": q([e["width_at_cross"] for e in forced]),
        },
        "lane_change": {
            "active": len(lc), "drifted_as_lane_tapered": len(forced) - len(lc),
            "window_s": q([e["lc_window"] for e in lc]),
            "quintic_T_s": q(T_eq),
            "peak_lateral_speed_mps": q([e["lc_peak"] for e in lc]),
        },
        "accepted_gap": {
            "lead_gap_m": q([e.get("lead_gap") for e in forced], 1),
            "rear_gap_m": q([e.get("rear_gap") for e in forced], 1),
            "total_gap_m": q(total_gap, 1),
            "no_leader": frac(["lead_gap" not in e for e in forced]),
            "no_follower": frac(["rear_gap" not in e for e in forced]),
            "target_lane_speed_mps": q([e[k] for e in forced for k in ("lead_v", "rear_v")
                                        if k in e]),
            "ego_minus_lead_speed_mps": q([e["v"] - e["lead_v"] for e in forced if "lead_v" in e]),
            "rear_minus_ego_speed_mps": q([e["rear_v"] - e["v"] for e in forced if "rear_v" in e]),
        },
        "yielding": {
            "follower_braked": frac(braked),
            "braked_while_own_leader_did_not": frac(unexplained),
            "courtesy_lane_change": frac([e.get("courtesy_lc") for e in forced]),
            # Same test, same lanes, nobody alongside to yield to.
            "background_braked_while_own_leader_did_not": {
                "fraction": round(sum(r["bg_braked"] for r in results)
                                  / max(1, sum(r["bg_windows"] for r in results)), 3),
                "n": int(sum(r["bg_windows"] for r in results)),
            },
            # The 2.0% that yielded on their own (src/traffic/ yielding layer):
            "yielders": {
                "min_acc_mps2": q([e["f_min_acc"] for e, u in zip(with_f, unexplained) if u]),
                "onset_before_crossing_s": q([-e["f_onset_rel_s"] for e, u in zip(with_f, unexplained)
                                              if u and "f_onset_rel_s" in e]),
                "gap_to_merging_car_at_onset_m": q([e["f_onset_gap_m"] for e, u in zip(with_f, unexplained)
                                                    if u and "f_onset_gap_m" in e], 1),
                "merging_car_body_to_line_at_onset_m": q(
                    [e["f_onset_ego_to_line_m"] for e, u in zip(with_f, unexplained)
                     if u and "f_onset_ego_to_line_m" in e]),
            },
        },
        "mainline": {
            "speed_mps": q(ml_speed),
            "density_veh_per_km_per_lane": q(density, 1),
            "lane_width_m": q(np.concatenate([r["ml_width"] for r in results])),
        },
        "acceleration_check": {
            "mainline_lon_acc": q(np.concatenate([r["ml_acc"] for r in results])),
            "merging_lon_acc": q(np.concatenate([r["merge_acc"] for r in results])),
            "merging_lon_acc_p99": round(float(np.percentile(
                np.concatenate([r["merge_acc"] for r in results]), 99)), 2),
            "mainline_lon_acc_p1": round(float(np.percentile(
                np.concatenate([r["ml_acc"] for r in results]), 1)), 2),
        },
    }

    # ------------------------------------------------------------------ #
    # IDM population and held-out check
    # ------------------------------------------------------------------ #
    P = np.array([f["params"] for f in fits])
    free_idx = [FIT_NAMES.index(k) for k in FIT_FREE]
    fitted_median = np.median(P, axis=0)
    population = IDMParams(*fitted_median)          # v0, s0 are x0's by construction
    at_bound = {k: round(float(np.mean([k in f["at_bound"] for f in fits])), 3) for k in FIT_FREE}
    acc_at_bound = {k: round(float(np.mean([k in f["acc_at_bound"] for f in fits])), 3)
                    for k in FIT_NAMES}
    logP = np.log(P[:, free_idx])
    free_all = np.array([s for r in results for s in r["free_speeds"]])

    def replay(params_for):
        ade, fde = [], []
        for seg in (s for r in results for s in r["validation"]):
            pos, _ = simulate_follower(seg["dt"], seg["leader_pos"], seg["leader_v"],
                                       0.0, float(seg["v"][0]), params_for(seg))
            err = np.abs(pos - seg["pos"])
            ade.append(float(np.mean(err)))
            fde.append(float(err[-1]))
        return ade, fde

    def fitted_for(seg) -> IDMParams:
        # The population's T, a, b; v0 by the same rule the fit used, from
        # TRAINING free-driving speeds only.
        return IDMParams(v0=desired_speed_for(float(np.max(seg["v"])), free_train),
                         T=population.T, s0=population.s0, a=population.a, b=population.b)

    ade_lit, fde_lit = replay(lambda seg: TREIBER_2000)
    ade_fit, fde_fit = replay(fitted_for)

    idm = {
        "generated_by": "tools/exid_extract.py",
        "generated_on": dt.date.today().isoformat(),
        "code_commit": git_head(),
        "source": {"dataset": "exiD", "release": version},
        "method": {
            "model": "IDM, delta = 4 (src/traffic/idm.py)",
            "v0": f"free-driving speed: a vehicle's median speed while it has no leader "
                  f"or one more than {FREE_THW_S} s ahead, for >= {FREE_MIN_S} s, above "
                  f"{FREE_MIN_SPEED} m/s. A FOLLOWER's v0 is not observable; it is set to the "
                  "median free-driving speed among drivers faster than the follower's own "
                  "maximum, since a v0 below the speed it sustained makes IDM brake it",
            "s0": "held at the literature value. It only acts near standstill and exiD's "
                  "mainline hardly stops, so the data cannot see it",
            "fitted": list(FIT_FREE),
            "objective": "MAP: spacing error of the follower replayed behind its recorded "
                         f"leader (units of {GAP_SIGMA} m) plus a log-normal prior on the "
                         f"literature value (sigma {PRIOR_SIGMA} in log space), so parameters "
                         "a segment does not excite stay at the literature value",
            "why_not_five_free": "fitting all five let v0 trade against T and pushed most "
                                 "vehicles onto the search box; the acceleration objective of "
                                 "the v5.0 plan did the same -- see "
                                 "fit_diagnostics.acceleration_objective_at_bound",
            "segments": f"longest same-leader mainline stretch per vehicle, >= {FOLLOW_MIN_S} s, "
                        f"median time headway <= {FOLLOW_MAX_THW_S} s, sampled at {FIT_HZ} Hz",
            "search_box": {"lower": FIT_LOWER.as_dict(), "upper": FIT_UPPER.as_dict()},
            "split": "recordings with id % 5 == 4 are held out of every fit and used only "
                     "for the replay check below",
        },
        "literature_default": {"source": "Treiber, Hennecke & Helbing, Phys. Rev. E 62 (2000)",
                               **TREIBER_2000.as_dict()},
        "population_median": {
            **{k: round(float(getattr(population, k)), 3) for k in FIT_NAMES},
            "v0_note": "median of the per-follower v0 used in the fits",
        },
        "distribution": {
            "v0": {"from": "free driving, training recordings", **q(free_train, 2),
                   "log_mean": round(float(np.mean(np.log(free_train))), 4),
                   "log_std": round(float(np.std(np.log(free_train))), 4)},
            "s0": {"fixed": TREIBER_2000.s0},
            "fitted": {
                "n_vehicles": len(fits),
                "order": list(FIT_FREE),
                "quantiles": {k: q(P[:, FIT_NAMES.index(k)], 3) for k in FIT_FREE},
                "log_mean": [round(float(x), 4) for x in logP.mean(axis=0)],
                "log_cov": [[round(float(x), 5) for x in row] for row in np.cov(logP.T)],
            },
            "note": "sample v0 and (T, a, b) independently from these log-normals, "
                    "clip to the search box; s0 fixed",
            "free_driving_all_recordings_mps": q(free_all, 2),
        },
        "fit_diagnostics": {
            "spacing_rms_m": q([f["rms"] for f in fits], 3),
            "fraction_at_search_bound": at_bound,
            "acceleration_objective_at_bound": acc_at_bound,
        },
        "held_out_replay": {
            "segments": len(ade_lit),
            "what": "follower integrated behind the recorded leader from its recorded "
                    "initial state; |position error| vs the recording",
            "literature_default": {"ade_m": q(ade_lit), "fde_m": q(fde_lit)},
            "population_median": {"ade_m": q(ade_fit), "fde_m": q(fde_fit)},
        },
    }

    print(yaml.safe_dump({"merge": merge, "idm": idm}, sort_keys=False, allow_unicode=True))
    if a.dry_run:
        return
    header = ("# GENERATED by tools/exid_extract.py from the exiD release -- do not edit.\n"
              "# Summary statistics only (dataset licence: no redistribution of tracks).\n")
    (REPO / "config" / "exid_merge.yaml").write_text(
        header + yaml.safe_dump(merge, sort_keys=False, allow_unicode=True))
    (REPO / "config" / "idm_params.yaml").write_text(
        header + yaml.safe_dump(idm, sort_keys=False, allow_unicode=True))
    print("wrote config/exid_merge.yaml and config/idm_params.yaml")


if __name__ == "__main__":
    main()
