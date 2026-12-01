"""Arm D: a kinematic-bicycle trajectory optimised by IPOPT, judged like the others.

What D shares with arms A-C, so that C vs D compares the planning model and the
search and nothing else (DESIGN.md section 2):
  lanes        the same options as the grid: the lane it is in and the adjacent
               ones that exist here (planner/candidates.py, generate)
  objective    the same four cost terms with the same weights (planner/cost.py).
               Inside the solver, a peak and an RMS become epigraph variables
               (exact), and the time term -- a step at the moment a lane change
               completes -- becomes twice the time spent away from the target
               lane, normalised: equal to it for a quintic lane change, whose
               lateral offset averages exactly half its width when driven at
               constant speed (and about a hundredth of the horizon off when the
               speed changes). The options are
               then ranked by cost.evaluate itself, as the grid ranks its own.
  constraints  the envelope's six (planner/envelope.py) as NLP constraints at
               every node, and the traffic check's: the body grown by the arm's
               margin clear of every car the ego is responsible for, each
               predicted at constant velocity (planner/conflict.py). Then the
               dense trajectory has to pass Envelope.check and conflicts() --
               the same code the grid's candidates pass.
  fallback     the same declared fallback when no option survives
What differs: the model -- the kinematic bicycle (src/model/kinematic_bicycle.py)
with acceleration and steering integrated from jerk and steering rate -- and the
search, a continuous optimum per lane instead of the best of a fixed grid.

Nodes are the planning period apart: the plan is replaced every period, so its
inputs need change no more often. Stock IPOPT with its default options, silenced:
a baseline that converges badly flatters the method (DESIGN.md section 3).

Frames. The model integrates the rear axle; everything handed back is the CoG
(src/model/frames.py): position, speed and course of the CoG, its lateral and
longitudinal acceleration. `kappa` is the curvature the steering commands,
tan(delta)/L, and `kappa_rate` its rate: what the envelope's curvature and
steering-rate limits bound, and what the tracker's feed-forward steers by.
Straight roads only: the NLP is written in road coordinates.

Which way round, decided outside the solver. "Clear of a car" is "far enough
ahead or behind, OR to the side"; "past the drop" is "inside the through lanes".
A local optimiser cannot choose between such branches: started on the wrong
one it neither converges nor proves the problem infeasible, and runs to its
iteration limit. Handed both at once, 16 of the starts of design seeds 0-39 did
so on some option (3000 iterations, about 14 s). So each option is solved once
per way of passing the cars -- per gap of the target lane (_gaps) -- and the
cheapest survivor is kept: the local planners per homotopy class of de Groot et
al., "Topology-Driven Parallel Trajectory Optimization in Dynamic
Environments", IEEE T-RO 2024. What is left is "beside, OR in line": the switch
from the side to one fixed end of a car as the ego moves over, and from before
the drop to inside the through lanes. A solve that fails is counted, never
retried with something else.
"""
from __future__ import annotations

import time
from dataclasses import dataclass
from types import SimpleNamespace

import casadi as ca
import numpy as np

from ..model.frames import body_extents
from ..model.kinematic_bicycle import KinematicBicycleRates
from ..model.params import REFERENCE_CAR, VehicleParams
from ..road.road import Lane, MergeRoad
from .candidates import CandidateGrid, Sampled
from .conflict import Actor, MarginProfile, conflicts, responsible_for
from .cost import JERK_REF, URGENCY_CAP, CostWeights, evaluate
from .envelope import Envelope
from .search import TRAFFIC, Diagnostics, Plan, fallback_plan

NP = SimpleNamespace(atan=np.arctan, tan=np.tan, cos=np.cos, sin=np.sin, abs=np.abs)
CA = SimpleNamespace(atan=ca.atan, tan=ca.tan, cos=ca.cos, sin=ca.sin, abs=ca.fabs)
SOLVER = "solver"          # rejection reason: IPOPT did not converge
GAP = "gap_closed"         # rejection reason: the gap cannot hold the ego at the end
N_ACTOR = 7                # per car: s, v, length, lane centre, width, end, side
# IPOPT's documented default for constr_viol_tol, the constraint violation a
# converged solution may still carry (IPOPT options reference). Inequalities
# are held this far inside their bounds (see _Solver).
IPOPT_CONSTR_VIOL_TOL = 1e-4


def kinematics(x, omega, p: VehicleParams, m=NP) -> dict:
    """CoG quantities of a rear-axle state x = (X, Y, psi, v, a, delta) under
    steering rate omega. m is numpy (NP) or CasADi (CA)."""
    X, Y, psi, v, a, delta = (x[i] for i in range(6))
    k = p.lr / p.L
    tb = k * m.tan(delta)
    beta = m.atan(tb)
    cb = m.cos(beta)
    beta_rate = k * omega / (m.cos(delta) ** 2 * (1 + tb ** 2))
    V = v / cb
    course_rate = v * m.tan(delta) / p.L + beta_rate
    fore, aft, half_w = body_extents(p)
    sp, cp = m.abs(m.sin(psi)), m.abs(m.cos(psi))
    return {"s": X + p.lr * m.cos(psi), "d": Y + p.lr * m.sin(psi), "V": V,
            "course": psi + beta, "course_rate": course_rate,
            "a_lon": a / cb + v * m.sin(beta) * beta_rate / cb ** 2,
            "a_lat": V * course_rate,
            "half": max(fore, aft) * sp + half_w * cp,
            "long_sin": max(fore, aft) * m.sin(psi), "half_cos": half_w * m.cos(psi),
            "fore": fore * cp + half_w * sp, "aft": aft * cp + half_w * sp,
            "kappa": m.tan(delta) / p.L,
            "kappa_rate": omega / (m.cos(delta) ** 2 * p.L)}


def rear_axle_state(s0: float, d0: float, v0: float, acc0: float, dd0: float, ddd0: float,
                    p: VehicleParams) -> np.ndarray:
    """The rear-axle state whose CoG has this position, speed, course and path
    curvature (straight road; steady sideslip: the CoG path curvature of the
    kinematic bicycle is sin(beta)/lr)."""
    course = np.arctan(dd0)
    kappa = ddd0 / (1.0 + dd0 ** 2) ** 1.5
    beta = float(np.arcsin(np.clip(p.lr * kappa, -1.0, 1.0)))
    delta = float(np.clip(np.arctan(np.tan(beta) * p.L / p.lr), -p.delta_max, p.delta_max))
    beta = float(np.arctan(p.lr / p.L * np.tan(delta)))
    psi = course - beta
    return np.array([s0 - p.lr * np.cos(psi), d0 - p.lr * np.sin(psi), psi,
                     v0 * np.cos(beta), acc0 * np.cos(beta), delta])


# --------------------------------------------------------------------------- #
@dataclass(frozen=True)
class _Path:
    """The CoG path of a solved trajectory, read the way planner/candidates.py's
    PathCandidate is read: d, slope and second derivative by arc length."""

    target_lane: Lane
    s: np.ndarray
    d: np.ndarray
    slope: np.ndarray
    second: np.ndarray
    s_complete: float

    def _at(self, arr, s):
        keep = np.r_[True, np.diff(self.s) > 1e-9]
        return np.interp(s, self.s[keep], arr[keep])

    def d_of(self, s):
        return self._at(self.d, s)

    def slope_of(self, s):
        return self._at(self.slope, s)

    def curvature_rate_of(self, s):
        return self._at(self.second, s)


@dataclass(frozen=True)
class _Speed:
    t: np.ndarray
    s: np.ndarray
    v: np.ndarray
    a: np.ndarray

    @property
    def T(self) -> float:
        return float(self.t[-1])

    def s_of(self, tau):
        return np.interp(tau, self.t, self.s)

    def v_of(self, tau):
        return np.interp(tau, self.t, self.v)

    def a_of(self, tau):
        return np.interp(tau, self.t, self.a)


@dataclass(frozen=True)
class NlpCandidate:
    path: _Path
    speed: _Speed
    nodes: np.ndarray          # (N+1, 6) rear-axle states
    controls: np.ndarray       # (N, 2) jerk, steering rate


@dataclass(frozen=True)
class NlpDiagnostics(Diagnostics):
    iterations: tuple = ()     # per option, IPOPT iterations
    statuses: tuple = ()       # per option, IPOPT return status
    build_wall_s: float = 0.0  # building solvers this call: not planning, not in the delay


# --------------------------------------------------------------------------- #
class _IterationLimit(ca.Callback):
    """Stops IPOPT once `limit` iterations are done (None: IPOPT's own limit).
    Set per solve: a CasADi solver's options are fixed when it is built, and the
    limit depends on how many solves share the plan's time (NlpPlanner)."""

    def __init__(self, nx: int, ng: int, npar: int):
        ca.Callback.__init__(self)
        self.sizes = {"f": 1, "x": nx, "lam_x": nx, "g": ng, "lam_g": ng, "p": npar,
                      "lam_p": npar}
        self.limit, self.calls = None, 0
        self.construct("arm_d_iteration_limit", {})

    def get_n_in(self):
        return ca.nlpsol_n_out()

    def get_n_out(self):
        return 1

    def get_name_in(self, i):
        return ca.nlpsol_out(i)

    def get_name_out(self, i):
        return "stop"

    def get_sparsity_in(self, i):
        return ca.Sparsity.dense(self.sizes[ca.nlpsol_out(i)], 1)

    def eval(self, arg):
        # Called once before the first iteration and once after each.
        self.calls += 1
        return [1 if self.limit is not None and self.calls > self.limit else 0]


class _Solver:
    """One NLP for N nodes and n cars; everything that varies is a parameter.
    `stays`: the option ends in the lane that ends."""

    def __init__(self, n: int, n_cars: int, sub: int, p: VehicleParams, stays: bool):
        self.n, self.n_cars, self.sub = n, n_cars, sub
        F = KinematicBicycleRates(p).discretiser("rk4")
        nx, nu = 6, 2
        nX, nU = nx * (n + 1), nu * n
        nz = nX + nU + n + 2
        z = ca.MX.sym("z", nz)
        X = ca.reshape(z[:nX], nx, n + 1)
        U = ca.reshape(z[nX:nX + nU], nu, n)
        apart = z[nX + nU:nX + nU + n]      # |target - d| / width per interval (epigraph)
        rms, peak = z[-2], z[-1]
        # Parameters: x0, h, target d, merge / time switches, 1/width of the lane
        # change, v_ref, the four weights, road (drop, right edge before and
        # after, left edge), margins lon and lat per node, then the cars.
        npar = 6 + 1 + 1 + 2 + 1 + 1 + 4 + 4 + 2 * (n + 1) + N_ACTOR * n_cars
        q = ca.MX.sym("q", npar)
        i = 0

        def take(k):
            nonlocal i
            out = q[i:i + k]
            i += k
            return out
        x0, h, d_t = take(6), take(1), take(1)
        merge_on, time_on, inv_width, v_ref = take(1), take(1), take(1), take(1)
        w_merge, w_speed, w_comfort, w_time = (take(1) for _ in range(4))
        drop, right0, right1, left = (take(1) for _ in range(4))
        m_lon, m_lat = take(n + 1), take(n + 1)
        cars = ca.reshape(take(N_ACTOR * n_cars), N_ACTOR, n_cars) if n_cars else None

        g, lbg, ubg = [], [], []

        def keep(expr, lo, hi):
            # An inequality is kept IPOPT's own violation tolerance inside its
            # bound, so a converged solution is inside the bound itself and the
            # exact checks after the solve see what the solver promised.
            lo, hi = np.asarray(lo, dtype=float), np.asarray(hi, dtype=float)
            if not np.array_equal(lo, hi):
                lo = np.where(np.isfinite(lo), lo + IPOPT_CONSTR_VIOL_TOL, lo)
                hi = np.where(np.isfinite(hi), hi - IPOPT_CONSTR_VIOL_TOL, hi)
            g.append(expr)
            lbg.append(lo)
            ubg.append(hi)

        inf = np.inf
        keep(X[:, 0] - x0, [0.0] * nx, [0.0] * nx)
        lat_sq, away = [], 0
        node, clear, drop_ok = [], [], []
        for k in range(n + 1):
            # At a node the steering rate changes: the envelope's samples see the
            # end of the last interval and the start of the next, so both count.
            rates = [U[1, k - 1]] if k > 0 else []
            rates += [U[1, k]] if k < n else []
            for omega in rates:
                c = kinematics(X[:, k], omega, p, CA)
                keep(c["a_lat"] - peak, -inf, 0.0)          # |a_lat| <= peak,
                keep(-c["a_lat"] - peak, -inf, 0.0)         # as a smooth pair
                keep(c["a_lat"], -p.a_lat_max, p.a_lat_max)
                keep(c["a_lon"] ** 2 + c["a_lat"] ** 2, -inf, (p.mu * p.g) ** 2)
                # Steering rate: |d kappa/dt| <= delta_rate_max / L (envelope).
                keep(c["kappa_rate"], -p.kappa_rate_max, p.kappa_rate_max)
            if k < n:
                keep(X[:, k + 1] - F(X[:, k], U[:, k], h), [0.0] * nx, [0.0] * nx)
                lat_sq.append(U[0, k] ** 2)
                # Distance from the target lane, never negative: overshooting it
                # must not buy time.
                keep(apart[k] - inv_width * (d_t - c["d"]), 0.0, inf)
                keep(apart[k] + inv_width * (d_t - c["d"]), 0.0, inf)
                away += h * apart[k]
                # Speed inside the interval is the exact polynomial v + a*tau +
                # j*tau^2/2: no reversing at any of the envelope's sample times.
                for i in range(1, sub):
                    tau = h * i / sub
                    keep(X[3, k] + X[4, k] * tau + 0.5 * U[0, k] * tau ** 2, 0.0, inf)
            keep(c["V"], 0.0, p.v_max_abs)
            # Road edges against the body's reach across the lane, longest end
            # times |sin(psi)| plus half width times cos(psi) (frames.py): the
            # |.| split into both signs, each smooth.
            for sign in (1.0, -1.0):
                reach = sign * c["long_sin"] + c["half_cos"]
                keep(left - (c["d"] + reach), 0.0, inf)
                keep((c["d"] - reach) - right0, 0.0, inf)
            drop_ok.append((drop - c["s"], (c["d"] - c["half"]) - right1))
            # Clear of a car on either lane axis -- the two lane-aligned separating
            # axes of planner/conflict.py's test, with the ego's rectangle grown
            # by the margin as there. Apart on one of them is apart: at the end
            # of the car this solve keeps to (+1 ahead of the ego, -1 behind),
            # or on the side it keeps to (+1: the car's lane is to the left).
            t_k = k * h
            fore, aft, half_w = body_extents(p)
            cpsi, spsi = ca.cos(X[2, k]), ca.fabs(ca.sin(X[2, k]))
            ex = c["s"] + 0.5 * (fore - aft) * ca.cos(X[2, k])
            ey = c["d"] + 0.5 * (fore - aft) * ca.sin(X[2, k])
            h_len, h_wid = 0.5 * (fore + aft) + m_lon[k], half_w + m_lat[k]
            row = []
            for j in range(n_cars):
                dx = cars[0, j] + cars[1, j] * t_k - ex
                dy = cars[3, j] - ey
                hl, hw = 0.5 * cars[2, j], 0.5 * cars[4, j]
                row.append((cars[5, j] * dx - (hl + h_len * cpsi + h_wid * spsi),
                            cars[6, j] * dy - (hw + h_len * spsi + h_wid * cpsi)))
            clear.append(row)
        # Over each interval, not just at its nodes: clear ahead-or-behind at both
        # ends, or clear to the side at both ends. Clear ahead at one node and to
        # the side at the next can cut the corner in between. (Along one axis the
        # gap would have to change sign within 0.1 s, a closing speed no car has;
        # conflicts() on the dense samples checks that anyway.)
        for k in range(n):
            a, b = drop_ok[k], drop_ok[k + 1]
            if stays:
                # Ending in the lane that ends, never reversing: before the drop
                # throughout. The other branch cannot be the one that holds.
                keep(b[0], 0.0, inf)
            else:
                keep(ca.fmax(b[0], ca.fmin(a[1], b[1])), 0.0, inf)   # before, or inside
            for j in range(n_cars):
                (lon_a, lat_a), (lon_b, lat_b) = clear[k][j], clear[k + 1][j]
                keep(ca.fmax(ca.fmin(lon_a, lon_b), ca.fmin(lat_a, lat_b)), 0.0, inf)
        end = kinematics(X[:, n], U[1, n - 1], p, CA)
        keep(end["d"] - d_t, 0.0, 0.0)              # in the target lane's centre,
        keep(X[2, n], 0.0, 0.0)                     # aligned with it,
        keep(X[5, n], 0.0, 0.0)                     # wheel straight
        keep(rms ** 2 - ca.sum1(ca.vertcat(*lat_sq)) / n, 0.0, inf)
        T = n * h
        merge = merge_on * drop / ca.fmax(drop - end["s"], drop / URGENCY_CAP)
        speed = ((end["V"] - v_ref) / v_ref) ** 2
        comfort = rms / JERK_REF + peak / p.a_lat_max
        timing = time_on * 2.0 * away / T
        cost = w_merge * merge + w_speed * speed + w_comfort * comfort + w_time * timing

        lbx = np.full(nz, -inf)
        ubx = np.full(nz, inf)
        lbx[3:nx * (n + 1):nx] = 0.0                      # no reversing
        lbx[5:nx * (n + 1):nx] = -(p.delta_max - IPOPT_CONSTR_VIOL_TOL)   # the steering stop
        ubx[5:nx * (n + 1):nx] = p.delta_max - IPOPT_CONSTR_VIOL_TOL
        lbx[nX + nU:] = 0.0
        self.lbx, self.ubx = lbx, ubx
        self.lbg = np.concatenate([np.atleast_1d(np.asarray(b, dtype=float)) for b in lbg])
        self.ubg = np.concatenate([np.atleast_1d(np.asarray(b, dtype=float)) for b in ubg])
        self.nz, self.npar = nz, npar
        self.limit = _IterationLimit(nz, self.lbg.size, npar)
        self.solver = ca.nlpsol("arm_d", "ipopt",
                                {"x": z, "p": q, "f": cost, "g": ca.vertcat(*g)},
                                {"expand": True, "print_time": False,
                                 "iteration_callback": self.limit,
                                 "ipopt": {"print_level": 0, "sb": "yes"}})
        # The dense trajectory the checks read: the same discretiser, `sub`
        # steps per interval, from each node with that interval's inputs.
        hh = ca.MX.sym("h")
        xs = [X[:, 0]]
        for k in range(n):
            x = X[:, k]
            for _ in range(sub):
                x = F(x, U[:, k], hh / sub)
                xs.append(x)
        self.dense = ca.Function("arm_d_dense", [z, hh], [ca.horzcat(*xs)]).expand()

    def solve(self, z0: np.ndarray, q: np.ndarray, max_iter: int | None = None):
        self.limit.limit, self.limit.calls = max_iter, 0
        sol = self.solver(x0=z0, p=q, lbx=self.lbx, ubx=self.ubx, lbg=self.lbg, ubg=self.ubg)
        st = self.solver.stats()
        return np.asarray(sol["x"]).ravel(), bool(st["success"]), int(st["iter_count"]), \
            str(st["return_status"])


def _reachable(cars, here: Lane, target: Lane, s0: float, horizon: float, m_lon: float,
               p: VehicleParams) -> list:
    """The cars the NLP has to keep clear of for one lane option: in the lane it
    leaves or the lane it enters, and close enough to meet within the horizon.

    Close enough: one ahead the ego can reach at its top speed, one behind that
    can reach the ego at its own speed (the ego cannot go backwards), margin and
    bodies included. Every other car is still checked -- by conflicts() on the
    dense trajectory, against everyone the ego is responsible for -- so leaving
    it out of the NLP changes the cost of solving, never the verdict.
    """
    fore, aft, _ = body_extents(p)
    out = []
    for c in cars:
        if c.lane not in (here.index, target.index):
            continue
        ahead = (c.s - 0.5 * c.length) - (s0 + fore)
        behind = (s0 - aft) - (c.s + 0.5 * c.length)
        if ahead > p.v_max_abs * horizon + m_lon or behind > c.v * horizon + m_lon:
            continue
        out.append(c)
    return out


_SOLVERS: dict = {}


def _solver(n: int, n_cars: int, sub: int, p: VehicleParams,
            stays: bool) -> tuple[_Solver, float]:
    key = (n, n_cars, sub, p, stays)
    if key in _SOLVERS:
        return _SOLVERS[key], 0.0
    t0 = time.perf_counter()
    _SOLVERS[key] = _Solver(n, n_cars, sub, p, stays)
    return _SOLVERS[key], time.perf_counter() - t0


def _gaps(near: list, target: Lane, s0: float, d0: float, lane_d: dict, changing: bool):
    """The ways one lane option can pass the cars its NLP sees, one solve each:
    (end, side, gap) with +1 / -1 per car and the two cars bounding the gap.

    Changing lanes, the gaps of the target lane: behind all its cars, between
    two neighbours, or ahead of all. Every other car keeps the end the ego is
    at now. Beside a car, the ego is on the side its manoeuvre puts it: a
    target-lane car on the side the ego comes from, any other car on the side
    of its own lane as seen from the target lane."""
    side = [float(np.sign(lane_d[c.lane] - (d0 if c.lane == target.index else target.d_center)))
            for c in near]
    now = {c.id: 1.0 if c.s >= s0 else -1.0 for c in near}
    lane_cars = sorted((c for c in near if c.lane == target.index), key=lambda c: c.s)
    if not changing:
        lane_cars = []                       # already there: the order it has now
    for g in range(len(lane_cars) + 1):
        end = dict(now)
        end.update({c.id: -1.0 for c in lane_cars[:g]})
        end.update({c.id: 1.0 for c in lane_cars[g:]})
        gap = (lane_cars[g - 1] if g else None, lane_cars[g] if g < len(lane_cars) else None)
        yield [end[c.id] for c in near], side, gap


def _gap_open(gap: tuple, s0: float, v0: float, T: float, m_lon_end: float,
              p: VehicleParams) -> bool:
    """Whether the end of the horizon can find the ego in this gap, on the
    NLP's own constraints: it ends centred and aligned in the target lane, so
    there it must be clear behind the car ahead of the gap and ahead of the one
    behind, margin included; and it can get no further than full acceleration
    within friction up to top speed, no less far than braking at the friction
    limit. A necessary condition -- a gap that passes can still fail -- but for
    one approximation: the braking side counts distance driven as distance
    along the road, which a lane change's heading shortens by some decimetres.
    A gap feasible only by that much is not solved."""
    behind, ahead = gap
    fore, aft, _ = body_extents(p)
    a = p.mu * p.g
    t_acc = min(T, max(p.v_max_abs - v0, 0.0) / a)
    s_max = s0 + v0 * t_acc + 0.5 * a * t_acc ** 2 + max(v0 + a * t_acc, 0.0) * (T - t_acc)
    t_stop = min(T, v0 / a)
    s_min = s0 + v0 * t_stop - 0.5 * a * t_stop ** 2
    lo = s_min if behind is None else max(
        s_min, behind.s + behind.v * T + 0.5 * behind.length + aft + m_lon_end)
    hi = s_max if ahead is None else min(
        s_max, ahead.s + ahead.v * T - 0.5 * ahead.length - fore - m_lon_end)
    return lo <= hi


# --------------------------------------------------------------------------- #
class NlpPlanner:
    """Arm D. Keeps each gap's last solution to warm-start the next plan, so a
    fresh planner belongs to each run.

    `deadline_s` and `delay`: when a plan's answer stops being of use, and how
    the loop counts a solve's time (sim/latency.py, arm D's factors). The
    solves of one plan share the deadline equally, each stopped once its share
    is spent (sim/loop.py, arm_d_planner, says which deadline). Counted, not
    timed, so a plan is the same on any machine and with the delay applied or
    not. Without them, IPOPT's own limit -- for measuring those factors."""

    def __init__(self, node_dt: float, params: VehicleParams = REFERENCE_CAR,
                 deadline_s: float | None = None, delay=None):
        self.node_dt, self.p = float(node_dt), params
        self.deadline_s, self.delay = deadline_s, delay
        self.previous: dict[tuple, tuple[np.ndarray, np.ndarray, np.ndarray]] = {}

    def _iteration_limit(self, n_solves: int, n_cars: int) -> int | None:
        """Iterations one solve may take: its equal share of the deadline after
        the plan's fixed cost, at the counted cost of one iteration with these
        cars. A solve that needs more is stopped and counted as not solved."""
        if self.deadline_s is None:
            return None
        d = self.delay
        share = (self.deadline_s - d.seconds_fixed) / n_solves
        return max(1, int(share // (d.seconds_per_unit + n_cars * d.seconds_per_traffic_unit)))

    # The same call as planner/search.py's plan(), so the loop can run either.
    # `carry` is not needed here: the grid needs it because a fixed-length rung
    # restarted every cycle never ends; D re-optimises from where the car is,
    # and its time term charges the time still away from the lane centre --
    # all of it, down to the last decimetre (plan(), `remainder`).
    def plan(self, road: MergeRoad, s0: float, d0: float, v0: float, acc0: float, *,
             v_ref: float, envelope: Envelope | None = None, grid: CandidateGrid | None = None,
             weights: CostWeights | None = None, params: VehicleParams | None = None,
             dd0: float = 0.0, ddd0: float = 0.0, dt: float = 0.02, method: str = "nlp",
             carry=None, actors: tuple[Actor, ...] = (),
             margin: MarginProfile | None = None) -> Plan:
        p = params or self.p
        if road.curve.max_abs_kappa > 0.0:
            raise NotImplementedError("arm D is written in road coordinates: straight roads only")
        grid = grid or CandidateGrid()
        envelope = envelope or Envelope(p, road)
        weights = weights or CostWeights()
        margin = margin or MarginProfile.zero()
        n = int(round(grid.horizon / self.node_dt))
        h = grid.horizon / n
        x0 = rear_axle_state(s0, d0, v0, acc0, dd0, ddd0, p)
        here = min(road.lanes, key=lambda lane: abs(lane.d_center - d0))
        lanes = [lane for lane in road.lanes
                 if abs(lane.index - here.index) <= 1 and bool(np.all(lane.exists_at(s0)))]
        cars = responsible_for(actors, road, s0, d0, dd0, p)
        lane_d = {lane.index: lane.d_center for lane in road.through}
        sub = int(round(h / dt))
        t_nodes = np.arange(n + 1) * h
        m_lon, m_lat = margin.at(t_nodes)

        # First the solves this plan makes -- per lane option, per gap -- then
        # each one solved, so their number is known when the time is shared.
        rejections = {SOLVER: 0, TRAFFIC: 0}
        n_options, solves, build = 0, [], 0.0
        for lane in lanes:
            changing = abs(d0 - lane.d_center) > 0.5 * lane.width
            width = abs(lane.d_center - d0)
            # The time term holds while ANY of the move to the lane centre is
            # left, as the grid's does (every grid path, carried lane changes
            # included, finishes at its own s_complete). Held only beyond half a
            # lane, the last of a lane change cost nothing, was put off by every
            # replan and never finished (2026-12-01, design seed 2: the ego
            # hovered 0.9 m off the centre for 6 s). Below the solver's own
            # tolerance it is done. Measured in lane widths, not in what is left:
            # a whole lane change is the same either way, and a small remainder
            # divided by itself made the NLP ill-conditioned (0.2 mm off the
            # centre ran to 3000 iterations). A part-done lane change is charged
            # its remaining fraction, where the grid charges its remaining time.
            remainder = width > IPOPT_CONSTR_VIOL_TOL
            if lane.is_dropping and v0 ** 2 / (2.0 * p.mu * p.g) > road.drop_at - s0:
                n_options += 1
                # Staying needs a stop before the drop, and braking at the
                # friction limit cannot make one: infeasible on the NLP's own
                # constraints. IPOPT does not prove that, it runs to its
                # iteration limit, so it is not asked. The grid's stopping
                # candidates fail the same road check.
                rejections["road_bounds"] = rejections.get("road_bounds", 0) + 1
                continue
            near = _reachable(cars, here, lane, s0, grid.horizon, float(np.max(m_lon)), p)
            solver, built = _solver(n, len(near), sub, p, lane.is_dropping)
            build += built
            road_q = [h, lane.d_center, float(lane.is_dropping), float(remainder),
                      (1.0 / lane.width) if remainder else 0.0, v_ref,
                      weights.merge, weights.speed, weights.comfort, weights.time,
                      road.drop_at, road.dropping.d_center - 0.5 * road.dropping.width,
                      road.through[0].d_center - 0.5 * road.through[0].width, road.d_left_edge]
            for end, side, gap in _gaps(near, lane, s0, d0, lane_d, changing):
                n_options += 1
                if not _gap_open(gap, s0, v0, grid.horizon, float(m_lon[-1]), p):
                    # Infeasible on the NLP's own constraints; IPOPT would not
                    # prove it but run to its limit (module docstring).
                    rejections[GAP] = rejections.get(GAP, 0) + 1
                    continue
                q = np.concatenate([
                    x0, road_q, m_lon, m_lat,
                    np.ravel([[c.s, c.v, c.length, lane_d[c.lane], c.width, e, si]
                              for c, e, si in zip(near, end, side)]) if near else []])
                key = (lane.index, *(c.id if c is not None else None for c in gap))
                solves.append((lane, solver, q, key, gap, len(near)))

        survivors, iters, statuses, n_in_nlp = [], [], [], []
        for lane, solver, q, key, gap, n_cars in solves:
            z, ok, it, status = solver.solve(
                self._guess(key, lane, gap, x0, n, h, p, road.drop_at), q,
                self._iteration_limit(len(solves), n_cars))
            iters.append(it)
            statuses.append(status)
            n_in_nlp.append(n_cars)
            if not ok:
                rejections[SOLVER] += 1
                continue
            nodes = z[:6 * (n + 1)].reshape(n + 1, 6)
            controls = z[6 * (n + 1):6 * (n + 1) + 2 * n].reshape(n, 2)
            sam = sample(road, lane, np.asarray(solver.dense(z, h)).T, nodes, controls, h, p, d0)
            # Any converged solution seeds this gap's next solve, kept or not:
            # a starting point only, it cannot change what the checks decide.
            self.previous[key] = (nodes, controls, sam.s.copy())
            verdict = envelope.check(sam)
            if not verdict.feasible:
                rejections[verdict.binding] = rejections.get(verdict.binding, 0) + 1
                continue
            # Every car the ego is responsible for, not just the ones the NLP saw.
            if conflicts(sam, cars, road, p, margin):
                rejections[TRAFFIC] += 1
                continue
            survivors.append((evaluate(sam, road, v_ref, p.a_lat_max, weights), sam))

        work = int(sum(iters))
        diag = dict(n_candidates=n_options, rejections=rejections, method="nlp",
                    work_units=work,
                    traffic_work=int(sum(i * k for i, k in zip(iters, n_in_nlp))),
                    iterations=tuple(iters), statuses=tuple(statuses), build_wall_s=build)
        if not survivors:
            return Plan(trajectory=fallback_plan(road, s0, d0, v0, acc0, grid.horizon, dt),
                        diagnostics=NlpDiagnostics(n_survivors=0, cost=None, fallback=True, **diag))
        cost, best = min(survivors, key=lambda pair: pair[0].total)
        return Plan(trajectory=best,
                    diagnostics=NlpDiagnostics(n_survivors=len(survivors), cost=cost,
                                               fallback=False, **diag))

    def _guess(self, key: tuple, lane: Lane, gap: tuple, x0: np.ndarray, n: int, h: float,
               p: VehicleParams, drop_at: float) -> np.ndarray:
        """This gap's last solution, moved along to where the car is now; or, the
        first time, a quintic to the lane centre over the horizon, at the one
        constant acceleration (within friction) that ends the horizon in the
        gap: midway between the cars bounding it, or just clear of the one
        there is, and short of the drop in the lane that ends. A seed for the
        optimiser, not a plan."""
        t = np.arange(n + 1) * h
        if key in self.previous:
            nodes, controls, s_prev = self.previous[key]
            tau = float(np.interp(x0[0] + p.lr * np.cos(x0[2]), s_prev,
                                  np.linspace(0.0, n * h, s_prev.size)))
            X = np.array([np.interp(t + tau, t, nodes[:, j]) for j in range(6)]).T
            U = np.array([np.interp(t[:-1] + tau, t[:-1], controls[:, j]) for j in range(2)]).T
        else:
            T, v = t[-1], x0[3]
            fore, aft, _ = body_extents(p)
            behind, ahead = gap
            lo = behind.s + behind.v * T + 0.5 * behind.length + aft if behind else -np.inf
            hi = ahead.s + ahead.v * T - 0.5 * ahead.length - fore if ahead else np.inf
            if lane.is_dropping:
                hi = min(hi, drop_at - fore)
            s_start = x0[0] + p.lr * np.cos(x0[2])
            s_end = s_start + v * T
            if np.isfinite(lo) and np.isfinite(hi):
                s_end = 0.5 * (lo + hi)
            else:
                s_end = min(max(s_end, lo), hi)
            acc = float(np.clip(2.0 * (s_end - s_start - v * T) / T ** 2, -p.mu * p.g, p.mu * p.g))
            vel = np.maximum(v + acc * t, 0.0)
            # Stopped, it stays stopped: the distance stops growing.
            t_run = np.minimum(t, -v / acc) if acc < 0.0 else t
            u = t / T
            shape = 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5
            X = np.zeros((n + 1, 6))
            X[:, 0] = x0[0] + v * t_run + 0.5 * acc * t_run ** 2
            X[:, 1] = x0[1] + (lane.d_center - x0[1]) * shape
            X[:, 3] = vel
            X[:, 4] = np.where(vel > 0.0, acc, 0.0)
            U = np.zeros((n, 2))
        X[0] = x0
        return np.concatenate([X.ravel(), U.ravel(), np.zeros(n + 2)])


def sample(road: MergeRoad, lane: Lane, xs: np.ndarray, nodes: np.ndarray,
           controls: np.ndarray, h: float, p: VehicleParams, d0: float) -> Sampled:
    """A Sampled from the dense rear-axle states `xs` (the solver's `dense`):
    CoG quantities throughout. A sample at a node takes the next interval's
    steering rate, as the NLP's own constraints at that node do."""
    sub = (xs.shape[0] - 1) // controls.shape[0]
    om = np.r_[np.repeat(controls[:, 1], sub), controls[-1, 1]]
    t = np.arange(xs.shape[0]) * (h / sub)
    c = kinematics(xs.T, om, p, NP)
    slope = np.tan(c["course"])
    path_kappa = c["course_rate"] / np.maximum(c["V"], p.v_eps)
    second = path_kappa * (1.0 + slope ** 2) ** 1.5
    if abs(d0 - lane.d_center) > IPOPT_CONSTR_VIOL_TOL:
        # The time term's own reading of when the lane change is done (module
        # docstring): twice the normalised time spent away from the lane, the
        # distance unsigned as in the NLP -- overshooting the centre is away too.
        away = np.abs(lane.d_center - c["d"]) / lane.width
        t_done = float(np.clip(2.0 * np.trapezoid(away, t), 0.0, t[-1]))
        s_complete = float(np.interp(t_done, t, c["s"]))
    else:
        s_complete = float(c["s"][0])
    x, y = road.to_global(c["s"], c["d"])
    return Sampled(t=t, s=c["s"], d=c["d"], v=c["V"], a_lon=c["a_lon"],
                   jerk=np.gradient(c["a_lon"], t), kappa=c["kappa"],
                   kappa_rate=c["kappa_rate"], a_lat=c["a_lat"],
                   a_lat_rate=np.gradient(c["a_lat"], t), x=np.asarray(x), y=np.asarray(y),
                   psi=c["course"], psi_rel=xs[:, 2],
                   candidate=NlpCandidate(path=_Path(lane, c["s"], c["d"], slope, second,
                                                     s_complete),
                                          speed=_Speed(t, c["s"], c["V"], c["a_lon"]),
                                          nodes=nodes, controls=controls))
