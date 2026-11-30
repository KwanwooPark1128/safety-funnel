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
               constant speed (and to within a hundredth of the horizon on the
               grid's rungs otherwise). The options are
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

The NLP is the one non-smooth thing here: "clear of a car" is "far enough ahead
or behind, OR far enough to the side", written max(lon, lat) >= 0, as is "past
the drop, inside the through lanes". IPOPT is handed it as is; a solve that
fails is counted, never retried with something else.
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
N_ACTOR = 5                # per car: s, v, length, lane centre, width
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
class _Solver:
    """One NLP for N nodes and n cars; everything that varies is a parameter."""

    def __init__(self, n: int, n_cars: int, sub: int, p: VehicleParams):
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
            # by the margin as there. Apart on one of them is apart.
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
                row.append((ca.fmax(dx, -dx) - (hl + h_len * cpsi + h_wid * spsi),
                            ca.fmax(dy, -dy) - (hw + h_len * spsi + h_wid * cpsi)))
            clear.append(row)
        # Over each interval, not just at its nodes: clear ahead-or-behind at both
        # ends, or clear to the side at both ends. Clear ahead at one node and to
        # the side at the next can cut the corner in between. (Along one axis the
        # gap would have to change sign within 0.1 s, a closing speed no car has;
        # conflicts() on the dense samples checks that anyway.)
        for k in range(n):
            a, b = drop_ok[k], drop_ok[k + 1]
            keep(ca.fmax(b[0], ca.fmin(a[1], b[1])), 0.0, inf)   # before the drop, or inside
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
        self.solver = ca.nlpsol("arm_d", "ipopt",
                                {"x": z, "p": q, "f": cost, "g": ca.vertcat(*g)},
                                {"expand": True, "print_time": False,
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

    def solve(self, z0: np.ndarray, q: np.ndarray):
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


def _solver(n: int, n_cars: int, sub: int, p: VehicleParams) -> tuple[_Solver, float]:
    key = (n, n_cars, sub, p)
    if key in _SOLVERS:
        return _SOLVERS[key], 0.0
    t0 = time.perf_counter()
    _SOLVERS[key] = _Solver(n, n_cars, sub, p)
    return _SOLVERS[key], time.perf_counter() - t0


# --------------------------------------------------------------------------- #
class NlpPlanner:
    """Arm D. Keeps each lane's last solution to warm-start the next plan, so a
    fresh planner belongs to each run."""

    def __init__(self, node_dt: float, params: VehicleParams = REFERENCE_CAR):
        self.node_dt, self.p = float(node_dt), params
        self.previous: dict[int, tuple[np.ndarray, np.ndarray, np.ndarray]] = {}

    # The same call as planner/search.py's plan(), so the loop can run either.
    # `carry` is not needed here: the grid needs it because a fixed-length rung
    # restarted every cycle never ends; D re-optimises from where the car is,
    # its time term charges the time still away, and it starts from its last
    # solution, so it finishes a lane change rather than restarting it.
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

        survivors, iters, statuses, n_in_nlp, build = [], [], [], [], 0.0
        rejections = {SOLVER: 0, TRAFFIC: 0}
        for lane in lanes:
            changing = abs(d0 - lane.d_center) > 0.5 * lane.width
            width = abs(lane.d_center - d0)
            if lane.is_dropping and v0 ** 2 / (2.0 * p.mu * p.g) > road.drop_at - s0:
                # Staying needs a stop before the drop, and braking at the
                # friction limit cannot make one: infeasible on the NLP's own
                # constraints. IPOPT does not prove that, it runs to its
                # iteration limit, so it is not asked. The grid's stopping
                # candidates fail the same road check.
                rejections["road_bounds"] = rejections.get("road_bounds", 0) + 1
                continue
            near = _reachable(cars, here, lane, s0, grid.horizon, float(np.max(m_lon)), p)
            n_in_nlp.append(len(near))
            solver, built = _solver(n, len(near), sub, p)
            build += built
            q = np.concatenate([
                x0, [h, lane.d_center, float(lane.is_dropping), float(changing),
                     (1.0 / width) if changing else 0.0, v_ref,
                     weights.merge, weights.speed, weights.comfort, weights.time,
                     road.drop_at, road.dropping.d_center - 0.5 * road.dropping.width,
                     road.through[0].d_center - 0.5 * road.through[0].width, road.d_left_edge],
                m_lon, m_lat,
                np.ravel([[c.s, c.v, c.length, lane_d[c.lane], c.width] for c in near])
                if near else []])
            z, ok, it, status = solver.solve(self._guess(lane, x0, n, h, p), q)
            iters.append(it)
            statuses.append(status)
            if not ok:
                rejections[SOLVER] += 1
                continue
            nodes = z[:6 * (n + 1)].reshape(n + 1, 6)
            controls = z[6 * (n + 1):6 * (n + 1) + 2 * n].reshape(n, 2)
            sam = sample(road, lane, np.asarray(solver.dense(z, h)).T, nodes, controls, h, p, d0)
            # Any converged solution seeds this lane's next solve, kept or not:
            # a starting point only, it cannot change what the checks decide.
            self.previous[lane.index] = (nodes, controls, sam.s.copy())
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
        diag = dict(n_candidates=len(lanes), rejections=rejections, method="nlp",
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

    def _guess(self, lane: Lane, x0: np.ndarray, n: int, h: float, p: VehicleParams) -> np.ndarray:
        """The lane's last solution, moved along to where the car is now; or, the
        first time, constant speed and a quintic to the lane centre over the
        horizon -- a seed for the optimiser, not a plan."""
        t = np.arange(n + 1) * h
        if lane.index in self.previous:
            nodes, controls, s_prev = self.previous[lane.index]
            tau = float(np.interp(x0[0] + p.lr * np.cos(x0[2]), s_prev,
                                  np.linspace(0.0, n * h, s_prev.size)))
            X = np.array([np.interp(t + tau, t, nodes[:, j]) for j in range(6)]).T
            U = np.array([np.interp(t[:-1] + tau, t[:-1], controls[:, j]) for j in range(2)]).T
        else:
            u = t / t[-1]
            shape = 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5
            X = np.zeros((n + 1, 6))
            X[:, 0] = x0[0] + x0[3] * t
            X[:, 1] = x0[1] + (lane.d_center - x0[1]) * shape
            X[:, 3] = x0[3]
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
    changing = abs(d0 - lane.d_center) > 0.5 * lane.width
    if changing:
        # The time term's own reading of when the lane change is done (module
        # docstring): twice the normalised time spent away from the lane.
        away = np.sign(lane.d_center - d0) * (lane.d_center - c["d"]) / abs(lane.d_center - d0)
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
