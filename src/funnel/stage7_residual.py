"""Independent residual calibration of time-aligned synthetic tracking error.

The existing fit remains frozen. No computational-release latency is included.
"""
from __future__ import annotations
from dataclasses import dataclass
from pathlib import Path
from hashlib import sha256
import math
import numpy as np
import yaml
from .fit import TrackingCase, DESIGN_T_BANDS_S, sampling_ranges, evaluate_tracking_bounds
from .characterise import track_plan
from .margin import MarginProfile
from ..planner.candidates import Candidate, make_path, make_speed
from ..road import MergeRoad
from ..sim.sensor import NOISE_LEVELS
from ..tracker import Reference

SPLITS = {'calibration': (8100, 8499), 'validation': (8500, 8899), 'validation_c2': (12000, 12399), 'validation_global': (13000, 13399)}
EPSILON = 0.05
STATUS = 'experimental_temporal_tracking_no_computational_latency_cv_undercoverage'
STATUS_C2 = 'experimental_temporal_tolerance_rank_no_computational_latency_cv_new_recording'
STATUS_NEW_CV = 'experimental_temporal_tracking_whole_plan_undercoverage_no_computational_latency_cv_new_recording'


def sample_case(seed: int, split: str) -> TrackingCase:
    if split not in SPLITS or isinstance(seed, bool) or not isinstance(seed, int):
        raise ValueError('invalid Stage7 tracking split or seed')
    lo, hi = SPLITS[split]
    if not lo <= seed <= hi:
        raise ValueError('seed outside declared Stage7 split')
    rng = np.random.default_rng(seed)
    ranges = sampling_ranges()
    v0 = float(rng.uniform(*ranges['v0_mps']))
    dv = float(rng.uniform(*ranges['speed_offset_mps']))
    band = int(rng.integers(3))
    duration = float(rng.uniform(*DESIGN_T_BANDS_S[band]))
    noise = 'small' if rng.random() < .5 else 'large'
    road = MergeRoad()
    cand = Candidate(make_path(road, road.through[0], 40., road.dropping.d_center,
                               0., 0., v0 * duration),
                     make_speed(40., v0, 0., v0 + dv, 7.))
    return TrackingCase(seed, split, road, cand.sample(road, dt=.02, T=7.),
                        noise, NOISE_LEVELS[noise], v0, dv, duration)


def temporal_errors(sampled, deviation):
    """Recover temporal position error from logged geometric path deviation."""
    ref = Reference.from_sampled(sampled, t0=0.)
    t = np.asarray(deviation.t, dtype=float)
    lon = np.asarray(deviation.e_lon, dtype=float)
    geometric = np.asarray(deviation.e_lat, dtype=float)
    if t.ndim != 1 or t.shape != lon.shape or t.shape != geometric.shape:
        raise ValueError('tracking arrays must match')
    if not all(np.all(np.isfinite(a)) for a in (t, lon, geometric)):
        raise ValueError('tracking arrays must be finite')
    actual_s = np.interp(t, sampled.t, sampled.s) + lon
    actual_d = geometric + np.array([ref.at_s(float(s))[0] for s in actual_s])
    temporal_lat = actual_d - np.interp(t, sampled.t, sampled.d)
    return lon, temporal_lat


def correction_weight(times):
    t = np.asarray(times, dtype=float)
    if not np.all(np.isfinite(t)) or np.any(t < 0):
        raise ValueError('times must be finite nonnegative')
    return np.minimum(t / .02, 1.)


def residual_score(errors, bounds, times):
    e, b, t = (np.asarray(a, dtype=float) for a in (errors, bounds, times))
    if e.shape != b.shape or e.shape != t.shape or e.ndim != 1:
        raise ValueError('matching one-dimensional arrays required')
    if not all(np.all(np.isfinite(a)) for a in (e, b, t)) or np.any(b < 0):
        raise ValueError('finite errors and nonnegative bounds required')
    positive = t > 1e-12
    if not np.any(positive):
        raise ValueError('need positive-time observation')
    if np.any(np.abs(e[~positive]) > 1e-9):
        raise ValueError('nonzero initial true error unsupported')
    return float(max(0., np.max((np.abs(e[positive])-b[positive]) /
                                correction_weight(t[positive]))))


def calibration_quantile(scores, alpha):
    a = np.asarray(scores, dtype=float)
    if a.ndim != 1 or len(a) == 0 or not np.all(np.isfinite(a)) or np.any(a < 0):
        raise ValueError('scores must be nonempty finite nonnegative')
    if not np.isfinite(alpha) or not 0 < alpha < 1:
        raise ValueError('alpha must be in (0,1)')
    k = math.ceil((len(a)+1)*(1-alpha))
    if k > len(a):
        raise ValueError('insufficient calibration sample for requested tail')
    return float(np.sort(a)[k-1]), k


@dataclass(frozen=True)
class Stage7ResidualMargin:
    tracking_map: dict
    correction_lon_m: float
    correction_lat_m: float
    prediction_cv_m: np.ndarray
    epsilon: float
    budget_path: str
    budget_sha256: str
    arm: str = 'C'
    source: str = 'stage7_temporal_residual_calibrated_tracking_plus_stage5_cv'
    status: str = STATUS
    coverage_scope: str = ('synthetic open-loop tracker-sample temporal error; '
                          'no computation latency; CV undercoverage; not safety guarantee')

    @classmethod
    def from_yaml(cls, path, epsilon=.05):
        location = Path(path).resolve(strict=True)
        raw = location.read_bytes()
        doc = yaml.safe_load(raw)
        if doc.get('schema_version') != 1 or doc.get('kind') != 'stage7_temporal_residual':
            raise ValueError('invalid Stage7 residual map')
        if epsilon != EPSILON or doc.get('epsilon') != EPSILON or doc.get('status') not in (STATUS,STATUS_NEW_CV,STATUS_C2):
            raise ValueError('unsupported epsilon or status')
        if doc.get('calibration_seed_range') != [8100,8499] or doc.get('calibration_n') != 400:
            raise ValueError('calibration split must match protocol')
        correction = np.asarray(doc['correction_m'],dtype=float)
        cv = np.asarray(doc['prediction_cv_m'],dtype=float)
        if (correction.shape != (2,) or cv.shape != (8,) or
            not np.all(np.isfinite(correction)) or np.any(correction < 0) or
            not np.all(np.isfinite(cv)) or np.any(cv < 0) or cv[0] != 0):
            raise ValueError('invalid correction or prediction values')
        return cls(doc['base_tracking_map'],float(correction[0]),float(correction[1]),
                   cv,epsilon,str(location),sha256(raw).hexdigest(),
                   source='stage7_temporal_residual_calibrated_tracking_plus_' + ('stage7_cv' if doc['status'] in (STATUS_NEW_CV,STATUS_C2) else 'stage5_cv'),
                   status=doc['status'],coverage_scope='synthetic tracker-sample temporal error; no computational latency; check corresponding independent validation report; CV descriptive recording-disjoint validation; not safety guarantee')

    def tracking_profile(self, sampled):
        """Temporal ego-tracking component only, excluding other-car CV error."""
        times = np.asarray(sampled.t,dtype=float)
        knot_t = np.r_[0.,.02,np.arange(1.,8.)]
        base = evaluate_tracking_bounds(self.tracking_map,self.epsilon,sampled,times)
        kb = evaluate_tracking_bounds(self.tracking_map,self.epsilon,sampled,knot_t)
        lon = base.longitudinal_m + correction_weight(times)*self.correction_lon_m
        lat = base.lateral_m + correction_weight(times)*self.correction_lat_m
        klon = kb.longitudinal_m + correction_weight(knot_t)*self.correction_lon_m
        klat = kb.lateral_m + correction_weight(knot_t)*self.correction_lat_m
        return MarginProfile(lon,lat,(knot_t,klon,klat),base.out_of_support,
                             base.out_of_support_features)

    def profile(self, sampled):
        track = self.tracking_profile(sampled)
        kt,klon,klat = track.knots
        cv = np.interp(sampled.t,np.arange(8.),self.prediction_cv_m)
        kcv = np.interp(kt,np.arange(8.),self.prediction_cv_m)
        return MarginProfile(track.longitudinal_m+cv,track.lateral_m,
                             (kt,klon+kcv,klat),track.out_of_support,
                             track.out_of_support_features)
