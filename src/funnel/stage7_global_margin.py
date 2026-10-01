"""Global C tracking ablation matching D2's margin family, not its data."""
from dataclasses import dataclass
from pathlib import Path
from hashlib import sha256
import numpy as np
import yaml
from .margin import MarginProfile
from .fit import plan_features

@dataclass(frozen=True)
class Stage7GlobalTrackingMargin:
    time_s: np.ndarray
    tracking_lon_m: np.ndarray
    lateral_m: np.ndarray
    prediction_cv_m: np.ndarray
    feature_support: dict
    epsilon: float
    budget_path: str
    budget_sha256: str
    prediction_budget_path: str
    prediction_budget_sha256: str
    arm: str = 'C'
    source: str = 'stage7_C_common_global_tracking_family_ablation'
    status: str = 'experimental_ablation_global_tracking_no_computational_latency'
    coverage_scope: str = ('diagnostic C-global versus C2 and D2; synthetic randomized '
                           'feasible candidates, exact initial pose, no latency/replanning')

    @classmethod
    def from_yaml(cls,tracking_path,prediction_path,epsilon=.05):
        tp=Path(tracking_path).resolve(strict=True);pp=Path(prediction_path).resolve(strict=True)
        tr=tp.read_bytes();pr=pp.read_bytes();d=yaml.safe_load(tr);p=yaml.safe_load(pr)
        if epsilon!=.05 or d.get('epsilon')!=.05 or p.get('epsilon')!=.05:
            raise ValueError('global ablation requires epsilon.05')
        if d.get('kind')!='stage7_C_global_tracking' or d.get('calibration_seed_range')!=[8100,8499] or d.get('n')!=400:
            raise ValueError('expected C global own calibration')
        if p.get('kind')!='stage7_cv_max_horizon_scale':raise ValueError('expected common CV')
        b=np.asarray(d['tracking_bound_m'],dtype=float);cv=np.asarray(p['prediction_cv_m'],dtype=float)
        if b.shape!=(2,) or cv.shape!=(8,) or not np.all(np.isfinite(b)) or not np.all(np.isfinite(cv)) or np.any(b<0) or np.any(cv<0) or cv[0]!=0:
            raise ValueError('invalid tracking/CV arrays')
        t=np.r_[0.,.02,np.arange(1.,8.)];w=np.minimum(t/.02,1)
        return cls(t,b[0]*w,b[1]*w,cv,d['feature_support'],epsilon,str(tp),sha256(tr).hexdigest(),str(pp),sha256(pr).hexdigest())

    def tracking_profile(self,sampled):
        t=np.asarray(sampled.t,dtype=float)
        if t.ndim!=1 or not np.all(np.isfinite(t)) or np.any(t<0) or np.any(t>7+1e-9):raise ValueError('timesmustbe0..7')
        features=plan_features(sampled)
        outside=tuple(k for k,v in features.items() if v<self.feature_support[k]['min']-1e-12 or v>self.feature_support[k]['max']+1e-12)
        return MarginProfile(np.interp(t,self.time_s,self.tracking_lon_m),np.interp(t,self.time_s,self.lateral_m),
                             (self.time_s,self.tracking_lon_m,self.lateral_m),bool(outside),outside)

    def profile(self,sampled):
        track=self.tracking_profile(sampled);t,lon,lat=track.knots
        return MarginProfile(track.longitudinal_m+np.interp(sampled.t,np.arange(8),self.prediction_cv_m),
                             track.lateral_m,(t,lon+np.interp(t,np.arange(8),self.prediction_cv_m),lat),
                             track.out_of_support,track.out_of_support_features)
