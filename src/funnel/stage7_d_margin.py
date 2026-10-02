"""D-only measured tracking budget plus the common CV prediction budget."""
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path
import numpy as np
import yaml
from .margin import MarginProfile

@dataclass(frozen=True)
class Stage7DMeasuredMargin:
    time_s: np.ndarray
    longitudinal_m: np.ndarray
    lateral_m: np.ndarray
    epsilon: float
    budget_path: str
    budget_sha256: str
    prediction_budget_path: str
    prediction_budget_sha256: str
    calibration_nlp_sha256: str
    tracking_longitudinal_m: np.ndarray
    arm: str = 'D'
    source: str = 'stage7_D_own_temporal_tracking_plus_common_stage7_cv'
    status: str = 'experimental_D_own_tracking_no_computational_latency_no_traffic'
    coverage_scope: str = ('own successful cold-start no-traffic D trajectories; '
                           'tracker-sampled temporal error; no computational latency; '
                           'not validated on traffic-conditioned/replanned paths')

    @classmethod
    def from_yaml(cls,tracking_path,prediction_path,epsilon=.05):
        tp=Path(tracking_path).resolve(strict=True);pp=Path(prediction_path).resolve(strict=True)
        tr=tp.read_bytes();pr=pp.read_bytes();d=yaml.safe_load(tr);p=yaml.safe_load(pr)
        if epsilon!=.05 or d.get('epsilon')!=.05 or p.get('epsilon')!=.05:
            raise ValueError('D measured epsilon must be .05')
        if d.get('kind')!='stage7_D_own_tracking' or d.get('calibration_seed_range')!=[9100,9499]:
            raise ValueError('expected D own tracking calibration')
        if d.get('n_attempted')!=400 or d.get('n_success',0)<59:
            raise ValueError('D calibration incomplete or insufficient')
        if p.get('kind')!='stage7_cv_max_horizon_scale':
            raise ValueError('expected shared Stage7 CV component')
        b=np.asarray(d['tracking_bound_m'],dtype=float);cv=np.asarray(p['prediction_cv_m'],dtype=float)
        if b.shape!=(2,) or cv.shape!=(8,) or not np.all(np.isfinite(b)) or not np.all(np.isfinite(cv)) or np.any(b<0) or np.any(cv<0) or cv[0]!=0:
            raise ValueError('invalid D/CV budget')
        t=np.r_[0.,.02,np.arange(1.,8.)];w=np.minimum(t/.02,1)
        return cls(t,b[0]*w+np.interp(t,np.arange(8),cv),b[1]*w,epsilon,
                   str(tp),sha256(tr).hexdigest(),str(pp),sha256(pr).hexdigest(),d['nlp_source_sha256'],b[0]*w)

    def profile(self,sampled):
        t=np.asarray(sampled.t,dtype=float)
        if t.ndim!=1 or not np.all(np.isfinite(t)) or np.any(t<0) or np.any(t>7+1e-9):
            raise ValueError('D margin requires times0..7')
        return MarginProfile(np.interp(t,self.time_s,self.longitudinal_m),
                             np.interp(t,self.time_s,self.lateral_m),
                             (self.time_s,self.longitudinal_m,self.lateral_m))

    def tracking_profile(self,sampled):
        """D's own temporal tracking component, excluding common CV error."""
        t=np.asarray(sampled.t,dtype=float)
        if t.ndim!=1 or not np.all(np.isfinite(t)) or np.any(t<0) or np.any(t>7+1e-9):
            raise ValueError('D tracking margin requires times0..7')
        return MarginProfile(np.interp(t,self.time_s,self.tracking_longitudinal_m),
                             np.interp(t,self.time_s,self.lateral_m),
                             (self.time_s,self.tracking_longitudinal_m,self.lateral_m))
