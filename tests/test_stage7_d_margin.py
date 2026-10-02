from pathlib import Path
import numpy as np
import pytest
from src.funnel.stage7_d_margin import Stage7DMeasuredMargin
from src.funnel.stage7_residual import sample_case

ROOT=Path(__file__).resolve().parents[1]
def test_d_uses_own_tracking_plus_common_cv():
    m=Stage7DMeasuredMargin.from_yaml(ROOT/'config/stage7_D_tracking.yaml',ROOT/'config/prediction_cv_stage7.yaml')
    p=m.profile(sample_case(8100,'calibration').sampled)
    assert m.arm=='D'
    assert np.max(p.lateral_m)==pytest.approx(.3368675253606188)
    assert p.lateral_m[0]==0
    assert 'no_computational_latency' in m.status
    assert np.allclose(p.lateral_m,np.interp(sample_case(8100,'calibration').sampled.t,*p.knots[::2]))

def test_c_map_rejected_as_d_tracking():
    with pytest.raises(ValueError):
        Stage7DMeasuredMargin.from_yaml(ROOT/'config/stage7_temporal_margin.yaml',ROOT/'config/prediction_cv_stage7.yaml')

def test_wrong_d_epsilon_rejected():
    with pytest.raises(ValueError):
        Stage7DMeasuredMargin.from_yaml(ROOT/'config/stage7_D_tracking.yaml',ROOT/'config/prediction_cv_stage7.yaml',.1)

def test_d_tracking_initializes_body_heading_and_steering(monkeypatch):
    import src.funnel.stage7_d_tracking as tracking
    from src.planner.nlp import _sample,rk4_numpy
    from src.road import MergeRoad
    from src.model.params import REFERENCE_CAR as p
    from src.sim.sensor import NOISE_LEVELS
    road=MergeRoad();x=np.array([40.,-3.5,.05,18.,.02]);u=np.array([0.,.1])
    sam=_sample(np.array([x,rk4_numpy(x,u,.2)]),np.array([u]),np.array([0.,.2]),road,road.through[0],.02,p)
    captured={}
    class Plant:
        def __init__(self,*args):pass
        def reset(self,state,delta0):
            self.x=np.array(state);captured['state']=self.x.copy();captured['delta']=delta0
        def step(self,*args):pass
    monkeypatch.setattr(tracking,'Plant',Plant)
    tracking.track_d_plan(road,sam,NOISE_LEVELS['small'],9000)
    state=captured['state'];beta=np.arctan(p.lr/p.L*np.tan(.02))
    assert state[2]==pytest.approx(.05)
    assert captured['delta']==pytest.approx(.02)
    assert state[3]==pytest.approx(18*np.cos(beta))
    assert state[4]==pytest.approx(18*np.sin(beta))
    assert state[5]==pytest.approx(18*np.cos(beta)*np.tan(.02)/p.L)
    assert not np.isclose(state[2],sam.psi[0])

def test_d_tracking_profile_excludes_common_cv():
    m=Stage7DMeasuredMargin.from_yaml(ROOT/'config/stage7_D_tracking.yaml',ROOT/'config/prediction_cv_stage7.yaml')
    sam=sample_case(8100,'calibration').sampled
    tr=m.tracking_profile(sam);all_=m.profile(sam)
    assert np.max(tr.longitudinal_m)==pytest.approx(.09552350120522135)
    assert np.max(all_.longitudinal_m)>np.max(tr.longitudinal_m)
    assert np.array_equal(all_.lateral_m,tr.lateral_m)
    assert np.allclose(tr.longitudinal_m,np.interp(sam.t,tr.knots[0],tr.knots[1]))

def test_d2_separate_frozen_config_uses_tolerance_rank():
    import yaml
    doc=yaml.safe_load((ROOT/'config/stage7_D_tracking_d2.yaml').read_text(encoding='utf8'))
    assert doc['order_statistic']==398
    assert doc['validation_seed_range']==[10000,10399]
    assert doc['prior_validation_exposure'].startswith('9500..9899')
    d1=Stage7DMeasuredMargin.from_yaml(ROOT/'config/stage7_D_tracking.yaml',ROOT/'config/prediction_cv_stage7.yaml')
    d2=Stage7DMeasuredMargin.from_yaml(ROOT/'config/stage7_D_tracking_d2.yaml',ROOT/'config/prediction_cv_stage7.yaml')
    assert np.all(d2.tracking_longitudinal_m>=d1.tracking_longitudinal_m)
    assert np.all(d2.lateral_m>=d1.lateral_m)
