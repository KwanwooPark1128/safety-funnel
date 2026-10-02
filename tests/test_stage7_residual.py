from types import SimpleNamespace
import numpy as np
import pytest
from src.funnel.stage7_residual import (sample_case, temporal_errors, residual_score,
    calibration_quantile, correction_weight)
from src.tracker import Reference

def test_split_protection():
    for seed in (0,1000,1299,7000,7059,8500):
        with pytest.raises(ValueError):sample_case(seed,'calibration')
    assert sample_case(8100,'calibration').split=='calibration'

def test_temporal_lateral_includes_longitudinal_phase_error():
    sam=sample_case(8100,'calibration').sampled
    ref=Reference.from_sampled(sam,0)
    t=np.array([0.,1.,2.,3.]); lon=np.array([0.,-1.,-2.,-3.])
    geom=np.zeros(4)
    _,lat=temporal_errors(sam,SimpleNamespace(t=t,e_lon=lon,e_lat=geom))
    expected=np.array([ref.at_s(ref.at_time(ti)[0]+ei)[0] for ti,ei in zip(t,lon)])-np.interp(t,sam.t,sam.d)
    assert np.allclose(lat,expected)
    assert np.max(np.abs(lat))>0

def test_residual_dominates_every_calibration_sample():
    t=np.array([0.,.01,.02,.5,1.]); e=np.array([0.,.4,.8,.5,.2]); b=np.zeros(5)
    score=residual_score(e,b,t)
    assert score==pytest.approx(.8)
    assert np.all(e<=b+score*correction_weight(t)+1e-12)

def test_order_statistic_not_interpolated():
    q,k=calibration_quantile(np.arange(400),.05/3)
    assert k==395 and q==394
    with pytest.raises(ValueError):calibration_quantile([1.,2.],.01)

def test_nonzero_initial_error_rejected():
    with pytest.raises(ValueError):residual_score([1.,1.],[0.,0.],[0.,1.])

def test_live_stage7_maps_load_and_interpolate():
    from pathlib import Path
    from src.funnel.stage7_residual import Stage7ResidualMargin
    root=Path(__file__).resolve().parents[1]
    sam=sample_case(8100,'calibration').sampled
    for name in ('stage7_temporal_margin.yaml','stage7_temporal_margin_cv_v2.yaml'):
        m=Stage7ResidualMargin.from_yaml(root/'config'/name)
        profile=m.profile(sam)
        assert np.all(np.isfinite(profile.longitudinal_m))
        assert np.all(np.isfinite(profile.lateral_m))
        assert profile.longitudinal_m[0]==0
        assert profile.lateral_m[0]==0
        assert 'no_computational_latency' in m.status
        kt,lon,lat=profile.knots
        assert np.allclose(profile.longitudinal_m,np.interp(sam.t,kt,lon))
        assert np.allclose(profile.lateral_m,np.interp(sam.t,kt,lat))

def test_c2_fresh_candidate_has_predeclared_tolerance_rank():
    from pathlib import Path
    import yaml
    from scipy.stats import binom
    from src.funnel.stage7_residual import Stage7ResidualMargin
    root=Path(__file__).resolve().parents[1]
    doc=yaml.safe_load((root/'config/stage7_temporal_margin_c2.yaml').read_text(encoding='utf8'))
    assert doc['calibration_order_statistic']==int(binom.ppf(.95,400,1-.05/3))+1==398
    assert doc['validation_seed_range']==[12000,12399]
    m=Stage7ResidualMargin.from_yaml(root/'config/stage7_temporal_margin_c2.yaml')
    assert m.profile(sample_case(12000,'validation_c2').sampled).lateral_m[0]==0
    assert 'tolerance_rank' in m.status

def test_tracking_profile_excludes_cv_and_preserves_combined_profile():
    from pathlib import Path
    from src.funnel.stage7_residual import Stage7ResidualMargin
    root=Path(__file__).resolve().parents[1]
    sam=sample_case(12000,'validation_c2').sampled
    m=Stage7ResidualMargin.from_yaml(root/'config/stage7_temporal_margin_c2.yaml')
    tr=m.tracking_profile(sam);all_=m.profile(sam)
    assert np.allclose(all_.longitudinal_m-tr.longitudinal_m,np.interp(sam.t,np.arange(8),m.prediction_cv_m))
    assert np.array_equal(all_.lateral_m,tr.lateral_m)
    assert np.max(all_.longitudinal_m)>np.max(tr.longitudinal_m)
    assert tr.out_of_support==all_.out_of_support

def test_stage7_split_registry_has_no_seed_or_recording_overlap():
    from pathlib import Path
    import yaml
    root=Path(__file__).resolve().parents[1]
    d=yaml.safe_load((root/'config/stage7_splits.yaml').read_text(encoding='utf8'))
    sets=[set(range(a['seed_range'][0],a['seed_range'][1]+1)) for a in d['tracking'].values()]
    sets.append(set(range(1000,1300)))
    for i,a in enumerate(sets):
        for b in sets[i+1:]: assert a.isdisjoint(b)
    cv=d['cv_prediction']
    c=set(cv['stage7_calibration_recordings']);v=set(cv['stage7_validation_recordings']);old=set(cv['legacy_recordings'])
    assert c.isdisjoint(v) and c.isdisjoint(old) and v.isdisjoint(old)
