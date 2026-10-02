"""Global tracking family ablation is explicit and separate from C2/D2."""
from pathlib import Path
import numpy as np
import pytest
from src.funnel.stage7_global_margin import Stage7GlobalTrackingMargin
from src.funnel.stage7_residual import sample_case
ROOT=Path(__file__).resolve().parents[1]

def test_global_family_separates_tracking_and_prediction():
    m=Stage7GlobalTrackingMargin.from_yaml(ROOT/'config/stage7_C_global_tracking.yaml',ROOT/'config/prediction_cv_stage7.yaml')
    sam=sample_case(13000,'validation_global').sampled
    tr=m.tracking_profile(sam);full=m.profile(sam)
    assert m.arm=='C' and 'ablation' in m.status
    assert tr.longitudinal_m[0]==0 and tr.lateral_m[0]==0
    assert np.ptp(tr.longitudinal_m[1:])==0
    assert np.ptp(tr.lateral_m[1:])==0
    assert np.allclose(full.longitudinal_m-tr.longitudinal_m,np.interp(sam.t,np.arange(8),m.prediction_cv_m))
    assert np.array_equal(full.lateral_m,tr.lateral_m)

def test_other_tracking_families_rejected():
    for name in ('stage7_temporal_margin_c2.yaml','stage7_D_tracking_d2.yaml'):
        with pytest.raises(ValueError):
            Stage7GlobalTrackingMargin.from_yaml(ROOT/'config'/name,ROOT/'config/prediction_cv_stage7.yaml')
