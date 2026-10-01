import pytest
from tools.stage7_compare import summarize


def row(arm, outcome='merged'):
    return dict(seed=0, mode='reactive', arm=arm,margin_constant_m=.5 if arm=='B' else None,
        outcome=outcome,void=False,collision_observed=False,t_end=10.,t_max_config_s=40.,
        initial_state_sha256='same',latency_model_status='zero_latency_experiment',run_signature='test')


def test_paired_failure_ties_and_missing_are_preserved():
    report=summarize([row('A'),row('B'),row('C','unresolved_planning_emergency'),row('D')],.5,[0])
    assert report['paired_comparisons'][1]['a_wins']==1
    assert report['paired_comparisons'][0]['ties']==1
    assert report['groups']['reactive_C']['completion_time_penalized_mean_s']==40.
    assert report['groups']['non_reactive_D']['missing_seeds']==[0]


def test_different_initial_states_and_duplicate_variants_rejected():
    a,b=row('A'),row('B');b['initial_state_sha256']='different'
    with pytest.raises(ValueError,match='initial state'):
        summarize([a,b],.5,[0])
    with pytest.raises(ValueError,match='duplicate'):
        summarize([a,a],.5,[0])
