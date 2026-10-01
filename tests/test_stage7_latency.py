import json
from types import SimpleNamespace
import pytest
from src.sim.latency import LatencyModel


def diagnostics():
    return SimpleNamespace(work_units=100, as_row=lambda: {'work_units': 100, 'n_candidates': 4})


def test_wall_delay_rounds_up_and_ignores_legacy_work():
    model = LatencyModel(mode='wall')
    assert model.planning_ticks(diagnostics(), .101, .005, planner_family='nlp') == 21
    assert model.planning_seconds(diagnostics(), .101, planner_family='grid') == .101


def test_zero_and_legacy_family_contract():
    assert LatencyModel(mode='zero').planning_ticks(diagnostics(), 10., .005, planner_family='nlp') == 0
    with pytest.raises(ValueError, match='legacy grid'):
        LatencyModel().planning_seconds(diagnostics(), .1, planner_family='nlp')


def test_profile_persisted_features_and_family(tmp_path):
    path = tmp_path / 'profile.json'
    path.write_text(json.dumps({'schema': 'stage7_latency_profile_v1', 'seconds_fixed': .01,
        'feature_coefficients': {'n_candidates': .02}, 'planner_family': 'grid',
        'status': 'experimental_test_profile'}))
    model = LatencyModel.from_profile(path)
    assert model.planning_seconds(diagnostics(), 99., planner_family='grid') == pytest.approx(.09)
    assert len(model.profile_sha256) == 64
    with pytest.raises(ValueError, match='different planner'):
        model.planning_seconds(diagnostics(), .1, planner_family='nlp')


@pytest.mark.parametrize('wall', [-1, float('nan'), float('inf')])
def test_invalid_observed_time_rejected(wall):
    with pytest.raises(ValueError):
        LatencyModel(mode='wall').planning_seconds(diagnostics(), wall, planner_family='grid')


def test_missing_profile_feature_is_not_silently_zero():
    model = LatencyModel(mode='profile', feature_coefficients=(('absent', .1),),
                         planner_family='grid', profile_status='experimental')
    with pytest.raises(ValueError, match='missing or invalid'):
        model.planning_seconds(diagnostics(), .1, planner_family='grid')


def test_nlp_cache_and_uncached_cannot_share_profile_silently():
    model = LatencyModel(mode='profile', feature_coefficients=(('work_units', 0.),),
                         planner_family='nlp', planner_backend='CachedNlpPlanner',
                         profile_status='experimental')
    row = SimpleNamespace(as_row=lambda: {'work_units': 0, 'nlp_backend': 'NlpPlanner'})
    with pytest.raises(ValueError, match='backend mismatch'):
        model.planning_seconds(row, .1, planner_family='nlp')
