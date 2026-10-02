"""Synthetic timing-model tests; these never execute a driving benchmark."""
import json
import numpy as np
import pytest
from tools.stage7_latency_benchmark import (append_record,read_records,feature_row,
    fit_nonnegative,predict,make_profile,STATUS,SPLITS,FEATURES,describe)


def samples():
    return [{'x':np.array([float(i),float(i*i),float(i%3)]),'wall_s':.01+.002*i+.0001*i*i,
             'case_id':str(i),'cold':i==1,'seed':i} for i in range(1,10)]


def test_nonnegative_fit_recovers_affine_workload():
    values=samples();coef=fit_nonnegative(values)
    assert np.all(coef>=0)
    np.testing.assert_allclose(predict(values,coef),[v['wall_s'] for v in values],atol=1e-10)


def test_unknown_feature_is_unavailable_not_zero():
    row={'wall_s':.1,**dict.fromkeys(FEATURES['D'],1)}
    row['nlp_solver_iterations_total']=None
    vector,reason=feature_row('D',row)
    assert vector is None and 'unavailable' in reason


def test_forced_fallback_is_retained_but_excluded_from_fit():
    vector,reason=feature_row('B',{'forced_fallback':True})
    assert vector is None and 'forced_common_fallback' in reason


def test_resume_rejects_signature_mismatch_and_partial_line(tmp_path):
    path=tmp_path/'cases.jsonl'
    append_record(path,{'signature':'abc','case_id':'one','status':'error'})
    assert read_records(path,'abc')[0]['status']=='error'
    with pytest.raises(ValueError,match='signature'):read_records(path,'def')
    with path.open('a') as stream:stream.write('{bad')
    with pytest.raises(ValueError,match='partial/corrupt'):read_records(path,'abc')


def test_profile_calibration_uplift_and_validation_separation(tmp_path):
    rows=[]
    for split,seeds in SPLITS.items():
        for seed in seeds:
            plans=[]
            for k in range(1,5):
                offset=.03 if split=='calibration' else .01 if split=='validation' else 0
                plans.append({'wall_s':.01+.002*k+offset,'n_candidates':k,
                              'interaction_work_units':k*k,'interval_work_units':k%2})
            rows.append({'case_id':f'{split}{seed}','seed':seed,'arm':'B','split':split,
                         'status':'completed','summary':{'outcome':'timeout'},'plans':plans})
    contract={'source_sha256':{},'environment':{},'splits':SPLITS,'modes':['reactive'],
              't_max_s':6,'trace_enabled':False,'injected_latency':'zero',
              'tracking_coverage_enabled':False,'config_sha256':{}}
    profile=make_profile(rows,'B','sig',contract)
    assert profile['status']==STATUS
    assert profile['schema']=='stage7_latency_profile_v1'
    assert profile['planner_family']=='grid'
    assert profile['calibration_uplift_s']==pytest.approx(.03)
    assert profile['metrics']['validation']['all']['underprediction_rate']==0
    assert profile['metrics']['validation']['cold']['n']==3
    assert profile['expected_case_count']==9
    before=profile['seconds_fixed'],profile['feature_coefficients']
    for row in rows:
        if row['split']=='validation':
            for plan in row['plans']:plan['wall_s']+=1
    changed=make_profile(rows,'B','sig',contract)
    assert before==(changed['seconds_fixed'],changed['feature_coefficients'])
    assert changed['metrics']['validation']['all']['underprediction_rate']==1
    assert changed['status']==STATUS
    path=tmp_path/'profile.json';path.write_text(json.dumps(profile))
    from src.sim.latency import LatencyModel
    loaded=LatencyModel.from_profile(path)
    assert loaded.planner_family=='grid'
    assert loaded.seconds_fixed==profile['seconds_fixed']


def test_no_samples_is_not_evaluated():
    assert describe([],np.array([0.]))['status']=='NOT_EVALUATED'
    assert make_profile([],'D','sig',{})['status']=='NOT_EVALUATED'

def test_runner_persists_errors_and_resumes_without_real_benchmark(tmp_path,monkeypatch):
    import tools.stage7_latency_benchmark as module
    from src.funnel.stage7_residual import Stage7ResidualMargin
    from src.funnel.stage7_d_margin import Stage7DMeasuredMargin
    contract={'source_sha256':{},'environment':{},'splits':SPLITS,'modes':['reactive'],
              't_max_s':6,'trace_enabled':False,'injected_latency':'zero',
              'tracking_coverage_enabled':False,'config_sha256':{}}
    monkeypatch.setattr(module,'run_contract',lambda args:contract)
    monkeypatch.setattr(module,'source_hashes',lambda:{})
    monkeypatch.setattr(Stage7ResidualMargin,'from_yaml',classmethod(lambda cls,*a,**k:object()))
    monkeypatch.setattr(Stage7DMeasuredMargin,'from_yaml',classmethod(lambda cls,*a,**k:object()))
    calls=[]
    def fake(seed,arm,mode,args,policies):
        calls.append((seed,arm))
        if len(calls)==1:raise RuntimeError('synthetic case failure')
        return {'summary':{'outcome':'timeout'},'plans':[{'wall_s':.01,
                **dict.fromkeys(set(FEATURES['B'])|set(FEATURES['D']),1)}]}
    monkeypatch.setattr(module,'execute_case',fake)
    args=['--output-dir',str(tmp_path/'run'),'--c2-config','unused_c',
          '--d2-config','unused_d','--cv-config','unused_cv']
    assert module.main(args)==0
    assert len(calls)==27
    journal=tmp_path/'run'/'cases.jsonl'
    rows=[json.loads(s) for s in journal.read_text().splitlines()]
    assert len(rows)==27 and rows[0]['status']=='error'
    assert module.main(args+['--resume'])==0
    assert len(calls)==27
    assert module.main(args+['--resume','--retry-errors'])==0
    assert len(calls)==28
    rows=[json.loads(s) for s in journal.read_text().splitlines()]
    assert len(rows)==28 and rows[-1]['attempt']==2

def test_execute_case_uses_declared_common_configuration_without_simulating(monkeypatch):
    from types import SimpleNamespace
    import src.eval.scenarios as scenarios
    import src.eval.batch as batch
    import src.sim.loop as loop
    from tools.stage7_latency_benchmark import execute_case
    scenario=SimpleNamespace(start=object(),fleet=lambda mode:object())
    monkeypatch.setattr(scenarios,'design_scenario',lambda seed:scenario)
    monkeypatch.setattr(scenarios,'design_road',lambda:object())
    monkeypatch.setattr(batch,'initial_state_sha256',lambda x:'initial_hash')
    captured=[]
    def fake_run(road,start,cfg,**kwargs):
        captured.append(cfg)
        return SimpleNamespace(plans=[],unreleased_plans=[],tracking_coverage_frames=[],summary=lambda:{'outcome':'timeout'})
    monkeypatch.setattr(loop,'run',fake_run)
    for arm in ('B','C','D'):
        execute_case(0,arm,'reactive',SimpleNamespace(t_max=6.,tracking_coverage=False),{arm:object()})
    for config in captured:
        assert config.grid.deadline_completion_path is True
        assert config.grid.horizon==7
        assert config.grid.allowed_target_lane_indices is None
        assert config.traffic_carry_endpoint is False
        assert config.record_tracking_coverage is False
        assert config.latency.mode=='zero'
    assert captured[-1].nlp_cached is True
    assert captured[-1].planner_method=='nlp'
