from types import SimpleNamespace
import numpy as np

from src.eval.batch import DesignCase, run_design_case


def backend_log(frames=None):
    log = SimpleNamespace(summary=lambda: {'outcome': 'merged', 'void': False, 't_end': .08},
                          collision_actor_id=None, plans=[])
    if frames is not None:
        log.frames = frames
    return log


def test_design_batch_audits_truth_without_changing_outcome_or_frames():
    t = np.arange(5)*.02
    frames = dict(t=t, X=40.+10.*t, Y=np.zeros(5), psi=np.zeros(5), vx=np.full(5, 10.),
                  vy=np.zeros(5), r=np.zeros(5), delta=t, a=np.zeros(5))
    preserved = {key: value.copy() for key, value in frames.items()}
    log = backend_log(frames)
    row = run_design_case(DesignCase(0, 'reactive', 'A'), backend=lambda *a, **kw: log)
    assert row['outcome'] == 'merged'
    assert row['actual_constraint_audit']['status'] == 'VIOLATIONS_OBSERVED'
    assert 'abs_steering_rate_radps' in row['actual_constraint_audit']['failed_checks']
    for key in frames:
        np.testing.assert_array_equal(frames[key], preserved[key])


def test_design_batch_does_not_reconstruct_missing_historical_truth():
    row = run_design_case(DesignCase(0, 'reactive', 'A'), backend=lambda *a, **kw: backend_log())
    audit = row['actual_constraint_audit']
    assert audit['status'] == 'NOT_EVALUATED'
    assert audit['reason'] == 'missing_fields'
    assert not audit['metrics']


def test_design_batch_does_not_promote_partial_old_trace_to_audit():
    log = backend_log({'t': np.arange(5)*.02, 's': np.ones(5), 'd': np.zeros(5)})
    row = run_design_case(DesignCase(0, 'reactive', 'A'), backend=lambda *a, **kw: log)
    assert row['actual_constraint_audit']['status'] == 'NOT_EVALUATED'
    assert 'X' in row['actual_constraint_audit']['missing_fields']
