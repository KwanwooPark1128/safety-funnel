"""Counterexamples for the independent D checker, without changing NLP ranking."""
import numpy as np
import pytest
from src.planner.nlp import NlpConfig,_sample,rk4_numpy,validate_trajectory
from src.funnel.margin import NoMargin
from src.road.road import MergeRoad


def straight_sample(speed=10.,heading=0.):
    road=MergeRoad();times=np.array([0.,.2,.4]);u=np.zeros((2,2))
    nodes=[np.array([40.,0.,heading,speed,0.])]
    for control in u:nodes.append(rk4_numpy(nodes[-1],control,.2))
    sample=_sample(np.array(nodes),u,times,road,road.through[0],.02,NlpConfigParams())
    return road,sample


def NlpConfigParams():
    from src.model.params import REFERENCE_CAR
    return REFERENCE_CAR


def test_validator_default_floor_rejects_subfloor_consistent_trajectory():
    road,sam=straight_sample(.5)
    result=validate_trajectory(sam,road,(),NoMargin().profile(sam))
    assert result['accepted'] is False
    assert result['violations']['speed']==pytest.approx(.5)
    assert result['speed_floor_mps_checked']==1.
    assert result['initial_state_checked'] is False


def test_validator_uses_actual_configured_speed_floor():
    road,sam=straight_sample(4.5)
    assert validate_trajectory(sam,road,(),NoMargin().profile(sam))['accepted']
    result=validate_trajectory(sam,road,(),NoMargin().profile(sam),config=NlpConfig(speed_floor_mps=5.))
    assert result['accepted'] is False
    assert result['violations']['speed']==pytest.approx(.5)


def test_validator_checks_fixed_solver_heading_domain():
    road,sam=straight_sample(10.,.6)
    result=validate_trajectory(sam,road,(),NoMargin().profile(sam))
    assert result['violations']['heading']==pytest.approx(.1)
    assert result['heading_limit_rad_checked']==.5


def test_validator_checks_requested_initial_state_and_output_consistency():
    road,sam=straight_sample()
    initial=sam.candidate.state_nodes[0].copy()
    assert validate_trajectory(sam,road,(),NoMargin().profile(sam),initial_state=initial)['accepted']
    wrong=initial.copy();wrong[0]-=.5
    result=validate_trajectory(sam,road,(),NoMargin().profile(sam),initial_state=wrong)
    assert result['accepted'] is False
    assert result['initial_state_checked'] is True
    assert result['violations']['initial_state']==pytest.approx(.5)
    sam.s[0]+=.1
    result=validate_trajectory(sam,road,(),NoMargin().profile(sam),initial_state=initial)
    assert result['violations']['initial_output_consistency']==pytest.approx(.1)
    assert result['accepted'] is False


def test_validator_refuses_invalid_initial_contract():
    road,sam=straight_sample()
    with pytest.raises(ValueError,match='initial_state'):
        validate_trajectory(sam,road,(),NoMargin().profile(sam),initial_state=[1.,2.])
